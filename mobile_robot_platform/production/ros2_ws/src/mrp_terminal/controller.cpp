// One FollowPath action and one command owner, including the final approach.
#include <algorithm>
#include <atomic>
#include "control_utils.hpp"
#include "axis_cost.hpp"
#include <cmath>
#include <mutex>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include "nmpc.hpp"
#include <nav2_core/controller.hpp>
#include <nav2_core/controller_exceptions.hpp>
#include <nav2_costmap_2d/footprint_collision_checker.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace mrp_terminal {
using Pose = geometry_msgs::msg::PoseStamped;
using Cmd = geometry_msgs::msg::TwistStamped;
using Map = nav2_costmap_2d::Costmap2D;
using Node = rclcpp_lifecycle::LifecycleNode;

class Controller : public nav2_core::Controller {
protected:
  pluginlib::ClassLoader<nav2_core::Controller> loader_{"nav2_core", "nav2_core::Controller"};
  nav2_core::Controller::Ptr cruise_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp_lifecycle::LifecyclePublisher<Pose>::SharedPtr tracking_pose_;
  Pose goal_;
  std::atomic<double> cap_{0.};
  double speed_, yaw_rate_, accel_, angular_accel_, range_, band_;
  double position_gain_, heading_gain_, lateral_speed_ = 0., lateral_gain_ = 0.;
  bool lateral_ = false, tracking_ = false;
  double damping_ = 0.;

  void checkMotion(const Pose & pose, const geometry_msgs::msg::Twist & twist) {
    const double brake = std::max(std::hypot(twist.linear.x, twist.linear.y)/accel_,
                                  std::abs(twist.angular.z)/angular_accel_);
    if (!std::isfinite(brake) || !std::isfinite(twist.angular.z)) throw nav2_core::NoValidControl("Invalid terminal velocity");
    check(pose, twist.linear.x, twist.linear.y, twist.angular.z, .1 + brake/2);
  }

  // Check the entire padded outline through reaction and braking, not just
  // the centre cell. Collision Monitor and the independent grid check remain on.
  void check(const Pose & pose, double vx, double vy, double w, double horizon) {
    auto * grid = map_->getCostmap();
    auto footprint = map_->getRobotFootprint();
    if (footprint.size() < 3) throw nav2_core::NoValidControl("Missing terminal footprint");
    std::unique_lock<Map::mutex_t> lock(*grid->getMutex());
    nav2_costmap_2d::FootprintCollisionChecker<Map *> checker(grid);
    double radius = 0.;
    for (auto & p : footprint) radius = std::max(radius, std::hypot(p.x, p.y));
    double x = pose.pose.position.x, y = pose.pose.position.y, yaw = tf2::getYaw(pose.pose.orientation);
    int steps = std::max(1, int(std::ceil(2*horizon*(std::abs(vx)+std::abs(vy)+radius*std::abs(w))/grid->getResolution())));
    double dt = horizon/steps;
    for (int i=0; i<=steps; ++i) {
      if (checker.footprintCostAtPose(x,y,yaw,footprint) >= nav2_costmap_2d::LETHAL_OBSTACLE)
        throw nav2_core::NoValidControl("Terminal approach blocked");
      double c = std::cos(yaw + w*dt/2), s = std::sin(yaw + w*dt/2);
      x += (vx*c - vy*s)*dt;
      y += (vx*s + vy*c)*dt;
      yaw += w*dt;
    }
  }

public:
  void configure(const Node::WeakPtr & parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override {
    auto n = parent.lock();
    if (!n) throw nav2_core::ControllerException("Missing controller node");
    tf_ = tf; map_ = map;
    tracking_pose_ = n->create_publisher<Pose>("terminal_tracking_pose", 10);
    auto param = [&](const std::string & key, auto fallback) {
      auto path = name + "." + key;
      if (!n->has_parameter(path)) n->declare_parameter(path, fallback);
      return n->get_parameter(path).get_value<decltype(fallback)>();
    };
    auto plugin = param("cruise_plugin", std::string());
    if (plugin.empty() || plugin == "mrp_terminal::Controller")
      throw nav2_core::ControllerException("Invalid cruise plugin");
    range_ = param("terminal_range", 0.);
    band_ = param("terminal_band", 0.);
    cap_ = speed_ = param("terminal_speed", 0.);
    accel_ = param("terminal_accel", 0.);
    yaw_rate_ = param("terminal_yaw_rate", 0.);
    angular_accel_ = param("terminal_angular_accel", 0.);
    position_gain_ = param("terminal_position_gain", .8);
    heading_gain_ = param("terminal_heading_gain", 4.);
    lateral_ = param("terminal_lateral", false);
    if (lateral_) {
      damping_ = param("terminal_damping", 0.);
      if (!std::isfinite(damping_) || damping_ < 0. || damping_ > .5)
        throw nav2_core::ControllerException("Invalid terminal damping");
    }
    lateral_speed_ = param("terminal_lateral_speed", speed_);
    lateral_gain_ = param("terminal_lateral_gain", position_gain_);
    for (auto x : {range_, band_, speed_, accel_, yaw_rate_, angular_accel_, position_gain_, heading_gain_})
      if (!(x > 0) || !std::isfinite(x)) throw nav2_core::ControllerException("Invalid terminal limits");
    if (!std::isfinite(lateral_speed_) || lateral_speed_ < 0. || !std::isfinite(lateral_gain_) || lateral_gain_ < 0.)
      throw nav2_core::ControllerException("Invalid lateral terminal limits");
    if (lateral_ && (!(lateral_speed_ > 0) || !(lateral_gain_ > 0)))
      throw nav2_core::ControllerException("Invalid lateral terminal limits");
    cruise_ = loader_.createSharedInstance(plugin);
    cruise_->configure(parent, name, tf, map);
  }
  void activate() override { tracking_ = false; cruise_->activate(); tracking_pose_->on_activate(); }
  void deactivate() override { tracking_pose_->on_deactivate(); cruise_->deactivate(); }
  void cleanup() override { cruise_->cleanup(); cruise_.reset(); tracking_pose_.reset(); }
  void reset() override { tracking_ = false; cruise_->reset(); }
  bool cancel() override { return tracking_ || cruise_->cancel(); }
  void setSpeedLimit(const double & limit, const bool & percent) override {
    cruise_->setSpeedLimit(limit,percent);
    cap_ = speedCap(speed_, limit, percent);
  }
  void setPlan(const nav_msgs::msg::Path & path) override {
    if (path.poses.empty()) throw nav2_core::InvalidPath("Empty terminal path");
    Pose next = path.poses.back();
    if (next.header.frame_id.empty()) next.header.frame_id = path.header.frame_id;
    if (next.header.frame_id != goal_.header.frame_id || next.pose != goal_.pose) tracking_ = false;
    goal_ = next;
    cruise_->setPlan(path);
  }
  Cmd computeVelocityCommands(const Pose & pose, const geometry_msgs::msg::Twist & velocity,
                              nav2_core::GoalChecker * checker) override {
    Pose target = goal_;
    target.header.stamp = pose.header.stamp;
    try {
      target = tf_->transform(target, pose.header.frame_id, tf2::durationFromSec(.1));
    } catch (const tf2::TransformException & e) { throw nav2_core::ControllerTFError(e.what()); }
    const double yaw = tf2::getYaw(target.pose.orientation);
    const double dx = target.pose.position.x-pose.pose.position.x;
    const double dy = target.pose.position.y-pose.pose.position.y;
    const double d = dx*std::cos(yaw)+dy*std::sin(yaw);
    const double lateral = -dx*std::sin(yaw)+dy*std::cos(yaw);
    const double theta = std::remainder(tf2::getYaw(pose.pose.orientation)-yaw, 2*M_PI);
    const double distance = std::hypot(dx,dy);
    if (!tracking_ && distance <= range_) {
      if (lateral_) {
        tracking_ = true;
      } else if (d > 0 && std::abs(lateral) <= d && std::abs(theta) < M_PI/2 &&
                 velocity.linear.x >= 0 &&
                 velocity.linear.x*velocity.linear.x/(2*accel_) + .1*velocity.linear.x < d) {
        tracking_ = true;
      }
    }
    if (!tracking_) return cruise_->computeVelocityCommands(pose,velocity,checker);
    Cmd out;
    out.header = pose.header;
    if (lateral_) {
      // Three-axis P by default, PD only with explicit velocity feedback.
      if (!std::isfinite(velocity.linear.x) || !std::isfinite(velocity.linear.y) ||
          !std::isfinite(velocity.angular.z))
        throw nav2_core::NoValidControl("Missing finite odometry velocity");
      if (distance > band_*.5) {
        const double c = std::cos(tf2::getYaw(pose.pose.orientation));
        const double s = std::sin(tf2::getYaw(pose.pose.orientation));
        const double ex = dx*c + dy*s;
        const double ey = -dx*s + dy*c;
        out.twist.linear.x = poseRate(ex, velocity.linear.x, position_gain_, damping_, speed_);
        out.twist.linear.y = poseRate(ey, velocity.linear.y, lateral_gain_, damping_, lateral_speed_);
      }
      out.twist.angular.z = poseRate(-theta, velocity.angular.z, heading_gain_, damping_, yaw_rate_);
    } else {
      // Tangent to a quadratic cross-track profile e(s) proportional to s^2.
      // Speed decays with distance to leave time for heading convergence.
      double reference = 0.;
      if (distance > band_*.5) {
        if (d <= 0.) throw nav2_core::NoValidControl("Terminal plane passed");
        reference = std::atan2(2*lateral,d);
        const double closing = std::max(0.,std::cos(reference-theta));
        const double v = std::min({speed_, position_gain_*d, std::sqrt(accel_*d)});
        out.twist.linear.x = v*closing*closing;
      }
      out.twist.angular.z = std::clamp(heading_gain_*(reference-theta), -yaw_rate_, yaw_rate_);
    }
    limitTranslation(out.twist, cap_.load());
    checkMotion(pose, velocity);
    checkMotion(pose, out.twist);
    tracking_pose_->publish(pose);
    return out;
  }
};
class OmniController : public Controller {};

class NmpcController : public Controller {
  DualSteerNmpc solver_;
  bool cruise_first_ = false;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64MultiArray>::SharedPtr steer_targets_;
  PathCursor path_;
  std::string path_frame_;
  EstimateClock clock_;
  double lookahead_ = .65, fine_speed_ = .05, fine_switch_ = .08;
  double straight_length_ = 0., straight_tolerance_ = 0.;
  double steer_est_[2] = {0., 0.}, last_target_[2] = {0., 0.};


  template <typename T>
  T param(const rclcpp_lifecycle::LifecycleNode::SharedPtr & n, const std::string & name,
          const std::string & key, T fallback) {
    const auto path = name + "." + key;
    if (!n->has_parameter(path)) n->declare_parameter(path, fallback);
    return n->get_parameter(path).get_value<T>();
  }

  void moveSteerEstimate(double dt) {
    for (int i = 0; i < 2; ++i) {
      const auto & w = solver_.params().wheel[i];
      const double limit = w.steer_rate * dt;
      const double delta = std::clamp(DualSteerNmpc::wrap(last_target_[i] - steer_est_[i]), -limit, limit);
      steer_est_[i] = std::clamp(steer_est_[i] + delta, w.steer_min, w.steer_max);
    }
  }

  void targetsFor(const Cmd & command, double * angles, double * speeds) const {
    const auto & p = solver_.params();
    for (int i = 0; i < 2; ++i) {
      const double vx = command.twist.linear.x - p.wheel[i].y * command.twist.angular.z;
      const double vy = command.twist.linear.y + p.wheel[i].x * command.twist.angular.z;
      const double speed = std::hypot(vx, vy);
      if (speed < 1e-9) {
        angles[i] = steer_est_[i];
        speeds[i] = 0.;
        continue;
      }
      const double base = std::atan2(vy, vx);
      bool found = false;
      double best = steer_est_[i], best_delta = 1e9, sign = 1.;
      for (int turn = -2; turn <= 2; ++turn) {
        const double angle = base + turn * M_PI;
        if (angle < p.wheel[i].steer_min - 1e-9 || angle > p.wheel[i].steer_max + 1e-9) continue;
        const double delta = std::abs(DualSteerNmpc::wrap(angle - steer_est_[i]));
        if (!found || delta < best_delta) {
          found = true; best_delta = delta; best = angle;
          sign = (turn % 2 == 0) ? 1. : -1.;
        }
      }
      angles[i] = best;
      speeds[i] = found ? sign * speed / std::max(1e-6, p.wheel[i].radius) : 0.;
    }
  }

  void publishSteerState(const double angle[2], const double speed[2], double mode) {
    if (!steer_targets_) return;
    std_msgs::msg::Float64MultiArray msg;
    msg.layout.dim.resize(1);
    msg.layout.dim[0].label = "estimated_steer_1,estimated_steer_2,target_1,target_2,wheel_speed_1,wheel_speed_2,mode";
    msg.layout.dim[0].size = msg.layout.dim[0].stride = 7;
    // [estimated steer 1/2, target steer 1/2, wheel speed 1/2, mode] where mode 0=NMPC, 1=fine, 2=cruise fallback
    msg.data = {steer_est_[0], steer_est_[1], angle[0], angle[1], speed[0], speed[1], mode};
    steer_targets_->publish(msg);
  }

  void publishSteer(const Cmd & command, double mode = 0.) {
    double angle[2], speed[2];
    targetsFor(command, angle, speed);
    for (int i = 0; i < 2; ++i) last_target_[i] = angle[i];
    publishSteerState(angle, speed, mode);
  }

public:
  void configure(const Node::WeakPtr & parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override {
    Controller::configure(parent, name, tf, map);
    auto n = parent.lock();
    if (!n) throw nav2_core::ControllerException("Missing controller node");
    steer_targets_ = n->create_publisher<std_msgs::msg::Float64MultiArray>("terminal_steer_targets", 10);
    cruise_first_ = param<bool>(n, name, "terminal_cruise_first", false);
    NmpcParams p;
    p.horizon = std::max(8, int(param<int>(n, name, "terminal_nmpc_horizon", 30)));
    p.dt = param<double>(n, name, "terminal_nmpc_dt", .05);
    p.samples = std::max(8, int(param<int>(n, name, "terminal_nmpc_samples", 96)));
    p.iterations = std::max(1, int(param<int>(n, name, "terminal_nmpc_iterations", 2)));
    p.elites = std::clamp(p.samples / 16, 2, 12);
    p.forward = param<double>(n, name, "terminal_speed", 1.2);
    p.reverse = param<double>(n, name, "terminal_reverse", .5);
    p.lateral = param<double>(n, name, "terminal_lateral_limit", .5);
    p.yaw_rate = param<double>(n, name, "terminal_yaw_rate", 1.0471975511965976);
    p.linear_accel = param<double>(n, name, "terminal_accel", .5);
    p.angular_accel = param<double>(n, name, "terminal_angular_accel", 2.);
    auto xs = param<std::vector<double>>(n, name, "terminal_wheel_x", {.245, -.245});
    auto ys = param<std::vector<double>>(n, name, "terminal_wheel_y", {.2, -.2});
    auto mins = param<std::vector<double>>(n, name, "terminal_steer_min", {-1.8325957145940461, -1.8325957145940461});
    auto maxs = param<std::vector<double>>(n, name, "terminal_steer_max", {1.8325957145940461, 1.8325957145940461});
    auto rates = param<std::vector<double>>(n, name, "terminal_steer_rate", {1.5707963267948966, 1.5707963267948966});
    auto radii = param<std::vector<double>>(n, name, "terminal_wheel_radius", {.075, .075});
    auto speeds = param<std::vector<double>>(n, name, "terminal_wheel_max_speed", {18., 18.});
    if (xs.size() != 2 || ys.size() != 2 || mins.size() != 2 || maxs.size() != 2 ||
        rates.size() != 2 || radii.size() != 2 || speeds.size() != 2)
      throw nav2_core::ControllerException("Dual-steer NMPC needs two wheel descriptors");
    for (int i = 0; i < 2; ++i) {
      p.wheel[i] = {xs[i], ys[i], mins[i], maxs[i], rates[i], radii[i], speeds[i]};
      if (!(p.wheel[i].steer_rate > 0) || !(p.wheel[i].max_wheel_speed > 0) ||
          !(p.wheel[i].radius > 0) || p.wheel[i].steer_min >= p.wheel[i].steer_max)
        throw nav2_core::ControllerException("Invalid dual-steer wheel limits");
    }
    if (!std::isfinite(p.dt) || !(p.dt > 0) || !(p.forward > 0) || !(p.reverse > 0) || !(p.lateral > 0) ||
        !(p.yaw_rate > 0) || !(p.linear_accel > 0) || !(p.angular_accel > 0))
      throw nav2_core::ControllerException("Invalid dual-steer NMPC limits");
    solver_.setParams(p);
    lookahead_ = std::max(.15, param<double>(n, name, "terminal_nmpc_lookahead", .65));
    fine_switch_ = std::max(.01, param<double>(n, name, "terminal_fine_switch", .08));
    const double fine_speed = param<double>(n, name, "terminal_fine_speed", .05);
    if (!std::isfinite(fine_speed) || fine_speed <= 0.)
      throw nav2_core::ControllerException("Invalid terminal fine speed");
    fine_speed_ = std::min({p.forward, p.reverse, fine_speed});
    straight_length_ = param<double>(n, name, "terminal_straight_length", 0.);
    straight_tolerance_ = param<double>(n, name, "terminal_straight_tolerance", 0.);
  }
  void activate() override { clock_ = {}; Controller::activate(); if (steer_targets_) steer_targets_->on_activate(); }
  void deactivate() override { if (steer_targets_) steer_targets_->on_deactivate(); Controller::deactivate(); }
  void cleanup() override { Controller::cleanup(); steer_targets_.reset(); }
  void reset() override { Controller::reset(); path_ = {}; clock_ = {}; solver_.reset(); }
  void setPlan(const nav_msgs::msg::Path & path) override {
    Controller::setPlan(path);
    path_ = {};
    path_frame_ = path.header.frame_id.empty() ? goal_.header.frame_id : path.header.frame_id;
    for (const auto & point : path.poses)
      path_.append({point.pose.position.x, point.pose.position.y, tf2::getYaw(point.pose.orientation)});
    solver_.reset();
  }
  Cmd computeVelocityCommands(const Pose & pose, const geometry_msgs::msg::Twist & velocity,
                              nav2_core::GoalChecker * checker) override {
    if (path_.points.empty()) throw nav2_core::InvalidPath("Missing NMPC path");
    Pose current = pose;
    try {
      if (!path_frame_.empty() && pose.header.frame_id != path_frame_)
        current = tf_->transform(pose, path_frame_, tf2::durationFromSec(.1));
    } catch (const tf2::TransformException & e) { throw nav2_core::ControllerTFError(e.what()); }
    moveSteerEstimate(clock_.elapsed(rclcpp::Time(pose.header.stamp).nanoseconds(), solver_.params().dt));
    const double cx = current.pose.position.x, cy = current.pose.position.y;
    const double cyaw = tf2::getYaw(current.pose.orientation);
    bool final;
    const auto [tx, ty, tyaw] = path_.target(cx, cy, lookahead_, final);
    // Only hand over on the last stretch, even when a loop passes close to its end.
    if (cruise_first_ && !tracking_) {
      const auto & goal = path_.points.back();
      if (path_.arc.back() - path_.progress > range_ ||
          std::hypot(goal.x - cx, goal.y - cy) > range_) {
        auto cruise = cruise_->computeVelocityCommands(pose, velocity, checker);
        publishSteer(cruise, 2.);
        return cruise;
      }
      tracking_ = true;
    }
    const double dx = tx - cx, dy = ty - cy, distance = std::hypot(dx, dy);
    Cmd out;
    out.header = pose.header;

    if (final && distance < fine_switch_) {
      const double xy_band = std::max(1e-6, band_);
      const double yaw_error = DualSteerNmpc::wrap(tyaw - cyaw);
      const double linear_speed = std::hypot(velocity.linear.x, velocity.linear.y);
      if (distance > xy_band) {
        if (std::abs(velocity.angular.z) <= 1e-6) {
          const double v = std::min({fine_speed_, 6.*distance, std::sqrt(2.*accel_*distance)});
          const double ux = dx / distance * v, uy = dy / distance * v;
          const double c = std::cos(cyaw), s = std::sin(cyaw);
          out.twist.linear.x = c*ux + s*uy;
          out.twist.linear.y = -s*ux + c*uy;
        }
      } else if (linear_speed <= 1e-6 && std::abs(yaw_error) > std::max(1e-5, band_ / 2.)) {
        const double limit = std::min(.35, yaw_rate_);
        out.twist.angular.z = std::clamp(2.*yaw_error, -limit, limit);
      }
    } else {
      NmpcState state;
      state.x = cx; state.y = cy; state.yaw = cyaw;
      state.steer[0] = steer_est_[0]; state.steer[1] = steer_est_[1];
      state.vx = velocity.linear.x; state.vy = velocity.linear.y; state.w = velocity.angular.z;
      double reference = tyaw;
      // The primary solver does not call the fallback MPPI critic. Apply the
      // same directed tangent to its yaw reference, never to the stored goal.
      if (!final && straight_length_ > 0.) {
        const auto & arc = path_.arc;
        const size_t first = (std::upper_bound(arc.begin(), arc.end(), path_.progress) - arc.begin()) - 1;
        const auto stop = std::lower_bound(arc.begin()+first, arc.end(), path_.progress+straight_length_);
        const size_t count = std::min<size_t>(arc.end()-arc.begin()-first, stop-(arc.begin()+first)+1);
        auto line = straightAhead({cx, cy}, count, [&](size_t i) {
          const auto & point = path_.points[first+i];
          return PathPoint{point.x, point.y};
        }, straight_length_, straight_tolerance_);
        // A grid planner may use zero yaw for *all* intermediate poses.
        // During the final approach release to the requested goal orientation.
        if (arc.back()-path_.progress < straight_length_)
          reference = path_.points.back().yaw;
        reference += line.strength * DualSteerNmpc::wrap(line.yaw-reference);
      }
      auto solution = solver_.solve(state, tx, ty, reference);
      const auto & p = solver_.params();
      double scale = 1.;
      for (int i = 0; i < 2; ++i)
        if (std::abs(solution.wheel_speed[i]) > p.wheel[i].max_wheel_speed)
          scale = std::min(scale, p.wheel[i].max_wheel_speed / std::abs(solution.wheel_speed[i]));
      out.twist.linear.x = solution.vx * scale;
      out.twist.linear.y = solution.vy * scale;
      out.twist.angular.z = solution.w * scale;
    }
    const bool fallback = checkedCommand<nav2_core::NoValidControl>(velocity, out, cap_.load(),
      [&](const auto & twist) { checkMotion(pose, twist); },
      [&]() { return cruise_->computeVelocityCommands(pose, velocity, checker); });
    publishSteer(out, fallback ? 2. : (final && distance < fine_switch_ ? 1. : 0.));
    if (!fallback) tracking_pose_->publish(pose);
    return out;
  }
};
}  // namespace mrp_terminal
PLUGINLIB_EXPORT_CLASS(mrp_terminal::Controller, nav2_core::Controller)
PLUGINLIB_EXPORT_CLASS(mrp_terminal::OmniController, nav2_core::Controller)
PLUGINLIB_EXPORT_CLASS(mrp_terminal::NmpcController, nav2_core::Controller)
