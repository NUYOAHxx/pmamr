// One FollowPath action and one command owner, including the final approach.
#include <algorithm>
#include <cmath>
#include <mutex>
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

class Controller final : public nav2_core::Controller {
  pluginlib::ClassLoader<nav2_core::Controller> loader_{"nav2_core", "nav2_core::Controller"};
  nav2_core::Controller::Ptr cruise_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp_lifecycle::LifecyclePublisher<Pose>::SharedPtr tracking_pose_;
  Pose goal_;
  double speed_, cap_, yaw_rate_, accel_, angular_accel_, range_, band_;
  double position_gain_, heading_gain_;
  bool tracking_ = false;

  // Check the entire padded outline through reaction and braking, not just
  // the centre cell. Collision Monitor and the independent grid check remain on.
  void check(const Pose & pose, double v, double w, double horizon) {
    auto * grid = map_->getCostmap();
    auto footprint = map_->getRobotFootprint();
    if (footprint.size() < 3) throw nav2_core::NoValidControl("Missing terminal footprint");
    std::unique_lock<Map::mutex_t> lock(*grid->getMutex());
    nav2_costmap_2d::FootprintCollisionChecker<Map *> checker(grid);
    double radius = 0.;
    for (auto & p : footprint) radius = std::max(radius, std::hypot(p.x, p.y));
    double x = pose.pose.position.x, y = pose.pose.position.y, yaw = tf2::getYaw(pose.pose.orientation);
    int steps = std::max(1, int(std::ceil(2*horizon*(std::abs(v)+radius*std::abs(w))/grid->getResolution())));
    double dt = horizon/steps;
    for (int i=0; i<=steps; ++i) {
      if (checker.footprintCostAtPose(x,y,yaw,footprint) >= nav2_costmap_2d::LETHAL_OBSTACLE)
        throw nav2_core::NoValidControl("Terminal approach blocked");
      x += v*dt*std::cos(yaw+w*dt/2);
      y += v*dt*std::sin(yaw+w*dt/2);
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
    for (auto x : {range_, band_, speed_, accel_, yaw_rate_, angular_accel_, position_gain_, heading_gain_})
      if (!(x > 0) || !std::isfinite(x)) throw nav2_core::ControllerException("Invalid terminal limits");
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
    cap_ = limit == 0. ? speed_ : std::clamp(percent ? speed_*limit/100. : limit, 0., speed_);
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
    if (!tracking_ && distance <= range_ && d > 0 && std::abs(lateral) <= d &&
        std::abs(theta) < M_PI/2 && velocity.linear.x >= 0 &&
        velocity.linear.x*velocity.linear.x/(2*accel_) + .1*velocity.linear.x < d) {
      tracking_ = true;
    }
    if (!tracking_) return cruise_->computeVelocityCommands(pose,velocity,checker);
    Cmd out;
    out.header = pose.header;
    // Tangent to a quadratic cross-track profile e(s) proportional to s^2.
    // Speed decays with distance to leave time for heading convergence.
    double reference = 0.;
    if (distance > band_*.5) {
      if (d <= 0.) throw nav2_core::NoValidControl("Terminal plane passed");
      reference = std::atan2(2*lateral,d);
      const double closing = std::max(0.,std::cos(reference-theta));
      const double v = std::min({cap_, position_gain_*d, std::sqrt(accel_*d)});
      out.twist.linear.x = v*closing*closing;
    }
    out.twist.angular.z = std::clamp(heading_gain_*(reference-theta), -yaw_rate_, yaw_rate_);
    for (const auto & twist : {velocity, out.twist}) {
      const double brake = std::max(std::abs(twist.linear.x)/accel_,
                                    std::abs(twist.angular.z)/angular_accel_);
      check(pose, twist.linear.x, twist.angular.z, .1 + brake/2);
    }
    tracking_pose_->publish(pose);
    return out;
  }
};
}  // namespace mrp_terminal
PLUGINLIB_EXPORT_CLASS(mrp_terminal::Controller, nav2_core::Controller)
