#include "axis_cost.hpp"
#include <dwb_core/trajectory_critic.hpp>
#include <nav2_mppi_controller/critic_function.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace mrp_terminal {
class DwbAxisCritic final : public dwb_core::TrajectoryCritic {
public:
  void onInit() override {
    const auto node = node_.lock();
    const auto prefix = dwb_plugin_name_ + "." + name_ + ".";
    auto parameter = [&](const char * key, double fallback) {
      if (!node->has_parameter(prefix + key)) node->declare_parameter(prefix + key, fallback);
      return node->get_parameter(prefix + key).as_double();
    };
    length_ = parameter("straight_length", 1.25);
    tolerance_ = parameter("straight_tolerance", .05);
  }
  bool prepare(const geometry_msgs::msg::Pose2D & pose, const nav_2d_msgs::msg::Twist2D &,
               const geometry_msgs::msg::Pose2D &, const nav_2d_msgs::msg::Path2D & plan) override {
    path_ = straightAhead({pose.x, pose.y}, plan.poses.size(), [&](size_t i) {
      return PathPoint{plan.poses[i].x, plan.poses[i].y};
    }, length_, tolerance_);
    return true;
  }
  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & t) override {
    if (!path_.strength || t.poses.empty()) return 0.;
    double sum = 0.;
    const double speed = std::hypot(t.velocity.x, t.velocity.y);
    for (const auto & p : t.poses)
      sum += straightPoseCost(path_, p.x, p.y, p.theta, speed);
    return sum/t.poses.size();
  }
private:
  Straight path_;
  double length_, tolerance_;
};

class MppiAxisCritic final : public mppi::critics::CriticFunction {
public:
  void initialize() override {
    auto get = parameters_handler_->getParamGetter(name_);
    get(weight_, "cost_weight", 0.0f);
    get(length_, "straight_length", 1.25f);
    get(tolerance_, "straight_tolerance", .05f);
  }
  void score(mppi::CriticData & data) override {
    if (!enabled_ || weight_ <= 0.0f) return;
    const auto & p = data.state.pose.pose.position;
    const Straight path = straightAhead({p.x, p.y}, data.path.x.size(), [&](size_t i) {
      return PathPoint{data.path.x(i), data.path.y(i)};
    }, length_, tolerance_);
    if (!path.strength) return;
    const auto & x = data.state.vx;
    const auto & y = data.state.vy;
    for (size_t i = 0; i < x.shape()[0]; ++i) {
      double total = 0.;
      for (size_t j = 0; j < x.shape()[1]; ++j)
        total += forwardCost(data.trajectories.yaws(i,j), x(i,j), y(i,j), path);
      data.costs(i) += weight_ * data.model_dt * total;
    }
  }
private:
  float weight_, length_, tolerance_;
};
}

PLUGINLIB_EXPORT_CLASS(mrp_terminal::DwbAxisCritic, dwb_core::TrajectoryCritic)
PLUGINLIB_EXPORT_CLASS(mrp_terminal::MppiAxisCritic, mppi::critics::CriticFunction)
