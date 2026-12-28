#include <algorithm>
#include <cmath>
#include <mutex>
#include <functional>
#include <memory>
#include <string>

#include "nav2_core/global_planner.hpp"
#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_smac_planner/smac_planner_lattice.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"

namespace mrp_terminal
{

// The holonomic / dual-steer adapter preserves the requested pose, including
// when Smac reaches the exact position with a quantized heading. Differential
// projects load the upstream plugin directly.
class LatticePlanner : public nav2_smac_planner::SmacPlannerLattice
{
public:
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override
  {
    auto path = nav2_smac_planner::SmacPlannerLattice::createPlan(start, goal, cancel_checker);
    if (path.poses.empty()) {
      return path;
    }
    const auto & last = path.poses.back().pose;
    const double dx = goal.pose.position.x - last.position.x;
    const double dy = goal.pose.position.y - last.position.y;
    const double distance = std::hypot(dx, dy);
    const double yaw = tf2::getYaw(last.orientation);
    const double turn = std::remainder(tf2::getYaw(goal.pose.orientation) - yaw, 2 * M_PI);
    const auto footprint = _costmap_ros->getRobotFootprint();
    double radius = 0.;
    for (const auto & pt : footprint) {
      radius = std::max(radius, std::hypot(pt.x, pt.y));
    }
    using Map = nav2_costmap_2d::Costmap2D;
    std::lock_guard<Map::mutex_t> lock(*_costmap->getMutex());
    nav2_costmap_2d::FootprintCollisionChecker<Map *> checker(_costmap);
    const int steps = std::max(1, static_cast<int>(std::ceil(
      (distance + radius * std::abs(turn)) / (0.5 * _costmap->getResolution()))));
    for (int i = 1; i <= steps; ++i) {
      const double t = static_cast<double>(i) / steps;
      if (checker.footprintCostAtPose(last.position.x + t * dx, last.position.y + t * dy,
          yaw + t * turn, footprint) >= nav2_costmap_2d::LETHAL_OBSTACLE) {
        throw nav2_core::NoValidPathCouldBeFound("Lattice goal approach intersects an obstacle");
      }
    }
    if (distance <= 1e-7) {
      path.poses.back().pose = goal.pose;
    } else {
      auto end = goal;
      end.header = path.header;
      path.poses.push_back(end);
    }
    return path;
  }
};

}  // namespace mrp_terminal

PLUGINLIB_EXPORT_CLASS(mrp_terminal::LatticePlanner, nav2_core::GlobalPlanner)
