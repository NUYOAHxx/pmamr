#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "nav2_core/global_planner.hpp"
#include "nav2_smac_planner/smac_planner_lattice.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"

namespace mrp_terminal
{

// Nav2's State Lattice planner can end its path at the closest lattice node
// inside tolerance rather than the exact requested goal.  High-precision
// docking needs the path's final pose to be the actual goal so the controller
// and goal checker can converge to it.  This thin wrapper preserves the
// upstream planner and appends the exact goal when it is not already present.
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
    if (std::hypot(dx, dy) > 1e-7) {
      geometry_msgs::msg::PoseStamped end = goal;
      end.header = path.header;
      path.poses.push_back(end);
    }
    return path;
  }
};

}  // namespace mrp_terminal

PLUGINLIB_EXPORT_CLASS(mrp_terminal::LatticePlanner, nav2_core::GlobalPlanner)
