// BehaviourTree.CPP adapter for the planar Graceful final segment contract.
#include <behaviortree_cpp/bt_factory.h>
#include <nav_msgs/msg/path.hpp>
#include <cmath>

namespace {
using Path = nav_msgs::msg::Path;
class ResampleGoal : public BT::SyncActionNode {
public:
  using BT::SyncActionNode::SyncActionNode;
  static BT::PortsList providedPorts() {
    return {BT::InputPort<Path>("input"), BT::InputPort<double>("radius"),
            BT::OutputPort<Path>("path")};
  }
  BT::NodeStatus tick() override {
    Path path;
    double radius;
    if (!getInput("input", path) || !getInput("radius", radius) ||
        !std::isfinite(radius) || radius <= 0 || path.poses.empty())
      return BT::NodeStatus::FAILURE;
    for (const auto & pose : path.poses) {
      const auto & p = pose.pose.position;
      if (!std::isfinite(p.x) || !std::isfinite(p.y))
        return BT::NodeStatus::FAILURE;
    }
    double gap = 1.2 * radius;
    if (!std::isfinite(gap)) return BT::NodeStatus::FAILURE;
    for (size_t i = path.poses.size() - 1; i > 0; --i) {
      const auto & a = path.poses[i-1].pose.position;
      auto sample = path.poses[i];
      auto & b = sample.pose.position;
      const double length = std::hypot(a.x - b.x, a.y - b.y);
      if (!std::isfinite(length)) return BT::NodeStatus::FAILURE;
      if (std::abs(length - gap) <= std::max(1e-12, 1e-9 * std::max(length, gap))) break;
      if (length < gap) {
        gap -= length;
        continue;
      }
      b.x += (a.x - b.x) * gap / length;
      b.y += (a.y - b.y) * gap / length;
      path.poses.insert(path.poses.begin() + i, sample);
      break;
    }
    return setOutput("path", path) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};
}
BT_REGISTER_NODES(factory) {
  factory.registerNodeType<ResampleGoal>("MrpResampleGoal");
}
