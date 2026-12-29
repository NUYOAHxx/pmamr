#include <behaviortree_cpp/bt_factory.h>
#include <nav_msgs/msg/path.hpp>
#include <cmath>

int main(int argc, char ** argv) {
  if (argc != 2) return 1;
  BT::BehaviorTreeFactory factory;
  factory.registerFromPlugin(argv[1]);
  auto board = BT::Blackboard::create();
  auto tree = factory.createTreeFromText(R"(
    <root BTCPP_format="4"><BehaviorTree ID="Check">
      <MrpResampleGoal input="{raw}" radius="{radius}" path="{out}"/>
    </BehaviorTree></root>)", board);
  using Path = nav_msgs::msg::Path;
  Path raw;
  raw.header.frame_id = "map";
  for (double radius : {.00001, .00075, .001, .05, .08}) {
    board->set("radius", radius);
    raw.poses.resize(4);
    for (auto & pt : raw.poses) pt.pose.position.y = 6.;
    raw.poses[0].pose.position.x = 1.5;
    raw.poses[1].pose.position.x = 5. - .2 * radius;
    raw.poses[2].pose.position.x = raw.poses[3].pose.position.x = 5.;
    raw.poses[3].pose.orientation.z = .5;
    board->set("raw", raw);
    if (tree.tickOnce() != BT::NodeStatus::SUCCESS) return 2;
    auto out = board->get<Path>("out");
    if (out.poses.size() != 5 || out.poses.back() != raw.poses.back() ||
        std::abs(out.poses[1].pose.position.x - (5. - 1.2 * radius)) > 1e-12) return 3;
    board->set("raw", out);
    if (tree.tickOnce() != BT::NodeStatus::SUCCESS || board->get<Path>("out") != out) return 4;
  }
  board->set("radius", 0.);
  if (tree.tickOnce() != BT::NodeStatus::FAILURE) return 5;
  board->set("radius", .001);
  board->set("raw", Path{});
  if (tree.tickOnce() != BT::NodeStatus::FAILURE) return 6;
}
