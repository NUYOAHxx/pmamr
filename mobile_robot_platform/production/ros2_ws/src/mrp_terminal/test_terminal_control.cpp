#include "control_utils.hpp"
#include "axis_cost.hpp"
#include <stdexcept>

using namespace mrp_terminal;
struct Twist { struct { double x = 0., y = 0.; } linear; };
struct Command { Twist twist; };
struct Blocked {};
#define REQUIRE(value) do { if (!(value)) throw std::runtime_error(#value); } while (false)

int main() {
  const PathPoint points[] = {{0.,0.}, {.5,.01}, {.5,.01}, {2.,0.}, {2.,1.}, {2.,2.}};
  auto line = [&](PathPoint at) {
    return straightAhead(at, 6, [&](size_t i){return points[i];}, 1.25, .05);
  };
  const Straight lane = line({.1,0.});
  REQUIRE(lane.strength > .99);
  REQUIRE(forwardCost(0., .8, 0., lane) < .01);
  REQUIRE(forwardCost(M_PI_2, 0., -.5, lane) > 1.);
  REQUIRE(forwardCost(M_PI, -.5, 0., lane) > 3.);
  REQUIRE(line({1.5,0.}).strength == 0.);  // bend
  REQUIRE(line({2.,1.1}).strength == 0.);  // short side step
  REQUIRE(line({2.,0.}).yaw == M_PI_2);
  REQUIRE(line({2.,.1}).strength > .99);
  REQUIRE(straightPoseCost(lane, 1., .2, 0., .5) > straightPoseCost(lane, 1., .01, 0., .5));
  REQUIRE(straightPoseCost(lane, 1., 0., M_PI, .4) > straightPoseCost(lane, 1., 0., M_PI, 0.));
  REQUIRE(straightPoseCost({}, 1., 0., M_PI, .4) == 0.);
  REQUIRE(forwardCost(-M_PI+.01, .5, 0., {M_PI-.01,1.}) < .021);
  REQUIRE(forwardCost(M_PI_2, 0., -.5, {}) == 0.);
  REQUIRE(straightAhead({0.,0.}, 3, [&](size_t){return points[0];}, 1.25, .05).strength == 0.);
  REQUIRE(poseRate(.5, .4, .8, 0., 1.) == .4);
  REQUIRE(std::abs(poseRate(.5, .4, .8, .25, 1.) - .3) < 1e-12);
  REQUIRE(poseRate(0., -.4, 4., .25, 1.) == .1);
  REQUIRE(poseRate(-.5, .4, 4., .25, .3) == -.3);
  REQUIRE(speedCap(1.2, 25., true) == .3);
  REQUIRE(speedCap(1.2, .1, false) == .1);
  REQUIRE(speedCap(1.2, 0., true) == 1.2);
  Command cmd{{{-3., 4.}}};
  limitTranslation(cmd.twist, .5);
  REQUIRE(std::abs(cmd.twist.linear.x + .3) < 1e-12);
  REQUIRE(std::abs(cmd.twist.linear.y - .4) < 1e-12);

  int calls = 0;
  auto cruise = [&] { ++calls; return Command{{{0., 1.}}}; };
  auto blocked = [](Twist t) { if (t.linear.x || t.linear.y) throw Blocked{}; };
  try {
    checkedCommand<Blocked>(cmd.twist, cmd, .1, blocked, cruise);
    REQUIRE(false);
  } catch (Blocked &) { REQUIRE(calls == 0); }
  try {
    checkedCommand<Blocked>(Twist{}, cmd, .1, blocked, cruise);
    REQUIRE(false);
  } catch (Blocked &) { REQUIRE(calls == 1); }
  cmd.twist.linear.x = 1.;
  auto clear_lateral = [](Twist t) {
    REQUIRE(std::hypot(t.linear.x, t.linear.y) <= .1 + 1e-12);
    if (t.linear.x) throw Blocked{};
  };
  REQUIRE(checkedCommand<Blocked>(Twist{}, cmd, .1, clear_lateral, cruise));
  REQUIRE(cmd.twist.linear.y == .1 && calls == 2);
  REQUIRE(!checkedCommand<Blocked>(Twist{}, cmd, .1, clear_lateral, cruise));
  REQUIRE(calls == 2);

  EstimateClock clock;
  REQUIRE(clock.elapsed(0, .08) == .08);
  REQUIRE(std::abs(clock.elapsed(30000000, .08) - .03) < 1e-12);
  REQUIRE(clock.elapsed(30000000, .08) == 0.);
  REQUIRE(clock.elapsed(0, .08) == 0.);
  REQUIRE(clock.elapsed(1000000000, .08) == .32);

  PathCursor path;
  path.append({0., 0., 3.1});
  path.append({0., 0., 3.1});
  path.append({2., 0., -3.1});
  path.append({2., .1, 0.});
  path.append({0., .1, 0.});
  bool final;
  auto target = path.target(.2, .1, .5, final);
  REQUIRE(!final && std::abs(target.x - .7) < 1e-12 && target.y == 0.);
  REQUIRE(target.yaw > 3.1);
  path.target(0., 0., .5, final);
  REQUIRE(path.progress >= .2);
  for (int i = 1; i <= 5; ++i) path.target(.4*i, 0., .5, final);
  for (int i = 1; i <= 5; ++i) target = path.target(2.-.4*i, .1, .5, final);
  REQUIRE(final && target.x == 0. && target.y == .1);
}
