#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

namespace mrp_terminal {
// Fixed world-frame target. Project -measured velocity onto the same
// body axes as the proportional error. Avoid differentiating sampled poses.
inline double poseRate(double error, double measured, double kp, double kd, double limit) {
  return std::clamp(kp*error - kd*measured, -limit, limit);
}

inline double speedCap(double speed, double limit, bool percent) {
  if (limit == 0.) return speed;  // Nav2 NO_SPEED_LIMIT
  if (!std::isfinite(limit)) return 0.;
  return std::clamp(percent ? speed * (limit / 100.) : limit, 0., speed);
}

template<class Twist>
void limitTranslation(Twist & twist, double cap) {
  const double v = std::hypot(twist.linear.x, twist.linear.y);
  if (v > cap) {
    twist.linear.x *= cap / v;
    twist.linear.y *= cap / v;
  }
}

// A blocked braking trajectory cannot be made safe by switching controllers.
template<class Blocked, class Twist, class Cmd, class Check, class Cruise>
bool checkedCommand(const Twist & measured, Cmd & out, double cap, Check check, Cruise cruise) {
  check(measured);
  limitTranslation(out.twist, cap);
  try {
    check(out.twist);
    return false;
  } catch (const Blocked &) {
    out = cruise();
    limitTranslation(out.twist, cap);
    check(out.twist);
    return true;
  }
}

struct EstimateClock {
  std::optional<int64_t> previous;
  double elapsed(int64_t stamp, double nominal) {
    const double dt = previous ? (stamp - *previous) * 1e-9 : nominal;
    previous = stamp;
    return std::clamp(dt, 0., 4. * nominal);
  }
};

struct Waypoint { double x, y, yaw; };
struct PathCursor {
  std::vector<Waypoint> points;
  std::vector<double> arc;
  double progress = 0.;
  void append(Waypoint p) {
    arc.push_back(points.empty() ? 0. : arc.back() +
      std::hypot(p.x - points.back().x, p.y - points.back().y));
    points.push_back(p);
  }
  // Project only onto the nearby forward arc. Equal distances keep the earlier branch.
  Waypoint target(double x, double y, double lookahead, bool & final) {
    const double end = progress + lookahead;
    double best = INFINITY;
    std::size_t i = std::upper_bound(arc.begin(), arc.end(), progress) - arc.begin();
    for (; i < arc.size() && arc[i-1] < end; ++i) {
      const double length = arc[i] - arc[i-1];
      if (length == 0.) continue;
      const auto & a = points[i-1];
      const double ux = (points[i].x-a.x)/length, uy = (points[i].y-a.y)/length;
      const double offset = std::clamp((x-a.x)*ux + (y-a.y)*uy,
        std::max(0., progress-arc[i-1]), std::min(end, arc[i])-arc[i-1]);
      const double distance = std::hypot(x-a.x-offset*ux, y-a.y-offset*uy);
      if (distance < best) { best = distance; progress = arc[i-1] + offset; }
    }
    const double s = progress + lookahead;
    final = s >= arc.back();
    if (final) return points.back();
    const auto j = std::upper_bound(arc.begin(), arc.end(), s) - arc.begin();
    const auto & a = points[j-1];
    const auto & b = points[j];
    const double t = (s-arc[j-1])/(arc[j]-arc[j-1]);
    return {a.x+t*(b.x-a.x), a.y+t*(b.y-a.y), a.yaw+t*std::remainder(b.yaw-a.yaw, 2.*M_PI)};
  }
};
}  // namespace mrp_terminal
