#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>

namespace mrp_terminal {
struct PathPoint { double x, y; };
struct Straight {
  double yaw = 0.;
  double strength = 0.;
  PathPoint origin{};
  double nx = 0., ny = 0.;
};

// A path is ordered from start to goal. Its chord is directed: a car facing
// backwards does not satisfy this preference. Ignore per-pose yaw (NavFn may
// leave it unset) and avoid chasing single-cell stair steps in raster paths.
template<class PointAt>
Straight straightAhead(PathPoint robot, size_t count, PointAt at, double length, double tolerance) {
  if (count < 2 || !(length > 0.) || !(tolerance > 0.)) return {};
  size_t next = 0;
  double best = 1e30;
  PathPoint begin{};
  for (size_t i = 1; i < count; ++i) {
    const auto a = at(i-1), b = at(i);
    const double dx = b.x-a.x, dy = b.y-a.y, d2 = dx*dx+dy*dy;
    if (d2 < 1e-12) continue;
    const double u = std::clamp(((robot.x-a.x)*dx+(robot.y-a.y)*dy)/d2, 0., 1.);
    const PathPoint p{a.x+u*dx, a.y+u*dy};
    const double ex = robot.x-p.x, ey = robot.y-p.y;
    if (ex*ex+ey*ey < best) { best = ex*ex+ey*ey; next = i; begin = p; }
  }
  if (!next || best > .25) return {};
  auto end = begin;
  double span = 0.;
  size_t last = next;
  for (; last < count; ++last) {
    auto b = at(last);
    const double dx = b.x-end.x, dy = b.y-end.y;
    const double ds = std::hypot(dx, dy);
    if (ds < 1e-6) continue;
    if (span + ds >= length) {
      const double u = (length - span)/ds;
      end = {end.x+u*dx, end.y+u*dy};
      span = length;
      break;
    }
    span += ds;
    end = b;
  }
  // Release the final approach, including lateral or reversing station moves.
  if (span <= .9*length) return {};
  const double dx = end.x-begin.x, dy = end.y-begin.y;
  const double chord = std::hypot(dx, dy);
  if (chord < .93*span) return {};
  double deviation = 0.;
  for (size_t i = next; i < last; ++i) {
    const auto p = at(i);
    const double perpendicular = std::abs(dx*(p.y-begin.y)-dy*(p.x-begin.x))/chord;
    deviation = std::max(deviation, perpendicular);
  }
  const double straight = std::clamp(2.*(1.-deviation/tolerance), 0., 1.);
  return {std::atan2(dy,dx), straight * std::clamp(10.*(span/length-.9), 0., 1.),
          begin, -dy/chord, dx/chord};
}

// DWB samples constant commands. Reward alignment before picking up speed
// and let a sideways correction bring a parallel but offset pose back to the line.
inline double straightPoseCost(const Straight & path, double x, double y, double yaw, double speed) {
  const double cross = std::abs(path.nx*(x-path.origin.x) + path.ny*(y-path.origin.y));
  const double angle = std::abs(std::remainder(yaw-path.yaw, 2.*M_PI));
  return path.strength * (angle + 3.*cross + 2.*speed*std::min(angle, 1.));
}

inline double forwardCost(double yaw, double vx, double vy, const Straight & path) {
  // Heading is evaluated even at zero speed, so a safe in-place turn can win.
  // Motion across the aisle and backwards travel are still legal candidates.
  const double angle = std::abs(std::remainder(yaw-path.yaw, 2.*M_PI));
  return path.strength * (angle + .75*std::abs(vy) + .5*std::max(0., -vx));
}
}
