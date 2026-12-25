// Sampling-based nonlinear MPC for a two-wheel independent-steering base.
// The model carries body twist, both steering angles, steering-rate limits and
// the align-before-drive behaviour of vehicle_core.drive's dual-steer actuator.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace mrp_terminal {

struct NmpcWheel {
  double x = 0., y = 0., steer_min = 0., steer_max = 0., steer_rate = 0.;
  double radius = .075, max_wheel_speed = 18.;
};
struct NmpcState {
  double x = 0., y = 0., yaw = 0.;
  double steer[2] = {0., 0.};
  double vx = 0., vy = 0., w = 0.;
};
struct NmpcParams {
  int horizon = 30;
  double dt = .05;
  double forward = 1.2, reverse = .5, lateral = .5, yaw_rate = 1.0471975511965976;
  double linear_accel = .5, angular_accel = 2.;
  double running_position_weight = .35, running_yaw_weight = .15;
  double final_position_weight = 4., final_yaw_weight = 2.;
  double control_weight = 1e-5, smooth_weight = .02;
  double alignment_tolerance = .015;
  int samples = 96, elites = 6, iterations = 2;
  int seed = 0x4d5250;
  NmpcWheel wheel[2];
};
struct NmpcResult {
  double vx = 0., vy = 0., w = 0.;
  double steer_target[2] = {0., 0.};
  double wheel_speed[2] = {0., 0.};
};

class DualSteerNmpc {
public:
  explicit DualSteerNmpc(NmpcParams params = {}) : p_(params), rng_(params.seed) {}

  void setParams(const NmpcParams & params) { p_ = params; rng_.seed(params.seed); }
  void reset() { nominal_.clear(); }
  const NmpcParams & params() const { return p_; }

  using Control = std::array<double, 3>;  // body vx, vy, yaw rate

  double rollout(const NmpcState & initial, const std::vector<Control> & controls,
                 double tx, double ty, double tyaw, NmpcState * final = nullptr,
                 bool * all_valid = nullptr) const {
    NmpcState s = initial;
    double running = 0., invalid = 0.;
    bool trajectory_valid = true;
    for (const auto & control : controls) {
      const double ex = tx - s.x, ey = ty - s.y;
      const double eyaw = wrap(tyaw - s.yaw);
      running += (p_.running_position_weight * (ex*ex + ey*ey) +
                  p_.running_yaw_weight * eyaw*eyaw) * p_.dt;
      double target[2] = {s.steer[0], s.steer[1]};
      bool step_valid = true;
      for (int i = 0; i < 2; ++i) {
        const auto direction = heading(p_.wheel[i], s.steer[i],
                                       control[0] - p_.wheel[i].y * control[2],
                                       control[1] + p_.wheel[i].x * control[2]);
        if (!direction.valid) { step_valid = false; invalid += 25. * p_.dt; }
        target[i] = direction.angle;
      }
      trajectory_valid = trajectory_valid && step_valid;
      bool aligned = true;
      for (int i = 0; i < 2; ++i) {
        const double limit = p_.wheel[i].steer_rate * p_.dt;
        const double delta = std::clamp(wrap(target[i] - s.steer[i]), -limit, limit);
        s.steer[i] = std::clamp(s.steer[i] + delta, p_.wheel[i].steer_min, p_.wheel[i].steer_max);
        if (std::abs(wrap(target[i] - s.steer[i])) > p_.alignment_tolerance) aligned = false;
      }
      if (aligned && step_valid) {
        const double dvx = std::clamp(control[0] - s.vx, -p_.linear_accel*p_.dt, p_.linear_accel*p_.dt);
        const double dvy = std::clamp(control[1] - s.vy, -p_.linear_accel*p_.dt, p_.linear_accel*p_.dt);
        const double dw = std::clamp(control[2] - s.w, -p_.angular_accel*p_.dt, p_.angular_accel*p_.dt);
        s.vx = std::clamp(s.vx + dvx, -p_.reverse, p_.forward);
        s.vy = std::clamp(s.vy + dvy, -p_.lateral, p_.lateral);
        s.w = std::clamp(s.w + dw, -p_.yaw_rate, p_.yaw_rate);
      } else {
        s.vx = s.vy = s.w = 0.;
      }
      advance(s);
    }
    const double ex = tx - s.x, ey = ty - s.y, eyaw = wrap(tyaw - s.yaw);
    const double terminal = p_.final_position_weight * (ex*ex + ey*ey) +
                            p_.final_yaw_weight * eyaw*eyaw;
    double smooth = 0., effort = 0.;
    for (size_t k = 0; k < controls.size(); ++k) {
      const auto & c = controls[k];
      effort += c[0]*c[0] + c[1]*c[1] + .2*c[2]*c[2];
      if (k) {
        const auto & o = controls[k-1];
        smooth += (c[0]-o[0])*(c[0]-o[0]) + (c[1]-o[1])*(c[1]-o[1]) +
                  .2*(c[2]-o[2])*(c[2]-o[2]);
      }
    }
    if (final) *final = s;
    if (all_valid) *all_valid = trajectory_valid;
    return running + terminal + invalid + p_.control_weight * effort +
           p_.smooth_weight * smooth +
           .0005 * effort / std::max<size_t>(1, controls.size());
  }

  NmpcResult solve(const NmpcState & state, double tx, double ty, double tyaw) {
    if ((int)nominal_.size() != p_.horizon)
      nominal_.assign(p_.horizon, Control{0., 0., 0.});
    else {
      for (int k = 0; k + 1 < p_.horizon; ++k) nominal_[k] = nominal_[k+1];
    }
    const double distance = std::hypot(tx - state.x, ty - state.y);
    const double scale = distance > .1 ? std::min(1., std::max(.15, distance))
                                       : std::max(1e-4, distance * 1.5);
    std::normal_distribution<double> normal(0., 1.);
    auto clipped = [&](Control c) {
      c[0] = std::clamp(c[0], -p_.reverse, p_.forward);
      c[1] = std::clamp(c[1], -p_.lateral, p_.lateral);
      c[2] = std::clamp(c[2], -p_.yaw_rate, p_.yaw_rate);
      return c;
    };
    // Warm-start from a body-frame proportional reference.  Without this the
    // sampling spread shrinks with distance and the controller crawls near the
    // end of a path (the horizon otherwise stays close to zero).
    const double dx = tx - state.x, dy = ty - state.y;
    const double c = std::cos(state.yaw), s = std::sin(state.yaw);
    const Control seed = clipped({1.2*(c*dx + s*dy), 1.2*(-s*dx + c*dy),
                                  2.*wrap(tyaw - state.yaw)});
    std::vector<Control> seeded(p_.horizon, seed);
    if (rollout(state, seeded, tx, ty, tyaw) <
        rollout(state, nominal_, tx, ty, tyaw))
      nominal_ = std::move(seeded);
    for (int iteration = 0; iteration < p_.iterations; ++iteration) {
      std::vector<std::pair<double, std::vector<Control>>> scored;
      scored.reserve(p_.samples + 1);
      scored.emplace_back(rollout(state, nominal_, tx, ty, tyaw), nominal_);
      for (int n = 0; n < p_.samples; ++n) {
        const double ox = .35 * scale * normal(rng_);
        const double oy = .35 * scale * normal(rng_);
        const double ow = .4 * scale * normal(rng_);
        std::vector<Control> candidate(p_.horizon);
        for (int k = 0; k < p_.horizon; ++k) {
          candidate[k] = clipped({
            nominal_[k][0] + ox + .02*scale*normal(rng_),
            nominal_[k][1] + oy + .02*scale*normal(rng_),
            nominal_[k][2] + ow + .03*scale*normal(rng_)});
        }
        scored.emplace_back(rollout(state, candidate, tx, ty, tyaw), std::move(candidate));
      }
      const int keep = std::min(p_.elites, (int)scored.size());
      std::partial_sort(scored.begin(), scored.begin() + keep, scored.end(),
                        [](const auto & a, const auto & b) { return a.first < b.first; });
      std::vector<Control> next(p_.horizon, Control{0., 0., 0.});
      for (int i = 0; i < keep; ++i)
        for (int k = 0; k < p_.horizon; ++k)
          for (int j = 0; j < 3; ++j) next[k][j] += scored[i].second[k][j] / keep;
      nominal_ = std::move(next);
    }
    const Control & first = nominal_.front();
    NmpcResult result;
    result.vx = first[0]; result.vy = first[1]; result.w = first[2];
    for (int i = 0; i < 2; ++i) {
      const double cx = first[0] - p_.wheel[i].y * first[2];
      const double cy = first[1] + p_.wheel[i].x * first[2];
      const auto direction = heading(p_.wheel[i], state.steer[i], cx, cy);
      result.steer_target[i] = direction.valid ? direction.angle : state.steer[i];
      result.wheel_speed[i] = direction.valid
          ? direction.sign * std::hypot(cx, cy) / std::max(1e-6, p_.wheel[i].radius) : 0.;
    }
    return result;
  }

  static double wrap(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

private:
  struct Direction { double angle = 0., sign = 1.; bool valid = false; };
  Direction heading(const NmpcWheel & wheel, double old, double vx, double vy) const {
    const double speed = std::hypot(vx, vy);
    if (speed < 1e-9) return {old, 1., true};
    const double base = std::atan2(vy, vx);
    bool found = false;
    double best_delta = std::numeric_limits<double>::infinity(), best_angle = old, best_sign = 1.;
    for (int turn = -2; turn <= 2; ++turn) {
      const double angle = base + turn * M_PI;
      if (angle < wheel.steer_min - 1e-9 || angle > wheel.steer_max + 1e-9) continue;
      const double delta = std::abs(wrap(angle - old));
      const double sign = (turn % 2 == 0) ? 1. : -1.;
      if (!found || delta < best_delta || (delta == best_delta && sign > best_sign)) {
        found = true; best_delta = delta; best_angle = angle; best_sign = sign;
      }
    }
    return {best_angle, best_sign, found};
  }
  void advance(NmpcState & s) const {
    const double half = s.w * p_.dt / 2.;
    const double angle = s.yaw + half;
    const double factor = std::abs(half) < 1e-9 ? p_.dt : p_.dt * std::sin(half) / half;
    s.x += (s.vx * std::cos(angle) - s.vy * std::sin(angle)) * factor;
    s.y += (s.vx * std::sin(angle) + s.vy * std::cos(angle)) * factor;
    s.yaw = wrap(s.yaw + s.w * p_.dt);
  }

  NmpcParams p_;
  std::vector<Control> nominal_;
  std::mt19937 rng_;
};

}  // namespace mrp_terminal
