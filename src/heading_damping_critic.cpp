// Copyright (c) 2026 Sandeep Dutta
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "jeeves_mppi_critics/heading_damping_critic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mppi::critics
{

namespace
{
// Signed difference a - b wrapped into [-pi, pi).
float angleDiff(float a, float b)
{
  float d = std::fmod(a - b + static_cast<float>(M_PI), 2.0f * static_cast<float>(M_PI));
  if (d < 0.0f) {d += 2.0f * static_cast<float>(M_PI);}
  return d - static_cast<float>(M_PI);
}
// Heading error folded into [-pi/2, pi/2]: driving the path forwards or backwards both line up.
float fold(float e)
{
  const float half_pi = 0.5f * static_cast<float>(M_PI);
  if (e > half_pi) {e -= static_cast<float>(M_PI);}
  if (e < -half_pi) {e += static_cast<float>(M_PI);}
  return e;
}
}  // namespace

// Reads the parameters and keeps the node clock, which time-stamps the command history.
void HeadingDampingCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 30.0f);
  // Off within this distance of the goal, m: the final approach and alignment are the goal
  // critics' job. Default similar to PathAngleCritic's.
  getParam(threshold_to_consider_, "threshold_to_consider", 0.6f);
  // Within this of the path direction (predicted heading) any turn beyond the path's curvature
  // costs; outside it only turning further away does, rad. Roughly the heading accuracy the
  // robot can hold (default 2 deg); 0 turns the "hold still near the path direction" part off.
  getParam(deadband_, "deadband", 0.035f);
  // Command -> turn model of MPPI's output: dead time `delay` (s, velocity smoother + motor
  // controller + transport), first-order lag `tau` (s) and steady-state gain `gain` (measured
  // over commanded angular velocity). The defaults are typical of a differential-drive base
  // behind a velocity smoother (example: 0.04 s smoother + 0.14 s base dead time, 0.16 s lag);
  // measure your own. Record the commanded angular velocity (the controller's cmd_vel) and the
  // gyro's angular velocity while the robot follows a few steps of the turn command (e.g. 0 ->
  // 0.5 -> 0 rad/s); `delay` is the time from a command step to the first gyro response,
  // `tau` the further time until the gyro reaches 63 % of the step, and `gain` the ratio of the
  // settled gyro rate to the command. A least-squares fit of this model over a normal drive
  // gives the same numbers with less noise. Overestimating the delay over-damps (slow heading
  // corrections); underestimating it leaves part of the overshoot.
  getParam(delay_, "delay", 0.18f);
  getParam(tau_, "tau", 0.16f);
  getParam(gain_, "gain", 1.0f);
  // Only trajectory points up to this far ahead are scored, s: the overshoot is a near-term
  // effect of the next few delays, and the far end of the rollout is the other critics' job.
  getParam(horizon_, "horizon", 1.0f);
  // Trajectory points further than this from the path are skipped, m: getting back to the path
  // is PathFollow's / PathAlign's job, and the path direction means little far from it.
  getParam(max_lateral_, "max_lateral", 0.3f);
  // The path direction at a point is taken from the path points this far either side of it, m:
  // smooths the noise of closely spaced planner points.
  getParam(tangent_window_, "tangent_window", 0.15f);
  // The path's curvature at a point is its direction change over this much path either side, m.
  getParam(curvature_window_, "curvature_window", 0.3f);
  // Score every n-th trajectory point (CPU).
  getParam(trajectory_point_step_, "trajectory_point_step", 2);
  // Log the pending rotation and the cheapest sample's cost once a second.
  getParam(debug_, "debug", false);
  auto node = parent_.lock();
  if (node) {clock_ = node->get_clock();}
  RCLCPP_INFO(
    logger_, "HeadingDampingCritic: weight %.1f, power %u, deadband %.3f rad, model delay %.2f s "
    "tau %.2f s gain %.2f, horizon %.1f s, off within %.2f m of the goal", weight_, power_,
    deadband_, delay_, tau_, gain_, horizon_, threshold_to_consider_);
}

// Appends a command at an explicit time (offline tests). A gap of more than 0.5 s since the last
// command starts a new history (the robot was not being driven); entries older than 2 s are
// dropped once the next one is too (the lag has forgotten them by then), so the command that was
// active 2 s ago is kept.
void HeadingDampingCritic::pushCommand(double t, float wz)
{
  external_time_ = true;
  if (!history_.empty() && t - history_.back().first > 0.5) {history_.clear();}
  history_.emplace_back(t, wz);
  while (history_.size() > 2 && t - history_[1].first > 2.0) {history_.pop_front();}
}

// Rotation still to come if the command went to zero now: the commands still inside the dead time
// (a first-order lag passes the whole integral of its input on) plus what the lag holds,
// tau * its current output. Commands are held from their time to the next one.
//
// Steps, for each held command u = gain * wz over [a, b]:
//  1. The part that left the dead time by `now - delay` drives the lag state x (the predicted
//     turn rate) with the exact step response of a first-order lag over that interval.
//  2. The part still inside the dead time, [max(a, now - delay), b], adds u * duration.
// The result is the integral of the turn rate from `now` on if no further command were sent.
float HeadingDampingCritic::pending(double now) const
{
  if (history_.empty()) {return 0.0f;}
  const double tin = now - delay_;
  double x = 0.0, in_pipe = 0.0;
  for (size_t i = 0; i < history_.size(); ++i) {
    const double a = history_[i].first;
    const double b = (i + 1 < history_.size()) ? history_[i + 1].first : now;
    const double u = gain_ * history_[i].second;
    // part of this command that has entered the lag by now: [a, min(b, tin)]
    const double h = std::min(b, tin) - a;
    if (h > 0.0) {
      // tau ~ 0 degenerates to no lag: the output follows the input at once
      x = u + (x - u) * (tau_ > 1e-3 ? std::exp(-h / tau_) : 0.0);
    }
    // part still in the dead time: [max(a, tin), b]
    const double p = b - std::max(a, tin);
    if (p > 0.0) {in_pipe += u * p;}
  }
  return static_cast<float>(in_pipe + tau_ * x);
}

// Steps:
//  1. Record the previous cycle's command (state.speed with open_loop) and predict the pending
//     rotation R. Done before the enabled / goal checks so the history stays continuous.
//  2. Off when disabled, within threshold_to_consider of the goal, or for a degenerate path.
//  3. From the path point closest to the robot on: arc length, direction (from the points within
//     tangent_window) and curvature (direction change over curvature_window either side).
//  4. lead_s: how far the robot travels before the pending rotation has happened.
//  5. For each trajectory, at every trajectory_point_step-th point within horizon: match a path
//     point by arc length travelled, skip the point if further than max_lateral from it, take the
//     path direction lead_s further on, and the predicted heading yaw + R. The excess turn rate
//     is wz minus what the path's curvature needs at the speed along the path. Inside the
//     deadband any excess costs; outside it only the excess that turns the predicted heading
//     further from the path direction.
//  6. Cost = weight * mean over the scored points of penalty^power.
void HeadingDampingCritic::score(CriticData & data)
{
  // MPPI's last command (open loop: state.speed is the previous output) is what was sent at the
  // previous cycle.
  if (!external_time_ && clock_) {
    const double now = clock_->now().seconds();
    if (prev_call_ > 0.0) {
      // same history rules as pushCommand(): restart after a gap, keep about the last 2 s
      if (!history_.empty() && prev_call_ - history_.back().first > 0.5) {history_.clear();}
      history_.emplace_back(prev_call_, static_cast<float>(data.state.speed.angular.z));
      while (history_.size() > 2 && now - history_[1].first > 2.0) {history_.pop_front();}
    }
    prev_call_ = now;
    pending_ = pending(now);
  } else if (!history_.empty()) {
    // offline tests: predict one control period (0.05 s) after the last pushed command
    pending_ = pending(history_.back().first + 0.05);
  }

  if (!enabled_ ||
    utils::withinPositionGoalTolerance(threshold_to_consider_, data.state.pose.pose, data.goal))
  {
    return;
  }
  const auto & px = data.path.x;
  const auto & py = data.path.y;
  const int n = static_cast<int>(px.shape(0));
  if (n < 2) {
    return;
  }

  // Path point closest to the robot: everything below is measured from it.
  const float rx = static_cast<float>(data.state.pose.pose.position.x);
  const float ry = static_cast<float>(data.state.pose.pose.position.y);
  int start = 0;
  float best = std::numeric_limits<float>::max();
  for (int i = 0; i < n; ++i) {
    const float d = (px(i) - rx) * (px(i) - rx) + (py(i) - ry) * (py(i) - ry);
    if (d < best) {best = d; start = i;}
  }
  // Arc length from the closest point.
  path_s_.assign(n, 0.0f);
  for (int i = start + 1; i < n; ++i) {
    path_s_[i] = path_s_[i - 1] + std::hypot(px(i) - px(i - 1), py(i) - py(i - 1));
  }
  // Path direction: chord between the outermost points within tangent_window of point i (at
  // least the segment to the next point).
  path_dir_.assign(n, 0.0f);
  for (int i = start; i < n; ++i) {
    int j0 = i, j1 = i;
    while (j0 > 0 && std::hypot(px(j0 - 1) - px(i), py(j0 - 1) - py(i)) <= tangent_window_) {--j0;}
    while (j1 < n - 1 && std::hypot(px(j1 + 1) - px(i), py(j1 + 1) - py(i)) <= tangent_window_) {
      ++j1;
    }
    if (j1 == j0) {j1 = std::min(n - 1, j0 + 1); j0 = j1 - 1;}
    path_dir_[i] = std::atan2(py(j1) - py(j0), px(j1) - px(j0));
  }
  // Path curvature: direction change over curvature_window of arc length either side, rad/m
  // (0 where less than 5 cm of path is available).
  path_curv_.assign(n, 0.0f);
  for (int i = start; i < n; ++i) {
    int j0 = i, j1 = i;
    while (j0 > start && path_s_[i] - path_s_[j0 - 1] <= curvature_window_) {--j0;}
    while (j1 < n - 1 && path_s_[j1 + 1] - path_s_[i] <= curvature_window_) {++j1;}
    const float ds = path_s_[j1] - path_s_[j0];
    if (ds > 0.05f) {path_curv_[i] = angleDiff(path_dir_[j1], path_dir_[j0]) / ds;}
  }

  const float R = pending_;
  // Where the robot will be once that rotation has happened: further along by speed x lag.
  const float lead_s = std::fabs(static_cast<float>(data.state.speed.linear.x)) * (delay_ + tau_);
  const auto & tx = data.trajectories.x;
  const auto & ty = data.trajectories.y;
  const auto & tyaws = data.trajectories.yaws;
  const auto & vx = data.state.vx;
  const auto & wz = data.state.wz;
  const int batch = static_cast<int>(tx.shape(0));
  // Trajectory points within the horizon (model_dt guarded against 0).
  const int steps = std::min(
    static_cast<int>(tx.shape(1)),
    1 + static_cast<int>(horizon_ / std::max(1e-3f, data.model_dt)));
  const int stride = std::max(1, trajectory_point_step_);
  const float lat2 = max_lateral_ * max_lateral_;
  // Number of scored points (the normaliser; points skipped below still count).
  int counted = 0;
  for (int t = stride; t < steps; t += stride) {
    ++counted;
  }
  if (counted == 0) {
    return;
  }

  float best_cost = std::numeric_limits<float>::max();
  for (int b = 0; b < batch; ++b) {
    float cost = 0.0f, s = 0.0f;
    float x0 = tx(b, 0), y0 = ty(b, 0);
    int k = start;  // path point at the arc length travelled
    int kl = start;  // path point lead_s further on
    for (int t = stride; t < steps; t += stride) {
      // Arc length travelled along the trajectory (chord between the scored points).
      const float x = tx(b, t), y = ty(b, t);
      s += std::hypot(x - x0, y - y0);
      x0 = x;
      y0 = y;
      while (k + 1 < n && path_s_[k + 1] <= s) {++k;}
      const float dx = px(k) - x, dy = py(k) - y;
      if (dx * dx + dy * dy > lat2) {
        continue;
      }
      if (kl < k) {kl = k;}
      while (kl + 1 < n && path_s_[kl + 1] <= s + lead_s) {++kl;}
      // Predicted heading: the sampled heading plus the rotation still to come.
      const float yaw_c = tyaws(b, t) + R;
      const float e = fold(angleDiff(path_dir_[kl], yaw_c));   // + = path direction to the left
      // yaws(b, t) = yaw0 + sum(wz(b, 0..t)) * dt (optimizer integrateStateVelocities)
      const int tc = t;
      // Speed along the path (positive forwards and in reverse) and the turn rate beyond what the
      // path's curvature needs at that speed.
      const float dsdt = vx(b, tc) * std::cos(yaw_c - path_dir_[kl]);
      const float excess = wz(b, tc) - path_curv_[kl] * dsdt;
      float pen;
      if (std::fabs(e) <= deadband_) {
        // near the path direction: any extra turn would overshoot
        pen = std::fabs(excess);
      } else {
        // turning away from the predicted path direction (further past it)
        pen = std::max(0.0f, e > 0.0f ? -excess : excess);
      }
      cost += power_ == 1 ? pen : std::pow(pen, static_cast<float>(power_));
    }
    const float c = weight_ * cost / static_cast<float>(counted);
    data.costs(b) += c;
    best_cost = std::min(best_cost, c);
  }

  if (debug_ && clock_) {
    const double now = clock_->now().seconds();
    if (now - last_debug_ >= 1.0) {
      last_debug_ = now;
      RCLCPP_INFO(
        logger_, "HeadingDampingCritic: last wz %.2f, pending rotation %.1f deg, lead %.2f m, "
        "cheapest sample %.2f", data.state.speed.angular.z, R * 180.0 / M_PI, lead_s, best_cost);
    }
  }
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mppi::critics::HeadingDampingCritic, mppi::critics::CriticFunction)
