#include "jeeves_mppi_critics/heading_damping_critic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mppi::critics
{

namespace
{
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

void HeadingDampingCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 30.0f);
  // Off within this distance of the goal, m (the goal critics' job).
  getParam(threshold_to_consider_, "threshold_to_consider", 0.6f);
  // Within this of the path direction (predicted heading) any turn beyond the path's curvature
  // costs; outside it only turning further away does, rad.
  getParam(deadband_, "deadband", 0.035f);
  // Command -> turn model of MPPI's output: dead time (smoother + base), first-order lag and gain.
  // Fitted 2026-11-18: smoother ~0.04 s, base 0.14 s dead time + 0.16 s lag (the controller's
  // command_model), gyro/command gain 1.04.
  getParam(delay_, "delay", 0.18f);
  getParam(tau_, "tau", 0.16f);
  getParam(gain_, "gain", 1.0f);
  // Only trajectory points up to this far ahead, s: the swing is a near-term effect.
  getParam(horizon_, "horizon", 1.0f);
  getParam(max_lateral_, "max_lateral", 0.3f);
  getParam(tangent_window_, "tangent_window", 0.15f);
  // The path's curvature at a point is its direction change over this much path either side, m.
  getParam(curvature_window_, "curvature_window", 0.3f);
  getParam(trajectory_point_step_, "trajectory_point_step", 2);
  getParam(debug_, "debug", false);
  auto node = parent_.lock();
  if (node) {clock_ = node->get_clock();}
  RCLCPP_INFO(
    logger_, "HeadingDampingCritic: weight %.1f, power %u, deadband %.3f rad, model delay %.2f s "
    "tau %.2f s gain %.2f, horizon %.1f s, off within %.2f m of the goal", weight_, power_,
    deadband_, delay_, tau_, gain_, horizon_, threshold_to_consider_);
}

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
      x = u + (x - u) * (tau_ > 1e-3 ? std::exp(-h / tau_) : 0.0);
    }
    // part still in the dead time: [max(a, tin), b]
    const double p = b - std::max(a, tin);
    if (p > 0.0) {in_pipe += u * p;}
  }
  return static_cast<float>(in_pipe + tau_ * x);
}

void HeadingDampingCritic::score(CriticData & data)
{
  // MPPI's last command (open loop: state.speed is the previous output) is what was sent at the
  // previous cycle.
  if (!external_time_ && clock_) {
    const double now = clock_->now().seconds();
    if (prev_call_ > 0.0) {
      if (!history_.empty() && prev_call_ - history_.back().first > 0.5) {history_.clear();}
      history_.emplace_back(prev_call_, static_cast<float>(data.state.speed.angular.z));
      while (history_.size() > 2 && now - history_[1].first > 2.0) {history_.pop_front();}
    }
    prev_call_ = now;
    pending_ = pending(now);
  } else if (!history_.empty()) {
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

  const float rx = static_cast<float>(data.state.pose.pose.position.x);
  const float ry = static_cast<float>(data.state.pose.pose.position.y);
  int start = 0;
  float best = std::numeric_limits<float>::max();
  for (int i = 0; i < n; ++i) {
    const float d = (px(i) - rx) * (px(i) - rx) + (py(i) - ry) * (py(i) - ry);
    if (d < best) {best = d; start = i;}
  }
  path_s_.assign(n, 0.0f);
  for (int i = start + 1; i < n; ++i) {
    path_s_[i] = path_s_[i - 1] + std::hypot(px(i) - px(i - 1), py(i) - py(i - 1));
  }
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
  const int steps = std::min(
    static_cast<int>(tx.shape(1)),
    1 + static_cast<int>(horizon_ / std::max(1e-3f, data.model_dt)));
  const int stride = std::max(1, trajectory_point_step_);
  const float lat2 = max_lateral_ * max_lateral_;
  int counted = 0;
  for (int t = stride; t < steps; t += stride) {++counted;}
  if (counted == 0) {
    return;
  }

  float best_cost = std::numeric_limits<float>::max();
  for (int b = 0; b < batch; ++b) {
    float cost = 0.0f, s = 0.0f;
    float x0 = tx(b, 0), y0 = ty(b, 0);
    int k = start;
    int kl = start;
    for (int t = stride; t < steps; t += stride) {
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
      const float yaw_c = tyaws(b, t) + R;
      const float e = fold(angleDiff(path_dir_[kl], yaw_c));   // + = path direction to the left
      // yaws(b, t) = yaw0 + sum(wz(b, 0..t)) * dt (optimizer integrateStateVelocities)
      const int tc = t;
      const float dsdt = vx(b, tc) * std::cos(yaw_c - path_dir_[kl]);
      const float excess = wz(b, tc) - path_curv_[kl] * dsdt;
      float pen;
      if (std::fabs(e) <= deadband_) {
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
