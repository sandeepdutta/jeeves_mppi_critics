#include "jeeves_mppi_critics/approach_speed_critic.hpp"

#include "nav2_costmap_2d/cost_values.hpp"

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
}  // namespace

void ApproachSpeedCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 100.0f);
  // Goal: braking curve to goal_min_speed at the goal, when the path MPPI follows ends there
  // (within goal_path_tolerance; MPPI prunes the path to prune_distance ahead).
  getParam(goal_enabled_, "goal_enabled", true);
  getParam(goal_decel_, "goal_decel", 0.1f);              // m/s^2
  getParam(goal_min_speed_, "goal_min_speed", 0.05f);     // m/s
  getParam(goal_path_tolerance_, "goal_path_tolerance", 0.1f);  // m
  // Turns: the path's direction change over turn_window ahead of each point; above
  // turn_threshold the speed is limited to turn_max_angular * window / angle.
  getParam(turn_enabled_, "turn_enabled", true);
  getParam(turn_window_, "turn_window", 0.4f);            // m
  getParam(turn_threshold_, "turn_threshold", 0.35f);     // rad
  getParam(turn_max_angular_, "turn_max_angular", 0.5f);  // rad/s
  getParam(turn_min_speed_, "turn_min_speed", 0.08f);     // m/s
  getParam(turn_decel_, "turn_decel", 0.15f);             // m/s^2
  // Narrow passages: where the local costmap's lethal-to-lethal width across the path is below
  // narrow_width (both walls within narrow_probe), speed narrow_speed, with a braking curve
  // (narrow_decel) before it.
  getParam(narrow_enabled_, "narrow_enabled", false);
  getParam(narrow_width_, "narrow_width", 0.75f);         // m
  getParam(narrow_probe_, "narrow_probe", 0.6f);          // m each side
  getParam(narrow_speed_, "narrow_speed", 0.12f);         // m/s
  getParam(narrow_decel_, "narrow_decel", 0.1f);          // m/s^2
  // The narrow stretch is extended by this much path either side, so the speed holds while any
  // part of the robot is in it: the longer overhang (rear 0.36 m), the robot drives both ways.
  getParam(narrow_margin_, "narrow_margin", 0.36f);       // m
  // Heading gap: where a trajectory point's heading (either direction of travel) differs from the
  // path's direction heading_lookahead further along by more than heading_threshold, speed such
  // that heading_max_angular closes the gap over the lookahead (v = w * lookahead / gap).
  getParam(heading_enabled_, "heading_enabled", true);
  getParam(heading_lookahead_, "heading_lookahead", 0.5f);       // m
  getParam(heading_threshold_, "heading_threshold", 0.35f);      // rad
  getParam(heading_max_angular_, "heading_max_angular", 0.25f);  // rad/s
  getParam(heading_min_speed_, "heading_min_speed", 0.06f);      // m/s
  // The path's direction at a point is taken over this much path either side of it, m: Smac's 2D
  // path steps between grid directions point to point.
  getParam(tangent_window_, "tangent_window", 0.15f);
  getParam(speed_tolerance_, "speed_tolerance", 0.02f);   // m/s over the limit that costs nothing
  getParam(trajectory_point_step_, "trajectory_point_step", 2);
  RCLCPP_INFO(
    logger_, "ApproachSpeedCritic: weight %.1f, power %u; goal %s (decel %.2f, min %.2f m/s); "
    "turns %s (> %.2f rad over %.2f m, %.2f rad/s, min %.2f m/s, decel %.2f); narrow %s (< %.2f m, "
    "%.2f m/s, decel %.2f); heading gap %s (> %.2f rad to the path %.2f m ahead, %.2f rad/s, "
    "min %.2f m/s)", weight_, power_, goal_enabled_ ? "on" : "off", goal_decel_,
    goal_min_speed_, turn_enabled_ ? "on" : "off", turn_threshold_, turn_window_,
    turn_max_angular_, turn_min_speed_, turn_decel_, narrow_enabled_ ? "on" : "off",
    narrow_width_, narrow_speed_, narrow_decel_, heading_enabled_ ? "on" : "off",
    heading_threshold_, heading_lookahead_, heading_max_angular_, heading_min_speed_);
}

float ApproachSpeedCritic::probeLethal(float x, float y, float dx, float dy) const
{
  const float res = static_cast<float>(costmap_->getResolution());
  for (float d = 0.5f * res; d <= narrow_probe_; d += res) {
    unsigned int mx, my;
    if (!costmap_->worldToMap(x + dx * d, y + dy * d, mx, my)) {
      return -1.0f;
    }
    if (costmap_->getCost(mx, my) == nav2_costmap_2d::LETHAL_OBSTACLE) {
      return d;
    }
  }
  return -1.0f;
}

void ApproachSpeedCritic::score(CriticData & data)
{
  limit_.clear();
  if (!enabled_ || (!goal_enabled_ && !turn_enabled_ && !narrow_enabled_ && !heading_enabled_)) {
    return;
  }
  const auto & px = data.path.x;
  const auto & py = data.path.y;
  const int n = static_cast<int>(px.shape(0));
  if (n < 2) {
    return;
  }

  // Distance along the path from the point nearest the robot, and the path's direction.
  const float rx = static_cast<float>(data.state.pose.pose.position.x);
  const float ry = static_cast<float>(data.state.pose.pose.position.y);
  start_ = 0;
  float best = std::numeric_limits<float>::max();
  for (int i = 0; i < n; ++i) {
    const float d = (px(i) - rx) * (px(i) - rx) + (py(i) - ry) * (py(i) - ry);
    if (d < best) {best = d; start_ = i;}
  }
  path_s_.assign(n, 0.0f);
  for (int i = start_ + 1; i < n; ++i) {
    path_s_[i] = path_s_[i - 1] + std::hypot(px(i) - px(i - 1), py(i) - py(i - 1));
  }
  path_dir_.assign(n, 0.0f);
  for (int i = start_; i < n; ++i) {
    int j0 = i, j1 = i;
    while (j0 > 0 && std::hypot(px(j0 - 1) - px(i), py(j0 - 1) - py(i)) <= tangent_window_) {--j0;}
    while (j1 < n - 1 && std::hypot(px(j1 + 1) - px(i), py(j1 + 1) - py(i)) <= tangent_window_) {
      ++j1;
    }
    if (j1 == j0) {j1 = std::min(n - 1, j0 + 1); j0 = j1 - 1;}
    path_dir_[i] = std::atan2(py(j1) - py(j0), px(j1) - px(j0));
  }

  // Speed limit along the path: turns, then braking curves back from them and from the goal.
  constexpr float kNone = 1.0e3f;
  limit_.assign(n, kNone);
  // A braking curve back from each limited point: v(s) = sqrt(v_k^2 + 2 * decel * (s_k - s)).
  auto brake = [&](std::vector<float> & v, float decel) {
      for (int k = n - 2; k >= start_; --k) {
        const float ds = path_s_[k + 1] - path_s_[k];
        v[k] = std::min(v[k], std::sqrt(v[k + 1] * v[k + 1] + 2.0f * decel * ds));
      }
      for (int k = start_; k < n; ++k) {limit_[k] = std::min(limit_[k], v[k]);}
    };
  if (turn_enabled_) {
    raw_.assign(n, kNone);
    int j = start_;
    for (int k = start_; k < n; ++k) {
      j = std::max(j, k);
      while (j + 1 < n && path_s_[j] - path_s_[k] < turn_window_) {++j;}
      const float angle = std::fabs(angleDiff(path_dir_[j], path_dir_[k]));
      if (angle > turn_threshold_) {
        const float v = std::max(turn_min_speed_, turn_max_angular_ * turn_window_ / angle);
        // The whole window: the turn is limited from where it starts until it has been made.
        for (int m = k; m <= j; ++m) {raw_[m] = std::min(raw_[m], v);}
      }
    }
    brake(raw_, turn_decel_);
  }
  if (narrow_enabled_ && costmap_ != nullptr) {
    raw_.assign(n, kNone);
    for (int k = start_; k < n; ++k) {
      // Across the path: (-sin, cos) is left.
      const float lx = -std::sin(path_dir_[k]), ly = std::cos(path_dir_[k]);
      const float left = probeLethal(px(k), py(k), lx, ly);
      const float right = probeLethal(px(k), py(k), -lx, -ly);
      if (left > 0.0f && right > 0.0f && left + right < narrow_width_) {
        // Hold the speed narrow_margin of path either side of this point.
        for (int m = k; m >= start_ && path_s_[k] - path_s_[m] <= narrow_margin_; --m) {
          raw_[m] = narrow_speed_;
        }
        for (int m = k; m < n && path_s_[m] - path_s_[k] <= narrow_margin_; ++m) {
          raw_[m] = narrow_speed_;
        }
      }
    }
    brake(raw_, narrow_decel_);
  }
  if (goal_enabled_) {
    const float gx = static_cast<float>(data.goal.position.x);
    const float gy = static_cast<float>(data.goal.position.y);
    if (std::hypot(px(n - 1) - gx, py(n - 1) - gy) <= goal_path_tolerance_) {
      const float v2 = goal_min_speed_ * goal_min_speed_;
      for (int k = start_; k < n; ++k) {
        const float s = path_s_[n - 1] - path_s_[k];
        limit_[k] = std::min(limit_[k], std::sqrt(v2 + 2.0f * goal_decel_ * s));
      }
    }
  }
  bool any = heading_enabled_;
  for (int k = start_; k < n && !any; ++k) {any = limit_[k] < kNone;}
  if (!any) {
    return;
  }
  // For the heading gap: the path index heading_lookahead further along from each point.
  ahead_.assign(n, n - 1);
  if (heading_enabled_) {
    int j = start_;
    for (int k = start_; k < n; ++k) {
      j = std::max(j, k);
      while (j + 1 < n && path_s_[j] - path_s_[k] < heading_lookahead_) {++j;}
      ahead_[k] = j;
    }
  }
  const float half_pi = 0.5f * static_cast<float>(M_PI);

  // Each trajectory point against the limit at the same distance along the path.
  const auto & tx = data.trajectories.x;
  const auto & ty = data.trajectories.y;
  const auto & vx = data.state.vx;
  const auto & tyaws = data.trajectories.yaws;
  const int batch = static_cast<int>(tx.shape(0));
  const int steps = static_cast<int>(tx.shape(1));
  const int stride = std::max(1, trajectory_point_step_);
  int counted = 0;
  for (int t = stride; t < steps; t += stride) {++counted;}
  if (counted == 0) {
    return;
  }
  for (int b = 0; b < batch; ++b) {
    float cost = 0.0f, s = 0.0f;
    float x0 = tx(b, 0), y0 = ty(b, 0);
    int k = start_;
    for (int t = stride; t < steps; t += stride) {
      const float x = tx(b, t), y = ty(b, t);
      s += std::hypot(x - x0, y - y0);
      x0 = x;
      y0 = y;
      while (k + 1 < n && path_s_[k + 1] <= s) {++k;}
      float lim = limit_[k];
      if (heading_enabled_) {
        // Either direction of travel lines up: the gap is folded into [0, pi/2].
        float gap = std::fabs(angleDiff(tyaws(b, t), path_dir_[ahead_[k]]));
        if (gap > half_pi) {gap = static_cast<float>(M_PI) - gap;}
        if (gap > heading_threshold_) {
          lim = std::min(
            lim, std::max(heading_min_speed_, heading_max_angular_ * heading_lookahead_ / gap));
        }
      }
      const float e = std::fabs(vx(b, t)) - lim - speed_tolerance_;
      if (e > 0.0f) {
        cost += power_ == 1 ? e : std::pow(e, static_cast<float>(power_));
      }
    }
    data.costs(b) += weight_ * cost / static_cast<float>(counted);
  }
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mppi::critics::ApproachSpeedCritic, mppi::critics::CriticFunction)
