#include "jeeves_mppi_critics/path_heading_critic.hpp"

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

void PathHeadingCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 5.0f);
  // Off within this distance of the goal, m.
  getParam(threshold_to_consider_, "threshold_to_consider", 0.6f);
  // Heading error that costs nothing, rad.
  getParam(heading_tolerance_, "heading_tolerance", 0.1f);
  // Trajectory points further than this from their path point don't count, m.
  getParam(max_lateral_, "max_lateral", 0.3f);
  // The path's direction at a point is taken over this much path either side of it, m: Smac's 2D
  // path steps between grid directions point to point.
  getParam(tangent_window_, "tangent_window", 0.15f);
  getParam(trajectory_point_step_, "trajectory_point_step", 4);
  RCLCPP_INFO(
    logger_, "PathHeadingCritic: weight %.1f, power %u, tolerance %.2f rad, max lateral %.2f m, "
    "off within %.2f m of the goal", weight_, power_, heading_tolerance_, max_lateral_,
    threshold_to_consider_);
}

void PathHeadingCritic::score(CriticData & data)
{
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

  // Distance along the path from the point nearest the robot, and the path's direction.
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

  const auto & tx = data.trajectories.x;
  const auto & ty = data.trajectories.y;
  const auto & tyaws = data.trajectories.yaws;
  const int batch = static_cast<int>(tx.shape(0));
  const int steps = static_cast<int>(tx.shape(1));
  const int stride = std::max(1, trajectory_point_step_);
  const float half_pi = 0.5f * static_cast<float>(M_PI);
  const float lat2 = max_lateral_ * max_lateral_;
  int counted = 0;
  for (int t = stride; t < steps; t += stride) {++counted;}
  if (counted == 0) {
    return;
  }

  for (int b = 0; b < batch; ++b) {
    float cost = 0.0f, s = 0.0f;
    float x0 = tx(b, 0), y0 = ty(b, 0);
    int k = start;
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
      // Either direction of travel lines up: the error is folded into [0, pi/2].
      float e = std::fabs(angleDiff(tyaws(b, t), path_dir_[k]));
      if (e > half_pi) {e = static_cast<float>(M_PI) - e;}
      e = std::max(0.0f, e - heading_tolerance_);
      cost += power_ == 1 ? e : std::pow(e, static_cast<float>(power_));
    }
    data.costs(b) += weight_ * cost / static_cast<float>(counted);
  }
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mppi::critics::PathHeadingCritic, mppi::critics::CriticFunction)
