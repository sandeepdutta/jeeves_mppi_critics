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

#include "jeeves_mppi_critics/path_heading_critic.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mppi::critics
{

namespace
{
/**
 * @brief Signed difference of two angles, wrapped to [-pi, pi)
 * @param a [in] Angle, rad
 * @param b [in] Angle, rad
 * @return a - b wrapped to [-pi, pi), rad
 */
float angleDiff(float a, float b)
{
  float d = std::fmod(a - b + static_cast<float>(M_PI), 2.0f * static_cast<float>(M_PI));
  // fmod keeps the sign of its first argument: move negative remainders into [0, 2 pi).
  if (d < 0.0f) {d += 2.0f * static_cast<float>(M_PI);}
  return d - static_cast<float>(M_PI);
}
}  // namespace

// Reads the parameters. The defaults give a moderate shaping term next to the stock path
// critics' defaults; see the README for tuning.
void PathHeadingCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  // Power of each point's heading error. 1 (linear) keeps a steady pull towards the path
  // direction even for small errors; 2 would let small errors through and punish large ones.
  getParam(power_, "cost_power", 1);
  // Weight of the critic. 5 sits in the range of the stock path critics' weights.
  getParam(weight_, "cost_weight", 5.0f);
  // Off within this distance of the goal, m: the goal critics take over there, and the path
  // direction near the last pose says little about the final heading. Close to the stock path
  // critics' 0.5 m.
  getParam(threshold_to_consider_, "threshold_to_consider", 0.6f);
  // Heading error that costs nothing, rad (0.1 rad ~ 6 deg). Without a dead zone the critic
  // keeps correcting noise in the path direction and the robot weaves; too wide and it lets
  // the heading lag in bends.
  getParam(heading_tolerance_, "heading_tolerance", 0.1f);
  // Trajectory points further than this from their path point don't count, m. Off the path the
  // local path direction is no longer the right heading; bringing the robot back is the job of
  // PathFollow / PathAlign, and avoiding obstacles must stay possible without a heading penalty.
  getParam(max_lateral_, "max_lateral", 0.3f);
  // The path's direction at a point is taken over this much path either side of it, m. Grid
  // planners (e.g. Smac 2D, NavFn) step between the 8 grid directions from point to point, so the
  // direction of a single segment jumps by 45 deg; a window of a few cells smooths it out.
  getParam(tangent_window_, "tangent_window", 0.15f);
  // Evaluate every n-th trajectory point to save compute (as PathAlign's trajectory_point_step).
  getParam(trajectory_point_step_, "trajectory_point_step", 4);
  RCLCPP_INFO(
    logger_, "PathHeadingCritic: weight %.1f, power %u, tolerance %.2f rad, max lateral %.2f m, "
    "off within %.2f m of the goal", weight_, power_, heading_tolerance_, max_lateral_,
    threshold_to_consider_);
}

// Scores every trajectory by how far its heading is from the path's local direction:
//  1. Return near the goal (threshold_to_consider) or when the path has fewer than 2 points.
//  2. Find the path point nearest the robot; from there, integrate the distance along the path
//     (path_s_) and compute the path's local direction (path_dir_) over a +-tangent_window
//     chord at each point.
//  3. For each trajectory, walk every trajectory_point_step-th point, integrating the distance
//     travelled, and match it to the path point at the same distance along the path (as
//     PathAlign does).
//  4. Skip points further than max_lateral from their path point; for the others take the
//     heading error to the path direction, folded so both directions of travel are aligned,
//     less heading_tolerance, raised to cost_power.
//  5. Add weight * (sum of point errors) / (number of evaluated points) to the trajectory cost.
void PathHeadingCritic::score(CriticData & data)
{
  // Near the goal the goal critics take over.
  if (!enabled_ ||
    utils::withinPositionGoalTolerance(threshold_to_consider_, data.state.pose.pose, data.goal))
  {
    return;
  }
  const auto & px = data.path.x;
  const auto & py = data.path.y;
  const int n = static_cast<int>(px.shape(0));
  // A direction needs at least one path segment.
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
  // Integrated distance from the nearest point; points before it stay 0 and are never matched.
  path_s_.assign(n, 0.0f);
  for (int i = start + 1; i < n; ++i) {
    path_s_[i] = path_s_[i - 1] + std::hypot(px(i) - px(i - 1), py(i) - py(i - 1));
  }
  // Local direction: the chord between the outermost neighbours still within tangent_window
  // (straight-line distance) of the point, on each side. This averages out the grid-direction
  // steps of grid planners' paths. The path's own yaws are not used, so paths without
  // orientations work, and a reversing segment does not flip the direction.
  path_dir_.assign(n, 0.0f);
  for (int i = start; i < n; ++i) {
    int j0 = i, j1 = i;
    while (j0 > 0 && std::hypot(px(j0 - 1) - px(i), py(j0 - 1) - py(i)) <= tangent_window_) {--j0;}
    while (j1 < n - 1 && std::hypot(px(j1 + 1) - px(i), py(j1 + 1) - py(i)) <= tangent_window_) {
      ++j1;
    }
    // No neighbour within the window (sparse path): use the segment to the next point, or the
    // last segment at the end of the path.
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
  // Number of evaluated points per trajectory (the same for all), used to normalize the cost.
  int counted = 0;
  for (int t = stride; t < steps; t += stride) {
    ++counted;
  }
  if (counted == 0) {
    return;
  }

  for (int b = 0; b < batch; ++b) {
    float cost = 0.0f, s = 0.0f;
    float x0 = tx(b, 0), y0 = ty(b, 0);
    int k = start;
    for (int t = stride; t < steps; t += stride) {
      const float x = tx(b, t), y = ty(b, t);
      // Distance travelled along the trajectory (direction-independent, so reversing advances
      // along the path just like driving forwards).
      s += std::hypot(x - x0, y - y0);
      x0 = x;
      y0 = y;
      // Advance the matched path point monotonically: the last one not beyond s.
      while (k + 1 < n && path_s_[k + 1] <= s) {++k;}
      const float dx = px(k) - x, dy = py(k) - y;
      // Too far off the path: the path direction does not apply here.
      if (dx * dx + dy * dy > lat2) {
        continue;
      }
      // Either direction of travel lines up: the error is folded into [0, pi/2].
      float e = std::fabs(angleDiff(tyaws(b, t), path_dir_[k]));
      if (e > half_pi) {e = static_cast<float>(M_PI) - e;}
      e = std::max(0.0f, e - heading_tolerance_);
      // Skip pow() for the common linear case.
      cost += power_ == 1 ? e : std::pow(e, static_cast<float>(power_));
    }
    // Normalized by all evaluated points, including skipped ones, so the scale does not depend
    // on the horizon length or trajectory_point_step.
    data.costs(b) += weight_ * cost / static_cast<float>(counted);
  }
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mppi::critics::PathHeadingCritic, mppi::critics::CriticFunction)
