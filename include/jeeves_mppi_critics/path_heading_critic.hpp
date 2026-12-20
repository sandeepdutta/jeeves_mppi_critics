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

#ifndef JEEVES_MPPI_CRITICS__PATH_HEADING_CRITIC_HPP_
#define JEEVES_MPPI_CRITICS__PATH_HEADING_CRITIC_HPP_

#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_mppi_controller/models/state.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"

namespace mppi::critics
{

/**
 * @class mppi::critics::PathHeadingCritic
 * @brief Critic objective function for keeping the robot's heading along the path's local
 * direction, in either direction of travel.
 *
 * For every sampled trajectory point, the critic finds the path point at the same distance
 * along the path (matched by integrated distance, as PathAlignCritic does) and charges the
 * angle between the trajectory's yaw and the path's local direction at that point, less a free
 * tolerance. The error is folded into [0, pi/2], so driving the path forwards or in reverse both
 * count as aligned: the critic has no forward bias and suits bidirectional robots (it was written
 * for one that drives both ways).
 *
 * Why: the stock path critics mostly score where a trajectory goes, not which way the robot
 * points on the way. PathAlignCritic compares positions; with use_path_orientations it also
 * compares headings, but against the path's direction of travel (path yaws), so a robot reversing
 * along the path is 180 deg off at every point and MPPI stops choosing to reverse. PathFollowCritic
 * pulls towards a point ahead, and PathAngleCritic only acts once the angle to a path point some
 * distance ahead exceeds max_angle_to_furthest. At a sharp bend these let the robot keep its old
 * heading until it has drifted off the path and is past the corner, so it turns late and then
 * pivots in the corner. This critic asks for the turn while the trajectory is still on the path,
 * so the heading follows the bend as it is driven.
 *
 * Use it when the path is the intended route through tight geometry (bends, doorways) and the
 * robot should face along it; skip it when the robot is meant to cut corners freely or holonomic
 * robots should hold an unrelated heading. Interactions:
 *  - PathAlignCritic (use_path_orientations: false) and PathFollowCritic keep the position;
 *    trajectory points further than max_lateral from their path point are skipped here, so
 *    getting back to the path is their job.
 *  - PathAngleCritic in NO_DIRECTIONAL_PREFERENCE mode is the coarse, far-ahead counterpart;
 *    this critic is the fine, along-the-path one. Both can run together.
 *  - PreferForwardCritic is the place for a direction preference; this critic adds none.
 *  - Near the goal (threshold_to_consider) the critic is off and the goal critics take over.
 */
class PathHeadingCritic : public CriticFunction
{
public:
  /**
   * @brief Initialize critic: read its parameters
   */
  void initialize() override;

  /**
   * @brief Evaluate the heading cost of each trajectory against the path's local direction
   * (not considered within threshold_to_consider of the goal)
   *
   * @param data [in,out] Critic data: reads the robot pose, goal, path and trajectories, and adds
   * the heading cost of each trajectory to data.costs
   */
  void score(CriticData & data) override;

protected:
  unsigned int power_{1};  ///< Power applied to each point's heading error (cost_power)
  float weight_{5.0f};  ///< Weight of the critic's cost (cost_weight)
  float threshold_to_consider_{0.6f};  ///< Critic is off within this distance of the goal, m
  float heading_tolerance_{0.1f};  ///< Heading error that costs nothing, rad
  float max_lateral_{0.3f};  ///< Points further than this from their path point are skipped, m
  float tangent_window_{0.15f};  ///< Path direction is taken over this much path either side, m
  int trajectory_point_step_{4};  ///< Every n-th trajectory point is evaluated

  /// Scratch buffers per score() call, one entry per path point: path_s_ is the integrated
  /// distance along the path from the path point nearest the robot (m; 0 before it), path_dir_
  /// the path's local direction there (rad, in the path frame; 0 before the nearest point).
  std::vector<float> path_s_, path_dir_;
};

}  // namespace mppi::critics

#endif  // JEEVES_MPPI_CRITICS__PATH_HEADING_CRITIC_HPP_
