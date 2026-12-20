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

#ifndef JEEVES_MPPI_CRITICS__NARROW_PASSAGE_FINDER_HPP_
#define JEEVES_MPPI_CRITICS__NARROW_PASSAGE_FINDER_HPP_

#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "jeeves_mppi_critics/msg/narrow_passage.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"

namespace jeeves_mppi_critics
{

/**
 * @class jeeves_mppi_critics::NarrowPassageFinder
 * @brief Finds the narrow passages of a global plan in an occupancy grid (the "zone map"), without
 * ROS: used by the NarrowPassageMarker smoother plugin and by the offline narrow_passage_tool.
 *
 * Per plan point: its direction, the free distance left and right to the first lethal cell, the
 * width and a narrow flag. Each run of at least min_narrow_points narrow points becomes a passage:
 * its line (moved towards the middle of the corridor with passage_centering), entry and exit axes,
 * the plan before it for the lead-in and, with curved_passages, a curved line with its exit and
 * the footprint's clearance along the straight and the curved line.
 */
class NarrowPassageFinder
{
public:
  /// Direction of travel against the path: forwards, reversing, or across it (either)
  enum Travel {kForwards = 0, kReversing = 1, kAcross = 2};

  /// Parameters (see docs/narrow_passage_marker.md)
  struct Params
  {
    float narrow_width{0.75f};       ///< Free width below which the plan is narrow, m
    float max_probe{0.6f};           ///< Furthest a wall is searched for each side, m
    int min_narrow_points{2};        ///< Fewest consecutive narrow plan points for a passage
    float approach_distance{0.7f};   ///< Plan kept before the entry for the lead-in, m
    float passage_centering{0.0f};   ///< 0 the plan's points .. 1 the middle of the passage
    bool curved_passages{false};     ///< Also build a curved line and the clearances
    float curve_window{0.4f};        ///< Arc length centred together on the curved line, m
    float clearance_search{0.2f};    ///< Furthest clearance looked for, m
    float exit_distance{0.4f};       ///< Exit hold margin, m (as NarrowPassageCritic)
    bool consider_footprint{false};  ///< Exit hold over the footprint's trailing reach
    int lethal{65};                  ///< Occupancy value from which a cell is a wall
  };

  /**
   * @brief Find the passages of a plan
   *
   * @param plan [in] Global plan, in the map's frame
   * @param map [in] Zone map
   * @param footprint [in] Robot footprint in base_link (padded), m; may be empty
   * @return The passages, plan order
   */
  std::vector<msg::NarrowPassage> find(
    const nav_msgs::msg::Path & plan, const nav_msgs::msg::OccupancyGrid & map,
    const std::vector<geometry_msgs::msg::Point> & footprint) const;

  /**
   * @brief Free distance along a ray to the first lethal cell of a grid, starting half a cell out
   *
   * @return Distance, m, or -1 if there is none within max_probe (leaving the grid: none)
   */
  float probeMap(
    const nav_msgs::msg::OccupancyGrid & m, float x, float y, float dx, float dy) const;

  /**
   * @brief The exit hold for a direction of travel: with consider_footprint, the footprint's reach
   * behind base_link that way (the longer reach across) plus exit_distance; else exit_distance
   */
  float exitHold(Travel travel, const std::vector<geometry_msgs::msg::Point> & footprint) const;

  Params params;

protected:
  /// The plan probed in the map, per point: position, direction, free distance left / right
  /// (-1 = no wall within max_probe), width and narrow flag
  struct PlanProbe
  {
    std::vector<float> x, y, yaw, lfree, rfree, width;
    std::vector<char> narrow;
  };

  /// One passage from plan points k..e-1
  msg::NarrowPassage makePassage(
    const PlanProbe & pp, int k, int e, const nav_msgs::msg::OccupancyGrid & map,
    const std::vector<geometry_msgs::msg::Point> & footprint) const;

  /// curved_passages: the curved line, its exit and both lines' footprint clearances
  void curvePassage(
    msg::NarrowPassage & p, const PlanProbe & pp, int k, int e,
    const nav_msgs::msg::OccupancyGrid & map,
    const std::vector<geometry_msgs::msg::Point> & footprint) const;

  /// Smallest footprint-to-lethal-cell distance over a line of poses (negative: a cell inside the
  /// footprint), capped at clearance_search
  float footprintClearance(
    const nav_msgs::msg::OccupancyGrid & m, const std::vector<float> & x,
    const std::vector<float> & y, const std::vector<float> & yaw, Travel travel,
    const std::vector<geometry_msgs::msg::Point> & footprint) const;
};

}  // namespace jeeves_mppi_critics

#endif  // JEEVES_MPPI_CRITICS__NARROW_PASSAGE_FINDER_HPP_
