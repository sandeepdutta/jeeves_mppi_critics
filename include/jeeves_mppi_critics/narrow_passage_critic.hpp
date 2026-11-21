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

#ifndef JEEVES_MPPI_CRITICS__NARROW_PASSAGE_CRITIC_HPP_
#define JEEVES_MPPI_CRITICS__NARROW_PASSAGE_CRITIC_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"

#include "nav2_mppi_controller/critic_function.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "nav2_mppi_controller/models/state.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"

namespace mppi::critics
{

/**
 * @class mppi::critics::NarrowPassageCritic
 * @brief Critic objective function that keeps the robot on a target line through narrow
 * passages (doorways, gaps between furniture, tight corridors) and its heading along that line,
 * from before the passage until its body has left it.
 *
 * The stock critics treat a narrow passage like open floor: PathAngleCritic tolerates a sizeable
 * heading error, PathAlignCritic and PathFollowCritic pull towards the path with the same weight
 * everywhere, and CostCritic only reacts once the footprint is already close to an obstacle. A
 * differential-drive robot whose footprint extends far from its rotation centre (e.g. a long rear
 * overhang) cannot correct its heading once it is inside a tight gap, because any rotation swings
 * the overhang into the walls. Such a robot has to arrive at the passage already lined up, stay
 * on the line through it, and keep the heading until the overhang is clear.
 *
 * The critic finds the narrow stretches of the path (free width, lethal cell to lethal cell
 * perpendicular to the path, below narrow_width) and builds a weighted target line around each:
 * a lead-in over approach_distance before it with the weight ramping from 0 to 1, the stretch
 * itself at weight 1, and a straight exit over exit_distance at weight 1. Each trajectory point
 * near that line pays for its heading error relative to the line (either direction of travel, so
 * it works for robots that drive both ways) and for its lateral offset from it, scaled by the
 * weight at its projection onto the line.
 *
 * Two sources for the passages are supported:
 * - Global-plan mode (global_plan_topic and zone_map_topic set): the passages are found once per
 *   global plan in an occupancy grid in a fixed frame (the "zone map", e.g. a persistent mapping
 *   layer). The zone map keeps both sides of a passage even when one side is outside the
 *   sensors' current view, so the passage is known well before the robot reaches it.
 * - Local-costmap mode (fallback): the passages are searched for every cycle along the pruned
 *   path within lookahead_distance, using the local costmap (and the zone map, if available).
 *
 * In both modes target points that would put the robot within half_width + repair_margin of a
 * lethal cell are moved away from that wall, so that a global path offset by localization error
 * does not hold the robot against a door jamb.
 *
 * Use it together with CostCritic (collision avoidance stays CostCritic's job) and the usual path
 * critics. Inside a passage it should dominate PathFollowCritic / PathAlignCritic / PathAngleCritic
 * so that the robot follows the straightened target line rather than a planner path that bends at
 * the passage entry. Away from narrow passages it adds no cost.
 */
class NarrowPassageCritic : public CriticFunction
{
public:
  /**
   * @brief Stops the subscription thread (if one was started) and joins it
   */
  ~NarrowPassageCritic() override;

  /**
   * @brief Initialize critic: read parameters and, if zone_map_topic or global_plan_topic is
   * set, create the subscriptions on a private node spun by a dedicated thread
   */
  void initialize() override;

  /**
   * @brief Evaluate the cost of deviating from the narrow-passage target line in heading and
   * lateral offset
   *
   * @param data [in,out] Critic data: reads the robot pose, path, goal and trajectories; adds
   * the cost of each trajectory to data.costs
   */
  void score(CriticData & data) override;

protected:
  /**
   * @struct mppi::critics::NarrowPassageCritic::ZonePoint
   * @brief One point of the target line in or near a narrow stretch: where to be, which way to
   * face and how much the critic counts there
   */
  struct ZonePoint
  {
    float x, y;      ///< Target position in the local costmap's global frame, m
    float yaw;       ///< Target direction (path direction), rad
    float ramp;      ///< Weight at this point, 0..1 (0 = not counted, 1 = full weight)
  };

  /**
   * @brief Free distance from a point along a direction to the first lethal cell, using the
   * nearer of the local costmap and the zone map (when the zone map is in use this cycle)
   *
   * @param x [in] Start x in the local costmap's global frame, m
   * @param y [in] Start y in the local costmap's global frame, m
   * @param dx [in] Unit direction, x component
   * @param dy [in] Unit direction, y component
   * @return Distance to the first lethal cell, m, or -1 if there is none within max_probe
   */
  float probe(float x, float y, float dx, float dy) const;

  /**
   * @brief Free distance to the first lethal cell of the local costmap
   *
   * @param x [in] Start x in the local costmap's global frame, m
   * @param y [in] Start y in the local costmap's global frame, m
   * @param dx [in] Unit direction, x component
   * @param dy [in] Unit direction, y component
   * @return Distance to the first lethal cell, m, or -1 if there is none within max_probe or
   * the ray leaves the costmap first
   */
  float probeCostmap(float x, float y, float dx, float dy) const;

  /**
   * @brief Free distance to the first lethal cell of the zone map, with the start point and
   * direction given in the local costmap's frame (transformed with this cycle's transform)
   *
   * @param x [in] Start x in the local costmap's global frame, m
   * @param y [in] Start y in the local costmap's global frame, m
   * @param dx [in] Unit direction, x component
   * @param dy [in] Unit direction, y component
   * @return Distance to the first lethal cell, m, or -1 if there is none within max_probe or
   * the ray leaves the map first
   */
  float probeZoneMap(float x, float y, float dx, float dy) const;

  /**
   * @brief Store the latest zone map (subscription callback; also usable from offline tests)
   *
   * @param map [in] Occupancy grid in a fixed frame
   */
  void setZoneMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map);

  /**
   * @brief Set a fixed transform from the local costmap's frame into the zone map's frame
   * instead of looking it up in TF every cycle (for offline tests)
   *
   * @param x [in] Translation x, m
   * @param y [in] Translation y, m
   * @param yaw [in] Rotation, rad
   */
  void setZoneTransform(float x, float y, float yaw);

  /**
   * @brief Take the latest zone map for this cycle and look up the transform from the local
   * costmap's frame into its frame
   *
   * @return True if the zone map can be used this cycle; false (local costmap only) when there
   * is no map or no transform
   */
  bool updateZoneTransform();

  /**
   * @brief Local-costmap mode: fill zone_ from the narrow stretches of the pruned path within
   * lookahead_distance ahead of the robot
   *
   * @param data [in] Critic data (robot pose and path)
   * @return True if a narrow stretch was found and zone_ is filled
   */
  bool findZone(const CriticData & data);

  /**
   * @brief Move target points away from walls that the robot on them would come too close to
   * (closer than half_width + repair_margin, checked over +-sweep_length along the line)
   *
   * @param tx [in,out] Target x per point, local costmap frame, m
   * @param ty [in,out] Target y per point, local costmap frame, m
   * @param yaw [in] Target direction per point, rad
   * @param ramp [in] Weight per point; points with weight 0 are left unchanged
   */
  void repairTargets(
    std::vector<float> & tx, std::vector<float> & ty, const std::vector<float> & yaw,
    const std::vector<float> & ramp);

  /**
   * @struct mppi::critics::NarrowPassageCritic::Passage
   * @brief A narrow stretch of the global plan found in the zone map (global-plan mode), with
   * the plan before it used for the lead-in. All coordinates are in the zone map's frame.
   */
  struct Passage
  {
    std::vector<float> x, y, yaw;  ///< Narrow stretch of the plan (after centering): m, m, rad
    float in_axis, out_axis;       ///< Mean direction at the entry and at the exit, rad
    float width;                   ///< Narrowest free width along the stretch, m
    float shift{0.0f};             ///< Mean passage_centering offset applied, m (+ = left)
    float plan_x0{0.0f}, plan_y0{0.0f};  ///< The plan's own entry point (before centering), m
    /// Free corridor common to the whole stretch, as lateral offsets from the entry, m
    float free_lo{0.0f}, free_hi{0.0f};
    /// The plan before the entry, up to approach_distance along it, farthest first: position
    /// (m), smoothed direction (rad) and distance along the plan to the entry (m)
    std::vector<float> lead_x, lead_y, lead_yaw, lead_s;
  };

  /**
   * @brief Store the latest global plan (subscription callback; also usable from offline tests)
   *
   * @param plan [in] Global plan; must be in the zone map's frame to be used
   */
  void setGlobalPlan(nav_msgs::msg::Path::ConstSharedPtr plan);

  /**
   * @brief Free distance to the first lethal cell of an occupancy grid, start point and
   * direction in the grid's own frame
   *
   * @param m [in] Occupancy grid
   * @param x [in] Start x in the grid's frame, m
   * @param y [in] Start y in the grid's frame, m
   * @param dx [in] Unit direction, x component
   * @param dy [in] Unit direction, y component
   * @return Distance to the first lethal cell, m, or -1 if there is none within max_probe or
   * the ray leaves the grid first
   */
  float probeMap(
    const nav_msgs::msg::OccupancyGrid & m, float x, float y, float dx, float dy) const;

  /**
   * @brief Global-plan mode: find the narrow passages of a plan in the zone map and store them
   * in passages_
   *
   * @param plan [in] Global plan, zone map frame
   * @param map [in] Zone map
   * @param log [in] Whether to log the passages found (true for a new plan)
   */
  void computePassages(
    const nav_msgs::msg::Path & plan, const nav_msgs::msg::OccupancyGrid & map, bool log);

  /**
   * @brief Global-plan mode: fill zone_ from the nearest passage whose target line the robot is
   * within global_activation_distance of and not yet past
   *
   * @param data [in] Critic data (robot pose)
   * @return True if a passage applies and zone_ is filled
   */
  bool findGlobalZone(const CriticData & data);

  unsigned int power_{2};  ///< Power applied to the heading error
  float weight_{40.0f};  ///< Weight of the heading term
  float lateral_weight_{10.0f};  ///< Weight of the lateral term, per (offset / 0.1 m)^2
  float narrow_width_{0.75f};  ///< Free width below which the path is narrow, m
  float max_probe_{0.6f};  ///< Maximum distance searched for a wall on each side, m
  float lookahead_distance_{1.6f};  ///< Path searched ahead of the robot (local mode), m
  float approach_distance_{0.7f};  ///< Lead-in length over which the weight ramps 0 -> 1, m
  float exit_distance_{0.4f};  ///< Length held at full weight after a narrow stretch, m
  float zone_radius_{0.4f};  ///< Lateral offset beyond which a point is off the line, m
  float heading_tolerance_{0.05f};  ///< Heading error not charged, rad
  float lateral_tolerance_{0.02f};  ///< Lateral offset not charged, m
  float costmap_centering_{0.0f};  ///< Local mode: 0 path .. 1 centre of the local gap
  float passage_centering_{0.0f};  ///< Global mode: 0 plan .. 1 middle of the passage
  float half_width_{0.19f};  ///< Half the robot's width (plus padding), m
  float repair_margin_{0.01f};  ///< Extra clearance required by the target repair, m
  float sweep_length_{0.36f};  ///< Body reach ahead of / behind base_link along the line, m
  int repaired_{0};  ///< Number of target points moved off a wall this cycle
  int min_narrow_points_{2};  ///< Minimum consecutive narrow path points for a passage
  int trajectory_point_step_{4};  ///< Step between evaluated trajectory points
  float threshold_to_consider_{0.3f};  ///< Distance to the goal within which the critic is off, m

  std::string zone_map_topic_;  ///< Zone map topic ("" = local costmap only)
  int zone_map_lethal_{65};  ///< Occupancy value from which a zone map cell is a wall
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr zone_map_sub_;  ///< Zone map sub
  std::mutex zone_map_mutex_;  ///< Guards zone_map_
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr zone_map_;  ///< Latest zone map received
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr zone_map_cycle_;  ///< The map this cycle uses
  bool fixed_zone_tf_{false};  ///< True: use the transform from setZoneTransform(), not TF
  /// Local costmap frame -> zone map frame: translation (m) and cos / sin of the rotation
  float zt_x_{0.0f}, zt_y_{0.0f}, zt_c_{1.0f}, zt_s_{0.0f};

  std::string global_plan_topic_;  ///< Global plan topic ("" = global-plan mode off)
  float global_activation_distance_{1.6f};  ///< Robot distance to a passage's line to use it, m
  float straight_lead_in_{1.2f};  ///< Length of the lead-in laid straight on the entry axis, m
  float lead_in_blend_{0.3f};  ///< Length over which the straight lead-in blends into the plan, m
  bool lead_in_line_yaw_{false};  ///< Lead-in yaw from the lead-in line's own direction
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;  ///< Global plan subscription
  bool publish_markers_{false};  ///< Publish the passages of each plan as markers (debug)
  /// Publisher of the passage markers
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  /**
   * @brief Publish passages_ as markers: red line = narrow stretch, yellow line = lead-in,
   * text = narrowest width
   *
   * @param frame [in] Frame of the passages (the zone map's frame)
   */
  void publishPassageMarkers(const std::string & frame);
  std::mutex plan_mutex_;  ///< Guards plan_
  /// Latest plan received, and the plan passages_ was computed from
  nav_msgs::msg::Path::ConstSharedPtr plan_, plan_used_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_used_;  ///< The map passages_ was computed in
  std::vector<Passage> passages_;  ///< Passages of the current plan (global-plan mode)

  // The subscriptions live on a private node spun by its own thread, never on the controller's
  // node or executor.
  rclcpp::Node::SharedPtr sub_node_;  ///< Private node for the subscriptions
  rclcpp::executors::SingleThreadedExecutor::SharedPtr sub_exec_;  ///< Executor of sub_node_
  std::thread sub_thread_;  ///< Thread spinning sub_exec_

  rclcpp::Clock::SharedPtr clock_;  ///< Clock for throttled logging and marker stamps
  std::vector<ZonePoint> zone_;  ///< This cycle's weighted target line
  float min_width_{0.0f};  ///< Narrowest free width of the active passage, m (for logging)
};

}  // namespace mppi::critics

#endif  // JEEVES_MPPI_CRITICS__NARROW_PASSAGE_CRITIC_HPP_
