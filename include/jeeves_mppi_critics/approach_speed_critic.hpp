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

#ifndef JEEVES_MPPI_CRITICS__APPROACH_SPEED_CRITIC_HPP_
#define JEEVES_MPPI_CRITICS__APPROACH_SPEED_CRITIC_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "nav2_mppi_controller/models/state.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"

namespace mppi::critics
{

/**
 * @class mppi::critics::ApproachSpeedCritic
 * @brief Critic objective function that penalizes speed above a speed limit profile built
 * along the path: slowing down ahead of the goal, sharp turns, narrow passages and large
 * heading errors to the path ahead.
 *
 * The stock MPPI critics score where trajectories go, not how fast they get there: GoalCritic
 * scores the distance to the goal, PathAlignCritic and PathFollowCritic score positions along
 * the path and PathAngleCritic headings. Nothing asks for less speed near the end of a path or
 * ahead of a bend, so a robot can arrive at the goal at cruise speed and overshoot it, take
 * sharp bends at full speed and swing wide, or arrive at a narrow passage at cruise speed,
 * which leaves MPPI no collision-free rollouts there.
 *
 * Similar to the approach and curvature velocity regulation of the Regulated Pure Pursuit
 * controller, this critic builds a speed limit for every path point ahead of the robot (the
 * minimum of the enabled terms) and penalizes trajectory speed above it:
 *   - goal (goal_enabled): when the path ends at the goal, the limit falls to goal_min_speed
 *     at the goal along a braking curve v = sqrt(v_min^2 + 2 * goal_decel * s), where s is the
 *     path distance to the goal.
 *   - turns (turn_enabled): where the path's direction changes by more than turn_threshold
 *     over turn_window, the speed is limited so that the turn needs at most turn_max_angular
 *     (v = w * window / angle, not below turn_min_speed), with a braking curve (turn_decel)
 *     before it.
 *   - narrow passages (narrow_enabled): where the costmap's lethal-to-lethal width across the
 *     path is below narrow_width, the limit is narrow_speed, held narrow_margin of path either
 *     side, with a braking curve (narrow_decel) before it. With narrow_zones_topic, the narrow
 *     zones come instead from another node's passage markers (e.g. NarrowPassageMarker's lead-in
 *     and passage lines): narrow_speed over the lead-ins and passages, held narrow_margin after
 *     each passage, with the same braking curve before.
 *   - heading gap (heading_enabled): evaluated per trajectory point. Where the trajectory's
 *     heading differs from the path's direction heading_lookahead further along by more than
 *     heading_threshold, the limit is the speed at which heading_max_angular closes the gap
 *     over the lookahead. A path's own bend can be mild while the robot enters it far off the
 *     path's direction (e.g. 35-50 deg); without this term it would keep its speed and swing
 *     wide.
 *
 * Each trajectory point is matched to the path point at the same distance along the path (as
 * PathAlignCritic matches them), and the speed above the limit (|vx|, so either direction of
 * travel) is added to the cost raised to cost_power. The critic is direction agnostic and has
 * no forward bias, so it can be used with robots that drive both ways.
 *
 * Use it when the robot overshoots goals, takes bends too fast, or arrives at narrow places too
 * fast to find collision-free rollouts. It does not change the velocity limits (vx_max, ...) and
 * is a soft penalty: progress-rewarding critics (GoalCritic, PathFollowCritic, PathAlignCritic)
 * favour keeping speed, so its weight must be high enough to win against them, and near
 * obstacles it can still lose to CostCritic; braking curves therefore have to start early
 * enough. GoalCritic and the goal checker remain responsible for the final convergence.
 */
class ApproachSpeedCritic : public CriticFunction
{
public:
  /**
   * @brief Stop the marker subscription's thread (narrow_zones_topic)
   */
  ~ApproachSpeedCritic() override;

  /**
   * @brief Initialize critic: read the parameters and log them; with narrow_zones_topic, start
   * a private node and thread for the marker subscription
   */
  void initialize() override;

  /**
   * @brief Store the latest narrow-zone markers (subscription callback; also usable from offline
   * tests)
   *
   * @param markers [in] Marker array: LINE_STRIP markers in namespace "lead_in" (approach) and
   * "passage" (narrow stretch); other markers are ignored
   */
  void setZoneMarkers(visualization_msgs::msg::MarkerArray::ConstSharedPtr markers);

  /**
   * @brief Fix the transform from the markers' frame into the costmap's frame instead of looking
   * it up in TF (offline tests without a Costmap2DROS)
   *
   * @param x [in] Translation x, m
   * @param y [in] Translation y, m
   * @param yaw [in] Rotation, rad
   */
  void setZonesTransform(float x, float y, float yaw);

  /**
   * @brief Evaluate the cost of trajectory speed above the speed limit along the path
   *
   * @param data [in,out] Critic data: path, goal, robot state and trajectories are read; the
   * cost of each trajectory is added to data.costs
   */
  void score(CriticData & data) override;

  /**
   * @brief Speed limit profile built by the last score() call, for tests and debugging
   *
   * @return Speed limit per path point, m/s; valid from index start(), 1000 where no term
   * limits the speed, empty when the critic did not run
   */
  const std::vector<float> & limit() const {return limit_;}

  /**
   * @brief Index of the path point nearest the robot in the last score() call
   *
   * @return Path index the speed limit profile starts at
   */
  int start() const {return start_;}

protected:
  unsigned int power_{1};  ///< Power applied to the speed excess (cost_power)
  float weight_{100.0f};  ///< Weight of the critic term (cost_weight)
  bool goal_enabled_{true};  ///< Limit the speed on approach to the goal
  float goal_decel_{0.1f};  ///< Deceleration of the braking curve to the goal, m/s^2
  float goal_min_speed_{0.05f};  ///< Speed limit at the goal, m/s
  float goal_path_tolerance_{0.1f};  ///< Max distance of the path's end from the goal, m
  bool turn_enabled_{true};  ///< Limit the speed in turns of the path
  float turn_window_{0.4f};  ///< Path distance a turn is measured over, m
  float turn_threshold_{0.35f};  ///< Direction change over turn_window that limits, rad
  float turn_max_angular_{0.5f};  ///< Angular velocity a turn may need, rad/s
  float turn_min_speed_{0.08f};  ///< Lowest speed limit in a turn, m/s
  float turn_decel_{0.15f};  ///< Deceleration of the braking curve before a turn, m/s^2
  bool narrow_enabled_{false};  ///< Limit the speed in narrow passages
  float narrow_width_{0.75f};  ///< Lethal-to-lethal width below which a passage is narrow, m
  float narrow_probe_{0.6f};  ///< Distance searched for lethal cells either side of the path, m
  float narrow_speed_{0.12f};  ///< Speed limit in a narrow passage, m/s
  float narrow_decel_{0.1f};  ///< Deceleration of the braking curve before a passage, m/s^2
  float narrow_margin_{0.36f};  ///< Path either side of a narrow point the limit holds for, m
  /// Marker topic whose lead-in and passage lines are the narrow zones ("" = costmap probing)
  std::string narrow_zones_topic_;
  float narrow_zone_match_{0.2f};  ///< Path point within this of a zone line is in the zone, m
  bool heading_enabled_{true};  ///< Limit the speed of trajectory points far off the path
  float heading_lookahead_{0.5f};  ///< Path distance ahead the heading is compared to, m
  float heading_threshold_{0.35f};  ///< Heading gap above which the speed is limited, rad
  float heading_max_angular_{0.25f};  ///< Angular velocity to close the heading gap, rad/s
  float heading_min_speed_{0.06f};  ///< Lowest speed limit from the heading gap, m/s
  /// Heading gap net of the path's own turn over heading_lookahead, so that following a bend is
  /// no gap and only lagging behind (or pointing away from) the path counts
  bool heading_subtract_path_turn_{false};
  float tangent_window_{0.15f};  ///< Path either side a point's direction is taken over, m
  float speed_tolerance_{0.02f};  ///< Speed above the limit that costs nothing, m/s
  int trajectory_point_step_{2};  ///< Step between the trajectory points evaluated

  /**
   * @brief Distance to the first lethal costmap cell from a point along a direction
   *
   * @param x [in] Start point x in the costmap frame, m
   * @param y [in] Start point y in the costmap frame, m
   * @param dx [in] Unit direction x
   * @param dy [in] Unit direction y
   * @return Distance to the first lethal cell, m, or -1 when there is none within
   * narrow_probe or the probe leaves the costmap
   */
  float probeLethal(float x, float y, float dx, float dy) const;

  /**
   * @struct mppi::critics::ApproachSpeedCritic::ZoneSegment
   * @brief One segment of a narrow-zone line in the costmap frame
   */
  struct ZoneSegment
  {
    float x0, y0, x1, y1;  ///< End points, m
    bool passage;  ///< On a passage line (else a lead-in line)
  };

  /**
   * @brief Rebuild zones_ in the costmap frame from the latest markers
   *
   * @return True if markers were received and could be transformed (zones_ may then be empty:
   * no passages on the current plan); false to fall back to costmap probing
   */
  bool updateZones();

  std::mutex zones_mutex_;  ///< Guards zone_markers_
  /// Latest narrow-zone markers received
  visualization_msgs::msg::MarkerArray::ConstSharedPtr zone_markers_;
  std::vector<ZoneSegment> zones_;  ///< This cycle's zone segments, costmap frame
  bool fixed_zone_tf_{false};  ///< Use the transform below instead of TF (tests)
  float zt_x_{0.0f}, zt_y_{0.0f}, zt_yaw_{0.0f};  ///< Fixed markers -> costmap transform
  rclcpp::Node::SharedPtr sub_node_;  ///< Private node for the marker subscription
  rclcpp::executors::SingleThreadedExecutor::SharedPtr sub_exec_;  ///< Executor of sub_node_
  std::thread sub_thread_;  ///< Thread spinning sub_exec_
  /// Marker subscription
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr zones_sub_;

  int start_{0};  ///< Index of the path point nearest the robot
  /// Distance along the path from start_ (0 before it), m; path direction per point, rad;
  /// speed limit per point, m/s; per-term limit scratch buffer, m/s
  std::vector<float> path_s_, path_dir_, limit_, raw_;
  std::vector<int> ahead_;  ///< Path index heading_lookahead further along each point
  std::vector<float> path_turn_;  ///< The path's own turn over heading_lookahead from each point
  /// Each term's limit along the path after its braking curve (debug)
  std::vector<float> lim_turn_, lim_narrow_, lim_goal_;
  bool debug_{false};  ///< Publish which term limits the speed where (see publishDebug())
  std::string debug_topic_;  ///< Topic of the debug output
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr debug_pub_;  ///< Debug output

  /**
   * @brief debug: publish, per cycle, the robot's speed, its heading gap to the path
   * heading_lookahead ahead and the heading term's limit for it, then the smallest turn, narrow
   * and goal limits (after their braking curves) over the path 0-0.3, 0.3-1.0 and 1.0-2.0 m
   * ahead of the robot, then the path's own turn over heading_lookahead at the robot: 13 floats,
   * -1 = no limit (std_msgs/Float32MultiArray). The gap is net of the path's turn with
   * heading_subtract_path_turn.
   */
  void publishDebug(const CriticData & data);
};

}  // namespace mppi::critics

#endif  // JEEVES_MPPI_CRITICS__APPROACH_SPEED_CRITIC_HPP_
