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

#ifndef JEEVES_MPPI_CRITICS__HEADING_DAMPING_CRITIC_HPP_
#define JEEVES_MPPI_CRITICS__HEADING_DAMPING_CRITIC_HPP_

#include <deque>
#include <utility>
#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_mppi_controller/models/state.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"
#include "rclcpp/clock.hpp"

namespace mppi::critics
{

/**
 * @class mppi::critics::HeadingDampingCritic
 * @brief Critic objective function for damping the heading overshoot and the heading
 * limit cycle caused by the delay between a turn command and the turn itself.
 *
 * MPPI rolls its trajectories out from the measured pose, but on a real base a turn
 * command takes effect only after a dead time (velocity smoother, motor controller,
 * communication) followed by a first-order lag. When MPPI decides to stop turning, the
 * robot therefore keeps rotating for a while. That rotation, already commanded but not
 * yet carried out, is invisible to the heading critics (PathAngle, PathAlign, ...): they
 * keep asking for more turn until the measured heading has crossed the path direction.
 * The robot overshoots, MPPI turns it back, it overshoots the other way, and the heading
 * settles into a limit cycle around the path direction, most visible at low speed and in
 * narrow places where the heading critics are stiff.
 *
 * This critic predicts the rotation still to come from the commands already sent
 * (MPPI's own recent commands passed through a dead time + first-order lag model), adds
 * it to each trajectory's heading, and compares that predicted heading with the path
 * direction a little further along the path (where the robot will be once the pending
 * rotation has happened, so that a steady bend is not mistaken for an overshoot). It
 * then charges only the turn rate beyond what the path's curvature needs
 * (speed x curvature), and only when that excess turn takes the predicted heading further
 * from the path direction, or anywhere within `deadband` of it. Turning towards the path
 * while still short of it, turning back from an overshoot and following a bend cost
 * nothing. The heading error is folded into [-pi/2, pi/2], so the path may be followed
 * forwards or in reverse with no directional preference. The critic is off within
 * `threshold_to_consider` of the goal (the goal critics' job) and for trajectory points
 * further than `max_lateral` from the path (PathFollow's job).
 *
 * When to use: a robot whose heading swings around the path direction while following
 * it (reversals of the angular velocity every second or two, a few degrees of
 * overshoot), with a measurable command-to-turn delay. It needs the optimizer's
 * `open_loop: true`, because it reads the previous command from `state.speed`.
 *
 * Interaction with the stock critics: it adds no pull towards the path itself, so keep
 * PathAngle / PathAlign (or another heading critic) for that; this critic only removes
 * their tendency to overshoot. Unlike TwirlingCritic, which charges every angular
 * velocity and can stall the robot at sharp corners, it leaves turns that reduce the
 * predicted heading error and turns that follow the path's curvature free.
 */
class HeadingDampingCritic : public CriticFunction
{
public:
  /**
    * @brief Initialize critic: read the parameters and get the node clock
    */
  void initialize() override;

  /**
   * @brief Record the previous command, predict the pending rotation and evaluate the
   * heading damping cost of the trajectories
   *
   * @param data [in,out] critic data; the cost of each trajectory is added to data.costs
   */
  void score(CriticData & data) override;

  /**
   * @brief Pending rotation computed by the last call of score()
   * @return Rotation (rad) the robot will still make from the commands already sent if
   * the command went to zero now; positive is counter-clockwise
   */
  float pendingRotation() const {return pending_;}

  /**
   * @brief Feed the command history with an explicit time instead of the node clock
   * (for offline tests). Once called, score() no longer records commands itself and
   * predicts the pending rotation 0.05 s after the last pushed command.
   * @param t [in] Time the command was sent, s
   * @param wz [in] Commanded angular velocity, rad/s
   */
  void pushCommand(double t, float wz);

protected:
  /**
    * @brief Predict the rotation still to come from the command history
    * @param now [in] Time to predict at, s (same time base as the history)
    * @return Rotation (rad) the robot will still make if the command went to zero at
    * `now`: the commands still inside the dead time plus what the lag holds
    */
  float pending(double now) const;

  unsigned int power_{1};  ///< Power applied to each trajectory point's penalty
  float weight_{30.0f};  ///< Weight applied to the critic's cost
  float threshold_to_consider_{0.6f};  ///< Off within this distance of the goal, m
  float deadband_{0.035f};  ///< Predicted heading error within which any excess turn costs, rad
  float delay_{0.18f};  ///< Dead time from MPPI's command to the start of the turn, s
  float tau_{0.16f};  ///< Time constant of the first-order turn lag, s
  float gain_{1.0f};  ///< Ratio of measured to commanded angular velocity in steady state
  float horizon_{1.0f};  ///< Only trajectory points up to this far ahead are scored, s
  float max_lateral_{0.3f};  ///< Trajectory points further than this from the path are skipped, m
  float tangent_window_{0.15f};  ///< Path direction from the points this far either side, m
  float curvature_window_{0.3f};  ///< Path curvature from the direction change over this much
                                  ///< path either side, m
  int trajectory_point_step_{2};  ///< Score every n-th trajectory point
  bool debug_{false};  ///< Log the pending rotation and the cheapest cost once a second

  rclcpp::Clock::SharedPtr clock_;  ///< Node clock, time base of the command history
  bool external_time_{false};  ///< Commands are pushed by pushCommand() instead of score()
  double prev_call_{-1.0};  ///< Time of the previous score() call, s (-1: none yet)
  std::deque<std::pair<double, float>> history_;  ///< (time s, commanded wz rad/s), each held
                                                  ///< until the next entry; about the last 2 s
  float pending_{0.0f};  ///< Pending rotation of the last score() call, rad
  double last_debug_{0.0};  ///< Time of the last debug log, s
  /// Per path point, rebuilt by every score() call: path_s_ is the arc length from the point
  /// closest to the robot (m), path_dir_ the path direction (rad), path_curv_ the path
  /// curvature (rad/m). Points before the closest one are left at 0.
  std::vector<float> path_s_, path_dir_, path_curv_;
};

}  // namespace mppi::critics

#endif  // JEEVES_MPPI_CRITICS__HEADING_DAMPING_CRITIC_HPP_
