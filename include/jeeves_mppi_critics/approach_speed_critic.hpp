// Jeeves MPPI critic: slow down ahead of the goal and of sharp turns in the path.
//
// MPPI's stock critics score where trajectories go, not how fast they get there near the end of a
// path or into a bend: the goal critic is a distance to the goal, the path critics positions and
// headings. With nothing asking for less speed the robot reached the Front Door goal at
// 0.25 m/s and ran 0.5 m past it (2026-10-27 10:34, also at GoalCritic thresholds 0.6 and 0.8),
// and took bends at full speed and swung wide (user, 2026-10-27).
//
// Like Regulated Pure Pursuit's approach and curvature regulation, this critic builds a speed
// limit along the path and penalises trajectory speed above it:
//   - goal: when the path ends at the goal, the limit falls to goal_min_speed at the goal along a
//     braking curve v = sqrt(v_min^2 + 2 * goal_decel * s), s = path distance to the goal
//   - narrow passages (narrow_enabled): where the local costmap's lethal-to-lethal width across
//     the path is below narrow_width, narrow_speed, with a braking curve (narrow_decel) before
//     it. The robot reached the 0.56 m laundry doorway at 0.26-0.29 m/s on every pass of
//     2026-10-27 and MPPI found every rollout in collision there ("Controller patience exceeded").
//   - turns: where the path's direction changes by more than turn_threshold over turn_window, the
//     speed is limited so the turn needs at most turn_max_angular rad/s (v = w * window / angle,
//     not below turn_min_speed), with the same kind of braking curve (turn_decel) before it
//   - heading gap (heading_enabled): where a trajectory point's heading differs from the path's
//     direction heading_lookahead further along by more than heading_threshold, the speed at which
//     heading_max_angular closes the gap over the lookahead. The path's own bend can be mild while
//     the robot enters it 35-50 deg off: reversing out of the Front Door bend (2026-10-27 11:32) it
//     kept 0.27 m/s, turned at 0.15 rad/s and swung 37 cm wide, almost into an obstacle.
// For each trajectory point, at the same distance along the path as PathAlign matches them, the
// critic adds the speed above the limit (|vx|: either direction of travel), to cost_power.
// Bidirectional, so no forward bias.

#ifndef JEEVES_MPPI_CRITICS__APPROACH_SPEED_CRITIC_HPP_
#define JEEVES_MPPI_CRITICS__APPROACH_SPEED_CRITIC_HPP_

#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_mppi_controller/models/state.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"

namespace mppi::critics
{

class ApproachSpeedCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

  // The speed limit along the path from the robot's nearest path point, for tests.
  const std::vector<float> & limit() const {return limit_;}
  int start() const {return start_;}

protected:
  unsigned int power_{1};
  float weight_{100.0f};
  bool goal_enabled_{true};
  float goal_decel_{0.1f};
  float goal_min_speed_{0.05f};
  float goal_path_tolerance_{0.1f};
  bool turn_enabled_{true};
  float turn_window_{0.4f};
  float turn_threshold_{0.35f};
  float turn_max_angular_{0.5f};
  float turn_min_speed_{0.08f};
  float turn_decel_{0.15f};
  bool narrow_enabled_{false};
  float narrow_width_{0.75f};
  float narrow_probe_{0.6f};
  float narrow_speed_{0.12f};
  float narrow_decel_{0.1f};
  float narrow_margin_{0.36f};
  bool heading_enabled_{true};
  float heading_lookahead_{0.5f};
  float heading_threshold_{0.35f};
  float heading_max_angular_{0.25f};
  float heading_min_speed_{0.06f};
  float tangent_window_{0.15f};
  float speed_tolerance_{0.02f};
  int trajectory_point_step_{2};

  // Distance to the first lethal cell from (x, y) along (dx, dy), or -1 within narrow_probe.
  float probeLethal(float x, float y, float dx, float dy) const;

  int start_{0};
  std::vector<float> path_s_, path_dir_, limit_, raw_;
  std::vector<int> ahead_;
};

}  // namespace mppi::critics

#endif  // JEEVES_MPPI_CRITICS__APPROACH_SPEED_CRITIC_HPP_
