// Jeeves MPPI critic: damps the heading swing caused by the turn delay.
//
// The robot turns ~0.27 s after MPPI commands it (MPPI -> smoother ~0.04 s, base dead time + lag
// ~0.23 s; bag 2026-11-18). MPPI rolls its trajectories out from the measured pose, so the part of
// the turn already commanded but not yet carried out is invisible to every heading critic: they keep
// asking for more turn until the measured heading has crossed the path direction, and the robot
// overshoots by 5-7 deg, then swings back (2.6-2.9 s period, ~25 reversals/min, worst in narrow
// lead-ins; reproduced in turn_sim with the same delay).
//
// This critic predicts the rotation still to come from the commands already sent (MPPI's own
// last commands, through the base's dead time + first-order lag), adds it to each trajectory's
// heading, and compares that with the path direction a little further along (where the robot will
// be when that rotation has happened, so a steady bend is not mistaken for an overshoot). It then
// charges only the turn rate beyond what the path's curvature needs (speed x curvature), and only
// when it pushes the predicted heading further past the path direction, or anywhere within
// `deadband` of it. Turning towards the path while still short of it, turning back from an
// overshoot and following a bend cost nothing, unlike TwirlingCritic, which charges every turn and
// stalled the sim at sharp corners. Either direction of travel (the error is folded, as in
// PathHeadingCritic), no forward bias. Off within threshold_to_consider of the goal and for
// trajectory points further than max_lateral from the path.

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

class HeadingDampingCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

  /// Rotation (rad) the robot will still make from the commands already sent (last call's value).
  float pendingRotation() const {return pending_;}
  /// For offline tests: feed the command history with explicit times instead of the node clock.
  void pushCommand(double t, float wz);

protected:
  float pending(double now) const;

  unsigned int power_{1};
  float weight_{30.0f};
  float threshold_to_consider_{0.6f};
  float deadband_{0.035f};
  float delay_{0.18f};
  float tau_{0.16f};
  float gain_{1.0f};
  float horizon_{1.0f};
  float max_lateral_{0.3f};
  float tangent_window_{0.15f};
  float curvature_window_{0.3f};
  int trajectory_point_step_{2};
  bool debug_{false};

  rclcpp::Clock::SharedPtr clock_;
  bool external_time_{false};
  double prev_call_{-1.0};
  std::deque<std::pair<double, float>> history_;   // (time s, MPPI's commanded wz)
  float pending_{0.0f};
  double last_debug_{0.0};
  std::vector<float> path_s_, path_dir_, path_curv_;
};

}  // namespace mppi::critics

#endif  // JEEVES_MPPI_CRITICS__HEADING_DAMPING_CRITIC_HPP_
