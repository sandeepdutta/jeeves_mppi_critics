// Jeeves MPPI critic: heading along the path, either direction of travel.
//
// The stock path critics score where a trajectory goes, not which way the robot points on the
// way: PathAlign compares positions (its use_path_orientations option compares headings too, but
// against the path's direction of travel, so a robot reversing along the path is 180 deg off at
// every point and MPPI stops choosing to reverse), PathFollow pulls towards a point ahead and
// PathAngle only acts beyond 15 deg off the direction to a point ~0.7 m ahead. In a bend the robot
// therefore keeps its heading until it has drifted off the path and turns late, then pivots in the
// corner (2026-10-26, Front Door bend: +12 deg where the path already pointed ~50 deg).
//
// For each trajectory point this critic takes the path point at the same distance along the path
// (as PathAlign matches them) and adds the heading error to the path's direction there, folded so
// that driving the path forwards or backwards both count as aligned. Bidirectional, so no forward
// bias. Points further than max_lateral from their path point are skipped (PathFollow's job), and
// the critic is off within threshold_to_consider of the goal (the goal critics' job).

#ifndef JEEVES_MPPI_CRITICS__PATH_HEADING_CRITIC_HPP_
#define JEEVES_MPPI_CRITICS__PATH_HEADING_CRITIC_HPP_

#include <vector>

#include "nav2_mppi_controller/critic_function.hpp"
#include "nav2_mppi_controller/models/state.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"

namespace mppi::critics
{

class PathHeadingCritic : public CriticFunction
{
public:
  void initialize() override;
  void score(CriticData & data) override;

protected:
  unsigned int power_{1};
  float weight_{5.0f};
  float threshold_to_consider_{0.6f};
  float heading_tolerance_{0.1f};
  float max_lateral_{0.3f};
  float tangent_window_{0.15f};
  int trajectory_point_step_{4};

  std::vector<float> path_s_, path_dir_;
};

}  // namespace mppi::critics

#endif  // JEEVES_MPPI_CRITICS__PATH_HEADING_CRITIC_HPP_
