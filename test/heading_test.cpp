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

// Offline check of PathHeadingCritic on a costmap / path snapshot: rolls out a fan of constant
// (vx, wz) unicycle trajectories from the snapshot's robot pose, scores them with
// PathHeadingCritic alone and prints, for each forward / reverse speed, the turn rate the critic
// likes best (marked when that rollout collides) next to the cost of driving straight on.
//
//   heading_test SNAPSHOT.txt [param=value ...]     e.g. cost_weight=5.0 heading_tolerance=0.1
//
// Parameters are given without the "FollowPath.PathHeadingCritic." prefix; a value containing a
// '.' is read as a double, anything else as an integer.
//
// Snapshot format (whitespace separated): W H resolution origin_x origin_y, then W*H occupancy
// values (row-major, -1..100), then the robot pose x y yaw, then the number of path points N and
// N lines of x y. All in the map frame (m, rad). Anything after the path is ignored.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "jeeves_mppi_critics/path_heading_critic.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace mppi::critics
{
/**
 * @class mppi::critics::PathHeadingCriticTest
 * @brief PathHeadingCritic with a setup() that replaces CriticFunction::on_configure(), so the
 * critic can run without a costmap and controller server
 */
class PathHeadingCriticTest : public PathHeadingCritic
{
public:
  /**
   * @brief Set the members on_configure() would set, then initialize the critic
   * @param node [in] Node the parameters are read from
   * @param ph [in] Parameters handler of that node
   */
  void setup(rclcpp_lifecycle::LifecycleNode::SharedPtr node, ParametersHandler * ph)
  {
    parent_ = node;
    parent_name_ = "FollowPath";
    name_ = "FollowPath.PathHeadingCritic";
    parameters_handler_ = ph;
    enabled_ = true;
    logger_ = node->get_logger();
    initialize();
  }
};
}  // namespace mppi::critics

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "heading_test SNAPSHOT.txt [param=value ...]\n");
    return 1;
  }
  // param=value arguments become node parameter overrides under the critic's namespace.
  std::vector<rclcpp::Parameter> overrides;
  for (int i = 2; i < argc; ++i) {
    std::string a = argv[i];
    const auto eq = a.find('=');
    const std::string key = "FollowPath.PathHeadingCritic." + a.substr(0, eq);
    const std::string val = a.substr(eq + 1);
    if (val.find('.') != std::string::npos) {
      overrides.emplace_back(key, std::stod(val));
    } else {
      overrides.emplace_back(key, std::stoi(val));
    }
  }
  rclcpp::init(1, argv);
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(overrides);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("heading_test", opts);

  // Snapshot: costmap, robot pose and path (format in the file header).
  std::ifstream f(argv[1]);
  unsigned int W, H;
  double res, ox, oy;
  f >> W >> H >> res >> ox >> oy;
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.width = W;
  grid.info.height = H;
  grid.info.resolution = res;
  grid.info.origin.position.x = ox;
  grid.info.origin.position.y = oy;
  grid.data.resize(W * H);
  for (auto & v : grid.data) {
    int c; f >> c; v = static_cast<int8_t>(c);
  }
  nav2_costmap_2d::Costmap2D costmap(grid);
  float rx, ry, ryaw;
  f >> rx >> ry >> ryaw;
  int n;
  f >> n;
  mppi::models::Path path;
  path.reset(n);
  for (int i = 0; i < n; ++i) {
    f >> path.x(i) >> path.y(i);
  }

  mppi::ParametersHandler ph(node);
  mppi::critics::PathHeadingCriticTest critic;
  critic.setup(node, &ph);

  // Rollouts: T steps of dt (2.8 s horizon), constant commands vx -0.3..0.3 m/s in 0.05 steps
  // and wz -0.9..0.9 rad/s in 0.15 steps.
  const int T = 56;
  const float dt = 0.05f;
  std::vector<std::pair<float, float>> cmds;
  for (float vx = -0.30f; vx <= 0.301f; vx += 0.05f) {
    for (float wz = -0.90f; wz <= 0.901f; wz += 0.15f) {
      cmds.emplace_back(vx, wz);
    }
  }
  const unsigned int B = cmds.size();
  mppi::models::Trajectories traj;
  traj.reset(B, T);
  std::vector<bool> hits(B, false);
  // Rectangular footprint in the robot frame, m: x from fx0 (rear) to fx1 (front), y +-fy.
  // Every 4th pose is checked for a lethal cell under the footprint (2.5 cm sampling).
  const float fx0 = -0.36f, fx1 = 0.16f, fy = 0.19f;
  for (unsigned int b = 0; b < B; ++b) {
    float x = rx, y = ry, th = ryaw;
    for (int t = 0; t < T; ++t) {
      th += cmds[b].second * dt;
      x += cmds[b].first * std::cos(th) * dt;
      y += cmds[b].first * std::sin(th) * dt;
      traj.x(b, t) = x;
      traj.y(b, t) = y;
      traj.yaws(b, t) = th;
      if (t % 4 == 0 && !hits[b]) {
        for (float u = fx0; u <= fx1 && !hits[b]; u += 0.025f) {
          for (float v = -fy; v <= fy; v += 0.025f) {
            unsigned int mx, my;
            if (costmap.worldToMap(
                x + u * std::cos(th) - v * std::sin(th), y + u * std::sin(th) + v * std::cos(th),
                mx, my) && costmap.getCost(mx, my) == nav2_costmap_2d::LETHAL_OBSTACLE)
            {
              hits[b] = true;
              break;
            }
          }
        }
      }
    }
  }
  // Only the robot pose and the goal (last path point) are used by the critic.
  mppi::models::State state;
  state.reset(B, T);
  state.pose.pose.position.x = rx;
  state.pose.pose.position.y = ry;
  state.pose.pose.orientation.z = std::sin(ryaw / 2);
  state.pose.pose.orientation.w = std::cos(ryaw / 2);
  geometry_msgs::msg::Pose goal;
  goal.position.x = path.x(n - 1);
  goal.position.y = path.y(n - 1);
  xt::xtensor<float, 1> costs = xt::zeros<float>({B});
  float model_dt = dt;
  mppi::CriticData data{state, traj, path, goal, costs, model_dt, false, nullptr, nullptr,
    std::nullopt, std::nullopt};
  critic.score(data);

  // For each speed: the turn rate with the lowest critic cost, and the cost of wz 0.
  std::printf("robot (%.2f, %.2f, %.0f deg)\n", rx, ry, ryaw * 180.0 / M_PI);
  std::printf("best turn rate per speed (critic alone; * = collides):\n");
  for (float vx = -0.30f; vx <= 0.301f; vx += 0.05f) {
    unsigned int bb = 0;
    float bc = 1e9f;
    for (unsigned int b = 0; b < B; ++b) {
      if (std::fabs(cmds[b].first - vx) < 1e-3f && costs(b) < bc) {bc = costs(b); bb = b;}
    }
    std::printf("  vx %+.2f: wz %+.2f cost %6.3f%s  (wz 0: %6.3f)\n", vx, cmds[bb].second, bc,
      hits[bb] ? " *" : "", [&]() {
        for (unsigned int b = 0; b < B; ++b) {
          if (std::fabs(cmds[b].first - vx) < 1e-3f && std::fabs(cmds[b].second) < 1e-3f) {
            return static_cast<float>(costs(b));
          }
        }
        return -1.0f;
      }());
  }
  rclcpp::shutdown();
  return 0;
}
