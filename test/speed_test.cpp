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

// Offline harness for ApproachSpeedCritic, without a running controller. It loads a snapshot of
// a local costmap, robot pose and plan, runs the critic once and prints the speed limit it builds
// along the plan (the goal is the plan's last point) and the cost of a set of rollouts along the
// plan, to compare with the costs of the other critics.
//
//   speed_test SNAPSHOT.txt [param=value ...]     e.g. goal_decel=0.1 turn_max_angular=0.5
//
// Parameters are given without the critic's prefix; "true"/"false" are booleans, other
// non-numeric values strings, numbers with a '.' doubles, other numbers integers.
//
// Snapshot format (whitespace separated text):
//   width height resolution origin_x origin_y   costmap size (cells), m/cell, origin (m)
//   width * height cell values                  nav_msgs/OccupancyGrid data, row major
//                                               (-1 unknown, 0..100; 100 becomes lethal)
//   robot_x robot_y robot_yaw                   m, m, rad
//   n, then n pairs x y                         the plan, m
//
// Environment variables:
//   SPEED_TEST_FAN=1    score a fan of constant (vx, wz) rollouts from the robot's pose instead
//   SPEED_TEST_V0       initial speed of the braking rollouts, m/s (default 0.28)
//   GOAL_WEIGHT         weight of the GoalCritic approximation printed alongside (default 16)
//   SPEED_TEST_ZONES    narrow zones instead of costmap probing (needs narrow_enabled=true and
//                       narrow_zones_topic set): a text file, one line per zone line,
//                       "lead_in|passage x y x y ..." in the snapshot's (costmap) frame

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "jeeves_mppi_critics/approach_speed_critic.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace mppi::critics
{
// Exposes the protected CriticFunction members so the critic can be set up without a
// controller server: the fields CriticFunction::on_configure() fills in, except costmap_ros_
// (the critic only uses costmap_), and the critic always enabled.
class ApproachSpeedCriticTest : public ApproachSpeedCritic
{
public:
  // Configure the critic with a node, parameter handler and costmap, then initialize it.
  void setup(
    rclcpp_lifecycle::LifecycleNode::SharedPtr node, ParametersHandler * ph,
    nav2_costmap_2d::Costmap2D * costmap)
  {
    costmap_ = costmap;
    parent_ = node;
    parent_name_ = "FollowPath";
    name_ = "FollowPath.ApproachSpeedCritic";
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
    std::fprintf(stderr, "speed_test SNAPSHOT.txt [param=value ...]\n");
    return 1;
  }
  // Command-line param=value pairs become parameter overrides of the critic's namespace.
  std::vector<rclcpp::Parameter> overrides;
  for (int i = 2; i < argc; ++i) {
    std::string a = argv[i];
    const auto eq = a.find('=');
    const std::string key = "FollowPath.ApproachSpeedCritic." + a.substr(0, eq);
    const std::string val = a.substr(eq + 1);
    const bool numeric = !val.empty() &&
      val.find_first_not_of("0123456789.-+eE") == std::string::npos;
    if (val == "true" || val == "false") {
      overrides.emplace_back(key, val == "true");
    } else if (!numeric) {
      overrides.emplace_back(key, val);
    } else if (val.find('.') != std::string::npos) {
      overrides.emplace_back(key, std::stod(val));
    } else {
      overrides.emplace_back(key, std::stoi(val));
    }
  }
  rclcpp::init(1, argv);
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(overrides);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("speed_test", opts);

  // Snapshot: local costmap, robot pose, plan.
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
    int c;
    f >> c;
    v = static_cast<int8_t>(c);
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
  mppi::critics::ApproachSpeedCriticTest critic;
  critic.setup(node, &ph, &costmap);
  if (const char * zf = std::getenv("SPEED_TEST_ZONES")) {
    auto ma = std::make_shared<visualization_msgs::msg::MarkerArray>();
    std::ifstream zs(zf);
    std::string line;
    while (std::getline(zs, line)) {
      std::istringstream ls(line);
      visualization_msgs::msg::Marker mk;
      ls >> mk.ns;
      mk.header.frame_id = "snapshot";
      mk.type = visualization_msgs::msg::Marker::LINE_STRIP;
      mk.action = visualization_msgs::msg::Marker::ADD;
      geometry_msgs::msg::Point p;
      while (ls >> p.x >> p.y) {
        mk.points.push_back(p);
      }
      if (!mk.ns.empty()) {
        ma->markers.push_back(mk);
      }
    }
    critic.setZoneMarkers(ma);
    critic.setZonesTransform(0.0f, 0.0f, 0.0f);
    std::printf("narrow zones: %zu lines from %s\n", ma->markers.size(), zf);
  }

  // Distance along the plan from the point nearest the robot (as the critic computes it), and
  // at(d, ...): the pose at distance d along the plan, interpolated, heading along the segment.
  std::vector<float> s(n, 0.0f);
  int k0 = 0;
  float best = 1e9f;
  for (int i = 0; i < n; ++i) {
    const float d = std::hypot(path.x(i) - rx, path.y(i) - ry);
    if (d < best) {best = d; k0 = i;}
  }
  for (int i = k0 + 1; i < n; ++i) {
    s[i] = s[i - 1] + std::hypot(path.x(i) - path.x(i - 1), path.y(i) - path.y(i - 1));
  }
  auto at = [&](float d, float & x, float & y, float & yaw) {
      int i = k0;
      while (i + 1 < n && s[i + 1] < d) {++i;}
      const int j = std::min(n - 1, i + 1);
      const float seg = std::max(1e-6f, s[j] - s[i]);
      const float u = std::clamp((d - s[i]) / seg, 0.0f, 1.0f);
      x = path.x(i) + u * (path.x(j) - path.x(i));
      y = path.y(i) + u * (path.y(j) - path.y(i));
      yaw = std::atan2(path.y(j) - path.y(i), path.x(j) - path.x(i));
    };
  // SPEED_TEST_FAN=1: a fan of constant (vx, wz) rollouts from the robot's pose and heading
  // instead, scored by this critic alone; prints, per vx, the cheapest wz and its cost.
  // Rollouts are integrated with a unicycle model, 56 steps of 0.05 s.
  if (std::getenv("SPEED_TEST_FAN")) {
    const int T = 56;
    const float dt = 0.05f;
    std::vector<std::pair<float, float>> cmds;
    for (float v = -0.30f; v <= 0.301f; v += 0.05f) {
      for (float w = -0.60f; w <= 0.601f; w += 0.05f) {
        cmds.emplace_back(v, w);
      }
    }
    const unsigned int B = cmds.size();
    mppi::models::Trajectories traj;
    traj.reset(B, T);
    mppi::models::State state;
    state.reset(B, T);
    for (unsigned int b = 0; b < B; ++b) {
      float x = rx, y = ry, th = ryaw;
      for (int t = 0; t < T; ++t) {
        th += cmds[b].second * dt;
        x += cmds[b].first * std::cos(th) * dt;
        y += cmds[b].first * std::sin(th) * dt;
        traj.x(b, t) = x;
        traj.y(b, t) = y;
        traj.yaws(b, t) = th;
        state.vx(b, t) = cmds[b].first;
      }
    }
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
    std::printf(
      "robot (%.2f, %.2f, %.0f deg); per vx: cheapest wz, its cost; cost at wz 0\n", rx, ry,
      ryaw * 180.0 / M_PI);
    for (float v = -0.30f; v <= 0.301f; v += 0.05f) {
      float bc = 1e9f, bw = 0.0f, c0 = 0.0f;
      for (unsigned int b = 0; b < B; ++b) {
        if (std::fabs(cmds[b].first - v) > 1e-3f) {continue;}
        if (costs(b) < bc) {bc = costs(b); bw = cmds[b].second;}
        if (std::fabs(cmds[b].second) < 1e-3f) {c0 = costs(b);}
      }
      std::printf("  vx %+.2f: wz %+.2f cost %6.2f   (wz 0: %6.2f)\n", v, bw, bc, c0);
    }
    rclcpp::shutdown();
    return 0;
  }

  // Rollouts along the plan, 56 steps of 0.05 s: constant speeds 0.05-0.30 m/s, and braking
  // from the robot's speed v0 (SPEED_TEST_V0, default 0.28 m/s) at a constant deceleration
  // until stopped. They follow the plan and run on straight past its end, as an overshooting
  // robot does.
  const int T = 56;
  const float dt = 0.05f;
  const char * v0env = std::getenv("SPEED_TEST_V0");
  const float v0 = v0env ? std::stof(v0env) : 0.28f;
  std::vector<std::pair<std::string, std::vector<float>>> profiles;
  for (float v = 0.05f; v <= 0.301f; v += 0.05f) {
    profiles.emplace_back("const " + std::to_string(v).substr(0, 4), std::vector<float>(T, v));
  }
  for (float a : {0.05f, 0.1f, 0.2f, 0.3f, 0.5f}) {
    std::vector<float> vs(T);
    for (int t = 0; t < T; ++t) {
      vs[t] = std::max(0.0f, v0 - a * dt * t);
    }
    profiles.emplace_back("brake " + std::to_string(a).substr(0, 4), vs);
  }
  const unsigned int B = profiles.size();
  mppi::models::Trajectories traj;
  traj.reset(B, T);
  mppi::models::State state;
  state.reset(B, T);
  for (unsigned int b = 0; b < B; ++b) {
    float d = 0.0f;
    for (int t = 0; t < T; ++t) {
      float x, y, yaw;
      at(std::min(d, s[n - 1]), x, y, yaw);
      if (d > s[n - 1]) {
        x += (d - s[n - 1]) * std::cos(yaw);
        y += (d - s[n - 1]) * std::sin(yaw);
      }
      traj.x(b, t) = x;
      traj.y(b, t) = y;
      traj.yaws(b, t) = yaw;
      state.vx(b, t) = profiles[b].second[t];
      d += profiles[b].second[t] * dt;
    }
  }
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

  std::printf("robot (%.2f, %.2f, %.0f deg), plan %.2f m ahead to (%.2f, %.2f)\n", rx, ry,
    ryaw * 180.0 / M_PI, s[n - 1], path.x(n - 1), path.y(n - 1));
  const auto & lim = critic.limit();
  if (lim.empty()) {
    std::printf("no limit\n");
  } else {
    std::printf("speed limit along the plan (every ~0.1 m):\n");
    float next = 0.0f;
    for (int i = k0; i < n; ++i) {
      if (s[i] + 1e-4f >= next || i == n - 1) {
        std::printf("  s %4.2f  (%+.2f, %+.2f)  %s\n", s[i], path.x(i), path.y(i),
          lim[i] >= 1.0e3f ? "-" : (std::to_string(lim[i]).substr(0, 5) + " m/s").c_str());
        next += 0.1f;
      }
    }
  }
  // An approximation of GoalCritic for comparison (weight GOAL_WEIGHT, default 16, power 1,
  // active within 0.9 m of the goal): weight times the mean distance of the trajectory's points
  // to the goal. Printed per rollout with this critic's cost, their sum and how far past the
  // goal the rollout ends.
  const char * gwenv = std::getenv("GOAL_WEIGHT");
  const float gw = gwenv ? std::stof(gwenv) : 16.0f;
  const bool goal_on = std::hypot(path.x(n - 1) - rx, path.y(n - 1) - ry) <= 0.9f;
  std::printf("rollouts (v0 %.2f m/s): ApproachSpeed + GoalCritic%s = total, end past goal\n", v0,
    goal_on ? "" : " (off: > 0.9 m)");
  for (unsigned int b = 0; b < B; ++b) {
    float g = 0.0f;
    for (int t = 0; t < T; ++t) {
      g += std::hypot(traj.x(b, t) - path.x(n - 1), traj.y(b, t) - path.y(n - 1));
    }
    g = goal_on ? gw * g / T : 0.0f;
    float d = 0.0f;
    for (int t = 0; t < T; ++t) {
      d += profiles[b].second[t] * dt;
    }
    std::printf("  %-10s %6.2f + %6.2f = %6.2f   %+.2f m\n", profiles[b].first.c_str(), costs(b), g,
      costs(b) + g, d - s[n - 1]);
  }
  rclcpp::shutdown();
  return 0;
}
