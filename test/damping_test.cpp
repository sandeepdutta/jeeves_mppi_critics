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

// Offline check of HeadingDampingCritic on synthetic cases (no robot, no controller server): a
// fan of constant (vx, wz) rollouts from a given pose on a straight path or a 1 m radius bend,
// with a given history of MPPI's commanded turn rate. Prints the predicted pending rotation and
// the cost of each turn rate, so the effect of a parameter can be read off directly.
//
//   damping_test [param=value ...]     e.g. cost_weight=30.0 deadband=0.035
//
// Parameters are the critic's own (without the FollowPath.HeadingDampingCritic. prefix); a value
// containing '.' is passed as a double, otherwise as an integer.

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "jeeves_mppi_critics/heading_damping_critic.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace mppi::critics
{
// Gives the test access to the protected members CriticFunction::on_configure() would set.
class HeadingDampingCriticTest : public HeadingDampingCritic
{
public:
  void setup(rclcpp_lifecycle::LifecycleNode::SharedPtr node, ParametersHandler * ph)
  {
    parent_ = node;
    parent_name_ = "FollowPath";
    name_ = "FollowPath.HeadingDampingCritic";
    parameters_handler_ = ph;
    enabled_ = true;
    logger_ = node->get_logger();
    initialize();
  }
};
}  // namespace mppi::critics

// One synthetic situation.
struct Case
{
  const char * name;  // printed description
  bool bend;          // path: straight along +x, or a left arc of radius 1 m starting at (0.5, 0)
  float yaw_deg;      // robot heading, deg (robot at (0.5, 0))
  float v;            // speed of the history and of the fan, m/s
  // Command history: (s before now, commanded wz rad/s), each held until the next entry.
  std::vector<std::pair<float, float>> hist;
};

// Parses the parameter overrides, then for every case: fills the command history, builds the
// path and the rollout fan, scores it and prints the pending rotation and the cost per turn rate.
int main(int argc, char ** argv)
{
  std::vector<rclcpp::Parameter> overrides;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    const auto eq = a.find('=');
    const std::string key = "FollowPath.HeadingDampingCritic." + a.substr(0, eq);
    const std::string val = a.substr(eq + 1);
    if (val.find('.') != std::string::npos) {overrides.emplace_back(key, std::stod(val));} else {
      overrides.emplace_back(key, std::stoi(val));
    }
  }
  rclcpp::init(1, argv);
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(overrides);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("damping_test", opts);
  mppi::ParametersHandler ph(node);

  const std::vector<Case> cases = {
    {"straight, 5 deg short of the path, turning towards it at 0.3", false, -5.0f, 0.15f,
      {{1.0f, 0.3f}}},
    {"straight, 15 deg short, turning towards it at 0.3", false, -15.0f, 0.15f, {{1.0f, 0.3f}}},
    {"straight, aligned, not turning", false, 0.0f, 0.15f, {{1.0f, 0.0f}}},
    {"straight, 3 deg past, MPPI reversed 0.1 s ago (0.3 -> -0.2)", false, 3.0f, 0.15f,
      {{1.0f, 0.3f}, {0.1f, -0.2f}}},
    {"1 m bend, on the tangent, turning with it (0.2 at 0.2 m/s)", true, 0.0f, 0.2f,
      {{1.0f, 0.2f}}},
    {"in place, 30 deg short, turning at 0.5", false, -30.0f, 0.0f, {{1.0f, 0.5f}}},
    {"in place, 8 deg short, turning at 0.5", false, -8.0f, 0.0f, {{1.0f, 0.5f}}},
  };
  // Rollout fan: 56 steps of 0.05 s, wz from -0.6 to 0.6 rad/s in 0.1 steps.
  const int T = 56;
  const float dt = 0.05f;
  std::vector<float> wzs;
  for (float w = -0.6f; w <= 0.601f; w += 0.1f) {
    wzs.push_back(w);
  }
  const unsigned int B = wzs.size();

  for (const auto & c : cases) {
    mppi::critics::HeadingDampingCriticTest critic;
    critic.setup(node, &ph);
    const double now = 100.0;
    for (size_t i = 0; i < c.hist.size(); ++i) {
      // commands every 0.05 s from hist[i].first before now until the next entry
      const double t0 = now - c.hist[i].first;
      const double t1 = i + 1 < c.hist.size() ? now - c.hist[i + 1].first : now - 0.05;
      for (double t = t0; t <= t1 + 1e-6; t += 0.05) {
        critic.pushCommand(t, c.hist[i].second);
      }
    }
    // Path: 5 m with 2.5 cm spacing, from the robot's position.
    mppi::models::Path path;
    const int n = 200;
    path.reset(n);
    for (int i = 0; i < n; ++i) {
      const float s = 0.025f * i;
      if (c.bend) {
        path.x(i) = 0.5f + std::sin(s);
        path.y(i) = 1.0f - std::cos(s);
      } else {
        path.x(i) = 0.5f + s;
        path.y(i) = 0.0f;
      }
    }
    const float yaw0 = c.yaw_deg * static_cast<float>(M_PI) / 180.0f;
    mppi::models::Trajectories traj;
    traj.reset(B, T);
    mppi::models::State state;
    state.reset(B, T);
    // Constant (v, wz) rollouts, integrated like the optimizer does (heading first).
    for (unsigned int b = 0; b < B; ++b) {
      float x = 0.5f, y = 0.0f, th = yaw0;
      for (int t = 0; t < T; ++t) {
        th += wzs[b] * dt;
        x += c.v * std::cos(th) * dt;
        y += c.v * std::sin(th) * dt;
        traj.x(b, t) = x;
        traj.y(b, t) = y;
        traj.yaws(b, t) = th;
        state.vx(b, t) = c.v;
        state.wz(b, t) = wzs[b];
      }
    }
    state.pose.pose.position.x = 0.5;
    state.pose.pose.position.y = 0.0;
    state.pose.pose.orientation.z = std::sin(yaw0 / 2);
    state.pose.pose.orientation.w = std::cos(yaw0 / 2);
    state.speed.linear.x = c.v;
    // open_loop: state.speed is MPPI's previous command
    state.speed.angular.z = c.hist.back().second;
    geometry_msgs::msg::Pose goal;
    goal.position.x = path.x(n - 1);
    goal.position.y = path.y(n - 1);
    xt::xtensor<float, 1> costs = xt::zeros<float>({B});
    float model_dt = dt;
    mppi::CriticData data{state, traj, path, goal, costs, model_dt, false, nullptr, nullptr,
      std::nullopt, std::nullopt};
    critic.score(data);
    std::printf("%s\n  pending rotation %.1f deg; cost by wz:", c.name,
      critic.pendingRotation() * 180.0 / M_PI);
    for (unsigned int b = 0; b < B; ++b) {
      std::printf(" %+.1f:%.2f", wzs[b], costs(b));
    }
    std::printf("\n");
  }
  rclcpp::shutdown();
  return 0;
}
