// Offline check of PathHeadingCritic on a critic_test snapshot (nav2_debug/critic_test): rolls out
// the same fan of constant (vx, wz) trajectories, scores them with PathHeadingCritic alone and
// prints, for each speed, the turn rate it likes best, plus the best collision-free rollouts.
//
//   heading_test SNAPSHOT.txt [param=value ...]     e.g. cost_weight=5.0 heading_tolerance=0.1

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
class PathHeadingCriticTest : public PathHeadingCritic
{
public:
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
  for (auto & v : grid.data) {int c; f >> c; v = static_cast<int8_t>(c);}
  nav2_costmap_2d::Costmap2D costmap(grid);
  float rx, ry, ryaw;
  f >> rx >> ry >> ryaw;
  int n;
  f >> n;
  mppi::models::Path path;
  path.reset(n);
  for (int i = 0; i < n; ++i) {f >> path.x(i) >> path.y(i);}

  mppi::ParametersHandler ph(node);
  mppi::critics::PathHeadingCriticTest critic;
  critic.setup(node, &ph);

  const int T = 56;
  const float dt = 0.05f;
  std::vector<std::pair<float, float>> cmds;
  for (float vx = -0.30f; vx <= 0.301f; vx += 0.05f) {
    for (float wz = -0.90f; wz <= 0.901f; wz += 0.15f) {cmds.emplace_back(vx, wz);}
  }
  const unsigned int B = cmds.size();
  mppi::models::Trajectories traj;
  traj.reset(B, T);
  std::vector<bool> hits(B, false);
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
