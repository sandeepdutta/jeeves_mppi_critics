// Offline check of NarrowPassageCritic on a snapshot pulled from a bag
// (nav2_debug/critic_test/extract.py): the local costmap, the plan in odom and the robot pose.
// Rolls out a fan of constant (vx, wz) trajectories like MPPI's, marks the ones whose footprint
// hits a lethal cell, scores all of them with the critic, and prints how the collision-free
// ones rank.
//
//   critic_test SNAPSHOT.txt [param=value ...]     e.g. narrow_width=0.8 costmap_centering=0.5
//
// CRITIC_TEST_MAP=map.txt also gives the critic a zone map (extract.py --map): "W H res ox oy",
// the W*H cells, then the odom -> map transform "x y yaw".

#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <string>
#include <vector>
#include <algorithm>
#include <chrono>
#include <cstdlib>

#include "jeeves_mppi_critics/narrow_passage_critic.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace mppi::critics
{
class NarrowPassageCriticTest : public NarrowPassageCritic
{
public:
  void setup(
    rclcpp_lifecycle::LifecycleNode::SharedPtr node, ParametersHandler * ph,
    nav2_costmap_2d::Costmap2D * costmap)
  {
    parent_ = node;
    parent_name_ = "FollowPath";
    name_ = "FollowPath.NarrowPassageCritic";
    parameters_handler_ = ph;
    costmap_ = costmap;
    enabled_ = true;
    logger_ = node->get_logger();
    initialize();
  }
  using NarrowPassageCritic::setZoneMap;
  using NarrowPassageCritic::setZoneTransform;
  using NarrowPassageCritic::setGlobalPlan;
  size_t zoneSize() const {return zone_.size();}
  float minWidth() const {return min_width_;}
  int repaired() const {return repaired_;}
  const std::vector<ZonePoint> & zone() const {return zone_;}
};
}  // namespace mppi::critics

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "critic_test SNAPSHOT.txt [param=value ...]\n");
    return 1;
  }
  std::vector<rclcpp::Parameter> overrides;
  for (int i = 2; i < argc; ++i) {
    std::string a = argv[i];
    const auto eq = a.find('=');
    const std::string key = "FollowPath.NarrowPassageCritic." + a.substr(0, eq);
    const std::string val = a.substr(eq + 1);
    if (val == "true" || val == "false") {
      overrides.emplace_back(key, val == "true");
    } else if (val.find('.') != std::string::npos) {
      overrides.emplace_back(key, std::stod(val));
    } else {
      overrides.emplace_back(key, std::stoi(val));
    }
  }
  rclcpp::init(1, argv);
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(overrides);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("critic_test", opts);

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
  mppi::critics::NarrowPassageCriticTest critic;
  critic.setup(node, &ph, &costmap);
  if (const char * map_file = std::getenv("CRITIC_TEST_MAP")) {
    std::ifstream mf(map_file);
    auto m = std::make_shared<nav_msgs::msg::OccupancyGrid>();
    mf >> m->info.width >> m->info.height >> m->info.resolution >> m->info.origin.position.x >>
    m->info.origin.position.y;
    m->header.frame_id = "map";
    m->data.resize(m->info.width * m->info.height);
    for (auto & v : m->data) {int c; mf >> c; v = static_cast<int8_t>(c);}
    float zx, zy, zyaw;
    mf >> zx >> zy >> zyaw;
    critic.setZoneMap(m);
    critic.setZoneTransform(zx, zy, zyaw);
    // CRITIC_TEST_GLOBAL: also give the critic the snapshot's global plan, moved into the map frame
    // with the same odom -> map transform.
    if (std::getenv("CRITIC_TEST_GLOBAL")) {
      auto plan = std::make_shared<nav_msgs::msg::Path>();
      plan->header.frame_id = "map";
      const float c = std::cos(zyaw), s = std::sin(zyaw);
      for (int i = 0; i < n; ++i) {
        geometry_msgs::msg::PoseStamped ps;
        ps.pose.position.x = c * path.x(i) - s * path.y(i) + zx;
        ps.pose.position.y = s * path.x(i) + c * path.y(i) + zy;
        plan->poses.push_back(ps);
      }
      critic.setGlobalPlan(plan);
    }
    std::fprintf(stderr, "zone map %ux%u, odom -> map (%.3f, %.3f, %.2f deg)\n", m->info.width,
      m->info.height, zx, zy, zyaw * 180.0 / M_PI);
  }

  // CRITIC_TEST_TRAJ=in.txt CRITIC_TEST_OUT=out.txt: score given trajectories instead of the fan
  // (nav2_debug/critic_balance.py). in.txt: "B T" then B*T lines "x y yaw" (odom), trajectory by
  // trajectory; out.txt: one cost per trajectory.
  if (const char * traj_file = std::getenv("CRITIC_TEST_TRAJ")) {
    std::ifstream tf(traj_file);
    unsigned int B, T;
    tf >> B >> T;
    mppi::models::Trajectories traj;
    traj.reset(B, T);
    for (unsigned int b = 0; b < B; ++b) {
      for (unsigned int t = 0; t < T; ++t) {tf >> traj.x(b, t) >> traj.y(b, t) >> traj.yaws(b, t);}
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
    float model_dt = 0.05f;
    mppi::CriticData data{state, traj, path, goal, costs, model_dt, false, nullptr, nullptr,
      std::nullopt, std::nullopt};
    critic.score(data);
    std::ofstream out(std::getenv("CRITIC_TEST_OUT") ? std::getenv("CRITIC_TEST_OUT") : "/dev/stdout");
    for (unsigned int b = 0; b < B; ++b) {out << costs(b) << "\n";}
    std::fprintf(stderr, "zone %zu points, narrowest %.2f m\n", critic.zoneSize(), critic.minWidth());
    rclcpp::shutdown();
    return 0;
  }

  // Fan of constant-command rollouts, MPPI's horizon (56 x 0.05 s).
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
  // Jeeves footprint, base_link frame.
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
  // Timing at MPPI's batch size: the fan is 169 rollouts, so score it 5 times (845).
  {
    xt::xtensor<float, 1> c2 = xt::zeros<float>({B});
    mppi::CriticData d2{state, traj, path, goal, c2, model_dt, false, nullptr, nullptr,
      std::nullopt, std::nullopt};
    const auto t0 = std::chrono::steady_clock::now();
    for (int r = 0; r < 50; ++r) {critic.score(d2);}
    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count() / 50.0 * 5.0;
    std::printf("score() at ~845 rollouts: %.2f ms\n", ms);
  }

  std::printf("robot (%.2f, %.2f, %.0f deg)  zone %zu points  narrowest %.2f m  repaired %d\n", rx, ry,
    ryaw * 180.0 / M_PI, critic.zoneSize(), critic.minWidth(), critic.repaired());
  if (std::getenv("CRITIC_TEST_ZONE")) {
    // The target line, with how close the robot on it would come to a lethal cell.
    for (size_t k = 0; k < critic.zone().size(); k += 2) {
      const auto & z = critic.zone()[k];
      float clear = 1.0f;
      for (float a = 0.0f; a < 6.283f; a += 0.1f) {
        for (float d = 0.0125f; d < clear; d += 0.0125f) {
          unsigned int mx, my;
          if (costmap.worldToMap(z.x + d * std::cos(a), z.y + d * std::sin(a), mx, my) &&
            costmap.getCost(mx, my) == nav2_costmap_2d::LETHAL_OBSTACLE) {clear = d; break;}
        }
      }
      std::printf("   target (%.2f, %.2f) yaw %4.0f ramp %.2f  nearest wall %.2f m%s\n", z.x, z.y,
        z.yaw * 180.0 / M_PI, z.ramp, clear, clear < 0.19f ? "  << robot would touch" : "");
    }
  }
  std::vector<unsigned int> order(B);
  for (unsigned int b = 0; b < B; ++b) {order[b] = b;}
  std::sort(order.begin(), order.end(), [&](auto a, auto b) {return costs(a) < costs(b);});
  int free = 0;
  for (unsigned int b = 0; b < B; ++b) {free += !hits[b];}
  std::printf("%d of %u rollouts collision-free; best collision-free by critic cost:\n", free, B);
  int shown = 0;
  for (auto b : order) {
    if (hits[b]) {continue;}
    std::printf("  vx %+.2f wz %+.2f  cost %7.2f  end (%.2f, %.2f, %.0f deg)\n", cmds[b].first,
      cmds[b].second, costs(b), traj.x(b, T - 1), traj.y(b, T - 1),
      traj.yaws(b, T - 1) * 180.0 / M_PI);
    if (++shown == 8) {break;}
  }
  // CRITIC_TEST_VX=v: also list every rollout at that speed, best first.
  if (const char * env = std::getenv("CRITIC_TEST_VX")) {
    const float v = std::stof(env);
    std::printf("rollouts at vx %+.2f:\n", v);
    for (auto b : order) {
      if (std::fabs(cmds[b].first - v) > 1e-3f) {continue;}
      std::printf("  wz %+.2f  cost %7.2f %s end (%.2f, %.2f, %.0f deg)\n", cmds[b].second, costs(b),
        hits[b] ? "HIT" : "   ", traj.x(b, T - 1), traj.y(b, T - 1), traj.yaws(b, T - 1) * 180.0 / M_PI);
    }
  }
  std::printf("worst collision-free:\n");
  for (auto it = order.rbegin(); it != order.rend(); ++it) {
    if (hits[*it]) {continue;}
    std::printf("  vx %+.2f wz %+.2f  cost %7.2f\n", cmds[*it].first, cmds[*it].second, costs(*it));
    break;
  }
  rclcpp::shutdown();
  return 0;
}
