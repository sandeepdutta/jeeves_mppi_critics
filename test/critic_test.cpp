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

// Offline check of NarrowPassageCritic on a snapshot (e.g. extracted from a rosbag): the local
// costmap, the path in the costmap's frame (e.g. odom) and the robot pose. Rolls out a fan of
// constant (vx, wz) trajectories like MPPI's, marks the ones whose footprint hits a lethal cell,
// scores all of them with the critic, and prints how the collision-free ones rank.
//
//   critic_test SNAPSHOT.txt [param=value ...]     e.g. cost_weight=60.0 marker.narrow_width=0.8
//
// SNAPSHOT.txt (whitespace separated): "W H res ox oy", the W*H costmap cells as OccupancyGrid
// values (row by row), the robot pose "x y yaw", then "N" and N path points "x y".
// param=value overrides a critic parameter; marker.param=value a NarrowPassageMarker (finder)
// parameter (narrow_width, max_probe, min_narrow_points, approach_distance, passage_centering,
// curved_passages, curve_window, clearance_search). true / false is a bool, a value with a '.' a
// double, anything else an int.
//
// The passages are found in the snapshot's path with NarrowPassageFinder, as NarrowPassageMarker
// does on the robot: in the zone map (CRITIC_TEST_MAP, the path moved into its frame) or else in
// the snapshot's costmap itself.
//
// Environment variables:
//   CRITIC_TEST_MAP=map.txt   zone map: "W H res ox oy", the W*H cells, then the costmap frame ->
//                             map transform "x y yaw".
//   CRITIC_TEST_TRAJ, _OUT    score given trajectories instead of the fan (see below).
//   CRITIC_TEST_ZONE=1        print the target line with each point's clearance.
//   CRITIC_TEST_VX=v          also list every rollout at forward speed v.
//   CRITIC_TEST_FOOTPRINT="rear front half"  robot rectangle in base_link, m (reach behind
//                             and ahead of base_link, half width; padding included) for the
//                             collision check and consider_footprint, and print the exit
//                             hold. Default 0.36 0.16 0.19.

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
#include "jeeves_mppi_critics/narrow_passage_finder.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace mppi::critics
{
// Exposes the protected state of the critic and wires it up without a controller_server: the
// fields CriticFunction::on_configure() would set are assigned directly.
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
  /// Footprint for consider_footprint (no Costmap2DROS here): the rectangle used for the
  /// harness's collision check.
  std::vector<geometry_msgs::msg::Point> robotFootprint() const override
  {
    std::vector<geometry_msgs::msg::Point> fp(4);
    fp[0].x = -rear; fp[0].y = half;
    fp[1].x = -rear; fp[1].y = -half;
    fp[2].x = front; fp[2].y = -half;
    fp[3].x = front; fp[3].y = half;
    return fp;
  }
  float rear{0.36f}, front{0.16f}, half{0.19f};  ///< Footprint reach behind / ahead, half width, m
  using NarrowPassageCritic::exit_hold_;
  using NarrowPassageCritic::setZoneMap;
  using NarrowPassageCritic::setZoneTransform;
  using NarrowPassageCritic::setPassages;
  using NarrowPassageCritic::exitHold;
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
  jeeves_mppi_critics::NarrowPassageFinder finder;
  for (int i = 2; i < argc; ++i) {
    std::string a = argv[i];
    const auto eq = a.find('=');
    const std::string val = a.substr(eq + 1);
    if (a.rfind("marker.", 0) == 0) {
      const std::string k = a.substr(7, eq - 7);
      auto & fp = finder.params;
      const bool b = val == "true";
      if (k == "narrow_width") {
        fp.narrow_width = std::stof(val);
      } else if (k == "max_probe") {
        fp.max_probe = std::stof(val);
      } else if (k == "min_narrow_points") {
        fp.min_narrow_points = std::stoi(val);
      } else if (k == "approach_distance") {
        fp.approach_distance = std::stof(val);
      } else if (k == "passage_centering") {
        fp.passage_centering = std::stof(val);
      } else if (k == "curved_passages") {
        fp.curved_passages = b;
      } else if (k == "curve_window") {
        fp.curve_window = std::stof(val);
      } else if (k == "clearance_search") {
        fp.clearance_search = std::stof(val);
      } else {
        std::fprintf(stderr, "unknown marker parameter %s\n", k.c_str());
        return 1;
      }
      continue;
    }
    const std::string key = "FollowPath.NarrowPassageCritic." + a.substr(0, eq);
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
  mppi::critics::NarrowPassageCriticTest critic;
  // CRITIC_TEST_FOOTPRINT="rear front half": the robot rectangle in base_link, m (reach behind and
  // ahead of base_link, half width; padding included), for the collision check and
  // consider_footprint. Default 0.36 0.16 0.19.
  if (const char * fp = std::getenv("CRITIC_TEST_FOOTPRINT")) {
    std::sscanf(fp, "%f %f %f", &critic.rear, &critic.front, &critic.half);
  }
  critic.setup(node, &ph, &costmap);
  // The passages: the snapshot's path in the zone map (moved into its frame), or in the costmap.
  auto zone = std::make_shared<nav_msgs::msg::OccupancyGrid>(grid);
  zone->header.frame_id = "map";
  float zx = 0.0f, zy = 0.0f, zyaw = 0.0f;
  if (const char * map_file = std::getenv("CRITIC_TEST_MAP")) {
    std::ifstream mf(map_file);
    zone = std::make_shared<nav_msgs::msg::OccupancyGrid>();
    mf >> zone->info.width >> zone->info.height >> zone->info.resolution >>
    zone->info.origin.position.x >> zone->info.origin.position.y;
    zone->header.frame_id = "map";
    zone->data.resize(zone->info.width * zone->info.height);
    for (auto & v : zone->data) {
      int c;
      mf >> c;
      v = static_cast<int8_t>(c);
    }
    mf >> zx >> zy >> zyaw;
    critic.setZoneMap(zone);
    std::fprintf(stderr, "zone map %ux%u, odom -> map (%.3f, %.3f, %.2f deg)\n", zone->info.width,
      zone->info.height, zx, zy, zyaw * 180.0 / M_PI);
  }
  critic.setZoneTransform(zx, zy, zyaw);
  {
    nav_msgs::msg::Path plan;
    plan.header.frame_id = "map";
    const float c = std::cos(zyaw), s = std::sin(zyaw);
    for (int i = 0; i < n; ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.pose.position.x = c * path.x(i) - s * path.y(i) + zx;
      ps.pose.position.y = s * path.x(i) + c * path.y(i) + zy;
      plan.poses.push_back(ps);
    }
    // The exit hold the curved line's exit is built for: as the critic's (declared by it).
    finder.params.exit_distance = static_cast<float>(
      node->get_parameter("FollowPath.NarrowPassageCritic.exit_distance").as_double());
    finder.params.consider_footprint =
      node->get_parameter("FollowPath.NarrowPassageCritic.consider_footprint").as_bool();
    auto passages = std::make_shared<jeeves_mppi_critics::msg::NarrowPassages>();
    passages->header.frame_id = "map";
    passages->passages = finder.find(plan, *zone, critic.robotFootprint());
    critic.setPassages(passages);
    std::fprintf(stderr, "%zu passage(s) on the path\n", passages->passages.size());
  }

  // CRITIC_TEST_TRAJ=in.txt CRITIC_TEST_OUT=out.txt: score given trajectories instead of the fan
  // (e.g. trajectories recorded from MPPI, to compare the critic with others). in.txt: "B T" then
  // B*T lines "x y yaw" (costmap frame), trajectory by trajectory; out.txt (default stdout): one
  // cost per trajectory.
  if (const char * traj_file = std::getenv("CRITIC_TEST_TRAJ")) {
    std::ifstream tf(traj_file);
    unsigned int B, T;
    tf >> B >> T;
    mppi::models::Trajectories traj;
    traj.reset(B, T);
    for (unsigned int b = 0; b < B; ++b) {
      for (unsigned int t = 0; t < T; ++t) {
        tf >> traj.x(b, t) >> traj.y(b, t) >> traj.yaws(b, t);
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
    float model_dt = 0.05f;
    mppi::CriticData data{state, traj, path, goal, costs, model_dt, false, nullptr, nullptr,
      std::nullopt, std::nullopt};
    critic.score(data);
    std::ofstream out(
      std::getenv("CRITIC_TEST_OUT") ? std::getenv("CRITIC_TEST_OUT") : "/dev/stdout");
    for (unsigned int b = 0; b < B; ++b) {
      out << costs(b) << "\n";
    }
    std::fprintf(
      stderr, "zone %zu points, narrowest %.2f m\n", critic.zoneSize(), critic.minWidth());
    rclcpp::shutdown();
    return 0;
  }

  // Fan of constant-command rollouts over an MPPI-like horizon (56 x 0.05 s), 13 speeds x 13 turn
  // rates.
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
  // Example rectangular footprint, base_link frame, m: rear edge, front edge, half width. The
  // collision check samples it on a 0.025 m grid every 4th trajectory point.
  const float fx0 = -critic.rear, fx1 = critic.front, fy = critic.half;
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
  // Timing at a typical MPPI batch size: the fan is 169 rollouts, so 5 times its scoring time
  // (~845 rollouts), averaged over 50 runs.
  {
    xt::xtensor<float, 1> c2 = xt::zeros<float>({B});
    mppi::CriticData d2{state, traj, path, goal, c2, model_dt, false, nullptr, nullptr,
      std::nullopt, std::nullopt};
    const auto t0 = std::chrono::steady_clock::now();
    for (int r = 0; r < 50; ++r) {
      critic.score(d2);
    }
    const double ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count() / 50.0 * 5.0;
    std::printf("score() at ~845 rollouts: %.2f ms\n", ms);
  }

  std::printf(
    "robot (%.2f, %.2f, %.0f deg)  zone %zu points  narrowest %.2f m  repaired %d\n", rx, ry,
    ryaw * 180.0 / M_PI, critic.zoneSize(), critic.minWidth(), critic.repaired());
  if (std::getenv("CRITIC_TEST_FOOTPRINT")) {
    std::printf("exit hold %.3f m\n", critic.exit_hold_);
  }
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
  for (unsigned int b = 0; b < B; ++b) {
    order[b] = b;
  }
  std::sort(order.begin(), order.end(), [&](auto a, auto b) {return costs(a) < costs(b);});
  int free = 0;
  for (unsigned int b = 0; b < B; ++b) {
    free += !hits[b];
  }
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
      std::printf(
        "  wz %+.2f  cost %7.2f %s end (%.2f, %.2f, %.0f deg)\n", cmds[b].second, costs(b),
        hits[b] ? "HIT" : "   ", traj.x(b, T - 1), traj.y(b, T - 1),
        traj.yaws(b, T - 1) * 180.0 / M_PI);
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
