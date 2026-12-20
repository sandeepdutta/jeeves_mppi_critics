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

// Offline NarrowPassageFinder: prints the passages it finds on each plan, every number.
//
//   narrow_passage_tool MAP.txt PLAN.txt [PLAN.txt ...] [param=value ...]
//
// MAP.txt: "W H res ox oy" then the W*H cells (OccupancyGrid values, row by row).
// PLAN.txt: "N" then N lines "x y" (the map's frame).
// param=value: narrow_width, max_probe, min_narrow_points, approach_distance, passage_centering,
// curved_passages, curve_window, clearance_search, exit_distance, consider_footprint, lethal, and
// footprint="x1,y1;x2,y2;..." (base_link, padded). Defaults: the finder's, and the local costmap
// footprint plus 0.01 m padding.

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "jeeves_mppi_critics/narrow_passage_finder.hpp"

int main(int argc, char ** argv)
{
  using jeeves_mppi_critics::NarrowPassageFinder;
  if (argc < 3) {
    std::fprintf(
      stderr, "narrow_passage_tool MAP.txt PLAN.txt [PLAN.txt ...] [param=value ...]\n");
    return 1;
  }
  NarrowPassageFinder finder;
  auto & p = finder.params;
  std::vector<geometry_msgs::msg::Point> fp;
  for (auto [x, y] : std::vector<std::pair<double, double>>{
    {0.111, 0.21}, {0.111, -0.21}, {-0.37, -0.21}, {-0.37, 0.21}})
  {
    geometry_msgs::msg::Point pt;
    pt.x = x;
    pt.y = y;
    fp.push_back(pt);
  }
  std::vector<std::string> plans;
  for (int a = 2; a < argc; ++a) {
    const std::string s = argv[a];
    const auto eq = s.find('=');
    if (eq == std::string::npos) {plans.push_back(s); continue;}
    const std::string k = s.substr(0, eq), v = s.substr(eq + 1);
    auto f = [&]() {return std::stof(v);};
    auto b = [&]() {return v == "true" || v == "1";};
    if (k == "narrow_width") {
      p.narrow_width = f();
    } else if (k == "max_probe") {
      p.max_probe = f();
    } else if (k == "min_narrow_points") {
      p.min_narrow_points = std::stoi(v);
    } else if (k == "approach_distance") {
      p.approach_distance = f();
    } else if (k == "passage_centering") {
      p.passage_centering = f();
    } else if (k == "curved_passages") {
      p.curved_passages = b();
    } else if (k == "curve_window") {
      p.curve_window = f();
    } else if (k == "clearance_search") {
      p.clearance_search = f();
    } else if (k == "exit_distance") {
      p.exit_distance = f();
    } else if (k == "consider_footprint") {
      p.consider_footprint = b();
    } else if (k == "lethal") {
      p.lethal = std::stoi(v);
    } else if (k == "footprint") {
      fp.clear();
      std::stringstream ss(v);
      std::string pair;
      while (std::getline(ss, pair, ';')) {
        geometry_msgs::msg::Point pt;
        std::sscanf(pair.c_str(), "%lf,%lf", &pt.x, &pt.y);
        fp.push_back(pt);
      }
    } else {
      std::fprintf(stderr, "unknown parameter %s\n", k.c_str());
      return 1;
    }
  }
  std::ifstream mf(argv[1]);
  nav_msgs::msg::OccupancyGrid m;
  mf >> m.info.width >> m.info.height >> m.info.resolution >> m.info.origin.position.x >>
  m.info.origin.position.y;
  m.header.frame_id = "map";
  m.data.resize(m.info.width * m.info.height);
  for (auto & c : m.data) {
    int x;
    mf >> x;
    c = static_cast<int8_t>(x);
  }
  auto v = [](const char * n, const std::vector<float> & a) {
      std::printf(" %s %zu:", n, a.size());
      for (float x : a) {
        std::printf(" %.6f", x);
      }
      std::printf("\n");
    };
  for (const auto & file : plans) {
    std::ifstream pf(file);
    int n;
    pf >> n;
    nav_msgs::msg::Path plan;
    plan.header.frame_id = "map";
    for (int i = 0; i < n; ++i) {
      geometry_msgs::msg::PoseStamped ps;
      pf >> ps.pose.position.x >> ps.pose.position.y;
      plan.poses.push_back(ps);
    }
    std::printf("== %s\n", file.c_str());
    const auto passages = finder.find(plan, m, fp);
    std::printf("passages %zu\n", passages.size());
    for (const auto & q : passages) {
      std::printf(
        "in %.6f out %.6f width %.6f shift %.6f plan0 %.6f %.6f free %.6f %.6f curve %d "
        "clear %.6f %.6f %.6f %.6f\n", q.in_axis, q.out_axis, q.width, q.shift, q.plan_x0,
        q.plan_y0,
        q.free_lo, q.free_hi, q.has_curve ? 1 : 0, q.clear_straight_forwards,
        q.clear_straight_reversing, q.clear_curved_forwards, q.clear_curved_reversing);
      v("x", q.x); v("y", q.y); v("yaw", q.yaw); v("lead_x", q.lead_x); v("lead_y", q.lead_y);
      v("lead_yaw", q.lead_yaw); v("lead_s", q.lead_s); v("cx", q.cx); v("cy", q.cy);
      v("cyaw", q.cyaw); v("exit_x", q.exit_x); v("exit_y", q.exit_y); v("exit_yaw", q.exit_yaw);
      v("exit_s", q.exit_s);
    }
  }
  return 0;
}
