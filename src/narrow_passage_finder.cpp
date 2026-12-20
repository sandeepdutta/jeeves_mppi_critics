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

#include "jeeves_mppi_critics/narrow_passage_finder.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace jeeves_mppi_critics
{

namespace
{
constexpr float kPi = static_cast<float>(M_PI);

// Mean of directions: the direction of their summed unit vectors.
struct MeanDirection
{
  float cx{0.0f}, cy{0.0f};
  void add(float a) {cx += std::cos(a); cy += std::sin(a);}
  float get() const {return std::atan2(cy, cx);}
};

// Direction of a polyline at point i over its points within 0.15 m (indices lo..hi): a grid
// planner's path changes between grid directions from point to point. Leaves yaw unchanged when
// no neighbour is that close.
void localDirection(
  const std::vector<float> & x, const std::vector<float> & y, int i, int lo, int hi, float & yaw)
{
  int j0 = i, j1 = i;
  while (j0 > lo && std::hypot(x[j0 - 1] - x[i], y[j0 - 1] - y[i]) <= 0.15f) {--j0;}
  while (j1 < hi && std::hypot(x[j1 + 1] - x[i], y[j1 + 1] - y[i]) <= 0.15f) {++j1;}
  if (j1 > j0) {yaw = std::atan2(y[j1] - y[j0], x[j1] - x[j0]);}
}
}  // namespace

float NarrowPassageFinder::exitHold(
  Travel travel, const std::vector<geometry_msgs::msg::Point> & footprint) const
{
  if (!params.consider_footprint) {
    return params.exit_distance;
  }
  float rear = 0.0f, front = 0.0f;
  for (const auto & p : footprint) {
    rear = std::max(rear, -static_cast<float>(p.x));
    front = std::max(front, static_cast<float>(p.x));
  }
  const float reach = travel == kForwards ? rear :
    (travel == kReversing ? front : std::max(rear, front));
  return reach + params.exit_distance;
}

// Ray march in steps of one cell, starting half a cell out. Leaving the grid counts as no wall.
float NarrowPassageFinder::probeMap(
  const nav_msgs::msg::OccupancyGrid & m, float x, float y, float dx, float dy) const
{
  const float res = m.info.resolution;
  const float ox = static_cast<float>(m.info.origin.position.x);
  const float oy = static_cast<float>(m.info.origin.position.y);
  const int w = static_cast<int>(m.info.width), h = static_cast<int>(m.info.height);
  for (float d = 0.5f * res; d <= params.max_probe; d += res) {
    const int i = static_cast<int>(std::floor((x + dx * d - ox) / res));
    const int j = static_cast<int>(std::floor((y + dy * d - oy) / res));
    if (i < 0 || j < 0 || i >= w || j >= h) {
      return -1.0f;
    }
    if (m.data[j * w + i] >= params.lethal) {
      return d;
    }
  }
  return -1.0f;
}

// Per plan point its direction (from its neighbours), free distance left / right in the map, width
// and narrow flag (a side without a wall within max_probe is never narrow); each run of at least
// min_narrow_points narrow points becomes a passage.
std::vector<msg::NarrowPassage> NarrowPassageFinder::find(
  const nav_msgs::msg::Path & plan, const nav_msgs::msg::OccupancyGrid & map,
  const std::vector<geometry_msgs::msg::Point> & footprint) const
{
  std::vector<msg::NarrowPassage> passages;
  const int n = static_cast<int>(plan.poses.size());
  if (n < 3) {
    return passages;
  }
  PlanProbe pp;
  pp.x.resize(n);
  pp.y.resize(n);
  pp.yaw.resize(n);
  pp.lfree.resize(n);
  pp.rfree.resize(n);
  pp.width.resize(n);
  pp.narrow.resize(n);
  for (int i = 0; i < n; ++i) {
    pp.x[i] = static_cast<float>(plan.poses[i].pose.position.x);
    pp.y[i] = static_cast<float>(plan.poses[i].pose.position.y);
  }
  for (int i = 0; i < n; ++i) {
    const int i0 = std::max(0, i - 1), i1 = std::min(n - 1, i + 1);
    pp.yaw[i] = std::atan2(pp.y[i1] - pp.y[i0], pp.x[i1] - pp.x[i0]);
    const float nx = -std::sin(pp.yaw[i]), ny = std::cos(pp.yaw[i]);
    pp.lfree[i] = probeMap(map, pp.x[i], pp.y[i], nx, ny);
    pp.rfree[i] = probeMap(map, pp.x[i], pp.y[i], -nx, -ny);
    pp.width[i] = (pp.lfree[i] >= 0.0f && pp.rfree[i] >= 0.0f) ? pp.lfree[i] + pp.rfree[i] : 1e9f;
    pp.narrow[i] = pp.width[i] < params.narrow_width;
  }
  for (int k = 0; k < n; ) {
    if (!pp.narrow[k]) {++k; continue;}
    int e = k;
    while (e < n && pp.narrow[e]) {++e;}
    if (e - k >= params.min_narrow_points) {
      passages.push_back(makePassage(pp, k, e, map, footprint));
    }
    k = e;
  }
  return passages;
}

// 1. The stretch's points, narrowest width, and the mean direction over its first / last 0.2 m
//    as entry / exit axes.
// 2. passage_centering: the stretch moves towards the middle of the corridor free along all of
//    its points at once (each point's free interval [o - r, o + l] across the stretch's mean
//    axis, o = its offset from the entry, intersected; per-point middles would follow every cell
//    step of the map's walls). At 1 the stretch becomes a straight line through that middle.
// 3. The plan before the entry, up to approach_distance along it, with a smoothed direction, for
//    the lead-in.
// 4. curved_passages: the curved line (curvePassage()).
msg::NarrowPassage NarrowPassageFinder::makePassage(
  const PlanProbe & pp, int k, int e, const nav_msgs::msg::OccupancyGrid & map,
  const std::vector<geometry_msgs::msg::Point> & footprint) const
{
  msg::NarrowPassage p;
  p.width = 1e9f;
  for (int i = k; i < e; ++i) {
    p.x.push_back(pp.x[i]);
    p.y.push_back(pp.y[i]);
    p.yaw.push_back(pp.yaw[i]);
    p.width = std::min(p.width, pp.width[i]);
  }
  auto endAxis = [&](int from, int step) {
      MeanDirection m;
      for (int i = from; i >= k && i < e &&
        std::hypot(pp.x[i] - pp.x[from], pp.y[i] - pp.y[from]) <= 0.2f; i += step)
      {
        m.add(pp.yaw[i]);
      }
      return m.get();
    };
  p.in_axis = endAxis(k, 1);
  p.out_axis = endAxis(e - 1, -1);

  if (params.passage_centering > 0.0f) {
    MeanDirection m;
    for (int i = k; i < e; ++i) {
      m.add(pp.yaw[i]);
    }
    const float a = m.get(), nx = -std::sin(a), ny = std::cos(a);
    float lo = -1e9f, hi = 1e9f;
    std::vector<float> o(e - k);
    for (int i = k; i < e; ++i) {
      o[i - k] = (pp.x[i] - pp.x[k]) * nx + (pp.y[i] - pp.y[k]) * ny;
      lo = std::max(lo, o[i - k] - pp.rfree[i]);
      hi = std::min(hi, o[i - k] + pp.lfree[i]);
    }
    p.plan_x0 = pp.x[k];
    p.plan_y0 = pp.y[k];
    p.free_lo = lo;
    p.free_hi = hi;
    if (hi > lo) {
      const float c = 0.5f * (lo + hi);
      float sum = 0.0f;
      for (size_t j = 0; j < p.x.size(); ++j) {
        const float sh = params.passage_centering * (c - o[j]);
        p.x[j] += nx * sh;
        p.y[j] += ny * sh;
        sum += sh;
      }
      p.shift = sum / static_cast<float>(p.x.size());
    }
  }

  float s = 0.0f;
  for (int i = k - 1; i >= 0; --i) {
    s += std::hypot(pp.x[i + 1] - pp.x[i], pp.y[i + 1] - pp.y[i]);
    if (s > params.approach_distance) {break;}
    float yaw = p.in_axis;
    localDirection(pp.x, pp.y, i, 0, k, yaw);
    p.lead_x.push_back(pp.x[i]);
    p.lead_y.push_back(pp.y[i]);
    p.lead_yaw.push_back(yaw);
    p.lead_s.push_back(s);
  }
  for (auto * v : {&p.lead_x, &p.lead_y, &p.lead_yaw, &p.lead_s}) {
    std::reverse(v->begin(), v->end());  // farthest first
  }

  if (params.curved_passages) {
    curvePassage(p, pp, k, e, map, footprint);
  }
  return p;
}

// 1. Curved line: per point, the plan points within curve_window / 2 of arc length; their mean
//    direction; their free intervals across it, intersected; the point moves passage_centering
//    of the way to that interval's middle. Then two passes of a [1/4 1/2 1/4] smoothing (ends
//    kept).
// 2. Its exit: the plan beyond the stretch, for the longest exit hold plus 0.15 m, each point
//    moved along the plan's normal by the line's offset from the plan at its last point (straight
//    on along the last direction where the plan ends first).
// 3. Headings from the line itself over +-0.15 m.
// 4. Footprint clearance of each line over the stretch and the longest exit hold (the straight
//    line's exit straight on the exit axis), forwards and reversing.
void NarrowPassageFinder::curvePassage(
  msg::NarrowPassage & p, const PlanProbe & pp, int k, int e,
  const nav_msgs::msg::OccupancyGrid & map,
  const std::vector<geometry_msgs::msg::Point> & footprint) const
{
  const auto & px = pp.x;
  const auto & py = pp.y;
  const int m = e - k, n = static_cast<int>(px.size());
  std::vector<float> s(m, 0.0f);
  for (int j = 1; j < m; ++j) {
    s[j] = s[j - 1] + std::hypot(px[k + j] - px[k + j - 1], py[k + j] - py[k + j - 1]);
  }
  std::vector<float> cx(px.begin() + k, px.begin() + e), cy(py.begin() + k, py.begin() + e);
  for (int j = 0; j < m; ++j) {
    auto inWindow = [&](int i) {return std::fabs(s[i] - s[j]) <= 0.5f * params.curve_window;};
    MeanDirection md;
    for (int i = 0; i < m; ++i) {
      if (inWindow(i)) {md.add(pp.yaw[k + i]);}
    }
    const float a = md.get(), nx = -std::sin(a), ny = std::cos(a);
    float lo = -1e9f, hi = 1e9f;
    for (int i = 0; i < m; ++i) {
      if (inWindow(i)) {
        const float o = (px[k + i] - px[k + j]) * nx + (py[k + i] - py[k + j]) * ny;
        lo = std::max(lo, o - pp.rfree[k + i]);
        hi = std::min(hi, o + pp.lfree[k + i]);
      }
    }
    if (hi > lo) {
      const float sh = params.passage_centering * 0.5f * (lo + hi);
      cx[j] += nx * sh;
      cy[j] += ny * sh;
    }
  }
  for (int pass = 0; pass < 2 && m > 2; ++pass) {
    const std::vector<float> ox = cx, oy = cy;
    for (int j = 1; j + 1 < m; ++j) {
      cx[j] = 0.25f * ox[j - 1] + 0.5f * ox[j] + 0.25f * ox[j + 1];
      cy[j] = 0.25f * oy[j - 1] + 0.5f * oy[j] + 0.25f * oy[j + 1];
    }
  }

  const float hold = exitHold(kAcross, footprint);  // the longest hold
  const float len = hold + 0.15f;
  const float off = (cx[m - 1] - px[e - 1]) * -std::sin(pp.yaw[e - 1]) +
    (cy[m - 1] - py[e - 1]) * std::cos(pp.yaw[e - 1]);
  std::vector<float> ex{cx[m - 1]}, ey{cy[m - 1]}, es{0.0f};
  float acc = 0.0f;
  int last = e - 1;
  for (int i = e; i < n && acc < len; ++i) {
    acc += std::hypot(px[i] - px[i - 1], py[i] - py[i - 1]);
    float a = pp.yaw[i];
    localDirection(px, py, i, 0, n - 1, a);
    ex.push_back(px[i] - std::sin(a) * off);
    ey.push_back(py[i] + std::cos(a) * off);
    es.push_back(acc);
    last = i;
  }
  if (acc < len) {
    const float a = pp.yaw[last];
    const float bx = ex.back(), by = ey.back(), bs = es.back();
    for (float d = 0.05f; bs + d <= len + 0.05f; d += 0.05f) {
      ex.push_back(bx + std::cos(a) * d);
      ey.push_back(by + std::sin(a) * d);
      es.push_back(bs + d);
    }
  }

  std::vector<float> lx(cx), ly(cy);  // the whole curved line: stretch, then exit
  lx.insert(lx.end(), ex.begin() + 1, ex.end());
  ly.insert(ly.end(), ey.begin() + 1, ey.end());
  const int nl = static_cast<int>(lx.size());
  std::vector<float> lyaw(nl);
  for (int i = 0; i < nl; ++i) {
    lyaw[i] = pp.yaw[k + std::min(i, m - 1)];
    localDirection(lx, ly, i, 0, nl - 1, lyaw[i]);
  }

  std::vector<float> sx(p.x), sy(p.y), syaw(p.yaw);
  for (float d = 0.05f; d <= hold + 1e-3f; d += 0.05f) {
    sx.push_back(p.x.back() + std::cos(p.out_axis) * d);
    sy.push_back(p.y.back() + std::sin(p.out_axis) * d);
    syaw.push_back(p.out_axis);
  }
  std::vector<float> qx(cx), qy(cy), qyaw(lyaw.begin(), lyaw.begin() + m);
  for (size_t i = 1; i < es.size() && es[i] <= hold + 1e-3f; ++i) {
    qx.push_back(ex[i]);
    qy.push_back(ey[i]);
    qyaw.push_back(lyaw[m - 1 + i]);
  }
  p.clear_straight_forwards = footprintClearance(map, sx, sy, syaw, kForwards, footprint);
  p.clear_curved_forwards = footprintClearance(map, qx, qy, qyaw, kForwards, footprint);
  p.clear_straight_reversing = footprintClearance(map, sx, sy, syaw, kReversing, footprint);
  p.clear_curved_reversing = footprintClearance(map, qx, qy, qyaw, kReversing, footprint);
  p.has_curve = true;
  p.cx = cx;
  p.cy = cy;
  p.cyaw.assign(lyaw.begin(), lyaw.begin() + m);
  p.exit_x = ex;
  p.exit_y = ey;
  p.exit_s = es;
  p.exit_yaw.assign(lyaw.begin() + (m - 1), lyaw.end());
}

// Per pose and facing: every lethal cell within the footprint's radius plus clearance_search,
// moved into the robot's frame; its distance to the footprint polygon (nearest edge), negative
// inside it. The smallest over all of them, capped at clearance_search.
float NarrowPassageFinder::footprintClearance(
  const nav_msgs::msg::OccupancyGrid & m, const std::vector<float> & x,
  const std::vector<float> & y, const std::vector<float> & yaw, Travel travel,
  const std::vector<geometry_msgs::msg::Point> & footprint) const
{
  const auto & fp = footprint;
  float best = params.clearance_search;
  if (fp.size() < 3) {
    return best;
  }
  const size_t nf = fp.size();
  std::vector<float> fx(nf), fy(nf);
  float radius = 0.0f;
  for (size_t i = 0; i < nf; ++i) {
    fx[i] = static_cast<float>(fp[i].x);
    fy[i] = static_cast<float>(fp[i].y);
    radius = std::max(radius, std::hypot(fx[i], fy[i]));
  }
  const float res = m.info.resolution;
  const float ox = static_cast<float>(m.info.origin.position.x);
  const float oy = static_cast<float>(m.info.origin.position.y);
  const int w = static_cast<int>(m.info.width), h = static_cast<int>(m.info.height);
  const float reach = radius + params.clearance_search;
  const int span = static_cast<int>(std::ceil(reach / res));
  for (size_t k = 0; k < x.size(); ++k) {
    const int ci = static_cast<int>(std::floor((x[k] - ox) / res));
    const int cj = static_cast<int>(std::floor((y[k] - oy) / res));
    for (int j = std::max(0, cj - span); j <= std::min(h - 1, cj + span); ++j) {
      for (int i = std::max(0, ci - span); i <= std::min(w - 1, ci + span); ++i) {
        if (m.data[j * w + i] < params.lethal) {
          continue;
        }
        const float dx = ox + (i + 0.5f) * res - x[k], dy = oy + (j + 0.5f) * res - y[k];
        if (dx * dx + dy * dy > reach * reach) {
          continue;
        }
        for (int facing = kForwards; facing <= kReversing; ++facing) {
          if (travel != kAcross && facing != travel) {
            continue;
          }
          const float a = yaw[k] + (facing == kReversing ? kPi : 0.0f);
          const float c = std::cos(a), s = std::sin(a);
          const float u = c * dx + s * dy, v = -s * dx + c * dy;
          float dmin = std::numeric_limits<float>::max();
          bool inside = false;
          for (size_t q = 0, r = nf - 1; q < nf; r = q++) {
            const float ex = fx[q] - fx[r], ey = fy[q] - fy[r];
            const float len2 = ex * ex + ey * ey;
            float t = len2 > 1e-12f ? ((u - fx[r]) * ex + (v - fy[r]) * ey) / len2 : 0.0f;
            t = std::min(1.0f, std::max(0.0f, t));
            dmin = std::min(dmin, std::hypot(fx[r] + t * ex - u, fy[r] + t * ey - v));
            if (((fy[q] > v) != (fy[r] > v)) &&
              (u < (fx[r] - fx[q]) * (v - fy[q]) / (fy[r] - fy[q]) + fx[q]))
            {
              inside = !inside;
            }
          }
          best = std::min(best, inside ? -dmin : dmin);
        }
      }
    }
  }
  return best;
}

}  // namespace jeeves_mppi_critics
