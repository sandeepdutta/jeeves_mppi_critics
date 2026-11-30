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

#include "jeeves_mppi_critics/narrow_passage_critic.hpp"

#include <algorithm>
#include <cstdio>
#include <cmath>
#include <limits>

#include "nav2_costmap_2d/cost_values.hpp"
#include "rclcpp/qos.hpp"
#include "tf2/exceptions.h"

namespace mppi::critics
{

namespace
{
constexpr float kPi = static_cast<float>(M_PI);

// Signed angle a - b, wrapped to [-pi, pi), rad.
float angleDiff(float a, float b)
{
  float d = std::fmod(a - b + kPi, 2.0f * kPi);
  if (d < 0.0f) {d += 2.0f * kPi;}
  return d - kPi;
}

// Yaw of a quaternion (both frames are planar), rad.
template<class Quaternion>
float yawOf(const Quaternion & q)
{
  return static_cast<float>(
    std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)));
}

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

// The footprint's reach behind (rear) and ahead of (front) base_link, m.
void footprintReach(
  const std::vector<geometry_msgs::msg::Point> & fp, float & rear, float & front)
{
  rear = front = 0.0f;
  for (const auto & p : fp) {
    rear = std::max(rear, -static_cast<float>(p.x));
    front = std::max(front, static_cast<float>(p.x));
  }
}

// Nearest point of a polyline to (x, y): squared distance, segment, position along it (0..1), and
// whether it lies beyond the end of the last segment.
struct Nearest
{
  float d2{std::numeric_limits<float>::max()};
  size_t seg{0};
  float u{0.0f};
  bool past_end{false};
};

template<class Point>
Nearest nearestOnLine(const std::vector<Point> & line, float x, float y)
{
  Nearest best;
  for (size_t k = 0; k + 1 < line.size(); ++k) {
    const Point & p0 = line[k];
    const Point & p1 = line[k + 1];
    const float sx = p1.x - p0.x, sy = p1.y - p0.y;
    const float len2 = sx * sx + sy * sy;
    const float u_raw = len2 > 1e-9f ? ((x - p0.x) * sx + (y - p0.y) * sy) / len2 : 0.0f;
    const float u = std::min(1.0f, std::max(0.0f, u_raw));
    const float qx = p0.x + u * sx - x, qy = p0.y + u * sy - y;
    const float d2 = qx * qx + qy * qy;
    if (d2 < best.d2) {
      best = {d2, k, u, k + 2 == line.size() && u_raw > 1.0f};
    }
  }
  return best;
}

// Index of the path point closest to the robot (-1 for an empty path).
int closestPathPoint(const CriticData & data)
{
  const float rx = static_cast<float>(data.state.pose.pose.position.x);
  const float ry = static_cast<float>(data.state.pose.pose.position.y);
  const auto & px = data.path.x;
  const auto & py = data.path.y;
  int closest = -1;
  float best = std::numeric_limits<float>::max();
  for (int i = 0; i < static_cast<int>(px.shape(0)); ++i) {
    const float d = (px(i) - rx) * (px(i) - rx) + (py(i) - ry) * (py(i) - ry);
    if (d < best) {best = d; closest = i;}
  }
  return closest;
}
}  // namespace

// Reads the parameters (the doc has the details). Only when a zone map or global plan topic is
// configured, creates a private node with its own executor and thread for those subscriptions
// (and the optional marker publisher), so the controller's own executor is never involved.
void NarrowPassageCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  // Cost: heading error^cost_power * cost_weight + (lateral offset / 0.1 m)^2 * lateral_weight,
  // times the weight along the line, averaged over the evaluated trajectory points.
  getParam(power_, "cost_power", 2);
  getParam(weight_, "cost_weight", 40.0f);
  getParam(lateral_weight_, "lateral_weight", 10.0f);
  // Narrow: free width (lethal to lethal, across the path) below narrow_width, m; walls searched
  // up to max_probe each side (over narrow_width / 2).
  getParam(narrow_width_, "narrow_width", 0.75f);
  getParam(max_probe_, "max_probe", 0.6f);
  // Local-costmap mode: path searched ahead of the robot, m.
  getParam(lookahead_distance_, "lookahead_distance", 1.6f);
  // Lead-in over which the weight ramps 0 -> 1 before a passage, m.
  getParam(approach_distance_, "approach_distance", 0.7f);
  // Exit hold at full weight after a passage, m (at least the footprint's reach behind
  // base_link). consider_footprint: the hold is the footprint's reach behind base_link in the
  // current direction of travel (the rear forwards, the front reversing) plus exit_distance.
  getParam(exit_distance_, "exit_distance", 0.4f);
  getParam(consider_footprint_, "consider_footprint", false);
  exit_hold_ = exit_distance_;
  // Lateral offset beyond which a point is off the line (worst heading, capped offset), m.
  getParam(zone_radius_, "zone_radius", 0.4f);
  // Heading error (rad) and lateral offset (m) not charged.
  getParam(heading_tolerance_, "heading_tolerance", 0.05f);
  getParam(lateral_tolerance_, "lateral_tolerance", 0.02f);
  // Local-costmap mode: 0 = the line is the path, 1 = the centre of the gap the costmap sees.
  getParam(costmap_centering_, "costmap_centering", 0.0f);
  // Target repair (both modes): points that put the robot within half_width + repair_margin of a
  // lethal cell, checked over +-sweep_length along the line, move away from that wall.
  getParam(half_width_, "half_width", 0.19f);
  getParam(repair_margin_, "repair_margin", 0.01f);
  getParam(sweep_length_, "sweep_length", 0.36f);
  // Fewest consecutive narrow path points that make a passage.
  getParam(min_narrow_points_, "min_narrow_points", 2);
  // Evaluate every n-th trajectory point.
  getParam(trajectory_point_step_, "trajectory_point_step", 4);
  // Off within this distance of the goal, m.
  getParam(threshold_to_consider_, "threshold_to_consider", 0.3f);
  // Zone map: an OccupancyGrid in a fixed frame whose cells from zone_map_lethal up are walls.
  getParam(zone_map_topic_, "zone_map_topic", std::string(""));
  getParam(zone_map_lethal_, "zone_map_lethal", 65);
  // Global-plan mode: passages found once per plan (in the zone map's frame) in the zone map;
  // markers on /narrow_passage_critic/passages; a passage applies within
  // global_activation_distance (m) of its line.
  getParam(global_plan_topic_, "global_plan_topic", std::string(""));
  getParam(publish_markers_, "publish_markers", false);
  getParam(global_activation_distance_, "global_activation_distance", 1.6f);
  // Global-plan lead-in: straight on the entry axis for straight_lead_in (m), blending into the
  // plan over lead_in_blend (m); straight_lead_in >= approach_distance = all straight. Options for
  // a lead-in built from the plan: lead_in_max_offset caps its distance from the plan (m, 0 = off);
  // lead_in_line_yaw takes its yaw from the line's own direction.
  getParam(straight_lead_in_, "straight_lead_in", 1.2f);
  getParam(lead_in_blend_, "lead_in_blend", 0.3f);
  getParam(lead_in_max_offset_, "lead_in_max_offset", 0.0f);
  getParam(lead_in_line_yaw_, "lead_in_line_yaw", false);
  // Cap each lead-in point's weight at the robot's own weight, so driving on costs no more than
  // waiting.
  getParam(lead_in_weight_from_robot_, "lead_in_weight_from_robot", false);
  // Global-plan passage line: 0 = the plan's points, 1 = the middle of the corridor free along
  // the whole stretch (a straight line). curved_passages: also a line centred per curve_window
  // (m) whose exit follows the plan; the line whose footprint keeps further from the walls in the
  // direction of travel is used (clearances above clearance_search, m, count as equal).
  getParam(passage_centering_, "passage_centering", 0.0f);
  getParam(curved_passages_, "curved_passages", false);
  getParam(curve_window_, "curve_window", 0.4f);
  getParam(clearance_search_, "clearance_search", 0.2f);

  auto node = parent_.lock();
  clock_ = node->get_clock();
  // Subscriptions added to controller_server's own node can keep it from acknowledging
  // follow_path goals, hence the private node. It ignores the process's global arguments (a
  // __node remap would give it the controller's name) and takes use_sim_time from the controller.
  if (!zone_map_topic_.empty() || !global_plan_topic_.empty()) {
    rclcpp::NodeOptions opts;
    opts.use_global_arguments(false);
    opts.start_parameter_services(false);
    opts.start_parameter_event_publisher(false);
    bool sim_time = false;
    if (node->has_parameter("use_sim_time")) {
      sim_time = node->get_parameter("use_sim_time").as_bool();
    }
    opts.parameter_overrides({rclcpp::Parameter("use_sim_time", sim_time)});
    sub_node_ = std::make_shared<rclcpp::Node>(
      std::string(node->get_name()) + "_narrow_passage", node->get_namespace(), opts);
    if (!zone_map_topic_.empty()) {
      zone_map_sub_ = sub_node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
        zone_map_topic_, rclcpp::QoS(1).reliable().transient_local(),
        [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {setZoneMap(m);});
    }
    if (!global_plan_topic_.empty()) {
      plan_sub_ = sub_node_->create_subscription<nav_msgs::msg::Path>(
        global_plan_topic_, rclcpp::QoS(1).reliable(),
        [this](nav_msgs::msg::Path::ConstSharedPtr p) {setGlobalPlan(p);});
    }
    if (publish_markers_ && !global_plan_topic_.empty()) {
      marker_pub_ = sub_node_->create_publisher<visualization_msgs::msg::MarkerArray>(
        "/narrow_passage_critic/passages", rclcpp::QoS(1).reliable().transient_local());
    }
    sub_exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    sub_exec_->add_node(sub_node_);
    sub_thread_ = std::thread([exec = sub_exec_]() {exec->spin();});
  }
  RCLCPP_INFO(
    logger_, "NarrowPassageCritic: narrow below %.2f m, approach %.2f m, exit %.2f m%s, "
    "weight %.1f, lateral %.1f, centering %.2f, zone map '%s', global plan '%s'",
    narrow_width_, approach_distance_, exit_distance_,
    consider_footprint_ ? " over the footprint's trailing reach" : "", weight_, lateral_weight_,
    costmap_centering_, zone_map_topic_.c_str(), global_plan_topic_.c_str());
}

// Stops the private executor and waits for its thread, so no callback runs on a destroyed critic.
NarrowPassageCritic::~NarrowPassageCritic()
{
  if (sub_exec_) {
    sub_exec_->cancel();
  }
  if (sub_thread_.joinable()) {
    sub_thread_.join();
  }
}

// ---- Inputs ----

// Subscription thread: only swaps the pointer; updateZoneTransform() takes it on the control thread.
void NarrowPassageCritic::setZoneMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map)
{
  std::lock_guard<std::mutex> lock(zone_map_mutex_);
  zone_map_ = map;
}

void NarrowPassageCritic::setZoneTransform(float x, float y, float yaw)
{
  fixed_zone_tf_ = true;
  zt_x_ = x;
  zt_y_ = y;
  zt_c_ = std::cos(yaw);
  zt_s_ = std::sin(yaw);
}

// Subscription thread: only swaps the pointer; findGlobalZone() takes it on the control thread.
void NarrowPassageCritic::setGlobalPlan(nav_msgs::msg::Path::ConstSharedPtr plan)
{
  std::lock_guard<std::mutex> lock(plan_mutex_);
  plan_ = plan;
}

std::vector<geometry_msgs::msg::Point> NarrowPassageCritic::robotFootprint() const
{
  if (!costmap_ros_) {
    return {};
  }
  return costmap_ros_->getRobotFootprint();
}

// ---- Per cycle ----

// One snapshot of the latest zone map for the whole cycle, then the costmap frame -> zone map
// frame transform (pinned, or the latest in TF). Without a transform the snapshot is dropped, so
// probe() falls back to the local costmap alone.
bool NarrowPassageCritic::updateZoneTransform()
{
  {
    std::lock_guard<std::mutex> lock(zone_map_mutex_);
    zone_map_cycle_ = zone_map_;
  }
  if (!zone_map_cycle_) {
    return false;
  }
  if (fixed_zone_tf_) {
    return true;
  }
  if (!costmap_ros_) {
    zone_map_cycle_.reset();
    return false;
  }
  try {
    const auto t = costmap_ros_->getTfBuffer()->lookupTransform(
      zone_map_cycle_->header.frame_id, costmap_ros_->getGlobalFrameID(), tf2::TimePointZero);
    const float yaw = yawOf(t.transform.rotation);
    zt_x_ = static_cast<float>(t.transform.translation.x);
    zt_y_ = static_cast<float>(t.transform.translation.y);
    zt_c_ = std::cos(yaw);
    zt_s_ = std::sin(yaw);
    return true;
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "NarrowPassageCritic: no %s -> %s transform, local costmap only: %s",
      zone_map_cycle_->header.frame_id.c_str(), costmap_ros_->getGlobalFrameID().c_str(), e.what());
    zone_map_cycle_.reset();
    return false;
  }
}

// The robot's heading against the path's direction at the closest path point (from its
// neighbours: the planner's orientations are not reliable): within 70 deg forwards, beyond 110 deg
// reversing, in between across. From the heading rather than the velocity, so it holds at
// standstill; the band around 90 deg keeps it from flickering while the robot turns in place.
void NarrowPassageCritic::updateTravel(const CriticData & data)
{
  travel_dir_ = kAcross;
  const auto & px = data.path.x;
  const auto & py = data.path.y;
  const int n = static_cast<int>(px.shape(0));
  if (n >= 2) {
    const int c = closestPathPoint(data);
    const int i0 = std::max(0, c - 1), i1 = std::min(n - 1, c + 1);
    const float path_yaw = std::atan2(py(i1) - py(i0), px(i1) - px(i0));
    const float off = std::fabs(angleDiff(yawOf(data.state.pose.pose.orientation), path_yaw));
    travel_dir_ = off < 70.0f * kPi / 180.0f ? kForwards :
      (off > 110.0f * kPi / 180.0f ? kReversing : kAcross);
  }
  exit_hold_ = exitHold(travel_dir_);
}

float NarrowPassageCritic::exitHold(Travel travel) const
{
  if (!consider_footprint_) {
    return exit_distance_;
  }
  float rear, front;
  footprintReach(robotFootprint(), rear, front);
  const float reach = travel == kForwards ? rear :
    (travel == kReversing ? front : std::max(rear, front));
  return reach + exit_distance_;
}

// ---- Walls ----

// A wall in either source counts (the nearer one wins), so a side present in only one of them
// still closes the passage.
float NarrowPassageCritic::probe(float x, float y, float dx, float dy) const
{
  const float a = probeCostmap(x, y, dx, dy);
  if (!zone_map_cycle_) {
    return a;
  }
  const float b = probeZoneMap(x, y, dx, dy);
  if (a < 0.0f) {return b;}
  if (b < 0.0f) {return a;}
  return std::min(a, b);
}

// Ray march in steps of one cell, starting half a cell out. Only LETHAL_OBSTACLE counts (not
// inflation or unknown space), so widths are wall to wall whatever the inflation settings.
float NarrowPassageCritic::probeCostmap(float x, float y, float dx, float dy) const
{
  const float res = static_cast<float>(costmap_->getResolution());
  for (float d = 0.5f * res; d <= max_probe_; d += res) {
    unsigned int mx, my;
    if (!costmap_->worldToMap(x + dx * d, y + dy * d, mx, my)) {
      return -1.0f;
    }
    if (costmap_->getCost(mx, my) == nav2_costmap_2d::LETHAL_OBSTACLE) {
      return d;
    }
  }
  return -1.0f;
}

// Into the zone map's frame (a rotation keeps distances), then the grid's own ray march.
float NarrowPassageCritic::probeZoneMap(float x, float y, float dx, float dy) const
{
  return probeMap(
    *zone_map_cycle_, zt_c_ * x - zt_s_ * y + zt_x_, zt_s_ * x + zt_c_ * y + zt_y_,
    zt_c_ * dx - zt_s_ * dy, zt_s_ * dx + zt_c_ * dy);
}

// Ray march in steps of one cell, starting half a cell out. Leaving the grid counts as no wall.
float NarrowPassageCritic::probeMap(
  const nav_msgs::msg::OccupancyGrid & m, float x, float y, float dx, float dy) const
{
  const float res = m.info.resolution;
  const float ox = static_cast<float>(m.info.origin.position.x);
  const float oy = static_cast<float>(m.info.origin.position.y);
  const int w = static_cast<int>(m.info.width), h = static_cast<int>(m.info.height);
  for (float d = 0.5f * res; d <= max_probe_; d += res) {
    const int i = static_cast<int>(std::floor((x + dx * d - ox) / res));
    const int j = static_cast<int>(std::floor((y + dy * d - oy) / res));
    if (i < 0 || j < 0 || i >= w || j >= h) {
      return -1.0f;
    }
    if (m.data[j * w + i] >= zone_map_lethal_) {
      return d;
    }
  }
  return -1.0f;
}

// Path-in-collision fallback on the whole weighted line, lead-in and exit included (a wall corner
// beside the lead-in has no wall opposite, so the narrow test never sees it). Per weighted point,
// the nearest wall each side over the robot's length (the body reaches up to sweep_length ahead
// of or behind base_link): with one side too close, a shift away by the missing clearance,
// limited by the clearance left on the other side; with both too close, the middle if the robot
// fits at all, else no change (collision avoidance is CostCritic's job). Moves are counted in
// repaired_.
void NarrowPassageCritic::repairTargets(std::vector<ZonePoint> & line)
{
  const float need = half_width_ + repair_margin_;
  for (auto & z : line) {
    if (z.ramp <= 0.0f) {continue;}
    const float nx = -std::sin(z.yaw), ny = std::cos(z.yaw);
    const float ax = std::cos(z.yaw), ay = std::sin(z.yaw);
    float left = -1.0f, right = -1.0f;
    for (float a = -sweep_length_; a <= sweep_length_ + 1e-3f; a += 0.05f) {
      const float l = probe(z.x + ax * a, z.y + ay * a, nx, ny);
      const float r = probe(z.x + ax * a, z.y + ay * a, -nx, -ny);
      if (l >= 0.0f && (left < 0.0f || l < left)) {left = l;}
      if (r >= 0.0f && (right < 0.0f || r < right)) {right = r;}
    }
    const bool l_close = left >= 0.0f && left < need;
    const bool r_close = right >= 0.0f && right < need;
    if (!l_close && !r_close) {continue;}
    float off;  // + towards the left
    if (l_close && r_close) {
      if (left + right < 2.0f * half_width_) {continue;}  // doesn't fit anywhere: leave it
      off = 0.5f * (left - right);
    } else if (l_close) {
      off = -(need - left);
      if (right >= 0.0f) {off = std::max(off, -std::max(0.0f, right - need));}
    } else {
      off = need - right;
      if (left >= 0.0f) {off = std::min(off, std::max(0.0f, left - need));}
    }
    z.x += nx * off;
    z.y += ny * off;
    ++repaired_;
  }
}

// ---- Global-plan mode ----

// Recomputes the passages when the plan or the zone map changed (the plan must be in the zone
// map's frame, else this mode is skipped), builds each passage's target line, and uses the one
// nearest the robot that it is close to and not yet past, repaired against walls.
bool NarrowPassageCritic::findGlobalZone(const CriticData & data)
{
  nav_msgs::msg::Path::ConstSharedPtr plan;
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    plan = plan_;
  }
  if (!plan || !zone_map_cycle_ || plan->header.frame_id != zone_map_cycle_->header.frame_id) {
    return false;
  }
  if (plan != plan_used_ || zone_map_cycle_ != map_used_) {
    computePassages(*plan, *zone_map_cycle_, plan != plan_used_);
    plan_used_ = plan;
    map_used_ = zone_map_cycle_;
  }
  const float rx = static_cast<float>(data.state.pose.pose.position.x);
  const float ry = static_cast<float>(data.state.pose.pose.position.y);
  const float step = static_cast<float>(costmap_->getResolution()) * 2.0f;
  float best_d = std::numeric_limits<float>::max();
  std::vector<ZonePoint> best;
  const Passage * best_p = nullptr;
  bool best_curved = false;
  for (const auto & p : passages_) {
    const bool curved = useCurved(p);
    auto line = targetLine(p, curved, step);
    const Nearest nr = nearestOnLine(line, rx, ry);
    const float d = std::sqrt(nr.d2);
    if (nr.past_end || d > global_activation_distance_ || d >= best_d) {
      continue;
    }
    best_d = d;
    best = std::move(line);
    best_p = &p;
    best_curved = curved;
  }
  if (!best_p) {
    return false;
  }
  repaired_ = 0;
  repairTargets(best);
  zone_ = std::move(best);
  min_width_ = best_p->width;
  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 2000, "NarrowPassageCritic: global-plan passage %.2f m wide, robot %.2f m "
    "from its line, %d target points moved off a wall, exit hold %.2f m%s", min_width_, best_d,
    repaired_, exit_hold_, best_curved ? ", curved line" : "");
  return true;
}

// Once per plan (and per new zone map): per plan point its direction (from its neighbours), free
// distance left / right in the zone map, width and narrow flag (a side without a wall within
// max_probe is never narrow); each run of at least min_narrow_points narrow points becomes a
// passage. Then the markers (if enabled) and, for a new plan, one log line.
void NarrowPassageCritic::computePassages(
  const nav_msgs::msg::Path & plan, const nav_msgs::msg::OccupancyGrid & map, bool log)
{
  passages_.clear();
  const int n = static_cast<int>(plan.poses.size());
  if (n < 3) {
    return;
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
    pp.narrow[i] = pp.width[i] < narrow_width_;
  }
  for (int k = 0; k < n; ) {
    if (!pp.narrow[k]) {++k; continue;}
    int e = k;
    while (e < n && pp.narrow[e]) {++e;}
    if (e - k >= min_narrow_points_) {
      passages_.push_back(makePassage(pp, k, e, map));
    }
    k = e;
  }
  if (marker_pub_) {
    publishPassageMarkers(map.header.frame_id);
  }
  if (log) {  // also recomputed on every new zone map; only a new plan is worth a log line
    std::string list;
    for (const auto & p : passages_) {
      char buf[200];
      std::snprintf(
        buf, sizeof(buf), "%s%.2f m, plan entry (%.2f, %.2f), free %+.3f..%+.3f, moved %+.3f m",
        list.empty() ? "; " : ", ", p.width, p.plan_x0, p.plan_y0, p.free_lo, p.free_hi, p.shift);
      list += buf;
      if (curved_passages_) {
        std::snprintf(
          buf, sizeof(buf), ", footprint clearance straight / curved: forwards %+.3f / %+.3f, "
          "reversing %+.3f / %+.3f m", p.clear[0][0], p.clear[1][0], p.clear[0][1], p.clear[1][1]);
        list += buf;
      }
    }
    RCLCPP_INFO(
      logger_, "NarrowPassageCritic: %zu narrow passage(s) on the new global plan (%d points)%s",
      passages_.size(), n, list.c_str());
  }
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
NarrowPassageCritic::Passage NarrowPassageCritic::makePassage(
  const PlanProbe & pp, int k, int e, const nav_msgs::msg::OccupancyGrid & map) const
{
  Passage p;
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

  if (passage_centering_ > 0.0f) {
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
        const float sh = passage_centering_ * (c - o[j]);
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
    if (s > approach_distance_) {break;}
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

  if (curved_passages_) {
    curvePassage(p, pp, k, e, map);
  }
  return p;
}

// 1. Curved line: per point, the plan points within curve_window / 2 of arc length; their mean
//    direction; their free intervals across it, intersected; the point moves passage_centering
//    of the way to that interval's middle. Then two passes of a [1/4 1/2 1/4] smoothing (ends kept).
// 2. Its exit: the plan beyond the stretch, for the longest exit hold plus 0.15 m, each point
//    moved along the plan's normal by the line's offset from the plan at its last point (straight
//    on along the last direction where the plan ends first).
// 3. Headings from the line itself over +-0.15 m.
// 4. Footprint clearance of each line over the stretch and the longest exit hold (the straight
//    line's exit straight on the exit axis), forwards and reversing.
void NarrowPassageCritic::curvePassage(
  Passage & p, const PlanProbe & pp, int k, int e, const nav_msgs::msg::OccupancyGrid & map) const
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
    auto inWindow = [&](int i) {return std::fabs(s[i] - s[j]) <= 0.5f * curve_window_;};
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
      const float sh = passage_centering_ * 0.5f * (lo + hi);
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

  const float hold = exitHold(kAcross);  // the longest hold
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
  for (Travel t : {kForwards, kReversing}) {
    p.clear[0][t] = footprintClearance(map, sx, sy, syaw, t);
    p.clear[1][t] = footprintClearance(map, qx, qy, qyaw, t);
  }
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
float NarrowPassageCritic::footprintClearance(
  const nav_msgs::msg::OccupancyGrid & m, const std::vector<float> & x,
  const std::vector<float> & y, const std::vector<float> & yaw, Travel travel) const
{
  const auto fp = robotFootprint();
  float best = clearance_search_;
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
  const float reach = radius + clearance_search_;
  const int span = static_cast<int>(std::ceil(reach / res));
  for (size_t k = 0; k < x.size(); ++k) {
    const int ci = static_cast<int>(std::floor((x[k] - ox) / res));
    const int cj = static_cast<int>(std::floor((y[k] - oy) / res));
    for (int j = std::max(0, cj - span); j <= std::min(h - 1, cj + span); ++j) {
      for (int i = std::max(0, ci - span); i <= std::min(w - 1, ci + span); ++i) {
        if (m.data[j * w + i] < zone_map_lethal_) {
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

bool NarrowPassageCritic::useCurved(const Passage & p) const
{
  if (!p.has_curve) {
    return false;
  }
  if (travel_dir_ != kAcross) {
    return p.clear[1][travel_dir_] > p.clear[0][travel_dir_];
  }
  return std::min(p.clear[1][0], p.clear[1][1]) > std::min(p.clear[0][0], p.clear[0][1]);
}

// In the local costmap frame:
// - Lead-in over approach_distance, weight 1 - s / approach_distance (s = distance to the entry):
//   with straight_lead_in >= approach_distance a straight line on the entry axis; otherwise the
//   plan's points, blended onto the entry axis over the last straight_lead_in + lead_in_blend
//   (share b, capped by lead_in_max_offset), positions and yaws alike (or, with lead_in_line_yaw,
//   the yaw of the line itself).
// - The stretch (straight or curved line) at weight 1.
// - The exit hold at weight 1: straight on along the exit axis, or along the curved line's exit;
//   then one point at weight 0.
std::vector<NarrowPassageCritic::ZonePoint> NarrowPassageCritic::targetLine(
  const Passage & p, bool curved, float step) const
{
  auto toLocal = [&](float mx, float my, float & lx, float & ly) {
      const float dx = mx - zt_x_, dy = my - zt_y_;
      lx = zt_c_ * dx + zt_s_ * dy;
      ly = -zt_s_ * dx + zt_c_ * dy;
    };
  const float dyaw = std::atan2(zt_s_, zt_c_);
  const auto & xs = curved ? p.cx : p.x;
  const auto & ys = curved ? p.cy : p.y;
  const auto & yaws = curved ? p.cyaw : p.yaw;
  const float ain = p.in_axis - dyaw, aout = p.out_axis - dyaw;
  std::vector<ZonePoint> line;
  float ex, ey, lx, ly;
  toLocal(xs.front(), ys.front(), ex, ey);

  const bool lead_from_plan = straight_lead_in_ < approach_distance_;
  if (!lead_from_plan) {
    for (float d = approach_distance_; d > 1e-3f; d -= step) {
      line.push_back({ex - std::cos(ain) * d, ey - std::sin(ain) * d, ain,
          1.0f - d / approach_distance_});
    }
  } else {
    for (size_t i = 0; i < p.lead_x.size(); ++i) {
      const float d = p.lead_s[i];
      float b = lead_in_blend_ > 1e-3f ?
        std::min(1.0f, std::max(0.0f, 1.0f - (d - straight_lead_in_) / lead_in_blend_)) :
        (d <= straight_lead_in_ ? 1.0f : 0.0f);
      toLocal(p.lead_x[i], p.lead_y[i], lx, ly);
      const float sx = ex - std::cos(ain) * d, sy = ey - std::sin(ain) * d;
      if (lead_in_max_offset_ > 0.0f) {
        const float gap = std::hypot(sx - lx, sy - ly);  // the point lies b * gap from the plan
        if (b * gap > lead_in_max_offset_) {b = lead_in_max_offset_ / gap;}
      }
      const float pyaw = p.lead_yaw[i] - dyaw;
      line.push_back({b * sx + (1.0f - b) * lx, b * sy + (1.0f - b) * ly,
          pyaw + b * angleDiff(ain, pyaw), 1.0f - d / approach_distance_});
    }
  }
  const size_t n_lead = line.size();
  for (size_t i = 0; i < xs.size(); ++i) {
    toLocal(xs[i], ys[i], lx, ly);
    line.push_back({lx, ly, yaws[i] - dyaw, 1.0f});
  }
  if (lead_in_line_yaw_ && lead_from_plan) {
    std::vector<float> px, py;
    for (const auto & z : line) {
      px.push_back(z.x);
      py.push_back(z.y);
    }
    for (size_t i = 0; i < n_lead; ++i) {
      localDirection(px, py, i, 0, static_cast<int>(line.size()) - 1, line[i].yaw);
    }
  }

  if (curved && p.exit_s.size() >= 2) {
    size_t j = 0;
    for (float d = step; d <= exit_hold_ + step + 1e-3f; d += step) {
      while (j + 2 < p.exit_s.size() && p.exit_s[j + 1] < d) {++j;}
      const float ds = p.exit_s[j + 1] - p.exit_s[j];
      const float u = ds > 1e-6f ? std::min(1.0f, std::max(0.0f, (d - p.exit_s[j]) / ds)) : 1.0f;
      toLocal(
        p.exit_x[j] + u * (p.exit_x[j + 1] - p.exit_x[j]),
        p.exit_y[j] + u * (p.exit_y[j + 1] - p.exit_y[j]), lx, ly);
      line.push_back({lx, ly, p.exit_yaw[u < 0.5f ? j : j + 1] - dyaw,
          d <= exit_hold_ ? 1.0f : 0.0f});
    }
  } else {
    toLocal(p.x.back(), p.y.back(), lx, ly);
    for (float d = step; d <= exit_hold_ + step + 1e-3f; d += step) {
      line.push_back({lx + std::cos(aout) * d, ly + std::sin(aout) * d, aout,
          d <= exit_hold_ ? 1.0f : 0.0f});
    }
  }
  return line;
}

// Rebuilds the whole array each time: DELETEALL first, then per passage a yellow lead-in strip, a
// red strip along the line in use and a label with its narrowest width at its middle.
void NarrowPassageCritic::publishPassageMarkers(const std::string & frame)
{
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = frame;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(clear);
  const auto stamp = clock_ ? clock_->now() : rclcpp::Clock().now();
  int id = 0;
  auto marker = [&](const char * ns, int type, float r, float g, float b) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = frame;
      m.header.stamp = stamp;
      m.ns = ns;
      m.id = id++;
      m.type = type;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.color.r = r;
      m.color.g = g;
      m.color.b = b;
      m.color.a = 1.0f;
      return m;
    };
  auto line = [&](const std::vector<float> & xs, const std::vector<float> & ys, float r, float g,
    float b, float w, const char * ns) {
      if (xs.size() < 2) {return;}
      auto m = marker(ns, visualization_msgs::msg::Marker::LINE_STRIP, r, g, b);
      m.scale.x = w;
      for (std::size_t i = 0; i < xs.size(); ++i) {
        geometry_msgs::msg::Point pt;
        pt.x = xs[i];
        pt.y = ys[i];
        pt.z = 0.05;
        m.points.push_back(pt);
      }
      arr.markers.push_back(m);
    };
  for (const auto & p : passages_) {
    const bool curved = useCurved(p);
    const auto & xs = curved ? p.cx : p.x;
    const auto & ys = curved ? p.cy : p.y;
    line(p.lead_x, p.lead_y, 1.0f, 0.85f, 0.0f, 0.02f, "lead_in");
    line(xs, ys, 1.0f, 0.1f, 0.1f, 0.05f, "passage");
    auto t = marker("width", visualization_msgs::msg::Marker::TEXT_VIEW_FACING, 1.0f, 1.0f, 1.0f);
    t.pose.position.x = xs[xs.size() / 2];
    t.pose.position.y = ys[ys.size() / 2];
    t.pose.position.z = 0.3;
    t.scale.z = 0.12;
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.2f m", p.width);
    t.text = buf;
    arr.markers.push_back(t);
  }
  marker_pub_->publish(arr);
}

// ---- Local-costmap mode ----

// On MPPI's pruned path (costmap frame):
// 1. A window from the exit hold behind the closest path point (the robot may be in a passage
//    already) to lookahead_distance ahead.
// 2. Per point: arc length, direction, free width (probe(): local costmap and zone map), narrow
//    flag and target (moved by costmap_centering on narrow points). Narrow runs shorter than
//    min_narrow_points are dropped.
// 3. Weights and targets: 1 on narrow points; 1 up to the exit hold after a run, its end carried
//    straight on; over approach_distance before a run, ramping 0 -> 1, the target moving from the
//    path onto the run's start carried straight back, heading along the run.
// 4. Target repair, then the weighted part plus one weight-0 point each side goes into zone_.
bool NarrowPassageCritic::findZone(const CriticData & data)
{
  zone_.clear();
  const auto & px = data.path.x;
  const auto & py = data.path.y;
  const int n = static_cast<int>(px.shape(0));
  if (n < 3) {
    return false;
  }
  const int closest = closestPathPoint(data);
  int first = closest;
  for (float back = 0.0f; first > 0 && back < exit_hold_ + 0.1f; --first) {
    back += std::hypot(px(first) - px(first - 1), py(first) - py(first - 1));
  }
  int last = closest;
  for (float ahead = 0.0f; last < n - 1 && ahead < lookahead_distance_; ++last) {
    ahead += std::hypot(px(last + 1) - px(last), py(last + 1) - py(last));
  }
  const int m = last - first + 1;

  std::vector<float> s(m, 0.0f);
  std::vector<ZonePoint> line(m);
  std::vector<char> narrow(m, 0);
  min_width_ = 0.0f;
  repaired_ = 0;
  for (int k = 0; k < m; ++k) {
    const int i = first + k;
    if (k > 0) {s[k] = s[k - 1] + std::hypot(px(i) - px(i - 1), py(i) - py(i - 1));}
    const int i0 = std::max(0, i - 1), i1 = std::min(n - 1, i + 1);
    const float yaw = std::atan2(py(i1) - py(i0), px(i1) - px(i0));
    const float nx = -std::sin(yaw), ny = std::cos(yaw);
    const float left = probe(px(i), py(i), nx, ny);
    const float right = probe(px(i), py(i), -nx, -ny);
    narrow[k] = left >= 0.0f && right >= 0.0f && left + right < narrow_width_;
    const float off = narrow[k] ? costmap_centering_ * 0.5f * (left - right) : 0.0f;
    line[k] = {px(i) + nx * off, py(i) + ny * off, yaw, 0.0f};
    if (narrow[k]) {
      min_width_ = (min_width_ == 0.0f) ? left + right : std::min(min_width_, left + right);
    }
  }
  for (int k = 0; k < m; ) {
    if (!narrow[k]) {++k; continue;}
    int e = k;
    while (e < m && narrow[e]) {++e;}
    if (e - k < min_narrow_points_) {
      std::fill(narrow.begin() + k, narrow.begin() + e, 0);
    }
    k = e;
  }

  // Direction of a narrow run at its ends: the mean path direction over its first / last 0.2 m.
  auto runAxis = [&](int k, int dir) {
      MeanDirection md;
      for (int j = k; j >= 0 && j < m && narrow[j] && std::fabs(s[j] - s[k]) <= 0.2f; j += dir) {
        md.add(line[j].yaw);
      }
      return md.get();
    };
  std::vector<int> prev_narrow(m, -1), next_narrow(m, -1);
  for (int k = 0, seen = -1; k < m; ++k) {
    if (narrow[k]) {seen = k;}
    prev_narrow[k] = seen;
  }
  for (int k = m - 1, seen = -1; k >= 0; --k) {
    if (narrow[k]) {seen = k;}
    next_narrow[k] = seen;
  }
  for (int k = 0; k < m; ++k) {
    ZonePoint & z = line[k];
    const int pb = prev_narrow[k], na = next_narrow[k];
    if (narrow[k]) {
      z.ramp = 1.0f;
    } else if (pb >= 0 && s[k] - s[pb] <= exit_hold_) {
      const float axis = runAxis(pb, -1), d = s[k] - s[pb];
      z = {line[pb].x + std::cos(axis) * d, line[pb].y + std::sin(axis) * d, axis, 1.0f};
    } else if (na >= 0 && s[na] - s[k] < approach_distance_) {
      const float axis = runAxis(na, 1), d = s[na] - s[k];
      const float r = 1.0f - d / approach_distance_;
      z = {(1.0f - r) * z.x + r * (line[na].x - std::cos(axis) * d),
        (1.0f - r) * z.y + r * (line[na].y - std::sin(axis) * d), axis, r};
    }
  }

  repairTargets(line);

  // The weighted part plus one weight-0 point either side, so a trajectory point beyond the ends
  // projects onto a weight-0 end.
  int k0 = -1, k1 = -1;
  for (int k = 0; k < m; ++k) {
    if (line[k].ramp > 0.0f) {
      if (k0 < 0) {k0 = k;}
      k1 = k;
    }
  }
  if (k0 < 0) {
    return false;
  }
  zone_.assign(line.begin() + std::max(0, k0 - 1), line.begin() + std::min(m - 1, k1 + 1) + 1);
  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 2000, "NarrowPassageCritic: narrow path ahead, %.2f m at its narrowest, "
    "%zu points in the zone, %d path points moved off a wall, exit hold %.2f m", min_width_,
    zone_.size(), repaired_, exit_hold_);
  return true;
}

// ---- Scoring ----

// Off near the goal. Otherwise the target line comes from global-plan mode, or from the local
// costmap when that mode has nothing. For each trajectory, every trajectory_point_step-th point is
// projected onto the line; the weight there (interpolated) scales the heading error (folded for
// both travel directions; pi/2 beyond zone_radius) and the lateral offset, each less its
// tolerance. The sum is averaged over the evaluated points, so the weight does not depend on the
// horizon length.
void NarrowPassageCritic::score(CriticData & data)
{
  if (!enabled_ ||
    utils::withinPositionGoalTolerance(threshold_to_consider_, data.state.pose.pose, data.goal))
  {
    return;
  }
  updateZoneTransform();
  updateTravel(data);
  if ((!findGlobalZone(data) && !findZone(data)) || zone_.size() < 2) {
    return;
  }

  const auto & tx = data.trajectories.x;
  const auto & ty = data.trajectories.y;
  const auto & tyaws = data.trajectories.yaws;
  const int batch = static_cast<int>(tx.shape(0));
  const int steps = static_cast<int>(tx.shape(1));
  const int stride = std::max(1, trajectory_point_step_);
  const int counted = (steps + stride - 1) / stride;
  const float half_pi = 0.5f * kPi;

  // lead_in_weight_from_robot: on the lead-in (the part of zone_ before its first full-weight
  // point), weights are capped at the weight of the robot's own projection onto the line.
  size_t first_full = zone_.size();
  float robot_ramp = 1.0f;
  if (lead_in_weight_from_robot_) {
    for (size_t k = 0; k < zone_.size(); ++k) {
      if (zone_[k].ramp >= 1.0f) {first_full = k; break;}
    }
    const Nearest r = nearestOnLine(
      zone_, static_cast<float>(data.state.pose.pose.position.x),
      static_cast<float>(data.state.pose.pose.position.y));
    if (r.d2 < std::numeric_limits<float>::max()) {
      robot_ramp = zone_[r.seg].ramp + r.u * (zone_[r.seg + 1].ramp - zone_[r.seg].ramp);
    }
  }

  for (int b = 0; b < batch; ++b) {
    float cost = 0.0f;
    for (int t = 0; t < steps; t += stride) {
      // No distance cut-off: leaving the line sideways is never a way out of the cost.
      const Nearest nr = nearestOnLine(zone_, tx(b, t), ty(b, t));
      const ZonePoint & p0 = zone_[nr.seg];
      const ZonePoint & p1 = zone_[nr.seg + 1];
      float ramp = p0.ramp + nr.u * (p1.ramp - p0.ramp);
      if (lead_in_weight_from_robot_ && nr.seg < first_full) {
        ramp = std::min(ramp, robot_ramp);
      }
      if (ramp <= 0.0f) {
        continue;
      }
      const float lat = std::sqrt(nr.d2);
      float e = half_pi;  // off the line altogether: the worst heading
      if (lat <= zone_radius_) {
        // Either direction of travel lines up: the error is folded into [0, pi/2].
        e = std::fabs(angleDiff(tyaws(b, t), nr.u < 0.5f ? p0.yaw : p1.yaw));
        if (e > half_pi) {e = kPi - e;}
      }
      e = std::max(0.0f, e - heading_tolerance_);
      const float l = std::max(0.0f, std::min(lat, zone_radius_) - lateral_tolerance_) / 0.1f;
      cost += ramp * (weight_ * std::pow(e, static_cast<float>(power_)) + lateral_weight_ * l * l);
    }
    data.costs(b) += cost / static_cast<float>(counted);
  }
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
  mppi::critics::NarrowPassageCritic,
  mppi::critics::CriticFunction)
