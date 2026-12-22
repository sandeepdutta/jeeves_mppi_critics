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

// The nearest point of segment k of a polyline to (x, y). The one place this arithmetic lives, so
// the full scan and the grid search below give bit-identical results.
template<class Point>
inline void segmentNearest(
  const std::vector<Point> & line, size_t k, float x, float y, float & d2, float & u, float & u_raw)
{
  const Point & p0 = line[k];
  const Point & p1 = line[k + 1];
  const float sx = p1.x - p0.x, sy = p1.y - p0.y;
  const float len2 = sx * sx + sy * sy;
  u_raw = len2 > 1e-9f ? ((x - p0.x) * sx + (y - p0.y) * sy) / len2 : 0.0f;
  u = std::min(1.0f, std::max(0.0f, u_raw));
  const float qx = p0.x + u * sx - x, qy = p0.y + u * sy - y;
  d2 = qx * qx + qy * qy;
}

// Full scan: the smallest distance, ties to the lowest segment index.
template<class Point>
Nearest nearestOnLine(const std::vector<Point> & line, float x, float y)
{
  Nearest best;
  for (size_t k = 0; k + 1 < line.size(); ++k) {
    float d2, u, u_raw;
    segmentNearest(line, k, x, y, d2, u, u_raw);
    if (d2 < best.d2) {
      best = {d2, k, u, k + 2 == line.size() && u_raw > 1.0f};
    }
  }
  return best;
}

// Exact nearestOnLine() for many points against one line (2026-12-21: the full scan per evaluated
// trajectory point took 6-11 ms per cycle near a passage). Each segment's bounding box is kept; a
// query first evaluates a hint segment (the one the previous point of the same trajectory matched,
// usually the answer or next to it), then skips every segment whose bounding box is already
// farther than the best distance so far (a lower bound on its distance). The segments that remain
// are evaluated with the same arithmetic as the full scan, ties to the lowest index, so the result
// is the full scan's.
template<class Point>
class LineIndex
{
public:
  void build(const std::vector<Point> & line)
  {
    const size_t n = line.size() < 2 ? 0 : line.size() - 1;
    bx0_.resize(n); by0_.resize(n); bx1_.resize(n); by1_.resize(n);
    px_.resize(n); py_.resize(n); sx_.resize(n); sy_.resize(n); len2_.resize(n);
    for (size_t k = 0; k < n; ++k) {
      bx0_[k] = std::min(line[k].x, line[k + 1].x);
      by0_[k] = std::min(line[k].y, line[k + 1].y);
      bx1_[k] = std::max(line[k].x, line[k + 1].x);
      by1_[k] = std::max(line[k].y, line[k + 1].y);
      px_[k] = line[k].x;
      py_[k] = line[k].y;
      sx_[k] = line[k + 1].x - line[k].x;
      sy_[k] = line[k + 1].y - line[k].y;
      len2_[k] = sx_[k] * sx_[k] + sy_[k] * sy_[k];
    }
    // Chunks of kChunk consecutive segments with their joint bounding box, so a query skips whole
    // chunks that cannot hold a closer segment.
    const size_t nc = (n + kChunk - 1) / kChunk;
    cx0_.assign(nc, 0.0f); cy0_.assign(nc, 0.0f); cx1_.assign(nc, 0.0f); cy1_.assign(nc, 0.0f);
    for (size_t c = 0; c < nc; ++c) {
      const size_t k0 = c * kChunk, k1 = std::min(n, k0 + kChunk);
      cx0_[c] = bx0_[k0]; cy0_[c] = by0_[k0]; cx1_[c] = bx1_[k0]; cy1_[c] = by1_[k0];
      for (size_t k = k0 + 1; k < k1; ++k) {
        cx0_[c] = std::min(cx0_[c], bx0_[k]); cy0_[c] = std::min(cy0_[c], by0_[k]);
        cx1_[c] = std::max(cx1_[c], bx1_[k]); cy1_[c] = std::max(cy1_[c], by1_[k]);
      }
    }
  }

  Nearest nearest(const std::vector<Point> & line, float x, float y, size_t hint) const
  {
    const size_t n = bx0_.size();
    Nearest best;
    if (n == 0) {
      return best;
    }
    auto consider = [&](size_t k) {
        float d2, u, u_raw;
        segmentNearest(line, k, x, y, d2, u, u_raw);
        if (d2 < best.d2 || (d2 == best.d2 && k < best.seg)) {
          best = {d2, k, u, k + 2 == line.size() && u_raw > 1.0f};
        }
      };
    if (hint >= n) {hint = 0;}
    consider(hint);
    const size_t nc = cx0_.size();
    for (size_t c = 0; c < nc; ++c) {
      const size_t k0 = c * kChunk, k1 = std::min(n, k0 + kChunk);
      {
        const float dx = std::max(std::max(cx0_[c] - x, x - cx1_[c]), 0.0f);
        const float dy = std::max(std::max(cy0_[c] - y, y - cy1_[c]), 0.0f);
        const float lb = dx * dx + dy * dy;
        // No segment of this chunk can be closer (or, at an equal distance, come first).
        if (lb > best.d2 || (lb == best.d2 && k0 > best.seg)) {
          continue;
        }
      }
      for (size_t k = k0; k < k1; ++k) {
        if (k == hint) {continue;}
        const float dx = std::max(std::max(bx0_[k] - x, x - bx1_[k]), 0.0f);
        const float dy = std::max(std::max(by0_[k] - y, y - by1_[k]), 0.0f);
        const float lb = dx * dx + dy * dy;
        if (lb > best.d2 || (lb == best.d2 && k > best.seg)) {
          continue;
        }
        // The segment is no closer than the infinite line through it: cross^2 / len2 is that
        // distance squared. Compared without the division, with a margin so that rounding can
        // only keep a segment, never drop one the full scan would take.
        const float cross = (x - px_[k]) * sy_[k] - (y - py_[k]) * sx_[k];
        if (len2_[k] > 1e-9f && cross * cross > best.d2 * len2_[k] * 1.0001f + 1e-12f) {
          continue;
        }
        consider(k);
      }
    }
    return best;
  }

private:
  static constexpr size_t kChunk = 8;
  std::vector<float> bx0_, by0_, bx1_, by1_, px_, py_, sx_, sy_, len2_;
  std::vector<float> cx0_, cy0_, cx1_, cy1_;  ///< Chunk bounding boxes
};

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

// Reads the parameters (the doc has the details) and creates a private node with its own executor
// and thread for the passages and zone map subscriptions, so the controller's own executor is never
// involved.
void NarrowPassageCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  // Cost: heading error^cost_power * cost_weight + (lateral offset / 0.1 m)^2 * lateral_weight,
  // times the weight along the line, averaged over the evaluated trajectory points.
  getParam(power_, "cost_power", 2);
  getParam(weight_, "cost_weight", 40.0f);
  getParam(lateral_weight_, "lateral_weight", 10.0f);
  // Lead-in over which the weight ramps 0 -> 1 before a passage, m.
  getParam(approach_distance_, "approach_distance", 0.7f);
  // Exit hold at full weight after a passage, m (at least the footprint's reach behind
  // base_link). consider_footprint: the hold is the footprint's reach behind base_link in the
  // current direction of travel (the rear forwards, the front reversing) plus exit_distance.
  getParam(exit_distance_, "exit_distance", 0.4f);
  getParam(consider_footprint_, "consider_footprint", false);
  exit_hold_ = exit_distance_;
  // Direction of travel (exit hold, straight or curved line). A robot that only drives forwards
  // (bidirectional false) always travels forwards. With bidirectional, from the robot's heading
  // against the path's direction, rad: below forwards_max_angle forwards, above
  // reversing_min_angle reversing, in between across the path.
  getParam(bidirectional_, "bidirectional", false);
  getParam(forwards_max_angle_, "forwards_max_angle", 1.2217305f);
  getParam(reversing_min_angle_, "reversing_min_angle", 1.9198622f);
  if (!(forwards_max_angle_ > 0.0f && forwards_max_angle_ <= reversing_min_angle_ &&
    reversing_min_angle_ < kPi))
  {
    RCLCPP_WARN(
      logger_, "NarrowPassageCritic: need 0 < forwards_max_angle (%.3f) <= reversing_min_angle "
      "(%.3f) < pi; using 1.222 and 1.920 (70 and 110 deg)", forwards_max_angle_,
      reversing_min_angle_);
    forwards_max_angle_ = 1.2217305f;
    reversing_min_angle_ = 1.9198622f;
  }
  // Lateral offset beyond which a point is off the line (worst heading, capped offset), m.
  getParam(zone_radius_, "zone_radius", 0.4f);
  // Heading error (rad) and lateral offset (m) not charged.
  getParam(heading_tolerance_, "heading_tolerance", 0.05f);
  getParam(lateral_tolerance_, "lateral_tolerance", 0.02f);
  // Target repair: points that put the robot within half_width + repair_margin of a lethal cell,
  // checked over +-sweep_length along the line, move away from that wall; walls searched up to
  // max_probe each side.
  getParam(half_width_, "half_width", 0.19f);
  getParam(repair_margin_, "repair_margin", 0.01f);
  getParam(sweep_length_, "sweep_length", 0.36f);
  getParam(max_probe_, "max_probe", 0.6f);
  // Evaluate every n-th trajectory point.
  getParam(trajectory_point_step_, "trajectory_point_step", 4);
  // Off within this distance of the goal, m.
  getParam(threshold_to_consider_, "threshold_to_consider", 0.3f);
  // Passages from NarrowPassageMarker; a passage applies within global_activation_distance (m)
  // of its line.
  getParam(passages_topic_, "passages_topic", std::string("/narrow_passages"));
  getParam(global_activation_distance_, "global_activation_distance", 1.6f);
  // Warn when following a path this long (s) without any passages from the marker.
  getParam(marker_timeout_, "marker_timeout", 10.0f);
  // Zone map for the target repair: an OccupancyGrid in the passages' frame whose cells from
  // zone_map_lethal up are walls ("" = the local costmap alone).
  getParam(zone_map_topic_, "zone_map_topic", std::string(""));
  getParam(zone_map_lethal_, "zone_map_lethal", 65);
  // Lead-in: straight on the entry axis for straight_lead_in (m), blending into the plan over
  // lead_in_blend (m); straight_lead_in >= approach_distance = all straight. Options for a lead-in
  // built from the plan: lead_in_max_offset caps its distance from the plan (m, 0 = off);
  // lead_in_line_yaw takes its yaw from the line's own direction.
  getParam(straight_lead_in_, "straight_lead_in", 1.2f);
  getParam(lead_in_blend_, "lead_in_blend", 0.3f);
  getParam(lead_in_max_offset_, "lead_in_max_offset", 0.0f);
  getParam(lead_in_line_yaw_, "lead_in_line_yaw", false);
  // Cap each lead-in point's weight at the robot's own weight, so driving on costs no more than
  // waiting.
  getParam(lead_in_weight_from_robot_, "lead_in_weight_from_robot", false);

  auto node = parent_.lock();
  clock_ = node->get_clock();
  // Subscriptions added to controller_server's own node can keep it from acknowledging
  // follow_path goals, hence the private node. It ignores the process's global arguments (a
  // __node remap would give it the controller's name) and takes use_sim_time from the controller.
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
  passages_sub_ = sub_node_->create_subscription<jeeves_mppi_critics::msg::NarrowPassages>(
    passages_topic_, rclcpp::QoS(1).reliable().transient_local(),
    [this](jeeves_mppi_critics::msg::NarrowPassages::ConstSharedPtr p) {setPassages(p);});
  if (!zone_map_topic_.empty()) {
    zone_map_sub_ = sub_node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
      zone_map_topic_, rclcpp::QoS(1).reliable().transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {setZoneMap(m);});
  }
  sub_exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  sub_exec_->add_node(sub_node_);
  sub_thread_ = std::thread([exec = sub_exec_]() {exec->spin();});
  RCLCPP_INFO(
    logger_, "NarrowPassageCritic: passages from '%s', approach %.2f m, exit %.2f m%s, "
    "weight %.1f, lateral %.1f, target repair in the local costmap%s%s, %s",
    passages_topic_.c_str(), approach_distance_, exit_distance_,
    consider_footprint_ ? " over the footprint's trailing reach" : "", weight_, lateral_weight_,
    zone_map_topic_.empty() ? "" : " and ", zone_map_topic_.c_str(),
    bidirectional_ ? "bidirectional (direction from the heading)" : "forwards only");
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

// Subscription thread: only swaps the pointer; updateTransform() takes it on the control thread.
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

// Subscription thread: only swaps the pointer; updateTransform() takes it on the control thread.
void NarrowPassageCritic::setPassages(
  jeeves_mppi_critics::msg::NarrowPassages::ConstSharedPtr passages)
{
  std::lock_guard<std::mutex> lock(passages_mutex_);
  passages_ = passages;
  passages_received_ = true;
}

// Called every scoring cycle, i.e. while the robot follows a path. Cheap: a graph query and two
// time comparisons, at most one warning per 30 s.
void NarrowPassageCritic::checkMarker()
{
  if (passages_received_) {
    if (!marker_ok_logged_) {
      marker_ok_logged_ = true;
      RCLCPP_INFO(
        logger_, "NarrowPassageCritic: receiving passages on '%s'", passages_topic_.c_str());
    }
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (!waiting_) {
    waiting_ = true;
    waiting_since_ = now;
  }
  if (now - last_marker_warn_ < std::chrono::seconds(30) &&
    last_marker_warn_ != std::chrono::steady_clock::time_point{})
  {
    return;
  }
  if (sub_node_ && sub_node_->count_publishers(passages_topic_) == 0) {
    last_marker_warn_ = now;
    RCLCPP_WARN(
      logger_, "NarrowPassageCritic: nothing publishes '%s', so there are no narrow passages and "
      "this critic adds no cost. Add jeeves_mppi_critics::NarrowPassageMarker to smoother_server's "
      "smoother_plugins (and check the smoother server is running).", passages_topic_.c_str());
  } else if (now - waiting_since_ > std::chrono::duration<float>(marker_timeout_)) {
    last_marker_warn_ = now;
    RCLCPP_WARN(
      logger_, "NarrowPassageCritic: following a path for over %.0f s but no passages received on "
      "'%s': NarrowPassageMarker is loaded but never called. Is a SmoothPath with its smoother_id "
      "after ComputePathToPose in the behaviour tree?", marker_timeout_, passages_topic_.c_str());
  }
}

std::vector<geometry_msgs::msg::Point> NarrowPassageCritic::robotFootprint() const
{
  if (!costmap_ros_) {
    return {};
  }
  return costmap_ros_->getRobotFootprint();
}

// ---- Per cycle ----

// One snapshot of the latest passages and zone map for the whole cycle, then the costmap frame ->
// passages frame transform (pinned, or the latest in TF). The zone map is kept only in that frame,
// so probe() falls back to the local costmap alone otherwise.
bool NarrowPassageCritic::updateTransform()
{
  {
    std::lock_guard<std::mutex> lock(passages_mutex_);
    passages_cycle_ = passages_;
  }
  {
    std::lock_guard<std::mutex> lock(zone_map_mutex_);
    zone_map_cycle_ = zone_map_;
  }
  if (!passages_cycle_ || passages_cycle_->passages.empty()) {
    passages_cycle_.reset();
    zone_map_cycle_.reset();
    return false;
  }
  const std::string & frame = passages_cycle_->header.frame_id;
  if (zone_map_cycle_ && zone_map_cycle_->header.frame_id != frame) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "NarrowPassageCritic: zone map in '%s', passages in '%s'; target "
      "repair in the local costmap only", zone_map_cycle_->header.frame_id.c_str(), frame.c_str());
    zone_map_cycle_.reset();
  }
  if (fixed_zone_tf_) {
    return true;
  }
  if (!costmap_ros_) {
    passages_cycle_.reset();
    zone_map_cycle_.reset();
    return false;
  }
  try {
    const auto t = costmap_ros_->getTfBuffer()->lookupTransform(
      frame, costmap_ros_->getGlobalFrameID(), tf2::TimePointZero);
    const float yaw = yawOf(t.transform.rotation);
    zt_x_ = static_cast<float>(t.transform.translation.x);
    zt_y_ = static_cast<float>(t.transform.translation.y);
    zt_c_ = std::cos(yaw);
    zt_s_ = std::sin(yaw);
    return true;
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "NarrowPassageCritic: no %s -> %s transform, no passages: %s",
      frame.c_str(), costmap_ros_->getGlobalFrameID().c_str(), e.what());
    passages_cycle_.reset();
    zone_map_cycle_.reset();
    return false;
  }
}

// The robot's heading against the path's direction at the closest path point (from its
// neighbours: the planner's orientations are not reliable): within forwards_max_angle forwards,
// beyond reversing_min_angle reversing, in between across. From the heading rather than the
// velocity, so it holds at standstill; the band around 90 deg keeps it from flickering while the
// robot turns in place. Without bidirectional the robot always travels forwards.
void NarrowPassageCritic::updateTravel(const CriticData & data)
{
  if (!bidirectional_) {
    travel_dir_ = kForwards;
    exit_hold_ = exitHold(travel_dir_);
    return;
  }
  travel_dir_ = kAcross;
  const auto & px = data.path.x;
  const auto & py = data.path.y;
  const int n = static_cast<int>(px.shape(0));
  if (n >= 2) {
    const int c = closestPathPoint(data);
    const int i0 = std::max(0, c - 1), i1 = std::min(n - 1, c + 1);
    const float path_yaw = std::atan2(py(i1) - py(i0), px(i1) - px(i0));
    const float off = std::fabs(angleDiff(yawOf(data.state.pose.pose.orientation), path_yaw));
    travel_dir_ = off < forwards_max_angle_ ? kForwards :
      (off > reversing_min_angle_ ? kReversing : kAcross);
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

// ---- Target line ----

// Builds each passage's target line and uses the one nearest the robot that it is close to and
// not yet past, repaired against walls.
bool NarrowPassageCritic::findZone(const CriticData & data)
{
  zone_.clear();
  if (!passages_cycle_) {
    return false;
  }
  const float rx = static_cast<float>(data.state.pose.pose.position.x);
  const float ry = static_cast<float>(data.state.pose.pose.position.y);
  const float step = static_cast<float>(costmap_->getResolution()) * 2.0f;
  float best_d = std::numeric_limits<float>::max();
  std::vector<ZonePoint> best;
  const Passage * best_p = nullptr;
  bool best_curved = false;
  for (const auto & p : passages_cycle_->passages) {
    if (p.x.empty()) {
      continue;
    }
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
    logger_, *clock_, 2000, "NarrowPassageCritic: passage %.2f m wide, robot %.2f m from its "
    "line, %d target points moved off a wall, exit hold %.2f m%s", min_width_, best_d,
    repaired_, exit_hold_, best_curved ? ", curved line" : "");
  return true;
}

bool NarrowPassageCritic::useCurved(const Passage & p) const
{
  if (!p.has_curve || p.cx.empty()) {
    return false;
  }
  if (travel_dir_ == kForwards) {
    return p.clear_curved_forwards > p.clear_straight_forwards;
  }
  if (travel_dir_ == kReversing) {
    return p.clear_curved_reversing > p.clear_straight_reversing;
  }
  return std::min(p.clear_curved_forwards, p.clear_curved_reversing) >
         std::min(p.clear_straight_forwards, p.clear_straight_reversing);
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

void NarrowPassageCritic::score(CriticData & data)
{
  if (!enabled_ ||
    utils::withinPositionGoalTolerance(threshold_to_consider_, data.state.pose.pose, data.goal))
  {
    return;
  }
  checkMarker();
  if (!updateTransform()) {
    return;
  }
  updateTravel(data);
  if (!findZone(data) || zone_.size() < 2) {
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

  // Exact nearest segment for every evaluated point: bounding-box pruning, hinted by the segment
  // the trajectory's previous evaluated point matched.
  LineIndex<ZonePoint> index;
  index.build(zone_);

  for (int b = 0; b < batch; ++b) {
    float cost = 0.0f;
    size_t hint = 0;
    for (int t = 0; t < steps; t += stride) {
      // No distance cut-off: leaving the line sideways is never a way out of the cost.
      const Nearest nr = index.nearest(zone_, tx(b, t), ty(b, t), hint);
      hint = nr.seg;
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
