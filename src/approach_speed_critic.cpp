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

#include "jeeves_mppi_critics/approach_speed_critic.hpp"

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
// Signed difference a - b of two angles, wrapped to [-pi, pi), rad.
float angleDiff(float a, float b)
{
  float d = std::fmod(a - b + static_cast<float>(M_PI), 2.0f * static_cast<float>(M_PI));
  if (d < 0.0f) {d += 2.0f * static_cast<float>(M_PI);}
  return d - static_cast<float>(M_PI);
}
}  // namespace

// Reads the parameters. Speeds are m/s, decelerations m/s^2, distances m, angles rad and
// angular velocities rad/s. The defaults suit a small indoor differential-drive robot cruising
// at about 0.3 m/s; scale them to the robot's speed and size.
void ApproachSpeedCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  // The cost is a mean speed excess in m/s (cost_power 1), so the weight is high: it has to
  // outweigh the progress-rewarding critics (GoalCritic, PathFollowCritic), which favour
  // keeping speed.
  getParam(power_, "cost_power", 1);
  getParam(weight_, "cost_weight", 100.0f);
  // Goal: braking curve to goal_min_speed at the goal, applied only when the path MPPI follows
  // ends at the goal (within goal_path_tolerance). MPPI prunes the path to prune_distance
  // ahead, so far from the goal the pruned path ends elsewhere and this term is off.
  // goal_decel 0.1 m/s^2 starts braking from 0.3 m/s about 0.45 m before the goal; a gentle
  // deceleration keeps MPPI's noisy rollouts able to follow the curve. goal_min_speed is above
  // zero so the robot still creeps onto the goal; the goal critics do the final convergence.
  getParam(goal_enabled_, "goal_enabled", true);
  getParam(goal_decel_, "goal_decel", 0.1f);              // m/s^2
  getParam(goal_min_speed_, "goal_min_speed", 0.05f);     // m/s
  getParam(goal_path_tolerance_, "goal_path_tolerance", 0.1f);  // m
  // Turns: the path's direction change over turn_window ahead of each point; above
  // turn_threshold the speed is limited to turn_max_angular * window / angle.
  // The 0.35 rad (20 deg) threshold ignores the small direction noise of grid paths;
  // turn_min_speed keeps the robot moving through sharp turns (above a typical drive deadband).
  getParam(turn_enabled_, "turn_enabled", true);
  getParam(turn_window_, "turn_window", 0.4f);            // m
  getParam(turn_threshold_, "turn_threshold", 0.35f);     // rad
  getParam(turn_max_angular_, "turn_max_angular", 0.5f);  // rad/s
  getParam(turn_min_speed_, "turn_min_speed", 0.08f);     // m/s
  getParam(turn_decel_, "turn_decel", 0.15f);             // m/s^2
  // Narrow passages: where the local costmap's lethal-to-lethal width across the path is below
  // narrow_width (both walls within narrow_probe), speed narrow_speed, with a braking curve
  // (narrow_decel) before it. Off by default: it probes the costmap at every path point, and
  // narrow_width depends on the robot's width: the passage width below which MPPI's rollouts
  // need a lower speed to stay collision free.
  getParam(narrow_enabled_, "narrow_enabled", false);
  getParam(narrow_width_, "narrow_width", 0.75f);         // m
  getParam(narrow_probe_, "narrow_probe", 0.6f);          // m each side
  getParam(narrow_speed_, "narrow_speed", 0.12f);         // m/s
  getParam(narrow_decel_, "narrow_decel", 0.1f);          // m/s^2
  // The narrow stretch is extended by this much path either side, so the speed holds while any
  // part of the robot is in it: set it to the longer overhang of the footprint from the robot's
  // origin (e.g. a 0.36 m rear overhang), since a bidirectional robot can lead with either end.
  getParam(narrow_margin_, "narrow_margin", 0.36f);       // m
  // Narrow zones from markers (option, "" = off): a visualization_msgs/MarkerArray topic whose
  // LINE_STRIP markers in namespace "lead_in" (the approach) and "passage" (the narrow stretch)
  // mark where the robot is to go slowly, e.g. NarrowPassageMarker's
  // /narrow_passages/markers (publish_markers). The costmap probing above treats every
  // gap under narrow_width alike, so a long corridor a little under it is driven at
  // narrow_speed throughout; the markers follow the passages another critic actually treats as
  // narrow, and their lead-ins start the slow zone early. With markers: narrow_speed over the
  // lead-ins and passages, held narrow_margin after each passage, braking (narrow_decel) before.
  // A path point counts as in a zone within narrow_zone_match of a zone line (the lines may be
  // centred in the passage rather than on the path). Until markers arrive, or when their frame
  // cannot be transformed, the costmap probing is used.
  getParam(narrow_zones_topic_, "narrow_zones_topic", std::string(""));
  getParam(narrow_zone_match_, "narrow_zone_match", 0.2f);   // m
  // Heading gap: where a trajectory point's heading (either direction of travel) differs from the
  // path's direction heading_lookahead further along by more than heading_threshold, speed such
  // that heading_max_angular closes the gap over the lookahead (v = w * lookahead / gap).
  // heading_max_angular is lower than turn_max_angular: a robot far off the path should mostly
  // turn before it moves on.
  getParam(heading_enabled_, "heading_enabled", true);
  getParam(heading_lookahead_, "heading_lookahead", 0.5f);       // m
  getParam(heading_threshold_, "heading_threshold", 0.35f);      // rad
  getParam(heading_max_angular_, "heading_max_angular", 0.25f);  // rad/s
  getParam(heading_min_speed_, "heading_min_speed", 0.06f);      // m/s
  // Heading gap net of the path's own turn over heading_lookahead (2026-12-21): measured against
  // the path heading_lookahead ahead, a robot following a bend exactly has a "gap" equal to the
  // bend's turn over that distance, and heading_max_angular * heading_lookahead / gap then caps
  // every bend's turn rate at heading_max_angular, below turn_max_angular. With this on, only the
  // heading's lag behind (or away from) the path counts; turns are the turn term's job.
  getParam(heading_subtract_path_turn_, "heading_subtract_path_turn", false);
  // The path's direction at a point is taken over this much path either side of it, m: paths from
  // grid planners (e.g. Smac 2D, NavFn) step between the 8 grid directions point to point, so the
  // direction between neighbouring points is too noisy for turn detection.
  getParam(tangent_window_, "tangent_window", 0.15f);
  // Speed over the limit that costs nothing, m/s: ignores the sampling noise of the rollouts.
  getParam(speed_tolerance_, "speed_tolerance", 0.02f);
  // Every n-th trajectory point is evaluated, to save compute (as PathAlignCritic).
  getParam(trajectory_point_step_, "trajectory_point_step", 2);
  // debug: per cycle, which term limits the speed at the robot and ahead (publishDebug()).
  getParam(debug_, "debug", false);
  getParam(debug_topic_, "debug_topic", std::string("/approach_speed_critic/debug"));
  RCLCPP_INFO(
    logger_, "ApproachSpeedCritic: weight %.1f, power %u; goal %s (decel %.2f, min %.2f m/s); "
    "turns %s (> %.2f rad over %.2f m, %.2f rad/s, min %.2f m/s, decel %.2f); narrow %s (< %.2f m, "
    "%.2f m/s, decel %.2f); heading gap %s (> %.2f rad to the path %.2f m ahead, %.2f rad/s, "
    "min %.2f m/s)", weight_, power_, goal_enabled_ ? "on" : "off", goal_decel_,
    goal_min_speed_, turn_enabled_ ? "on" : "off", turn_threshold_, turn_window_,
    turn_max_angular_, turn_min_speed_, turn_decel_, narrow_enabled_ ? "on" : "off",
    narrow_width_, narrow_speed_, narrow_decel_, heading_enabled_ ? "on" : "off",
    heading_threshold_, heading_lookahead_, heading_max_angular_, heading_min_speed_);
  const bool zones = narrow_enabled_ && !narrow_zones_topic_.empty();
  if (zones || debug_) {
    // As NarrowPassageCritic: a private node with its own executor and thread, so the
    // controller's node and executor are never involved.
    auto node = parent_.lock();
    rclcpp::NodeOptions opts;
    opts.use_global_arguments(false);
    opts.start_parameter_services(false);
    opts.start_parameter_event_publisher(false);
    bool sim_time = false;
    if (node && node->has_parameter("use_sim_time")) {
      sim_time = node->get_parameter("use_sim_time").as_bool();
    }
    opts.parameter_overrides({rclcpp::Parameter("use_sim_time", sim_time)});
    sub_node_ = std::make_shared<rclcpp::Node>(
      std::string(node ? node->get_name() : "controller") + "_approach_speed",
      node ? node->get_namespace() : "/", opts);
    if (zones) {
      zones_sub_ = sub_node_->create_subscription<visualization_msgs::msg::MarkerArray>(
        narrow_zones_topic_, rclcpp::QoS(1).reliable().transient_local(),
        [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr m) {setZoneMarkers(m);});
      RCLCPP_INFO(
        logger_, "ApproachSpeedCritic: narrow zones from the markers on '%s' (match %.2f m)",
        narrow_zones_topic_.c_str(), narrow_zone_match_);
    }
    if (debug_) {
      debug_pub_ = sub_node_->create_publisher<std_msgs::msg::Float32MultiArray>(
        debug_topic_, rclcpp::QoS(10));
      RCLCPP_INFO(logger_, "ApproachSpeedCritic: debug output on '%s'", debug_topic_.c_str());
    }
    sub_exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    sub_exec_->add_node(sub_node_);
    sub_thread_ = std::thread([exec = sub_exec_]() {exec->spin();});
  }
}

// Stops the private executor and waits for its thread, so no callback runs on a destroyed critic.
ApproachSpeedCritic::~ApproachSpeedCritic()
{
  if (sub_exec_) {
    sub_exec_->cancel();
  }
  if (sub_thread_.joinable()) {
    sub_thread_.join();
  }
}

// Subscription thread: only swaps the pointer; updateZones() takes it on the control thread.
void ApproachSpeedCritic::setZoneMarkers(
  visualization_msgs::msg::MarkerArray::ConstSharedPtr markers)
{
  std::lock_guard<std::mutex> lock(zones_mutex_);
  zone_markers_ = markers;
}

void ApproachSpeedCritic::setZonesTransform(float x, float y, float yaw)
{
  fixed_zone_tf_ = true;
  zt_x_ = x;
  zt_y_ = y;
  zt_yaw_ = yaw;
}

// The markers' lead-in and passage line strips, moved into the costmap's frame with the fixed
// transform (tests) or the latest TF transform from the markers' frame.
bool ApproachSpeedCritic::updateZones()
{
  visualization_msgs::msg::MarkerArray::ConstSharedPtr markers;
  {
    std::lock_guard<std::mutex> lock(zones_mutex_);
    markers = zone_markers_;
  }
  if (!markers) {
    return false;
  }
  zones_.clear();
  std::string frame;
  for (const auto & m : markers->markers) {
    if (m.type == visualization_msgs::msg::Marker::LINE_STRIP && !m.header.frame_id.empty()) {
      frame = m.header.frame_id;
      break;
    }
  }
  if (frame.empty()) {
    return true;  // no lines: no passages on the current plan
  }
  float tx = zt_x_, ty = zt_y_, tyaw = zt_yaw_;
  if (!fixed_zone_tf_) {
    if (!costmap_ros_) {
      return false;
    }
    try {
      const auto t = costmap_ros_->getTfBuffer()->lookupTransform(
        costmap_ros_->getGlobalFrameID(), frame, tf2::TimePointZero);
      const auto & q = t.transform.rotation;
      tx = static_cast<float>(t.transform.translation.x);
      ty = static_cast<float>(t.transform.translation.y);
      tyaw = static_cast<float>(
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        logger_, *parent_.lock()->get_clock(), 5000,
        "ApproachSpeedCritic: no transform %s -> %s for the narrow zones (%s); probing the "
        "costmap", frame.c_str(), costmap_ros_->getGlobalFrameID().c_str(), e.what());
      return false;
    }
  }
  const float c = std::cos(tyaw), sn = std::sin(tyaw);
  for (const auto & m : markers->markers) {
    if (m.type != visualization_msgs::msg::Marker::LINE_STRIP ||
      m.action != visualization_msgs::msg::Marker::ADD ||
      (m.ns != "lead_in" && m.ns != "passage"))
    {
      continue;
    }
    const bool passage = m.ns == "passage";
    for (size_t i = 0; i + 1 < m.points.size(); ++i) {
      const float ax = static_cast<float>(m.points[i].x), ay = static_cast<float>(m.points[i].y);
      const float bx = static_cast<float>(m.points[i + 1].x);
      const float by = static_cast<float>(m.points[i + 1].y);
      zones_.push_back(
        {c * ax - sn * ay + tx, sn * ax + c * ay + ty, c * bx - sn * by + tx, sn * bx + c * by + ty,
          passage});
    }
  }
  return true;
}

// Steps cell by cell (from half a cell out) along (dx, dy) up to narrow_probe and returns the
// distance of the first LETHAL_OBSTACLE cell. Leaving the costmap counts as no obstacle.
float ApproachSpeedCritic::probeLethal(float x, float y, float dx, float dy) const
{
  const float res = static_cast<float>(costmap_->getResolution());
  for (float d = 0.5f * res; d <= narrow_probe_; d += res) {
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

// Smallest of each term over three windows of path ahead; the heading term for the robot's own
// heading (a trajectory's points use their own headings, so this is the cycle's starting value).
void ApproachSpeedCritic::publishDebug(const CriticData & data)
{
  constexpr float kNone = 1.0e3f;
  const int n = static_cast<int>(path_s_.size());
  const float half_pi = 0.5f * static_cast<float>(M_PI);
  std_msgs::msg::Float32MultiArray m;
  m.data.push_back(static_cast<float>(data.state.speed.linear.x));
  const auto & q = data.state.pose.pose.orientation;
  const float yaw = static_cast<float>(
    std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)));
  float gap = std::fabs(angleDiff(yaw, path_dir_[ahead_[start_]]));
  if (gap > half_pi) {gap = static_cast<float>(M_PI) - gap;}
  float own = std::fabs(angleDiff(path_dir_[ahead_[start_]], path_dir_[start_]));
  if (own > half_pi) {own = static_cast<float>(M_PI) - own;}
  if (heading_subtract_path_turn_) {gap = std::max(0.0f, gap - own);}
  m.data.push_back(gap);
  m.data.push_back(
    heading_enabled_ && gap > heading_threshold_ ?
    std::max(heading_min_speed_, heading_max_angular_ * heading_lookahead_ / gap) : -1.0f);
  const float edges[4] = {0.0f, 0.3f, 1.0f, 2.0f};
  for (int w = 0; w < 3; ++w) {
    for (const auto * v : {&lim_turn_, &lim_narrow_, &lim_goal_}) {
      float lo = kNone;
      for (int k = start_; k < n && static_cast<int>(v->size()) == n; ++k) {
        if (path_s_[k] >= edges[w] && path_s_[k] < edges[w + 1]) {lo = std::min(lo, (*v)[k]);}
      }
      m.data.push_back(lo < kNone ? lo : -1.0f);
    }
  }
  m.data.push_back(own);
  debug_pub_->publish(m);
}

// 1. Find the path point nearest the robot (start_), the distance along the path from it and
//    the path's direction at each point (over tangent_window either side).
// 2. Build the speed limit profile limit_ along the path, the minimum of the enabled terms:
//    turns and narrow passages (each a raw per-point limit, then a braking curve back from it)
//    and the goal braking curve.
// 3. For the heading gap, find the path point heading_lookahead further along each point.
// 4. For each trajectory, walk its points (every trajectory_point_step), match each to the path
//    point at the same distance travelled along the path, lower the limit by the heading gap
//    term and add the speed excess |vx| - limit - speed_tolerance, raised to cost_power.
//    The trajectory's cost is weight times the mean over the evaluated points.
void ApproachSpeedCritic::score(CriticData & data)
{
  limit_.clear();
  lim_turn_.clear();
  lim_narrow_.clear();
  lim_goal_.clear();
  if (!enabled_ || (!goal_enabled_ && !turn_enabled_ && !narrow_enabled_ && !heading_enabled_)) {
    return;
  }
  const auto & px = data.path.x;
  const auto & py = data.path.y;
  const int n = static_cast<int>(px.shape(0));
  if (n < 2) {
    return;
  }

  // Distance along the path from the point nearest the robot, and the path's direction.
  // The nearest point is searched over the whole (pruned) path.
  const float rx = static_cast<float>(data.state.pose.pose.position.x);
  const float ry = static_cast<float>(data.state.pose.pose.position.y);
  start_ = 0;
  float best = std::numeric_limits<float>::max();
  for (int i = 0; i < n; ++i) {
    const float d = (px(i) - rx) * (px(i) - rx) + (py(i) - ry) * (py(i) - ry);
    if (d < best) {best = d; start_ = i;}
  }
  path_s_.assign(n, 0.0f);
  for (int i = start_ + 1; i < n; ++i) {
    path_s_[i] = path_s_[i - 1] + std::hypot(px(i) - px(i - 1), py(i) - py(i - 1));
  }
  path_dir_.assign(n, 0.0f);
  for (int i = start_; i < n; ++i) {
    // Widen [j0, j1] to every neighbouring point within tangent_window of point i, and take
    // the direction from the first to the last; at least one segment.
    int j0 = i, j1 = i;
    while (j0 > 0 && std::hypot(px(j0 - 1) - px(i), py(j0 - 1) - py(i)) <= tangent_window_) {--j0;}
    while (j1 < n - 1 && std::hypot(px(j1 + 1) - px(i), py(j1 + 1) - py(i)) <= tangent_window_) {
      ++j1;
    }
    if (j1 == j0) {j1 = std::min(n - 1, j0 + 1); j0 = j1 - 1;}
    path_dir_[i] = std::atan2(py(j1) - py(j0), px(j1) - px(j0));
  }

  // Speed limit along the path: turns, then braking curves back from them and from the goal.
  constexpr float kNone = 1.0e3f;  // No limit, m/s
  limit_.assign(n, kNone);
  if (debug_pub_) {lim_goal_.assign(n, kNone);}
  // A braking curve back from each limited point: v(s) = sqrt(v_k^2 + 2 * decel * (s_k - s)).
  // One backward pass applies it from every point at once (each point is limited by the curve
  // from the next one), then the term is merged into limit_ by the minimum.
  auto brake = [&](std::vector<float> & v, float decel) {
      for (int k = n - 2; k >= start_; --k) {
        const float ds = path_s_[k + 1] - path_s_[k];
        v[k] = std::min(v[k], std::sqrt(v[k + 1] * v[k + 1] + 2.0f * decel * ds));
      }
      for (int k = start_; k < n; ++k) {
        limit_[k] = std::min(limit_[k], v[k]);
      }
    };
  if (turn_enabled_) {
    raw_.assign(n, kNone);
    // j: the first point at least turn_window along the path from k (or the path's end); it
    // only moves forward, so the scan is linear.
    int j = start_;
    for (int k = start_; k < n; ++k) {
      j = std::max(j, k);
      while (j + 1 < n && path_s_[j] - path_s_[k] < turn_window_) {++j;}
      // The net direction change over the window; turning at turn_max_angular over
      // turn_window of path at speed v takes window / v s, hence v = w * window / angle.
      const float angle = std::fabs(angleDiff(path_dir_[j], path_dir_[k]));
      if (angle > turn_threshold_) {
        const float v = std::max(turn_min_speed_, turn_max_angular_ * turn_window_ / angle);
        // The whole window: the turn is limited from where it starts until it has been made.
        for (int m = k; m <= j; ++m) {
          raw_[m] = std::min(raw_[m], v);
        }
      }
    }
    brake(raw_, turn_decel_);
    if (debug_pub_) {lim_turn_ = raw_;}
  }
  if (narrow_enabled_ && !narrow_zones_topic_.empty() && updateZones()) {
    // Zones from the markers: narrow_speed on path points near a lead-in or passage line, held
    // narrow_margin of path after the last point near a passage line.
    raw_.assign(n, kNone);
    const float match2 = narrow_zone_match_ * narrow_zone_match_;
    for (int k = start_; k < n; ++k) {
      bool in = false, in_passage = false;
      for (const auto & z : zones_) {
        const float sx = z.x1 - z.x0, sy = z.y1 - z.y0;
        const float len2 = sx * sx + sy * sy;
        float u = len2 > 1e-9f ? ((px(k) - z.x0) * sx + (py(k) - z.y0) * sy) / len2 : 0.0f;
        u = std::min(1.0f, std::max(0.0f, u));
        const float qx = z.x0 + u * sx - px(k), qy = z.y0 + u * sy - py(k);
        if (qx * qx + qy * qy <= match2) {
          in = true;
          in_passage = in_passage || z.passage;
        }
      }
      if (in) {
        raw_[k] = narrow_speed_;
      }
      if (in_passage) {
        for (int m = k; m < n && path_s_[m] - path_s_[k] <= narrow_margin_; ++m) {
          raw_[m] = narrow_speed_;
        }
      }
    }
    brake(raw_, narrow_decel_);
    if (debug_pub_) {lim_narrow_ = raw_;}
  } else if (narrow_enabled_ && costmap_ != nullptr) {
    raw_.assign(n, kNone);
    for (int k = start_; k < n; ++k) {
      // Across the path: (-sin, cos) is left.
      const float lx = -std::sin(path_dir_[k]), ly = std::cos(path_dir_[k]);
      const float left = probeLethal(px(k), py(k), lx, ly);
      const float right = probeLethal(px(k), py(k), -lx, -ly);
      // Narrow only with a wall found on both sides.
      if (left > 0.0f && right > 0.0f && left + right < narrow_width_) {
        // Hold the speed narrow_margin of path either side of this point.
        for (int m = k; m >= start_ && path_s_[k] - path_s_[m] <= narrow_margin_; --m) {
          raw_[m] = narrow_speed_;
        }
        for (int m = k; m < n && path_s_[m] - path_s_[k] <= narrow_margin_; ++m) {
          raw_[m] = narrow_speed_;
        }
      }
    }
    brake(raw_, narrow_decel_);
    if (debug_pub_) {lim_narrow_ = raw_;}
  }
  if (goal_enabled_) {
    const float gx = static_cast<float>(data.goal.position.x);
    const float gy = static_cast<float>(data.goal.position.y);
    // Only when the path ends at the goal; s is the path distance left to the goal.
    if (std::hypot(px(n - 1) - gx, py(n - 1) - gy) <= goal_path_tolerance_) {
      const float v2 = goal_min_speed_ * goal_min_speed_;
      for (int k = start_; k < n; ++k) {
        const float s = path_s_[n - 1] - path_s_[k];
        limit_[k] = std::min(limit_[k], std::sqrt(v2 + 2.0f * goal_decel_ * s));
        if (debug_pub_) {lim_goal_[k] = std::sqrt(v2 + 2.0f * goal_decel_ * s);}
      }
    }
  }
  // Nothing to score when no path term limits the speed and the heading term is off.
  bool any = heading_enabled_;
  for (int k = start_; k < n && !any; ++k) {
    any = limit_[k] < kNone;
  }
  if (!any) {
    return;
  }
  // For the heading gap: the path index heading_lookahead further along from each point.
  ahead_.assign(n, n - 1);
  if (heading_enabled_) {
    int j = start_;
    for (int k = start_; k < n; ++k) {
      j = std::max(j, k);
      while (j + 1 < n && path_s_[j] - path_s_[k] < heading_lookahead_) {++j;}
      ahead_[k] = j;
    }
  }
  // The path's own turn from each point to heading_lookahead ahead, folded into [0, pi/2].
  path_turn_.assign(n, 0.0f);
  if (heading_enabled_ && heading_subtract_path_turn_) {
    for (int k = start_; k < n; ++k) {
      float a = std::fabs(angleDiff(path_dir_[ahead_[k]], path_dir_[k]));
      if (a > 0.5f * static_cast<float>(M_PI)) {a = static_cast<float>(M_PI) - a;}
      path_turn_[k] = a;
    }
  }
  const float half_pi = 0.5f * static_cast<float>(M_PI);
  if (debug_pub_) {
    publishDebug(data);
  }

  // Each trajectory point against the limit at the same distance along the path.
  const auto & tx = data.trajectories.x;
  const auto & ty = data.trajectories.y;
  const auto & vx = data.state.vx;
  const auto & tyaws = data.trajectories.yaws;
  const int batch = static_cast<int>(tx.shape(0));
  const int steps = static_cast<int>(tx.shape(1));
  const int stride = std::max(1, trajectory_point_step_);
  // Number of evaluated points per trajectory, for the mean.
  int counted = 0;
  for (int t = stride; t < steps; t += stride) {
    ++counted;
  }
  if (counted == 0) {
    return;
  }
  for (int b = 0; b < batch; ++b) {
    // s: distance travelled along the trajectory from its first point, matched to the path
    // distance from start_; k: the path point at that distance (monotonic).
    float cost = 0.0f, s = 0.0f;
    float x0 = tx(b, 0), y0 = ty(b, 0);
    int k = start_;
    for (int t = stride; t < steps; t += stride) {
      const float x = tx(b, t), y = ty(b, t);
      s += std::hypot(x - x0, y - y0);
      x0 = x;
      y0 = y;
      while (k + 1 < n && path_s_[k + 1] <= s) {++k;}
      float lim = limit_[k];
      if (heading_enabled_) {
        // Either direction of travel lines up: the gap is folded into [0, pi/2].
        float gap = std::fabs(angleDiff(tyaws(b, t), path_dir_[ahead_[k]]));
        if (gap > half_pi) {gap = static_cast<float>(M_PI) - gap;}
        if (heading_subtract_path_turn_) {
          gap = std::max(0.0f, gap - path_turn_[k]);
        }
        if (gap > heading_threshold_) {
          lim = std::min(
            lim, std::max(heading_min_speed_, heading_max_angular_ * heading_lookahead_ / gap));
        }
      }
      // Speed excess over the limit; either direction of travel counts.
      const float e = std::fabs(vx(b, t)) - lim - speed_tolerance_;
      if (e > 0.0f) {
        cost += power_ == 1 ? e : std::pow(e, static_cast<float>(power_));
      }
    }
    data.costs(b) += weight_ * cost / static_cast<float>(counted);
  }
}

}  // namespace mppi::critics

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(mppi::critics::ApproachSpeedCritic, mppi::critics::CriticFunction)
