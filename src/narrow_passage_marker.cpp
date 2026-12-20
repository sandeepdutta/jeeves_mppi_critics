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

#include "jeeves_mppi_critics/narrow_passage_marker.hpp"

#include <algorithm>
#include <cstdio>

#include "nav2_util/lifecycle_node.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace jeeves_mppi_critics
{

using nav2_util::declare_parameter_if_not_declared;

// Parameters under <name>.: the finder's (the doc has the details), the topics, and the footprint
// source (the local costmap's padded footprint, as MPPI checks it).
void NarrowPassageMarker::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber>,
  std::shared_ptr<nav2_costmap_2d::FootprintSubscriber>)
{
  node_ = parent;
  name_ = name;
  tf_ = tf;
  auto node = parent.lock();
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  auto & p = finder_.params;
  auto get = [&](const std::string & key, auto def, auto & out) {
      declare_parameter_if_not_declared(node, name + "." + key, rclcpp::ParameterValue(def));
      node->get_parameter(name + "." + key, out);
    };
  double d;
  get("narrow_width", 0.75, d); p.narrow_width = static_cast<float>(d);
  get("max_probe", 0.6, d); p.max_probe = static_cast<float>(d);
  get("min_narrow_points", 2, p.min_narrow_points);
  get("approach_distance", 0.7, d); p.approach_distance = static_cast<float>(d);
  get("passage_centering", 0.0, d); p.passage_centering = static_cast<float>(d);
  get("curved_passages", false, p.curved_passages);
  get("curve_window", 0.4, d); p.curve_window = static_cast<float>(d);
  get("clearance_search", 0.2, d); p.clearance_search = static_cast<float>(d);
  get("exit_distance", 0.4, d); p.exit_distance = static_cast<float>(d);
  get("consider_footprint", false, p.consider_footprint);
  get("zone_map_lethal", 65, p.lethal);
  get("zone_map_topic", std::string("/nimblox/map"), zone_map_topic_);
  get("passages_topic", std::string("/narrow_passages"), passages_topic_);
  get("publish_markers", true, publish_markers_);
  get("markers_topic", std::string("/narrow_passages/markers"), markers_topic_);
  get("footprint_topic", std::string("local_costmap/published_footprint"), footprint_topic_);
  std::string base_frame;
  double tf_tolerance;
  get("robot_base_frame", std::string("base_link"), base_frame);
  get("transform_tolerance", 0.5, tf_tolerance);

  auto util_node = std::dynamic_pointer_cast<nav2_util::LifecycleNode>(node);
  if (util_node) {
    footprint_sub_ = std::make_shared<nav2_costmap_2d::FootprintSubscriber>(
      std::weak_ptr<nav2_util::LifecycleNode>(util_node), footprint_topic_, *tf_, base_frame,
      tf_tolerance);
  } else {
    RCLCPP_WARN(logger_, "NarrowPassageMarker: not on a nav2 lifecycle node, no footprint");
  }
  passages_pub_ = node->create_publisher<msg::NarrowPassages>(
    passages_topic_, rclcpp::QoS(1).reliable().transient_local());
  if (publish_markers_) {
    marker_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      markers_topic_, rclcpp::QoS(1).reliable().transient_local());
  }
  map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    zone_map_topic_, rclcpp::QoS(1).reliable().transient_local(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {zoneMapCallback(m);});
  RCLCPP_INFO(
    logger_, "NarrowPassageMarker '%s': narrow below %.2f m in '%s', passages on '%s'%s, "
    "footprint from '%s'", name_.c_str(), p.narrow_width, zone_map_topic_.c_str(),
    passages_topic_.c_str(), publish_markers_ ? (", markers on '" + markers_topic_ + "'").c_str() :
    "", footprint_topic_.c_str());
}

void NarrowPassageMarker::cleanup()
{
  map_sub_.reset();
  footprint_sub_.reset();
  passages_pub_.reset();
  marker_pub_.reset();
}

void NarrowPassageMarker::activate()
{
  passages_pub_->on_activate();
  if (marker_pub_) {
    marker_pub_->on_activate();
  }
}

void NarrowPassageMarker::deactivate()
{
  passages_pub_->on_deactivate();
  if (marker_pub_) {
    marker_pub_->on_deactivate();
  }
}

bool NarrowPassageMarker::smooth(nav_msgs::msg::Path & path, const rclcpp::Duration &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  path_ = std::make_shared<nav_msgs::msg::Path>(path);
  update(true);
  return true;
}

void NarrowPassageMarker::zoneMapCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map)
{
  std::lock_guard<std::mutex> lock(mutex_);
  map_ = map;
  if (path_) {
    update(false);
  }
}

std::vector<geometry_msgs::msg::Point> NarrowPassageMarker::footprint()
{
  if (footprint_sub_) {
    std::vector<geometry_msgs::msg::Point> fp;
    std_msgs::msg::Header header;
    if (footprint_sub_->getFootprintInRobotFrame(fp, header) && fp.size() >= 3) {
      footprint_ = fp;
    }
  }
  return footprint_;
}

// Without a zone map, or with a path in another frame, the passages published are empty, so the
// critic drops those of an earlier path.
void NarrowPassageMarker::update(bool new_path)
{
  msg::NarrowPassages out;
  out.header.stamp = clock_->now();
  out.plan_stamp = path_->header.stamp;
  if (map_ && path_->header.frame_id == map_->header.frame_id) {
    out.header.frame_id = map_->header.frame_id;
    out.passages = finder_.find(*path_, *map_, footprint());
    warned_frame_ = false;
  } else {
    out.header.frame_id = path_->header.frame_id;
    if (map_ && !warned_frame_) {
      RCLCPP_WARN(
        logger_, "NarrowPassageMarker: path in '%s', zone map in '%s'; no passages marked",
        path_->header.frame_id.c_str(), map_->header.frame_id.c_str());
      warned_frame_ = true;
    }
  }
  if (passages_pub_ && passages_pub_->is_activated()) {
    passages_pub_->publish(out);
  }
  if (marker_pub_ && marker_pub_->is_activated()) {
    publishMarkers(out);
  }
  if (new_path) {  // also recomputed on every new zone map; only a new path is worth a log line
    std::string list;
    for (const auto & p : out.passages) {
      char buf[200];
      std::snprintf(
        buf, sizeof(buf), "%s%.2f m, plan entry (%.2f, %.2f), free %+.3f..%+.3f, moved %+.3f m",
        list.empty() ? "; " : ", ", p.width, p.plan_x0, p.plan_y0, p.free_lo, p.free_hi, p.shift);
      list += buf;
      if (p.has_curve) {
        std::snprintf(
          buf, sizeof(buf), ", footprint clearance straight / curved: forwards %+.3f / %+.3f, "
          "reversing %+.3f / %+.3f m", p.clear_straight_forwards, p.clear_curved_forwards,
          p.clear_straight_reversing, p.clear_curved_reversing);
        list += buf;
      }
    }
    RCLCPP_INFO(
      logger_, "NarrowPassageMarker: %zu narrow passage(s) on the new global plan (%zu points)%s",
      out.passages.size(), path_->poses.size(), list.c_str());
  }
}

// Rebuilds the whole array each time: DELETEALL first, then per passage a yellow lead-in strip, a
// red strip along its line and a label with its narrowest width at its middle. The line drawn is
// the curved one where its worse direction of travel is clearer (the critic picks per cycle).
void NarrowPassageMarker::publishMarkers(const msg::NarrowPassages & passages)
{
  const std::string & frame = passages.header.frame_id;
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = frame;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(clear);
  int id = 0;
  auto marker = [&](const char * ns, int type, float r, float g, float b) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = frame;
      m.header.stamp = passages.header.stamp;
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
  for (const auto & p : passages.passages) {
    const bool curved = p.has_curve &&
      std::min(p.clear_curved_forwards, p.clear_curved_reversing) >
      std::min(p.clear_straight_forwards, p.clear_straight_reversing);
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

}  // namespace jeeves_mppi_critics

PLUGINLIB_EXPORT_CLASS(jeeves_mppi_critics::NarrowPassageMarker, nav2_core::Smoother)
