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
float angleDiff(float a, float b)
{
  float d = std::fmod(a - b + static_cast<float>(M_PI), 2.0f * static_cast<float>(M_PI));
  if (d < 0.0f) {d += 2.0f * static_cast<float>(M_PI);}
  return d - static_cast<float>(M_PI);
}
}  // namespace

void NarrowPassageCritic::initialize()
{
  auto getParam = parameters_handler_->getParamGetter(name_);
  getParam(power_, "cost_power", 2);
  getParam(weight_, "cost_weight", 40.0f);
  // Per point, lateral offset counts as (offset / 0.1 m)^2 times this.
  getParam(lateral_weight_, "lateral_weight", 10.0f);
  // Free width, lethal to lethal, below which a stretch of path is a narrow passage, m.
  getParam(narrow_width_, "narrow_width", 0.75f);
  // How far to each side to look for a wall, m. Must be over narrow_width / 2.
  getParam(max_probe_, "max_probe", 0.6f);
  // How far along the path ahead of the robot to look for a passage, m.
  getParam(lookahead_distance_, "lookahead_distance", 1.6f);
  // Length of path before a narrow stretch over which the weight ramps 0 -> 1, m.
  getParam(approach_distance_, "approach_distance", 0.7f);
  // Length of path after a narrow stretch still at full weight, m: the rear overhang is still in
  // the passage after base_link leaves it.
  getParam(exit_distance_, "exit_distance", 0.4f);
  // Lateral offset from the path beyond which a point counts as off the path: worst heading,
  // lateral offset capped here, m.
  getParam(zone_radius_, "zone_radius", 0.4f);
  getParam(heading_tolerance_, "heading_tolerance", 0.05f);
  getParam(lateral_tolerance_, "lateral_tolerance", 0.02f);
  // 0: the target line is the global path. 1: the centre of the gap the local costmap sees.
  getParam(costmap_centering_, "costmap_centering", 0.0f);
  // Path-in-collision fallback: where the global path on a narrow stretch is closer than
  // half_width + repair_margin to a wall in the local costmap (the robot on it would touch), the
  // target there is the centre of the gap the local costmap sees instead, whatever
  // costmap_centering says. Localization corrections move the global path against the real
  // doorway by 5-10 cm; following it into a jamb stalled the robot for ~50 s (2026-10-25).
  getParam(half_width_, "half_width", 0.19f);
  getParam(repair_margin_, "repair_margin", 0.01f);
  // How far the robot's body reaches ahead of / behind base_link along the line, m (Jeeves: 0.16
  // front, 0.36 rear; it drives both ways, so the longer one).
  getParam(sweep_length_, "sweep_length", 0.36f);
  getParam(min_narrow_points_, "min_narrow_points", 2);
  getParam(trajectory_point_step_, "trajectory_point_step", 4);
  // Off within this distance of the goal, so the goal critics finish a goal set in a doorway.
  getParam(threshold_to_consider_, "threshold_to_consider", 0.3f);

  // OccupancyGrid in a fixed frame whose lethal cells also count as walls ("" = local costmap
  // only), and the occupancy value from which a cell is lethal.
  getParam(zone_map_topic_, "zone_map_topic", std::string(""));
  getParam(zone_map_lethal_, "zone_map_lethal", 65);

  // Passages from the global plan: nav_msgs/Path topic (e.g. /plan, in the zone map's frame) whose
  // narrow stretches are found once per plan in the zone map ("" = off; needs zone_map_topic).
  getParam(global_plan_topic_, "global_plan_topic", std::string(""));
  // Debug: publish the passages found on each global plan on /narrow_passage_critic/passages
  // (MarkerArray, zone map frame): red = narrow stretch, yellow = lead-in, text = narrowest width.
  getParam(publish_markers_, "publish_markers", false);
  // A passage takes part when the robot is within this distance of its target line, m.
  getParam(global_activation_distance_, "global_activation_distance", 1.6f);
  // Global-plan lead-in: straight on the passage's entry axis for this far before the entry, m,
  // then over lead_in_blend over to the plan's own points, which it follows for the rest of
  // approach_distance. The straight part lines the robot up where the planner's path bends right
  // at the passage; further out a straight line leaves the plan wherever it bends before the
  // passage, and the critic then pulls against the path critics (2026-10-26: 35-105 s stalls in the
  // laundry, the robot held at the doorway's entry heading 1 m early, 0.3 m off the plan).
  // straight_lead_in >= approach_distance: the whole lead-in straight.
  getParam(straight_lead_in_, "straight_lead_in", 1.2f);
  getParam(lead_in_blend_, "lead_in_blend", 0.3f);
  // Lead-in yaw from the lead-in line itself (2026-11-21): the blend mixes the plan's points and
  // the straight entry axis with one weight for the positions and the yaws, but where the plan
  // bends before the entry the blended points run in another direction than the blended yaw
  // (desk right, 11-20 12:26: the line ran -90..-122 deg where it asked for -131..-158). Every
  // move along the line then pays heading and every turn to the asked heading pays lateral, and
  // standing still at the lead-in's tail was cheapest (the robot rocked in place for 20 s).
  // true: each lead-in point's yaw is the line's own direction over +-0.15 m of it (positions
  // unchanged, so the line still arrives straight on the entry axis).
  getParam(lead_in_line_yaw_, "lead_in_line_yaw", false);
  // Global-plan passage line: 0 = the plan's own points, 1 = the middle of the passage in the zone
  // map (2026-11-09). The planner keeps the plan in the middle of the wider space before a doorway,
  // not the doorway's: at the laundry doorway its line ran at y -0.40 (-0.46 on the lead-in) while
  // the opening's centre is about -0.36, and the robot, held on that line, reached the mouth 7-10 cm
  // off centre with ~7 cm a side to spare and stalled or backed out (3 of 4 passes on 11-09).
  // costmap_centering does not apply in global-plan mode. The line goes to the middle of the
  // corridor free along the whole narrow stretch at once (the free intervals across it intersected:
  // per-point middles follow every 5 cm step of the zone map's jambs), straightened along the
  // stretch's mean axis, so the straight lead-in (laid back from the entry) and the exit line up
  // on the centre too. Fraction of the way from the plan's points: passage_centering.
  getParam(passage_centering_, "passage_centering", 0.0f);

  auto node = parent_.lock();
  clock_ = node->get_clock();
  // The subscriptions live on a private node spun by its own thread, not on the controller's node:
  // with them on controller_server, it stopped acknowledging follow_path goals (2026-10-26). The
  // node ignores the launch's global arguments (its __node remap would make it a second
  // "controller_server") and takes use_sim_time from the controller.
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
    logger_, "NarrowPassageCritic: narrow below %.2f m, approach %.2f m, exit %.2f m, weight %.1f, "
    "lateral %.1f, centering %.2f, zone map '%s', global plan '%s'", narrow_width_, approach_distance_,
    exit_distance_, weight_, lateral_weight_, costmap_centering_, zone_map_topic_.c_str(),
    global_plan_topic_.c_str());
}

NarrowPassageCritic::~NarrowPassageCritic()
{
  if (sub_exec_) {
    sub_exec_->cancel();
  }
  if (sub_thread_.joinable()) {
    sub_thread_.join();
  }
}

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
    const auto & q = t.transform.rotation;
    const float yaw = static_cast<float>(
      std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)));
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

float NarrowPassageCritic::probeZoneMap(float x, float y, float dx, float dy) const
{
  const auto & m = *zone_map_cycle_;
  const float res = m.info.resolution;
  const float ox = static_cast<float>(m.info.origin.position.x);
  const float oy = static_cast<float>(m.info.origin.position.y);
  const int w = static_cast<int>(m.info.width), h = static_cast<int>(m.info.height);
  // Into the map's frame: a rotation keeps distances, so d is the same in both frames.
  const float mx0 = zt_c_ * x - zt_s_ * y + zt_x_, my0 = zt_s_ * x + zt_c_ * y + zt_y_;
  const float mdx = zt_c_ * dx - zt_s_ * dy, mdy = zt_s_ * dx + zt_c_ * dy;
  for (float d = 0.5f * res; d <= max_probe_; d += res) {
    const int i = static_cast<int>(std::floor((mx0 + mdx * d - ox) / res));
    const int j = static_cast<int>(std::floor((my0 + mdy * d - oy) / res));
    if (i < 0 || j < 0 || i >= w || j >= h) {
      return -1.0f;
    }
    if (m.data[j * w + i] >= zone_map_lethal_) {
      return d;
    }
  }
  return -1.0f;
}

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

void NarrowPassageCritic::repairTargets(
  std::vector<float> & tx, std::vector<float> & ty, const std::vector<float> & yaw,
  const std::vector<float> & ramp)
{
  const float need = half_width_ + repair_margin_;
  const int m = static_cast<int>(tx.size());
  // Path-in-collision fallback on the whole weighted target line, lead-in and exit included (a
  // jamb corner beside the lead-in has no wall opposite, so the narrow test never sees it): where
  // the robot on the line would come closer than `need` to a lethal cell on one side, move the
  // line away from it, as far as the other side allows; with both sides too close, to the middle.
  for (int k = 0; k < m; ++k) {
    if (ramp[k] <= 0.0f) {continue;}
    const float nx = -std::sin(yaw[k]), ny = std::cos(yaw[k]);
    const float ax = std::cos(yaw[k]), ay = std::sin(yaw[k]);
    // Nearest wall each side over the robot's length: the body is up to sweep_length ahead of or
    // behind base_link (either way, it drives both directions), so a jamb corner just ahead or
    // behind the point is beside the robot when it is here.
    float left = -1.0f, right = -1.0f;
    for (float a = -sweep_length_; a <= sweep_length_ + 1e-3f; a += 0.05f) {
      const float l = probe(tx[k] + ax * a, ty[k] + ay * a, nx, ny);
      const float r = probe(tx[k] + ax * a, ty[k] + ay * a, -nx, -ny);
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
    tx[k] += nx * off;
    ty[k] += ny * off;
    ++repaired_;
  }

}

void NarrowPassageCritic::setGlobalPlan(nav_msgs::msg::Path::ConstSharedPtr plan)
{
  std::lock_guard<std::mutex> lock(plan_mutex_);
  plan_ = plan;
}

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

void NarrowPassageCritic::computePassages(
  const nav_msgs::msg::Path & plan, const nav_msgs::msg::OccupancyGrid & map, bool log)
{
  passages_.clear();
  const int n = static_cast<int>(plan.poses.size());
  if (n < 3) {
    return;
  }
  std::vector<float> px(n), py(n), yaw(n), width(n), lfree(n, -1.0f), rfree(n, -1.0f);
  std::vector<char> narrow(n, 0);
  for (int i = 0; i < n; ++i) {
    px[i] = static_cast<float>(plan.poses[i].pose.position.x);
    py[i] = static_cast<float>(plan.poses[i].pose.position.y);
  }
  for (int i = 0; i < n; ++i) {
    const int i0 = std::max(0, i - 1), i1 = std::min(n - 1, i + 1);
    yaw[i] = std::atan2(py[i1] - py[i0], px[i1] - px[i0]);
    const float nx = -std::sin(yaw[i]), ny = std::cos(yaw[i]);
    const float l = probeMap(map, px[i], py[i], nx, ny);
    const float r = probeMap(map, px[i], py[i], -nx, -ny);
    width[i] = (l >= 0.0f && r >= 0.0f) ? l + r : 1e9f;
    narrow[i] = width[i] < narrow_width_;
    lfree[i] = l;
    rfree[i] = r;
  }
  for (int k = 0; k < n; ) {
    if (!narrow[k]) {++k; continue;}
    int e = k;
    while (e < n && narrow[e]) {++e;}
    if (e - k >= min_narrow_points_) {
      Passage p;
      p.width = 1e9f;
      for (int i = k; i < e; ++i) {
        p.x.push_back(px[i]);
        p.y.push_back(py[i]);
        p.yaw.push_back(yaw[i]);
        p.width = std::min(p.width, width[i]);
      }
      // Axis at each end: mean direction over the first / last 0.2 m of the stretch.
      auto axis = [&](int from, int step) {
        float cx = 0.0f, cy = 0.0f;
        for (int i = from; i >= k && i < e &&
          std::hypot(px[i] - px[from], py[i] - py[from]) <= 0.2f; i += step)
        {
          cx += std::cos(yaw[i]);
          cy += std::sin(yaw[i]);
        }
        return std::atan2(cy, cx);
      };
      p.in_axis = axis(k, 1);
      p.out_axis = axis(e - 1, -1);
      if (passage_centering_ > 0.0f) {
        // The corridor free along the whole stretch at once (the robot's body spans it): each
        // point's free interval [o - r, o + l] across the passage, o = its offset from the entry
        // along the mean axis' normal, intersected over the stretch; the line goes to its middle.
        float cx = 0.0f, cy = 0.0f;
        for (int i = k; i < e; ++i) {cx += std::cos(yaw[i]); cy += std::sin(yaw[i]);}
        const float a = std::atan2(cy, cx), nx = -std::sin(a), ny = std::cos(a);
        float lo = -1e9f, hi = 1e9f;
        std::vector<float> o(e - k);
        for (int i = k; i < e; ++i) {
          o[i - k] = (px[i] - px[k]) * nx + (py[i] - py[k]) * ny;
          lo = std::max(lo, o[i - k] - rfree[i]);
          hi = std::min(hi, o[i - k] + lfree[i]);
        }
        p.plan_x0 = px[k];
        p.plan_y0 = py[k];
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
      // The plan before the entry, farthest first. Direction over +-0.15 m of plan: Smac's 2D
      // path steps between grid directions point to point.
      std::vector<int> lead;
      float s_acc = 0.0f;
      for (int i = k - 1; i >= 0; --i) {
        s_acc += std::hypot(px[i + 1] - px[i], py[i + 1] - py[i]);
        if (s_acc > approach_distance_) {break;}
        lead.push_back(i);
        p.lead_s.push_back(s_acc);
      }
      std::reverse(lead.begin(), lead.end());
      std::reverse(p.lead_s.begin(), p.lead_s.end());
      for (int i : lead) {
        int j0 = i, j1 = i;
        while (j0 > 0 && std::hypot(px[j0 - 1] - px[i], py[j0 - 1] - py[i]) <= 0.15f) {--j0;}
        while (j1 < k && std::hypot(px[j1 + 1] - px[i], py[j1 + 1] - py[i]) <= 0.15f) {++j1;}
        p.lead_x.push_back(px[i]);
        p.lead_y.push_back(py[i]);
        p.lead_yaw.push_back(
          j1 > j0 ? std::atan2(py[j1] - py[j0], px[j1] - px[j0]) : p.in_axis);
      }
      passages_.push_back(std::move(p));
    }
    k = e;
  }
  if (marker_pub_) {
    publishPassageMarkers(map.header.frame_id);
  }
  if (log) {  // recomputed on every new zone map too (~1 Hz); only a new plan is worth a line
    std::string shifts;
    for (const auto & p : passages_) {
      char buf[112];
      std::snprintf(buf, sizeof(buf), "%s%.2f m, plan entry (%.2f, %.2f), free %+.3f..%+.3f, moved %+.3f m",
        shifts.empty() ? "; " : ", ", p.width, p.plan_x0, p.plan_y0, p.free_lo, p.free_hi, p.shift);
      shifts += buf;
    }
    RCLCPP_INFO(
      logger_, "NarrowPassageCritic: %zu narrow passage(s) on the new global plan (%d points)%s",
      passages_.size(), n, shifts.c_str());
  }
}

void NarrowPassageCritic::publishPassageMarkers(const std::string & frame)
{
  visualization_msgs::msg::MarkerArray arr;
  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = frame;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(clear);
  const auto stamp = clock_ ? clock_->now() : rclcpp::Clock().now();
  int id = 0;
  auto line = [&](const std::vector<float> & xs, const std::vector<float> & ys, float r, float g,
      float b, float w, const char * ns) {
      if (xs.size() < 2) {return;}
      visualization_msgs::msg::Marker m;
      m.header.frame_id = frame;
      m.header.stamp = stamp;
      m.ns = ns;
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::LINE_STRIP;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.scale.x = w;
      m.color.r = r;
      m.color.g = g;
      m.color.b = b;
      m.color.a = 1.0f;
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
    line(p.lead_x, p.lead_y, 1.0f, 0.85f, 0.0f, 0.02f, "lead_in");
    line(p.x, p.y, 1.0f, 0.1f, 0.1f, 0.05f, "passage");
    visualization_msgs::msg::Marker t;
    t.header.frame_id = frame;
    t.header.stamp = stamp;
    t.ns = "width";
    t.id = id++;
    t.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    t.action = visualization_msgs::msg::Marker::ADD;
    const std::size_t mid = p.x.size() / 2;
    t.pose.position.x = p.x[mid];
    t.pose.position.y = p.y[mid];
    t.pose.position.z = 0.3;
    t.pose.orientation.w = 1.0;
    t.scale.z = 0.12;
    t.color.r = t.color.g = t.color.b = 1.0f;
    t.color.a = 1.0f;
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.2f m", p.width);
    t.text = buf;
    arr.markers.push_back(t);
  }
  marker_pub_->publish(arr);
}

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
    const bool new_plan = plan != plan_used_;
    computePassages(*plan, *zone_map_cycle_, new_plan);
    plan_used_ = plan;
    map_used_ = zone_map_cycle_;
  }
  if (passages_.empty()) {
    return false;
  }
  // Map -> costmap frame: the inverse of the local -> map transform this cycle.
  auto toLocal = [&](float mx, float my, float & lx, float & ly) {
    const float dx = mx - zt_x_, dy = my - zt_y_;
    lx = zt_c_ * dx + zt_s_ * dy;
    ly = -zt_s_ * dx + zt_c_ * dy;
  };
  const float dyaw = std::atan2(zt_s_, zt_c_);
  const float rx = static_cast<float>(data.state.pose.pose.position.x);
  const float ry = static_cast<float>(data.state.pose.pose.position.y);
  const float step = static_cast<float>(costmap_->getResolution()) * 2.0f;

  // Each passage as a target line in the costmap frame: a lead-in over approach_distance (weight
  // 0 -> 1 by distance from the entry; straight on the entry axis for straight_lead_in, the plan's
  // own points beyond, see straight_lead_in), the global path through the narrow stretch (weight
  // 1), straight on along the exit axis for exit_distance (weight 1), then one weight-0 point. The
  // passage nearest the robot that the robot is not past.
  float best_d = std::numeric_limits<float>::max();
  std::vector<float> btx, bty, byaw, bramp;
  float bwidth = 0.0f;
  for (const auto & p : passages_) {
    std::vector<float> tx, ty, yaw, ramp;
    float ex, ey, lx, ly;
    toLocal(p.x.front(), p.y.front(), ex, ey);
    const float ain = p.in_axis - dyaw, aout = p.out_axis - dyaw;
    if (straight_lead_in_ >= approach_distance_) {
      for (float d = approach_distance_; d > 1e-3f; d -= step) {
        tx.push_back(ex - std::cos(ain) * d);
        ty.push_back(ey - std::sin(ain) * d);
        yaw.push_back(ain);
        ramp.push_back(1.0f - d / approach_distance_);
      }
    } else {
      // b = 1 on the straight part, 1 -> 0 over lead_in_blend, 0 beyond (the plan's point).
      for (size_t i = 0; i < p.lead_x.size(); ++i) {
        const float d = p.lead_s[i];
        const float b = lead_in_blend_ > 1e-3f ?
          std::min(1.0f, std::max(0.0f, 1.0f - (d - straight_lead_in_) / lead_in_blend_)) :
          (d <= straight_lead_in_ ? 1.0f : 0.0f);
        toLocal(p.lead_x[i], p.lead_y[i], lx, ly);
        const float sx = ex - std::cos(ain) * d, sy = ey - std::sin(ain) * d;
        const float pyaw = p.lead_yaw[i] - dyaw;
        tx.push_back(b * sx + (1.0f - b) * lx);
        ty.push_back(b * sy + (1.0f - b) * ly);
        yaw.push_back(pyaw + b * angleDiff(ain, pyaw));
        ramp.push_back(1.0f - d / approach_distance_);
      }
    }
    const size_t n_lead = tx.size();
    for (size_t i = 0; i < p.x.size(); ++i) {
      toLocal(p.x[i], p.y[i], lx, ly);
      tx.push_back(lx);
      ty.push_back(ly);
      yaw.push_back(p.yaw[i] - dyaw);
      ramp.push_back(1.0f);
    }
    if (lead_in_line_yaw_ && straight_lead_in_ < approach_distance_) {
      // The lead-in's own direction over +-0.15 m of the line (into the passage's points too).
      const size_t n = tx.size();
      for (size_t i = 0; i < n_lead; ++i) {
        size_t j0 = i, j1 = i;
        while (j0 > 0 && std::hypot(tx[j0 - 1] - tx[i], ty[j0 - 1] - ty[i]) <= 0.15f) {--j0;}
        while (j1 + 1 < n && std::hypot(tx[j1 + 1] - tx[i], ty[j1 + 1] - ty[i]) <= 0.15f) {++j1;}
        if (j1 > j0) {yaw[i] = std::atan2(ty[j1] - ty[j0], tx[j1] - tx[j0]);}
      }
    }
    toLocal(p.x.back(), p.y.back(), lx, ly);
    for (float d = step; d <= exit_distance_ + step + 1e-3f; d += step) {
      tx.push_back(lx + std::cos(aout) * d);
      ty.push_back(ly + std::sin(aout) * d);
      yaw.push_back(aout);
      ramp.push_back(d <= exit_distance_ ? 1.0f : 0.0f);
    }
    // Distance from the robot to the line, and whether it is past the end.
    float dmin = std::numeric_limits<float>::max();
    bool past = false;
    for (size_t k = 0; k + 1 < tx.size(); ++k) {
      const float sx = tx[k + 1] - tx[k], sy = ty[k + 1] - ty[k];
      const float len2 = sx * sx + sy * sy;
      float u = len2 > 1e-9f ? ((rx - tx[k]) * sx + (ry - ty[k]) * sy) / len2 : 0.0f;
      const bool beyond_end = (k + 2 == tx.size()) && u > 1.0f;
      u = std::min(1.0f, std::max(0.0f, u));
      const float d = std::hypot(tx[k] + u * sx - rx, ty[k] + u * sy - ry);
      if (d < dmin) {dmin = d; past = beyond_end;}
    }
    if (past || dmin > global_activation_distance_ || dmin >= best_d) {
      continue;
    }
    best_d = dmin;
    btx = std::move(tx);
    bty = std::move(ty);
    byaw = std::move(yaw);
    bramp = std::move(ramp);
    bwidth = p.width;
  }
  if (btx.empty()) {
    return false;
  }
  repaired_ = 0;
  repairTargets(btx, bty, byaw, bramp);
  zone_.clear();
  for (size_t k = 0; k < btx.size(); ++k) {
    zone_.push_back({btx[k], bty[k], byaw[k], bramp[k]});
  }
  min_width_ = bwidth;
  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 2000, "NarrowPassageCritic: global-plan passage %.2f m wide, robot %.2f m "
    "from its line, %d target points moved off a wall", bwidth, best_d, repaired_);
  return true;
}

bool NarrowPassageCritic::findZone(const CriticData & data)
{
  zone_.clear();
  const auto & px = data.path.x;
  const auto & py = data.path.y;
  const int n = static_cast<int>(px.shape(0));
  if (n < 3) {
    return false;
  }

  const float rx = static_cast<float>(data.state.pose.pose.position.x);
  const float ry = static_cast<float>(data.state.pose.pose.position.y);
  int closest = 0;
  float best = std::numeric_limits<float>::max();
  for (int i = 0; i < n; ++i) {
    const float d = (px(i) - rx) * (px(i) - rx) + (py(i) - ry) * (py(i) - ry);
    if (d < best) {best = d; closest = i;}
  }

  // The window: from exit_distance behind the robot (it may be in a passage already, with its
  // rear still inside) to lookahead_distance ahead.
  int first = closest;
  for (float back = 0.0f; first > 0 && back < exit_distance_ + 0.1f; --first) {
    back += std::hypot(px(first) - px(first - 1), py(first) - py(first - 1));
  }
  int last = closest;
  for (float ahead = 0.0f; last < n - 1 && ahead < lookahead_distance_; ++last) {
    ahead += std::hypot(px(last + 1) - px(last), py(last + 1) - py(last));
  }
  const int m = last - first + 1;

  // Arc length, direction (from the neighbours: the planner's orientations are not reliable),
  // free width and the target line at each point of the window.
  std::vector<float> s(m, 0.0f), yaw(m), tx(m), ty(m);
  std::vector<char> narrow(m, 0);
  min_width_ = 0.0f;
  repaired_ = 0;
  for (int k = 0; k < m; ++k) {
    const int i = first + k;
    if (k > 0) {s[k] = s[k - 1] + std::hypot(px(i) - px(i - 1), py(i) - py(i - 1));}
    const int i0 = std::max(0, i - 1), i1 = std::min(n - 1, i + 1);
    yaw[k] = std::atan2(py(i1) - py(i0), px(i1) - px(i0));
    const float nx = -std::sin(yaw[k]), ny = std::cos(yaw[k]);
    const float left = probe(px(i), py(i), nx, ny);
    const float right = probe(px(i), py(i), -nx, -ny);
    narrow[k] = left >= 0.0f && right >= 0.0f && left + right < narrow_width_;
    const float off = narrow[k] ? costmap_centering_ * 0.5f * (left - right) : 0.0f;
    tx[k] = px(i) + nx * off;
    ty[k] = py(i) + ny * off;
    if (narrow[k]) {
      min_width_ = (min_width_ == 0.0f) ? left + right : std::min(min_width_, left + right);
    }
  }

  // Drop narrow runs shorter than min_narrow_points (a single cell of noise is not a passage).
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
    float cx = 0.0f, cy = 0.0f;
    for (int j = k; j >= 0 && j < m && narrow[j] && std::fabs(s[j] - s[k]) <= 0.2f; j += dir) {
      cx += std::cos(yaw[j]);
      cy += std::sin(yaw[j]);
    }
    return std::atan2(cy, cx);
  };

  // Weight and target per point. On a narrow stretch: weight 1, the path and its direction
  // (follow it closely). Up to exit_distance after one: weight 1, the stretch's centre line
  // carried straight on, so the overhang leaves it straight. Over approach_distance before one:
  // weight ramping 0 -> 1, the target moving from the path onto the stretch's centre line carried
  // straight back, heading along the stretch, so the robot arrives lined up even where the
  // planner's path (planned for a circle that turns in place) bends at the very entry.
  std::vector<float> ramp(m, 0.0f);
  std::vector<int> prev_narrow(m, -1), next_narrow(m, -1);
  for (int k = 0, last_seen = -1; k < m; ++k) {
    if (narrow[k]) {last_seen = k;}
    prev_narrow[k] = last_seen;
  }
  for (int k = m - 1, next_seen = -1; k >= 0; --k) {
    if (narrow[k]) {next_seen = k;}
    next_narrow[k] = next_seen;
  }
  for (int k = 0; k < m; ++k) {
    if (narrow[k]) {
      ramp[k] = 1.0f;
      continue;
    }
    const int pb = prev_narrow[k], na = next_narrow[k];
    if (pb >= 0 && s[k] - s[pb] <= exit_distance_) {
      const float axis = runAxis(pb, -1), d = s[k] - s[pb];
      ramp[k] = 1.0f;
      tx[k] = tx[pb] + std::cos(axis) * d;
      ty[k] = ty[pb] + std::sin(axis) * d;
      yaw[k] = axis;
    } else if (na >= 0 && s[na] - s[k] < approach_distance_) {
      const float axis = runAxis(na, 1), d = s[na] - s[k];
      const float r = 1.0f - d / approach_distance_;
      ramp[k] = r;
      tx[k] = (1.0f - r) * tx[k] + r * (tx[na] - std::cos(axis) * d);
      ty[k] = (1.0f - r) * ty[k] + r * (ty[na] - std::sin(axis) * d);
      yaw[k] = axis;
    }
  }

  repairTargets(tx, ty, yaw, ramp);

  // Trajectory points are projected onto the weighted part of the window plus one point either
  // side (weight 0), so where a point is along the path sets its weight and a point beyond the
  // ends lands on a weight-0 end.
  int k0 = -1, k1 = -1;
  for (int k = 0; k < m; ++k) {
    if (ramp[k] > 0.0f) {
      if (k0 < 0) {k0 = k;}
      k1 = k;
    }
  }
  if (k0 < 0) {
    return false;
  }
  for (int k = std::max(0, k0 - 1); k <= std::min(m - 1, k1 + 1); ++k) {
    zone_.push_back({tx[k], ty[k], yaw[k], ramp[k]});
  }
  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 2000, "NarrowPassageCritic: narrow path ahead, %.2f m at its narrowest, "
    "%zu points in the zone, %d path points moved off a wall", min_width_, zone_.size(), repaired_);
  return true;
}

void NarrowPassageCritic::score(CriticData & data)
{
  if (!enabled_ ||
    utils::withinPositionGoalTolerance(threshold_to_consider_, data.state.pose.pose, data.goal))
  {
    return;
  }
  updateZoneTransform();
  // Passages from the global plan in the zone map when available; otherwise (or with none near)
  // the local costmap along MPPI's path.
  if (!findGlobalZone(data) && !findZone(data)) {
    return;
  }

  const auto & tx = data.trajectories.x;
  const auto & ty = data.trajectories.y;
  const auto & tyaws = data.trajectories.yaws;
  const int batch = static_cast<int>(tx.shape(0));
  const int steps = static_cast<int>(tx.shape(1));
  const int stride = std::max(1, trajectory_point_step_);
  const float half_pi = 0.5f * static_cast<float>(M_PI);
  int counted = 0;
  for (int t = 0; t < steps; t += stride) {++counted;}

  for (int b = 0; b < batch; ++b) {
    float cost = 0.0f;
    for (int t = 0; t < steps; t += stride) {
      const float x = tx(b, t), y = ty(b, t);
      // Project onto the window's target line: the nearest point on any of its segments gives
      // the weight there, the lateral offset and the direction. No distance cut-off, so leaving
      // the line sideways is never a way out of the cost.
      float best = std::numeric_limits<float>::max(), lat = 0.0f, ramp = 0.0f, yaw = 0.0f;
      for (size_t k = 0; k + 1 < zone_.size(); ++k) {
        const ZonePoint & p0 = zone_[k];
        const ZonePoint & p1 = zone_[k + 1];
        const float sx = p1.x - p0.x, sy = p1.y - p0.y;
        const float len2 = sx * sx + sy * sy;
        float u = len2 > 1e-9f ? ((x - p0.x) * sx + (y - p0.y) * sy) / len2 : 0.0f;
        u = std::min(1.0f, std::max(0.0f, u));
        const float qx = p0.x + u * sx - x, qy = p0.y + u * sy - y;
        const float d2 = qx * qx + qy * qy;
        if (d2 < best) {
          best = d2;
          ramp = p0.ramp + u * (p1.ramp - p0.ramp);
          yaw = u < 0.5f ? p0.yaw : p1.yaw;
        }
      }
      if (ramp <= 0.0f) {
        continue;
      }
      lat = std::sqrt(best);
      float e;
      if (lat > zone_radius_) {
        e = half_pi;  // off the path altogether: the worst heading
      } else {
        // Either direction of travel lines up: the error is folded into [0, pi/2].
        e = std::fabs(angleDiff(tyaws(b, t), yaw));
        if (e > half_pi) {e = static_cast<float>(M_PI) - e;}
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
