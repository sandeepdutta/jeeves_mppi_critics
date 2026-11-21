// Jeeves MPPI critic for narrow passages: doorways, gaps between furniture, corridors.
//
// The stock critics drive a narrow passage like open floor: PathAngle allows 15 deg either way,
// PathAlign / PathFollow pull towards the path at the same weight everywhere, and CostCritic only
// reacts once the footprint is already close. A diff-drive robot with a long rear overhang
// (Jeeves: +0.16 / -0.36 m) cannot fix its heading once it is in a tight spot, because any
// rotation swings the rear into an obstacle. So in narrow places it has to stay on the global
// path and keep its heading along it, from before it gets there until its rear is clear.
//
// Each cycle the critic measures, in the local costmap, the free width (lethal to lethal,
// perpendicular to the path) at each path point ahead of the robot. Where it is below
// narrow_width the path is "narrow". For trajectory points near the path there it adds a cost for
// heading off the path's direction (either direction of travel) and for lateral offset from the
// path. The weight is 1 on narrow stretches and for exit_distance after them (the overhang), and
// ramps up from 0 over approach_distance before them, so the robot lines up while it still has
// room to turn. costmap_centering (0..1) moves the target line from the global path towards the
// centre of the gap the local costmap sees, for when the global map is off.
//
// zone_map_topic (an OccupancyGrid in a fixed frame, e.g. nimblox's /nimblox/map) adds a second
// source for the width test: a side's wall is the nearer lethal cell of the local costmap and that
// map. The local costmap only holds what the sensors see now, so a jamb outside the camera's view
// (a crooked approach) is missing from it and the passage went undetected until the robot was
// almost in it; the map keeps both sides. Without the map or its transform the local costmap is
// used alone.

#ifndef JEEVES_MPPI_CRITICS__NARROW_PASSAGE_CRITIC_HPP_
#define JEEVES_MPPI_CRITICS__NARROW_PASSAGE_CRITIC_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"

#include "nav2_mppi_controller/critic_function.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "nav2_mppi_controller/models/state.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"

namespace mppi::critics
{

class NarrowPassageCritic : public CriticFunction
{
public:
  ~NarrowPassageCritic() override;
  void initialize() override;
  void score(CriticData & data) override;

protected:
  // A path point in or near a narrow stretch: the target line, its direction, and how much the
  // critic counts there.
  struct ZonePoint
  {
    float x, y;      // costmap frame
    float yaw;       // path direction
    float ramp;      // 0..1
  };

  // Free distance from (x, y) along (dx, dy) to the first lethal cell, or -1 if none within
  // max_probe_: the nearer of the local costmap and the zone map (when it is in use this cycle).
  float probe(float x, float y, float dx, float dy) const;
  float probeCostmap(float x, float y, float dx, float dy) const;
  float probeZoneMap(float x, float y, float dx, float dy) const;

  // The zone map and the transform from the local costmap's frame into its frame. Also called by
  // critic_test, which then sets fixed_zone_tf_ instead of looking it up.
  void setZoneMap(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map);
  void setZoneTransform(float x, float y, float yaw);
  // Looks up the transform for this cycle; false (local costmap only) when there is no map or
  // no transform.
  bool updateZoneTransform();

  // Fills zone_ from the path; false when nothing within lookahead_distance_ is narrow.
  bool findZone(const CriticData & data);

  // Moves target points off walls the robot on them would touch (see repair_margin).
  void repairTargets(
    std::vector<float> & tx, std::vector<float> & ty, const std::vector<float> & yaw,
    const std::vector<float> & ramp);

  // Global-plan mode: passages found once per plan in the zone map, then used every cycle.
  struct Passage
  {
    std::vector<float> x, y, yaw;  // narrow stretch of the plan, zone map frame
    float in_axis, out_axis;       // direction at its entry and exit
    float width;                   // narrowest free width
    float shift{0.0f};             // passage_centering offset applied to x / y, m (+ = left)
    float plan_x0{0.0f}, plan_y0{0.0f};  // the plan's own entry point (before centering)
    float free_lo{0.0f}, free_hi{0.0f};  // corridor free along the stretch, from the entry, m
    // The plan before the entry, up to approach_distance along it, farthest first: position,
    // smoothed direction and distance along the plan to the entry.
    std::vector<float> lead_x, lead_y, lead_yaw, lead_s;
  };
  void setGlobalPlan(nav_msgs::msg::Path::ConstSharedPtr plan);
  float probeMap(const nav_msgs::msg::OccupancyGrid & m, float x, float y, float dx, float dy) const;
  void computePassages(
    const nav_msgs::msg::Path & plan, const nav_msgs::msg::OccupancyGrid & map, bool log);
  // Fills zone_ from the nearest passage the robot is within global_activation_distance of.
  bool findGlobalZone(const CriticData & data);

  unsigned int power_{2};
  float weight_{40.0f};
  float lateral_weight_{10.0f};
  float narrow_width_{0.75f};
  float max_probe_{0.6f};
  float lookahead_distance_{1.6f};
  float approach_distance_{0.7f};
  float exit_distance_{0.4f};
  float zone_radius_{0.4f};
  float heading_tolerance_{0.05f};
  float lateral_tolerance_{0.02f};
  float costmap_centering_{0.0f};
  float passage_centering_{0.0f};
  float half_width_{0.19f};
  float repair_margin_{0.01f};
  float sweep_length_{0.36f};
  int repaired_{0};
  int min_narrow_points_{2};
  int trajectory_point_step_{4};
  float threshold_to_consider_{0.3f};

  std::string zone_map_topic_;
  int zone_map_lethal_{65};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr zone_map_sub_;
  std::mutex zone_map_mutex_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr zone_map_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr zone_map_cycle_;  // the map this cycle uses
  bool fixed_zone_tf_{false};
  float zt_x_{0.0f}, zt_y_{0.0f}, zt_c_{1.0f}, zt_s_{0.0f};     // local frame -> zone map frame

  std::string global_plan_topic_;
  float global_activation_distance_{1.6f};
  float straight_lead_in_{1.2f};
  float lead_in_blend_{0.3f};
  bool lead_in_line_yaw_{false};
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  // Debug: the passages found on each plan, as markers (publish_markers).
  bool publish_markers_{false};
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  void publishPassageMarkers(const std::string & frame);
  std::mutex plan_mutex_;
  nav_msgs::msg::Path::ConstSharedPtr plan_, plan_used_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_used_;
  std::vector<Passage> passages_;

  // Private node + thread for the subscriptions (never the controller's executor).
  rclcpp::Node::SharedPtr sub_node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr sub_exec_;
  std::thread sub_thread_;

  rclcpp::Clock::SharedPtr clock_;
  std::vector<ZonePoint> zone_;
  float min_width_{0.0f};
};

}  // namespace mppi::critics

#endif  // JEEVES_MPPI_CRITICS__NARROW_PASSAGE_CRITIC_HPP_
