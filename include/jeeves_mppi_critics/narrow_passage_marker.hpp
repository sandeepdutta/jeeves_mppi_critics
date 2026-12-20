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

#ifndef JEEVES_MPPI_CRITICS__NARROW_PASSAGE_MARKER_HPP_
#define JEEVES_MPPI_CRITICS__NARROW_PASSAGE_MARKER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "jeeves_mppi_critics/msg/narrow_passages.hpp"
#include "jeeves_mppi_critics/narrow_passage_finder.hpp"
#include "nav2_core/smoother.hpp"
#include "nav2_costmap_2d/footprint_subscriber.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace jeeves_mppi_critics
{

/**
 * @class jeeves_mppi_critics::NarrowPassageMarker
 * @brief Smoother plugin that leaves the path unchanged and marks its narrow passages: finds them
 * in the zone map (NarrowPassageFinder) and publishes them as NarrowPassages, plus RViz markers.
 *
 * The passages are recomputed for each new path and again for every new zone map (with the last
 * path), so a passage appears as soon as the map shows both of its sides.
 */
class NarrowPassageMarker : public nav2_core::Smoother
{
public:
  /**
   * @brief A constructor for jeeves_mppi_critics::NarrowPassageMarker
   */
  NarrowPassageMarker() = default;

  /**
   * @brief A destructor for jeeves_mppi_critics::NarrowPassageMarker
   */
  ~NarrowPassageMarker() override = default;

  /**
   * @brief Read the parameters, create the publishers and subscribe to the zone map and footprint
   *
   * @param parent [in] Node of the smoother server
   * @param name [in] Name of this plugin, the parameters' prefix
   * @param tf [in] TF buffer, for the footprint
   * @param costmap_sub [in] Unused (the zone map has its own subscription)
   * @param footprint_sub [in] Unused (the footprint comes from footprint_topic)
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub,
    std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub) override;

  /**
   * @brief Method to cleanup resources.
   */
  void cleanup() override;

  /**
   * @brief Method to activate the publishers.
   */
  void activate() override;

  /**
   * @brief Method to deactivate the publishers.
   */
  void deactivate() override;

  /**
   * @brief Mark the narrow passages of the path; the path itself is not changed
   *
   * @param path [in,out] Global path, returned unchanged (must be in the zone map's frame for
   * passages to be found)
   * @param max_time [in] Unused (finding the passages takes milliseconds)
   * @return Always true, so the BT carries on
   */
  bool smooth(nav_msgs::msg::Path & path, const rclcpp::Duration & max_time) override;

protected:
  /// New zone map: store it and, with a path known, recompute the passages
  void zoneMapCallback(nav_msgs::msg::OccupancyGrid::ConstSharedPtr map);

  /// Find and publish the passages of path_ in map_ (both held; mutex_ locked by the caller)
  void update(bool new_path);

  /// The footprint in base_link (latest one received; the last good one if none can be had now)
  std::vector<geometry_msgs::msg::Point> footprint();

  /// Markers: red line = the narrow stretch (the curved line where it is the clearer one),
  /// yellow line = lead-in, text = narrowest width
  void publishMarkers(const msg::NarrowPassages & passages);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  rclcpp::Logger logger_{rclcpp::get_logger("NarrowPassageMarker")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  NarrowPassageFinder finder_;
  std::string zone_map_topic_, passages_topic_, markers_topic_, footprint_topic_;
  bool publish_markers_{true};

  std::mutex mutex_;  ///< Guards map_, path_ and the publishing
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  nav_msgs::msg::Path::SharedPtr path_;
  std::vector<geometry_msgs::msg::Point> footprint_;
  bool warned_frame_{false};

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub_;
  rclcpp_lifecycle::LifecyclePublisher<msg::NarrowPassages>::SharedPtr passages_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace jeeves_mppi_critics

#endif  // JEEVES_MPPI_CRITICS__NARROW_PASSAGE_MARKER_HPP_
