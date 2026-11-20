cmake_minimum_required(VERSION 3.8)
project(jeeves_mppi_critics)

# Built the way nav2_mppi_controller is (same xtensor / xsimd definitions and flags), so the
# xtensor types in CriticData have the same layout on both sides.
add_definitions(-DXTENSOR_ENABLE_XSIMD)
add_definitions(-DXTENSOR_USE_XSIMD)

find_package(ament_cmake REQUIRED)
find_package(xsimd REQUIRED)
find_package(xtensor REQUIRED)

set(dependencies_pkgs
  rclcpp
  pluginlib
  nav2_costmap_2d
  nav2_mppi_controller
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
)
foreach(pkg IN LISTS dependencies_pkgs)
  find_package(${pkg} REQUIRED)
endforeach()

add_compile_options(-O3 -finline-limit=10000000 -ffp-contract=fast -ffast-math -mtune=generic)

add_library(jeeves_mppi_critics SHARED
  src/narrow_passage_critic.cpp
  src/path_heading_critic.cpp
  src/approach_speed_critic.cpp
  src/heading_damping_critic.cpp
)
target_include_directories(jeeves_mppi_critics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${xsimd_INCLUDE_DIRS})
if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
  target_compile_features(jeeves_mppi_critics PUBLIC cxx_std_20)
else()
  target_compile_options(jeeves_mppi_critics PUBLIC -fconcepts)
endif()
target_link_libraries(jeeves_mppi_critics xtensor xtensor::optimize xtensor::use_xsimd)
ament_target_dependencies(jeeves_mppi_critics ${dependencies_pkgs})

# Offline check on bag snapshots (nav2_debug/critic_test); not installed.
find_package(rclcpp_lifecycle REQUIRED)
add_executable(critic_test test/critic_test.cpp)
target_link_libraries(critic_test jeeves_mppi_critics)
ament_target_dependencies(critic_test rclcpp_lifecycle)
add_executable(heading_test test/heading_test.cpp)
target_link_libraries(heading_test jeeves_mppi_critics)
ament_target_dependencies(heading_test rclcpp_lifecycle)
add_executable(damping_test test/damping_test.cpp)
target_link_libraries(damping_test jeeves_mppi_critics)
ament_target_dependencies(damping_test rclcpp_lifecycle)
add_executable(speed_test test/speed_test.cpp)
target_link_libraries(speed_test jeeves_mppi_critics)
ament_target_dependencies(speed_test rclcpp_lifecycle)

install(TARGETS jeeves_mppi_critics
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/)

pluginlib_export_plugin_description_file(nav2_mppi_controller critics.xml)
ament_export_libraries(jeeves_mppi_critics)
ament_export_include_directories(include)
ament_export_dependencies(${dependencies_pkgs})
ament_package()
