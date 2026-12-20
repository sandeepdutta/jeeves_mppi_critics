cmake_minimum_required(VERSION 3.8)
project(jeeves_mppi_critics)

# Built the way nav2_mppi_controller is (same xtensor / xsimd definitions and flags), so the
# xtensor types in CriticData have the same layout on both sides.
add_definitions(-DXTENSOR_ENABLE_XSIMD)
add_definitions(-DXTENSOR_USE_XSIMD)

find_package(ament_cmake REQUIRED)
find_package(xsimd REQUIRED)
find_package(xtensor REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(dependencies_pkgs
  rclcpp
  rclcpp_lifecycle
  builtin_interfaces
  std_msgs
  geometry_msgs
  nav2_core
  nav2_util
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

# Narrow passages found by NarrowPassageMarker and scored by NarrowPassageCritic.
rosidl_generate_interfaces(${PROJECT_NAME}_interfaces
  "msg/NarrowPassage.msg"
  "msg/NarrowPassages.msg"
  LIBRARY_NAME ${PROJECT_NAME}
  DEPENDENCIES builtin_interfaces std_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME}_interfaces rosidl_typesupport_cpp)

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
target_link_libraries(jeeves_mppi_critics xtensor xtensor::optimize xtensor::use_xsimd
  "${cpp_typesupport_target}")
ament_target_dependencies(jeeves_mppi_critics ${dependencies_pkgs})

# NarrowPassageMarker: nav2_core::Smoother plugin that marks the narrow passages of the global path.
add_library(jeeves_narrow_passage_marker SHARED
  src/narrow_passage_finder.cpp
  src/narrow_passage_marker.cpp
)
target_include_directories(jeeves_narrow_passage_marker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(jeeves_narrow_passage_marker "${cpp_typesupport_target}")
ament_target_dependencies(jeeves_narrow_passage_marker ${dependencies_pkgs})

# Offline passage finding (text map + plans in, every number out), for tests and recorded plans.
add_executable(narrow_passage_tool src/narrow_passage_finder.cpp tools/narrow_passage_tool.cpp)
target_include_directories(narrow_passage_tool PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(narrow_passage_tool "${cpp_typesupport_target}")
ament_target_dependencies(narrow_passage_tool nav_msgs geometry_msgs)

install(TARGETS jeeves_mppi_critics jeeves_narrow_passage_marker
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/)
install(TARGETS narrow_passage_tool RUNTIME DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Offline harnesses (not installed): score a fan of constant-velocity rollouts with one critic on a
  # snapshot of the local costmap, plan and robot pose, or on synthetic cases. See docs/.
  find_package(rclcpp_lifecycle REQUIRED)
  foreach(harness critic_test heading_test damping_test speed_test)
    add_executable(${harness} test/${harness}.cpp)
    target_link_libraries(${harness} jeeves_mppi_critics jeeves_narrow_passage_marker)
    ament_target_dependencies(${harness} rclcpp_lifecycle)
  endforeach()
endif()

pluginlib_export_plugin_description_file(nav2_mppi_controller critics.xml)
pluginlib_export_plugin_description_file(nav2_core smoothers.xml)
ament_export_libraries(jeeves_mppi_critics jeeves_narrow_passage_marker)
ament_export_dependencies(rosidl_default_runtime)
ament_export_include_directories(include)
ament_export_dependencies(${dependencies_pkgs})
ament_package()
