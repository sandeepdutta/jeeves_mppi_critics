# Additional MPPI critics for Nav2

A smoother plugin that marks the narrow passages of the global plan, and four critic plugins for
the [Nav2 MPPI controller](https://github.com/ros-navigation/navigation2/tree/main/nav2_mppi_controller),
one of which drives through those passages. They target behaviors the stock critics leave open:
driving through narrow passages, keeping the heading along the path in either direction of
travel, slowing down where speed causes trouble, and damping the heading oscillation caused by
the delay between a turn command and the robot's response.

| Smoother plugin | What it does | Documentation |
|---|---|---|
| `NarrowPassageMarker` | Leaves the path unchanged; finds its passages narrower than a threshold in a persistent map and publishes them (`jeeves_mppi_critics/NarrowPassages`, plus RViz markers) for `NarrowPassageCritic` and `ApproachSpeedCritic`. Run it with a `SmoothPath` BT node after the planner. | [docs/narrow_passage_marker.md](docs/narrow_passage_marker.md) |

| Critic | What it does | Documentation |
|---|---|---|
| `NarrowPassageCritic` | Takes the narrow passages of the global plan (from `NarrowPassageMarker`) and, from before the entry until the robot's rear is clear of the exit, penalizes heading and lateral offset from a target line through the passage. | [docs/narrow_passage_critic.md](docs/narrow_passage_critic.md) |
| `PathHeadingCritic` | Penalizes the heading difference to the path's local direction at each trajectory point, in either direction of travel, so a turn starts as the path bends rather than after the robot has passed the corner. | [docs/path_heading_critic.md](docs/path_heading_critic.md) |
| `ApproachSpeedCritic` | Builds a speed limit along the path (ahead of the goal, of sharp turns, of narrow passages, and while the heading is far off the path ahead) and penalizes trajectory speed above it. | [docs/approach_speed_critic.md](docs/approach_speed_critic.md) |
| `HeadingDampingCritic` | Predicts the rotation still to come from recent turn commands (dead time and first-order lag) and penalizes turning that takes the predicted heading further from the path direction. | [docs/heading_damping_critic.md](docs/heading_damping_critic.md) |

The package also defines the messages `NarrowPassage` and `NarrowPassages` (`msg/`).

None of the critics has a forward bias: all of them treat both directions of travel alike, so
they can be used with robots that drive forwards and backwards.

## Requirements

- ROS 2 Jazzy with Nav2 1.3.x. The critics use the xtensor-based `CriticData` of that release.
- `HeadingDampingCritic` needs `open_loop: true` on the MPPI controller: it reads the last
  commanded velocity from the optimizer's state, which holds odometry otherwise.

## Building

```bash
colcon build --packages-select jeeves_mppi_critics
```

The library is built with the same xtensor / xsimd definitions and compiler flags as
`nav2_mppi_controller`, so the xtensor types in `CriticData` have the same layout on both sides.

## Using the plugins

`NarrowPassageMarker` is registered with `nav2_core` (see [smoothers.xml](smoothers.xml)) as
`jeeves_mppi_critics::NarrowPassageMarker` and goes into the smoother server's
`smoother_plugins`, with a `SmoothPath` node right after the planner in the behaviour tree (see its
page). `NarrowPassageCritic` gets its passages from it, so set the marker up first:

```yaml
smoother_server:
  ros__parameters:
    smoother_plugins: ["simple_smoother", "narrow_passage_marker"]
    narrow_passage_marker:
      plugin: "jeeves_mppi_critics::NarrowPassageMarker"
      # ... see docs/narrow_passage_marker.md
```

The critics are registered with `nav2_mppi_controller` (see [critics.xml](critics.xml)) under the
`mppi::critics` namespace, so they are added to the controller's `critics` list by name, like
the stock critics:

```yaml
controller_server:
  ros__parameters:
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                "PathAlignCritic", "PathFollowCritic", "PathAngleCritic",
                "NarrowPassageCritic", "PathHeadingCritic", "ApproachSpeedCritic",
                "HeadingDampingCritic"]
      NarrowPassageCritic:
        enabled: true
        # ... see docs/narrow_passage_critic.md
```

Each plugin's page lists its parameters with their defaults and an example configuration.

## Offline test harnesses

Built when `BUILD_TESTING` is on, not installed. Each one rolls out a fan of constant
`(vx, wz)` trajectories, scores them with one critic and prints how they rank. Parameters are
overridden on the command line as `name=value`.

| Program | Critic | Input |
|---|---|---|
| `critic_test` | `NarrowPassageCritic` | a snapshot of the local costmap, plan and robot pose (format in the source); optional zone map; the passages are found with `NarrowPassageFinder` |
| `heading_test` | `PathHeadingCritic` | a snapshot, as above |
| `speed_test` | `ApproachSpeedCritic` | a snapshot, as above |
| `damping_test` | `HeadingDampingCritic` | synthetic cases (straight path and a bend, with a history of turn commands) |

`narrow_passage_tool` (installed in `lib/jeeves_mppi_critics`) runs `NarrowPassageMarker`'s
passage finding alone on a text map and plans and prints every passage.

## Linting

The sources follow the Nav2 code style (`ament_uncrustify`, `ament_cpplint`, `ament_copyright`);
`colcon test --packages-select jeeves_mppi_critics` runs the linters.

## License

Apache License 2.0, see [LICENSE](LICENSE).
