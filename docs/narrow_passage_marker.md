# Narrow Passage Marker

`jeeves_mppi_critics::NarrowPassageMarker` is a Nav2 smoother plugin (`nav2_core::Smoother`) that
finds the stretches of a global plan narrower than `narrow_width` in an occupancy grid and
publishes them as `jeeves_mppi_critics/NarrowPassages`, with RViz markers. For each passage it
gives a line through it, its entry and exit axes, its narrowest width, the plan before it as a
lead-in and, optionally, a curved line with the footprint's clearance along both lines. The
passages are computed again for every new map.

It does not change the path: `smooth()` returns it unchanged and always succeeds.

The passage finding is the class `NarrowPassageFinder` (no ROS), which the offline
`narrow_passage_tool` also runs.

## Inputs

| Input | Where it comes from | What it is used for |
|---|---|---|
| **Global plan** | The `SmoothPath` goal, i.e. the plan just computed by the planner server | Where the robot is going: the points whose widths are measured, and the shape of the lead-in |
| **Zone map** (`zone_map_topic`) | Any `nav_msgs/OccupancyGrid` in a fixed frame published by another node: the map server's `/map`, a SLAM map, a persistent mapping layer | Wall-to-wall widths along the plan and, with `passage_centering`, the middle of each passage |
| **Footprint** (`footprint_topic`) | The local costmap's published footprint (padded, as MPPI checks it), moved into `robot_base_frame` | The longest exit hold and, with `curved_passages`, the footprint clearances |

**The marker does not build or modify the zone map.** It subscribes to the topic, keeps the latest
message and only reads it. What matters is that the map holds both sides of each passage. The local
costmap only holds what the sensors see now: on a crooked approach a jamb can be out of the
cameras' view, so a passage would be found only when the robot is almost in it. A map that keeps
both sides lets the passage be found as soon as the plan is known.

**The plan must be in the zone map's frame.** The plan is not transformed: widths are measured by
stepping sideways from each plan point directly in the zone map's grid, so both have to share one
frame (usually `map`). A plan in another frame gets an empty passage list (with one warning).

## When the passages are computed

- **For every new plan:** the `SmoothPath` BT node right after `ComputePathToPose` (or
  `ComputePathThroughPoses`) calls `smooth()`. The plan is stored.
- **For every new zone map:** the passages of the stored plan are computed again in the new map, so
  a passage appears as soon as the map shows both of its sides, without waiting for a replan.

Each time the result is published on `passages_topic` (latched), replacing the previous list; an
empty list means the plan has no passage (or there is no map yet). The markers follow on
`markers_topic`. A new plan also gives one log line listing its passages.

## How the passages are found

1. For each plan point: the direction from its neighbours (plan orientations are not used) and the
   free distance to the left and to the right, up to `max_probe`, in the zone map. A cell is a wall
   from occupancy `zone_map_lethal` up; only lethal cells count (not inflation, not unknown space),
   so widths do not depend on the inflation settings.
2. Width = left + right. A point is narrow where the width is below `narrow_width`; a point with
   no wall within `max_probe` on one side is never narrow.
3. Each run of at least `min_narrow_points` narrow points becomes a passage: its points, its
   narrowest width, and its entry and exit axes (the mean direction over its first and last 0.2 m).
4. With `passage_centering` > 0, the stretch moves towards the middle of the corridor that is free
   along the **whole** stretch at once (the free intervals across it, intersected), measured
   across the stretch's mean axis. At 1 the stretch becomes a straight line along that axis
   through the middle. Per-point middles would follow every cell step of the map's walls.
5. The plan before the entry, up to `approach_distance` along it, is kept with a smoothed direction
   (over +-0.15 m) for the critic's lead-in.
6. With `curved_passages`, a curved line and its exit are built next to the straight one and both
   are checked with the footprint (below).

```mermaid
flowchart TD
  subgraph entry["narrow_passage_marker.cpp: smooth() / zoneMapCallback()"]
    A["New plan (SmoothPath) or new zone map"]
  end
  subgraph upd["narrow_passage_marker.cpp: update()"]
    B{"Plan in the zone map frame?"}
    X["Empty list"]
    FP["Latest footprint: footprint()"]
    S["Publish NarrowPassages"]
    LG["New plan only: one log line listing its passages"]
  end
  subgraph fnd["narrow_passage_finder.cpp: find()"]
    C["Each plan point: direction from its neighbours"]
    D["Probe the zone map left and right, up to max_probe: probeMap()"]
    E["Width = left + right, one side without a wall means not narrow"]
    F{"Width below narrow_width?"}
    G["Mark the point narrow"]
    H["Not narrow"]
    I["Group consecutive narrow points into runs"]
    J{"Run has at least min_narrow_points points?"}
    K["Discard the run"]
  end
  subgraph mk["narrow_passage_finder.cpp: makePassage()"]
    L["Passage: points, narrowest width, entry and exit axes"]
    M{"passage_centering above 0?"}
    N["Shift the stretch towards the middle of its common free corridor"]
    O["Keep the plan's points"]
    P["Keep the plan before the entry, up to approach_distance, for the lead-in: localDirection()"]
    Q{"curved_passages?"}
  end
  subgraph crv["narrow_passage_finder.cpp: curvePassage()"]
    R["Curved line and its exit; exit length from exitHold()"]
    R2["Clearances of both lines, forwards and reversing: footprintClearance()"]
  end
  subgraph pm["narrow_passage_marker.cpp: publishMarkers()"]
    T["Publish the markers"]
  end
  A --> B
  B -->|no| X
  B -->|yes| FP
  FP --> C
  C --> D --> E --> F
  F -->|yes| G
  F -->|no| H
  G --> I
  H --> I
  I --> J
  J -->|no| K
  J -->|yes| L
  L --> M
  M -->|yes| N
  M -->|no| O
  N --> P
  O --> P
  P --> Q
  Q -->|yes| R --> R2 --> S
  Q -->|no| S
  X --> S
  S --> T
  T --> LG
```

### Curved line

With `passage_centering` the whole stretch moves by one offset, so its line is straight even where
the passage curves or bends in an S. With `curved_passages: true` each passage also gets a curved
line:

- **The line:** per point, the plan points within `curve_window` / 2 of arc length; their mean
  direction; their free intervals across it, intersected; the point moves `passage_centering` of
  the way to that interval's middle. Then two passes of a [1/4 1/2 1/4] smoothing (ends kept).
- **Its exit:** the plan beyond the stretch, for the longest exit hold plus 0.15 m, each point moved
  along the plan's normal by the line's offset from the plan at its last point (straight on where
  the plan ends first).
- **Headings:** the line's own direction over +-0.15 m.
- **Clearances:** for the straight line (with its exit straight on the exit axis) and the curved
  line, each over the stretch and the longest exit hold, the smallest distance between the
  footprint polygon and a lethal zone-map cell, the robot facing along the line (forwards) or
  against it (reversing); negative where a cell lies inside the footprint, capped at
  `clearance_search`.

The critic picks the line each cycle from the robot's direction of travel; see
[Curved passages](narrow_passage_critic.md#curved-passages). The longest exit hold is the
footprint's longer reach plus `exit_distance` with `consider_footprint`, else `exit_distance`:
both must be the critic's values.

## Output

`jeeves_mppi_critics/NarrowPassages` on `passages_topic` (QoS reliable, transient local):

| Field | Meaning |
|---|---|
| `header` | `frame_id`: the frame of all coordinates (the zone map's); `stamp`: when computed |
| `plan_stamp` | Stamp of the plan the passages belong to |
| `passages[]` | `jeeves_mppi_critics/NarrowPassage`, plan order |

Each `NarrowPassage` holds the straight line (`x`, `y`, `yaw`), `in_axis` / `out_axis`, the
narrowest `width`, the centering applied (`shift`, `plan_x0`, `plan_y0`, `free_lo`, `free_hi`), the
lead-in (`lead_x`, `lead_y`, `lead_yaw`, `lead_s`, farthest first) and, with `has_curve`, the curved
line (`cx`, `cy`, `cyaw`), its exit (`exit_x`, `exit_y`, `exit_yaw`, `exit_s`) and the four
clearances (`clear_straight_forwards`, ...). See `msg/NarrowPassage.msg`.

With `publish_markers`, a `visualization_msgs/MarkerArray` on `markers_topic` (zone map frame):
a red line strip per passage in namespace `passage` (the curved line where its worse direction is
clearer), a yellow one in `lead_in`, and the narrowest width as text. `ApproachSpeedCritic` can read
these (`narrow_zones_topic`) to slow down over lead-ins and passages.

## Parameters

Under `smoother_server.ros__parameters.<name>.`:

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `plugin` | string | | `jeeves_mppi_critics::NarrowPassageMarker` |
| `narrow_width` | double | `0.75` | Free width (lethal to lethal, across the plan) below which the plan is narrow, m. |
| `max_probe` | double | `0.6` | How far to each side to look for a wall, m. Must be over `narrow_width` / 2. |
| `min_narrow_points` | int | `2` | Minimum consecutive narrow plan points for a passage. |
| `approach_distance` | double | `0.7` | Plan kept before a passage for the critic's lead-in, m. Same as the critic's. |
| `passage_centering` | double | `0.0` | 0 = the line on the plan's points, 1 = the middle of the passage in the zone map. |
| `curved_passages` | bool | `false` | Also build a curved line and the clearances of both lines. |
| `curve_window` | double | `0.4` | Arc length of the stretch centred together on the curved line, m (about the robot's length). |
| `clearance_search` | double | `0.2` | Furthest clearance looked for, m; beyond it two lines count as equal. |
| `exit_distance` | double | `0.4` | As the critic's: the exit hold margin, m (sizes the curved exit). |
| `consider_footprint` | bool | `false` | As the critic's: the exit hold over the footprint's trailing reach. |
| `zone_map_topic` | string | `/nimblox/map` | Zone map (`nav_msgs/OccupancyGrid`, QoS reliable, transient local). |
| `zone_map_lethal` | int | `65` | Occupancy value (0 to 100) from which a zone map cell is a wall. |
| `passages_topic` | string | `/narrow_passages` | Output, `jeeves_mppi_critics/NarrowPassages`. |
| `publish_markers` | bool | `true` | Also publish the passages as markers. |
| `markers_topic` | string | `/narrow_passages/markers` | Marker output. |
| `footprint_topic` | string | `local_costmap/published_footprint` | Footprint (`geometry_msgs/PolygonStamped`); the latest one that can be moved into `robot_base_frame` is used. |
| `robot_base_frame` | string | `base_link` | Frame the footprint is moved into. |
| `transform_tolerance` | double | `0.5` | TF tolerance for the footprint, s. |

## Example configuration

```yaml
smoother_server:
  ros__parameters:
    smoother_plugins: ["simple_smoother", "narrow_passage_marker"]
    narrow_passage_marker:
      plugin: "jeeves_mppi_critics::NarrowPassageMarker"
      narrow_width: 0.65
      approach_distance: 1.2      # = NarrowPassageCritic's
      passage_centering: 1.0
      curved_passages: true
      consider_footprint: true    # = NarrowPassageCritic's
      exit_distance: 0.03         # = NarrowPassageCritic's
      zone_map_topic: /nimblox/map
      passages_topic: /narrow_passages
      publish_markers: true
      markers_topic: /narrow_passages/markers
      footprint_topic: local_costmap/published_footprint
```

In the behaviour tree, right after the planner, wrapped in `ForceSuccess` so that a marker problem
never fails the planning (the path is unchanged either way):

```xml
<Sequence name="PlanAndMarkPassages">
  <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"/>
  <ForceSuccess>
    <SmoothPath unsmoothed_path="{path}" smoothed_path="{path}"
                smoother_id="narrow_passage_marker" check_for_collisions="false"/>
  </ForceSuccess>
</Sequence>
```

Inside a `ReactiveSequence` (e.g. with `RemovePassedGoals` before `ComputePathThroughPoses`) put
the `SmoothPath` after the `ReactiveSequence`, not in it: a reactive sequence allows only one
child that keeps running.

## Offline tool

`narrow_passage_tool MAP.txt PLAN.txt [PLAN.txt ...] [param=value ...]` (installed in
`lib/jeeves_mppi_critics`) runs `NarrowPassageFinder` on text files and prints every number of every
passage; the source's header comment describes the formats and parameters.

## Limitations

- Only lethal cells count as walls. Unknown cells (and an OccupancyGrid's `-1`) count as free, and
  a ray that leaves the map counts as finding no wall.
- Detection uses the zone map only; walls only the local costmap sees affect the critic's target
  repair, not the detection. A passage whose one side the zone map misses is not found.
- A point with no wall within `max_probe` on one side is never narrow: a passage open on one side
  (a single wall corner) is not detected, only handled by the critic's target repair.
- Passages come only with a plan: with no `SmoothPath` in the behaviour tree there are none, and the
  critic adds no cost.
- The topics are absolute by default and therefore not namespaced.
