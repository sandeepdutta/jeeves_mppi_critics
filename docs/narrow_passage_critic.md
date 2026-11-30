# Narrow Passage Critic

`mppi::critics::NarrowPassageCritic` is a critic for the Nav2 MPPI controller
(`nav2_mppi_controller`). It keeps the robot on a target line through narrow passages (doorways,
gaps between furniture, tight corridors) and its heading along that line, from before the passage
until the robot's body has left it. Away from narrow passages it adds no cost.

## The problem

The stock critics drive a narrow passage like open floor:

- `PathAngleCritic` tolerates a sizeable heading error before it starts to count,
- `PathAlignCritic` and `PathFollowCritic` pull towards the path with the same weight everywhere,
- `CostCritic` only reacts once the footprint is already close to an obstacle.

That is fine for a round robot that rotates about its centre. A differential-drive robot whose
footprint reaches far from its rotation centre (for example a long rear overhang behind
`base_link`) cannot correct its heading once it is inside a tight gap: every rotation swings the
overhang into a wall. Such a robot has to

1. arrive at the passage already lined up with it,
2. stay on the line through it, and
3. keep the heading until the part of the body behind `base_link` is clear as well.

A further problem is the planner's path itself. A path planned for a robot that turns in place
often bends right at the entry of a passage, and a path that keeps to the middle of the wider
space before a passage is not on the passage's own centre line. A robot that follows such a path
arrives crooked or off centre, and then either stalls in front of a jamb or has to back out.
The critic fixes the approach and the passage itself. It cannot fix a plan whose bend the body
cannot follow: that needs a footprint-aware global planner (see
[Dependency on the global planner](#dependency-on-the-global-planner)).

## When to use it, and when not

Use it when:

- the robot is rectangular or otherwise elongated, with `base_link` away from the footprint's
  centre, and has to pass gaps only a little wider than itself;
- the robot stalls, oscillates or backs out at doorways with the stock critics, even though the
  global path through the doorway is collision free;
- (global-plan mode) a map in a fixed frame is available that shows both sides of the passages,
  for example the static map or a persistent mapping layer;
- the global plan is checked against the real footprint, or can be (see
  [Dependency on the global planner](#dependency-on-the-global-planner)).

It is of little use when:

- the robot is round with `base_link` at its centre: it can turn in place inside the passage, and
  `CostCritic` plus the path critics are enough;
- the passages are much wider than the robot (raise `narrow_width` and the critic is active
  almost everywhere, which only stiffens path following);
- the controller must be free to leave the path through a passage to avoid dynamic obstacles:
  inside a passage this critic deliberately dominates the path critics.

The heading term accepts either direction of travel, so the critic works for robots that drive
both ways. It does not prefer one direction; combine it with `PreferForwardCritic` if that is
wanted.

## How it works

Each cycle the critic builds a **target line**: a polyline of points, each with a position, a
target heading and a weight (`ramp`, 0 to 1). Every evaluated trajectory point is projected onto
that line and pays for its heading error and its lateral offset, scaled by the weight at its
projection. The line consists of

- a **lead-in** over `approach_distance` before the passage, with the weight ramping from 0 to 1,
  laid straight on the passage's entry axis so that the robot lines up while it still has room to
  turn;
- the **passage** itself (the narrow stretch of the path), weight 1;
- an **exit** laid straight on the passage's exit axis for the *exit hold*, weight 1, so that the
  part of the robot trailing `base_link` leaves the passage straight; then one point of weight 0.
  The hold is `exit_distance`, or with `consider_footprint` the footprint's reach behind
  `base_link` in the current direction of travel plus `exit_distance` (see
  [Exit hold](#exit-hold)).

A stretch of path is *narrow* where its free width, measured from lethal cell to lethal cell
perpendicular to the path, is below `narrow_width`, for at least `min_narrow_points` consecutive
path points. Only lethal cells count as walls (not inflation and not unknown space), so the width
does not depend on the inflation settings.

The target line comes from one of two sources.

### Global-plan mode (zone map + global plan)

Enabled when both `zone_map_topic` and `global_plan_topic` are set. The critic then works with
three inputs:

| Input | Where it comes from | What the critic uses it for |
|---|---|---|
| **Zone map** (`zone_map_topic`) | Any `nav_msgs/OccupancyGrid` in a fixed frame that another node publishes, for example the map server's `/map`, a SLAM map, or the output of a persistent mapping layer | Finding the passages along the plan (wall-to-wall widths) and, with `passage_centering`, the middle of each passage |
| **Global plan** (`global_plan_topic`) | The planner server's `plan` topic (`nav_msgs/Path`) | Where the robot is going: the points whose widths are measured, and the shape of the lead-in |
| **Local costmap** | MPPI's own costmap | Moving target points off walls the sensors see now (target repair), and the fallback mode when global-plan mode does not apply |

**The critic does not build or modify the zone map.** It subscribes to the topic, keeps the
latest message, and only reads it. The zone map can be the same map the global planner uses, but
it does not have to be. What matters is that it holds both sides of each passage. The local
costmap only holds what the sensors see now: on a crooked approach a jamb can be out of the
cameras' view, so the passage would be detected only when the robot is almost in it. A map that
keeps both sides lets the critic find the passage as soon as the plan is known.

**The plan must be in the zone map's frame.** The critic does not transform the plan: it measures
widths by stepping sideways from each plan point directly in the zone map's grid, so both have to
share one frame (usually `map`). Only the result, the target line, is transformed into the local
costmap's frame each cycle, using TF.

Passages are found **once per plan** (and again when a new zone map arrives), in the zone map only:

1. For each plan point: the direction from its neighbours (plan orientations are not used) and
   the free distance to the left and to the right, up to `max_probe`, in the zone map. A cell is a
   wall from occupancy `zone_map_lethal` up.
2. Width = left + right. A point is narrow where the width is below `narrow_width`; a point with
   no wall within `max_probe` on one side is never narrow.
3. Each run of at least `min_narrow_points` narrow points becomes a passage: its points, its
   narrowest width, and its entry and exit axes (the mean direction over its first and last 0.2 m).
4. With `passage_centering` > 0, the stretch moves towards the middle of the corridor that is free
   along the **whole** stretch at once (the free intervals across it, intersected), measured
   across the stretch's mean axis. At 1 the stretch becomes a straight line along that axis
   through the middle. Per-point middles would follow every cell step of the map's walls.
5. The plan before the entry, up to `approach_distance` along it, is kept with a smoothed
   direction (over +-0.15 m) for the lead-in.
6. With `curved_passages`, a curved line and its exit are built next to the straight one and both
   are checked with the footprint (see [Curved passages](#curved-passages)).

```mermaid
flowchart TD
  A["New global plan or new zone map"] --> B{"Plan in the zone map frame?"}
  B -->|no| X["Global-plan mode skipped this cycle"]
  B -->|yes| C["Each plan point: direction from its neighbours"]
  C --> D["Probe the zone map left and right, up to max_probe"]
  D --> E["Width = left + right, one side without a wall means not narrow"]
  E --> F{"Width below narrow_width?"}
  F -->|yes| G["Mark the point narrow"]
  F -->|no| H["Not narrow"]
  G --> I["Group consecutive narrow points into runs"]
  H --> I
  I --> J{"Run has at least min_narrow_points points?"}
  J -->|no| K["Discard the run"]
  J -->|yes| L["Passage: points, narrowest width, entry and exit axes"]
  L --> M{"passage_centering above 0?"}
  M -->|yes| N["Shift the stretch towards the middle of its common free corridor"]
  M -->|no| O["Keep the plan's points"]
  N --> P["Store the plan before the entry, up to approach_distance, for the lead-in"]
  O --> P
  P --> Q["Publish markers if enabled, log the passages of a new plan"]
```

**Every cycle**, each passage is turned into a target line in the local costmap's frame:

- **Lead-in.** If `straight_lead_in` >= `approach_distance` (the default), the whole lead-in is a
  straight line on the entry axis. Otherwise it is straight for the last `straight_lead_in` before
  the entry and blends over `lead_in_blend` into the plan's own points further out: with $s$ the
  distance along the plan to the entry,
  $b = \mathrm{clamp}\left(1 - \frac{s - s_\mathrm{straight}}{s_\mathrm{blend}}, 0, 1\right)$,
  the point is $p = b\,p_\mathrm{straight} + (1 - b)\,p_\mathrm{plan}$ and the target yaw moves
  from the plan's direction to the entry axis by the same $b$. The weight is $1 - s / s_\mathrm{approach}$
  ($s_\mathrm{straight}$ = `straight_lead_in`, $s_\mathrm{blend}$ = `lead_in_blend`,
  $s_\mathrm{approach}$ = `approach_distance`).
- Optionally (`lead_in_line_yaw`), the lead-in's target yaw is replaced by the line's own
  direction over +-0.15 m (see [Tuning notes](#tuning-notes)).
- **Passage** points at weight 1, **exit** points straight on the exit axis at weight 1 for the
  exit hold, then one point at weight 0. With `curved_passages`, where the curved line is the
  clearer one for the robot's direction of travel, the passage points are the curved line's and
  the exit follows its continuation along the plan instead.

![Target line in global-plan mode. Top, with the defaults: the whole lead-in lies straight on the
passage's entry axis, off the plan where the plan bends before the entry. Bottom, with
straight_lead_in shorter than approach_distance: the lead-in is straight for straight_lead_in,
blends into the plan's points over lead_in_blend, and follows the plan beyond. The line's colour
is its weight, ramping from 0 at the far end of the lead-in to 1 at the entry, 1 through the
passage and the exit, and 0 at the last point; the arrows are the target
headings.](images/narrow_passage_target_line.svg)

*The target line in global-plan mode, computed with the critic's own formulas
([images/make_target_line_figure.py](images/make_target_line_figure.py)). Top: the defaults,
where the whole lead-in lies straight on the entry axis. Bottom: a shorter `straight_lead_in`,
where the lead-in blends from the plan's points onto the entry axis. Colour is the weight; arrows
are the target headings.*

The critic uses the passage whose line is nearest to the robot, provided the robot is within
`global_activation_distance` of it and not past its end. The target repair (below) runs on that
line, and the result is scored. If no passage applies, the critic falls back to local-costmap mode.

### Local-costmap mode (fallback)

Used when global-plan mode is not configured, when there is no zone map or no transform to it,
when the plan is in another frame, or when no passage of the plan is near. It works on MPPI's
pruned path in the local costmap's frame, every cycle:

1. A window of the path from the exit hold (+ 0.1 m) behind the point closest to the robot (the
   robot may already be inside a passage) to `lookahead_distance` ahead of it.
2. For each point: arc length, direction, free width (the nearer wall of the local costmap and, if
   available, the zone map), narrow flag, and the target point; on narrow points the target moves
   by `costmap_centering` towards the centre of the gap the local costmap sees.
3. Narrow runs shorter than `min_narrow_points` are dropped (one noisy cell is not a passage).
4. Weights and targets: 1 on narrow points; 1 for the exit hold after a run, on the run's exit
   axis carried straight on; over `approach_distance` before a run, a weight $r$ ramping from 0
   to 1, with the target moving from the path onto the run's entry axis carried straight back
   (blended by $r$) and the target yaw along the entry axis.
5. Target repair, then the weighted part of the window plus one weight-0 point at either end
   becomes the target line.

### Target repair (both modes)

Localization corrections can move the global path against the real passage by several
centimetres; following the plan's offset line into a jamb can stall the robot. So wherever the
robot on the target line would come closer than `half_width + repair_margin` to a lethal cell
(checked over `sweep_length` ahead of and behind the point, because the body reaches that far
along the line), the line there moves away from that wall, as far as the other side allows. With
both sides too close it moves to the middle if the robot fits at all, otherwise it is left as it
is (then the passage is too narrow for the robot, and collision avoidance is `CostCritic`'s job).
The repair covers the whole weighted line, lead-in and exit included: a wall corner beside the
lead-in has no wall opposite, so the narrow test alone never sees it.

### Per-cycle scoring

```mermaid
flowchart TD
  S["score called"] --> A{"Enabled and farther from the goal than threshold_to_consider?"}
  A -->|no| Z["No cost added"]
  A -->|yes| B["Take this cycle's zone map, look up the costmap frame to map transform"]
  B --> C{"Global-plan mode: a passage near the robot and not passed?"}
  C -->|yes| D["Target line: lead-in, passage and exit with ramped weights"]
  C -->|no| E{"Local-costmap mode: narrow stretch within lookahead_distance?"}
  E -->|no| Z
  E -->|yes| F["Target line from the pruned path and local costmap widths"]
  D --> G["Repair target points too close to a wall"]
  F --> G
  G --> H["Each trajectory, every trajectory_point_step-th point"]
  H --> I["Project onto the target line: weight, lateral offset, target heading"]
  I --> J{"Weight above 0?"}
  J -->|no| K["Point not counted"]
  J -->|yes| L["Heading error folded for both directions, pi/2 beyond zone_radius"]
  L --> M["Subtract the tolerances, add the weighted heading and lateral terms"]
  M --> N["Average over the evaluated points, add to the trajectory's cost"]
  K --> N
```

### Cost

For trajectory $k$ with the evaluated points $t \in T$ (every `trajectory_point_step`-th point,
$N = |T|$): let $d_t$ be the distance from the point to the target line, $w_t$ the line's weight
at the projection (interpolated between the segment's ends), $\psi_t$ the target heading (of the
segment's nearer end) and $\theta_t$ the trajectory's heading. Then

```math
e_t =
\begin{cases}
\pi/2 & d_t > r \\
\min\left(|\Delta_t|,\ \pi - |\Delta_t|\right) & \text{otherwise},
\quad \Delta_t = \mathrm{wrap}(\theta_t - \psi_t)
\end{cases}
```

```math
C_k = \frac{1}{N} \sum_{t \in T,\ w_t > 0} w_t \left[
W_h \max(0,\ e_t - \epsilon_h)^{p}
+ W_l \left(\frac{\max(0,\ \min(d_t, r) - \epsilon_l)}{0.1\ \mathrm{m}}\right)^{2}
\right]
```

with $W_h$ = `cost_weight`, $p$ = `cost_power`, $W_l$ = `lateral_weight`, $r$ = `zone_radius`,
$\epsilon_h$ = `heading_tolerance` and $\epsilon_l$ = `lateral_tolerance`. Folding the heading
error into $[0, \pi/2]$ makes driving through backwards as good as forwards. There is no distance
cut-off: a point beyond `zone_radius` is charged the worst heading and the capped lateral offset,
so leaving the line sideways is never a way out of the cost. Note that, unlike most stock critics,
`cost_power` applies to the heading error only, not to the weighted sum.

## Parameters

All parameters are read once, in `initialize()`, under `<controller>.NarrowPassageCritic.`.

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `enabled` | bool | `true` | Enable the critic (common to all critics). |
| `cost_power` | int | `2` | Power of the heading error. |
| `cost_weight` | double | `40.0` | Weight of the heading term, per rad^`cost_power`. |
| `lateral_weight` | double | `10.0` | Weight of the lateral term, per (offset / 0.1 m)^2. At the defaults a 0.1 m offset costs as much as a 0.5 rad heading error. |
| `narrow_width` | double | `0.75` | Free width (lethal to lethal, across the path) below which the path is narrow, m. |
| `max_probe` | double | `0.6` | How far to each side to look for a wall, m. Must be over `narrow_width` / 2. |
| `lookahead_distance` | double | `1.6` | Local-costmap mode: path searched ahead of the robot for a passage, m. |
| `approach_distance` | double | `0.7` | Lead-in length before a passage over which the weight ramps 0 to 1, m. |
| `exit_distance` | double | `0.4` | Length after a passage still at full weight, m. At least the footprint's reach behind `base_link`. With `consider_footprint`, the margin added to that reach instead. |
| `consider_footprint` | bool | `false` | Size the exit hold each cycle from the footprint and the direction of travel (see [Exit hold](#exit-hold)). |
| `zone_radius` | double | `0.4` | Lateral offset beyond which a point counts as off the line (worst heading, lateral offset capped), m. |
| `heading_tolerance` | double | `0.05` | Heading error not charged, rad. |
| `lateral_tolerance` | double | `0.02` | Lateral offset not charged, m. |
| `costmap_centering` | double | `0.0` | Local-costmap mode: 0 = target line on the path, 1 = centre of the gap in the local costmap. |
| `passage_centering` | double | `0.0` | Global-plan mode: 0 = target line on the plan's points, 1 = middle of the passage in the zone map. |
| `curved_passages` | bool | `false` | Global-plan mode: also build a curved line through each passage and use whichever line keeps the footprint further from the walls (see [Curved passages](#curved-passages)). |
| `curve_window` | double | `0.4` | Arc length of the stretch centred together on the curved line, m (about the robot's length). |
| `clearance_search` | double | `0.2` | Clearance beyond this counts as this much when the two lines are compared, m. |
| `half_width` | double | `0.19` | Half the robot's width plus any footprint padding, m (target repair). |
| `repair_margin` | double | `0.01` | Extra clearance on top of `half_width` for the target repair, m. |
| `sweep_length` | double | `0.36` | Reach of the body ahead of / behind `base_link` along the line (the longer of the two), m. |
| `min_narrow_points` | int | `2` | Minimum consecutive narrow path points for a passage. |
| `trajectory_point_step` | int | `4` | Evaluate every n-th trajectory point. |
| `threshold_to_consider` | double | `0.3` | Distance to the goal within which the critic is off, m, so the goal critics can finish a goal inside a passage. |
| `zone_map_topic` | string | `""` | Topic of an existing `nav_msgs/OccupancyGrid` in a fixed frame, published by another node (e.g. `/map`); the critic only reads it. Used to find passages along the plan; its lethal cells also count as walls in the local-costmap mode (QoS reliable, transient local). `""` = local costmap only. |
| `zone_map_lethal` | int | `65` | Occupancy value (0 to 100) from which a zone map cell is a wall. |
| `global_plan_topic` | string | `""` | `nav_msgs/Path` in the zone map's frame for global-plan mode (QoS reliable, volatile). `""` = off; needs `zone_map_topic`. |
| `global_activation_distance` | double | `1.6` | Global-plan mode: a passage is used when the robot is within this distance of its target line, m. |
| `straight_lead_in` | double | `1.2` | Global-plan mode: length of the lead-in laid straight on the entry axis, m. At or above `approach_distance` the whole lead-in is straight. |
| `lead_in_blend` | double | `0.3` | Global-plan mode: length over which the straight lead-in blends into the plan's points, m. |
| `lead_in_line_yaw` | bool | `false` | Global-plan mode: take the lead-in's target yaw from the lead-in line's own direction instead of the blended yaw. Only with `straight_lead_in` < `approach_distance`. |
| `lead_in_max_offset` | double | `0.0` | Global-plan mode: furthest a lead-in point may lie from the plan's own point at the same distance before the entry, m; the straight share is reduced to keep it within (0 = no cap). Only with `straight_lead_in` < `approach_distance`. |
| `lead_in_weight_from_robot` | bool | `false` | Cap each lead-in point's weight at the weight where the robot is, so driving on along the lead-in costs no more than waiting. |
| `publish_markers` | bool | `false` | Debug: publish the passages of each plan on `/narrow_passage_critic/passages` (`visualization_msgs/MarkerArray`, zone map frame; red = narrow stretch, yellow = lead-in, text = narrowest width). Needs `global_plan_topic`. |

## Example configuration

```yaml
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                "PathAlignCritic", "PathFollowCritic", "PathAngleCritic",
                "NarrowPassageCritic"]
      NarrowPassageCritic:
        enabled: true
        cost_power: 2
        cost_weight: 40.0
        lateral_weight: 10.0
        narrow_width: 0.75
        max_probe: 0.6
        lookahead_distance: 1.6
        approach_distance: 0.7
        exit_distance: 0.4
        consider_footprint: false
        zone_radius: 0.4
        heading_tolerance: 0.05
        lateral_tolerance: 0.02
        costmap_centering: 0.0
        passage_centering: 0.0
        curved_passages: false
        curve_window: 0.4
        clearance_search: 0.2
        half_width: 0.19
        repair_margin: 0.01
        sweep_length: 0.36
        min_narrow_points: 2
        trajectory_point_step: 4
        threshold_to_consider: 0.3
        # Global-plan mode: passages found once per plan in a map in a fixed frame. Both topics
        # must be in the same frame, e.g. the map server's map and the planner server's plan.
        # Leave both "" for local-costmap mode only.
        zone_map_topic: "/map"
        zone_map_lethal: 65
        global_plan_topic: "/plan"
        global_activation_distance: 1.6
        straight_lead_in: 1.2
        lead_in_blend: 0.3
        lead_in_line_yaw: false
        lead_in_max_offset: 0.0
        lead_in_weight_from_robot: false
        publish_markers: false
```

`zone_map_topic` can name any occupancy grid in a fixed frame that keeps both sides of the
passages (see [Global-plan mode](#global-plan-mode-zone-map--global-plan) for what it is used for);
the critic only subscribes to it. The subscriptions (and the marker publisher) live on a private node, named after the controller node with the suffix
`_narrow_passage`, that is spun by its own thread; the controller's node and executor are not
touched. That node ignores the process's global arguments (so a `__node` remap does not give it
the controller's name) and takes `use_sim_time` from the controller.

## Exit hold

After a passage the target line runs straight on along the exit axis at full weight, so that the
part of the body behind `base_link` is out of the passage before the robot turns. Which part that
is depends on the direction of travel: driving forwards the rear trails, reversing the front does.
For a robot whose `base_link` is far from the middle of its footprint the two differ a lot (0.36 m
rear and 0.10 m front above), and a fixed `exit_distance` sized for the rear keeps a reversing
robot straight well after its body has left the passage. Where the plan turns right after the
passage, the hold then pulls against the path critics (`PathAngleCritic` turning into the bend)
and the robot can stall at the exit until a new plan drops the passage.

With `consider_footprint: true` the hold is computed every cycle:

```mermaid
flowchart TD
    A[Footprint from the local costmap<br/>padded, base_link frame] --> B[rear = reach behind base_link<br/>front = reach ahead of it]
    C[Robot heading vs MPPI path direction<br/>at the closest path point] --> D{angle}
    D -- "< 70 deg: forwards" --> E[trailing = rear]
    D -- "> 110 deg: reversing" --> F[trailing = front]
    D -- "70-110 deg: across the path" --> G[trailing = longer of the two]
    B --> E & F & G
    E & F & G --> H[hold = trailing + exit_distance]
```

The direction comes from the heading, not the velocity, so it is also right when the robot has
stopped, and the band around 90 degrees keeps the hold from switching back and forth while the robot
turns in place. The footprint is read every cycle, so a footprint that changes at run time (for
example with an arm) is followed. Without a footprint (no costmap) the hold is `exit_distance`.
The same hold sets how far behind the robot the local-costmap window starts. The log lines report
the hold in use.

With the rear reach plus a margin equal to the old fixed value, driving forwards is unchanged; only
reversing exits get shorter. In the offline harness, on a scene with a 0.60 m stretch followed by
a turn (robot reversing, footprint 0.37 m rear and 0.11 m front, margin 0.03 m), turning towards
the plan at 0.15 m/s cost 0.2 / 1.5 / 4.3 for 0.15 / 0.30 / 0.45 rad/s instead of 5.8 / 29 / 70
with `exit_distance` 0.4, and the same scene driven forwards gave identical results.

## Curved passages

With `passage_centering` the whole narrow stretch moves by one offset across its mean axis, so the
line through it is straight even where the passage curves or bends in an S, and the exit hold then
carries it on straight along the exit axis while the plan turns. In a curved passage that holds
the body against one side, and where the plan turns just after the passage the straight exit can
put the trailing corner into the wall.

With `curved_passages: true` each passage also gets a curved line, and the critic uses whichever of
the two keeps the footprint further from the walls:

```mermaid
flowchart TD
    A[Passage: straight line from passage_centering] --> B[Curved line: per point, the corridor free<br/>over curve_window of the stretch, across that window's own axis;<br/>passage_centering of the way to its middle; smoothed]
    B --> C[Curved exit: the plan beyond the stretch,<br/>keeping the line's last offset from the plan]
    A --> D[Straight exit: on along the exit axis]
    C --> E[Footprint clearance to the zone map over the stretch<br/>and the longest exit hold, forwards and reversing]
    D --> E
    E --> F{Each cycle: direction of travel<br/>from the robot's heading}
    F -- forwards / reversing --> G[Line clearer in that direction]
    F -- across the path --> H[Line whose worse direction is clearer]
    G & H --> I[Target line; a tie keeps the straight line]
```

- The clearance is the smallest distance between the footprint polygon and a lethal zone-map cell
  over every point of the line, the robot facing along the line's direction (forwards) or against
  it (reversing), negative where a cell lies inside the footprint, capped at `clearance_search`.
- On the curved line the target headings are the line's own direction over +-0.15 m; on the
  straight line they stay the plan's.
- The direction of travel is the one the [exit hold](#exit-hold) uses (heading against MPPI's
  path), so it is available whether or not `consider_footprint` is set.
- A straight passage gives the same line both ways, so the straight one is kept; the option only
  changes passages where curving buys clearance.
- The markers show the line in use for the direction of travel when the passages were computed.
- The log line of a new plan lists both lines' clearances per passage, and the per-cycle line says
  when the curved line is in use.

In the offline harness on 42 snapshots with passages (doorways, a curved corridor, gaps between
furniture), the option off gave output identical to the critic without it. With it on, the curved
line was used where it was clearer, for example +0.081 m against +0.045 m in a corridor with a turn
right after it, and +0.029 m against +0.005 m reversing through a doorway whose plan bends at the exit.
No target line came closer to a wall than with the straight line.

## Tuning notes

Change one parameter at a time and check the result offline first where possible (see
[Offline harness](#offline-harness)).

- **Geometry first.** Set `half_width` to half the robot's width plus the footprint padding that
  the controller's collision check uses, `sweep_length` to the footprint's longest reach ahead of
  or behind `base_link`, and `exit_distance` to at least the reach behind `base_link`. For example,
  a robot 0.38 m wide with `base_link` 0.16 m from its front edge and 0.36 m from its rear edge:
  `half_width` 0.19 (plus padding), `sweep_length` 0.36, `exit_distance` 0.4. For a robot that
  drives both ways, use `consider_footprint` with `exit_distance` as a small margin instead.
- **`narrow_width`.** Set it to the width below which the robot can no longer turn freely. If it is
  too large the critic is active over much of the driving, also in rooms where it only stiffens
  path following; check how often the log reports a narrow path.
- **`cost_weight`** sets how hard the critic holds the heading against the path critics. If the
  robot still turns crooked inside the lead-in where the planner's path bends at the entry, raise
  it; the critic should clearly outweigh `PathFollowCritic` and `PathAngleCritic` there.
- **`lateral_weight`** holds the robot on the line. Too low and the robot drifts towards a jamb;
  too high, combined with the delay between command and motion, and it starts to oscillate around
  the line (frequent reversals of the turn command). Raise it in small steps.
- **`approach_distance`** must be long enough to correct the expected lateral offset at the start
  of the lead-in: if it is too short, the weight rises too late for the robot to move sideways
  before the entry.
- **Lead-in shape (global-plan mode).** The default lead-in is straight over its whole length. A
  long straight lead-in leaves the plan wherever the plan bends before the passage; the critic then
  pulls against the path critics, holding the robot at the entry heading too early and off the
  plan, which can stall it. Then set `straight_lead_in` to about the robot's length and keep
  `approach_distance` longer, so that only the last part is straight and the rest follows the plan.
- **`lead_in_line_yaw`** (off by default). With a blended lead-in, where the plan bends before the
  entry, the blended points can run in a different direction from the blended target yaw. Then
  every move along the line pays heading cost and every turn towards the asked heading pays lateral
  cost, and standing still at the lead-in's tail can become the cheapest choice. With
  `lead_in_line_yaw: true` the target yaw is the line's own direction, which removed such stalls in
  tests; but it can make tight passages reached through a bend worse, because the blended yaw
  pre-rotates the robot before the corner and the line's own direction does not. Test it on the
  passages that matter before enabling it.
- **Centering.** If the zone map or the plan is offset from what the sensors see, try
  `costmap_centering` (local-costmap mode) or `passage_centering` (global-plan mode). Planners tend
  to keep the path in the middle of the wider space before a passage rather than in the passage's
  own middle; `passage_centering: 1.0` moves the line to the passage's middle in the zone map.
- **`threshold_to_consider`** switches the critic off near the goal so that `GoalCritic` and
  `GoalAngleCritic` can finish a goal set inside a passage.
- **`publish_markers: true`** shows the detected passages in RViz (add a MarkerArray display on
  `/narrow_passage_critic/passages`).

## Interaction with the stock critics

- **CostCritic** remains responsible for collision avoidance; keep it. This critic does not look
  at the footprint cost of trajectories, only at their distance and heading relative to the target
  line. The target repair moves the line out of a wall's reach, but it does not guarantee a
  collision-free line.
- **PathAlignCritic / PathFollowCritic** pull towards the planner's path. Where that path bends at
  a passage entry, they pull against the straight lead-in; inside a passage this critic should
  dominate them (see `cost_weight`). Outside passages they act as usual.
- **PathAngleCritic** uses a wide angular tolerance; inside passages this critic's tighter heading
  term takes over. If `PathAngleCritic` is used in a forward-preference mode, it will still pull
  towards facing forwards, while this critic accepts either direction.
- **GoalCritic / GoalAngleCritic** take over within `threshold_to_consider` of the goal.

## Dependency on the global planner

The critic works on the global plan; it never changes it. The plan decides:
- where passages are looked for (widths are measured from the plan's points);
- the shape of the lead-in beyond `straight_lead_in`;
- the target yaws on the straight line;
- with `curved_passages`, where the curved exit goes.

Beyond the exit hold, MPPI follows the plan with the path critics. So the critic needs a plan
along which the robot's **footprint**, not only its centre, stays clear of the walls. A planner for
a round or point robot does not guarantee that.

**Why a point-robot plan breaks it.** Planners such as `SmacPlanner2D` or NavFn plan for the robot's
centre with a radius. To them, turning early is just a shorter path, so the plan often bends right at
the end of a passage. Take a robot whose `base_link` is near the front, with a long body behind it.
When `base_link` reaches that bend, the rear is still inside the passage, and turning there swings it
into the side. Then:

- **Exit hold vs path critics:** the exit hold asks for the passage axis, while `PathAlignCritic`,
  `PathFollowCritic` and `PathAngleCritic` ask for the bend.
- **`CostCritic` rejects both:** every rollout that turns enough to satisfy the path critics puts the
  rear into the wall.
- **Result:** no rollout satisfies everything, so the robot rocks between the two or stalls at the
  exit until a new plan happens to bend later.
- **Target repair doesn't help:** it moves the line sideways, away from a wall. It cannot move a
  bend along the path, and inside a passage there is no room to move sideways.

**Tuning the critics is not the fix.** On the robot this critic was developed on (`base_link` 0.11 m behind
the front and 0.37 m ahead of the rear, 0.42 m wide padded), the plan through a 0.52 m gap between
furniture bent at the exit. That bend overlapped the footprint by up to 4.4 cm, and the robot rocked
in place for 15 s until the next replan. In a closed-loop simulation of that drive:
- doubling this critic's `cost_weight` (120 → 240), widening `PathAngleCritic`'s `max_angle_to_furthest` (0.26 → 0.50 rad), or
  lengthening `exit_distance` (0.03 → 0.20 m) each left 0 of 4 runs through on the first plan;
- the same plan with the bend moved past the exit got 4 of 4 through, and the gap took 7 s instead
  of 20 s.

**What to use.** Use a global planner that checks the plan against the real footprint, turned along
the path (turned by π where the robot reverses). On that robot, `GridBased` is the
**footprint repair planner** (`jeeves_navigation/jeeves_footprint_repair_planner`). It wraps
`SmacPlanner2D` and replaces stretches below a clearance with the smallest smooth curve along which
the footprint clears, so the bend moves past the exit.
- **How the critic gets it:** the repaired plan is what planner_server publishes on `plan`. That is
  this critic's `global_plan_topic`, so the critic, MPPI's path critics and the behaviour tree all
  see the same path.
- **Checking against the zone map:** the repair checks the plan against the planner's map. Use the
  same map as `zone_map_topic`, so the critic's passages and clearances and the repaired plan agree.
- **Without such a planner:** the critic still works, but expect stalls or rocking at passage exits
  where the plan turns early. The symptom is the robot turning back and forth at the exit, with
  `CostCritic` high on both sides.

There is no code dependency: the critic runs with any planner. The dependency is that its
assumptions about the plan hold.

## Limitations

- Only lethal cells count as walls. Unknown cells (and an OccupancyGrid's `-1`) count as free, and
  a ray that leaves the map counts as finding no wall.
- Global-plan mode needs the plan in the zone map's frame; the plan is not transformed. Passage
  detection in that mode uses the zone map only; walls only the local costmap sees affect the
  target repair, not the detection. If the zone map misses one side of a passage, the critic falls
  back to local-costmap mode for it.
- A point with no wall within `max_probe` on one side is never narrow: a passage open on one side
  (a single wall corner) is not detected, only handled by the target repair.
- Only one passage is used at a time (the nearest one to the robot that it has not passed).
- The plan is taken as it is. A plan whose bend the footprint cannot follow (planned for the
  robot's centre) is not corrected; see [Dependency on the global planner](#dependency-on-the-global-planner).
- In global-plan mode with `passage_centering`, the target yaw on the straight line's passage
  points remains the plan's own direction per point, also where the stretch has been straightened.
- With `curved_passages`, the two lines are compared once per plan and zone map, on the zone map
  only; obstacles that only the local costmap sees are left to the target repair and the cost
  critics.
- Several shape constants are fixed: the lateral normalisation (0.1 m), the length over which the
  entry and exit axes are averaged (0.2 m), the yaw smoothing of the lead-in (+-0.15 m) and the
  repair's sampling step along the body (0.05 m).
- The marker topic `/narrow_passage_critic/passages` is absolute and therefore not namespaced.
- Compute cost: the widths and the repair are ray marches through the grids, and the scoring is a
  projection of every evaluated trajectory point onto the target line. In the offline harness this
  took about 2 ms per cycle at roughly 850 rollouts on an embedded ARM computer.

## Offline harness

`test/critic_test.cpp` builds an offline harness that runs the critic on a snapshot (local
costmap, path, robot pose; optionally a zone map and its transform), scores a fan of constant
`(vx, wz)` rollouts like MPPI's, marks those whose footprint hits a lethal cell, and prints how the
collision-free ones rank. Critic parameters can be overridden on the command line
(`critic_test SNAPSHOT.txt narrow_width=0.8`); the file's header comment describes the snapshot
format and the environment variables.
