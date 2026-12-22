# Narrow Passage Critic

`mppi::critics::NarrowPassageCritic` is a critic for the Nav2 MPPI controller
(`nav2_mppi_controller`). It keeps the robot on a target line through narrow passages (doorways,
gaps between furniture, tight corridors), with its heading along that line, from before the
passage until the robot's body has left it. Away from narrow passages it adds no cost. The
passages come from the [`NarrowPassageMarker`](narrow_passage_marker.md) smoother plugin.

## The problem

The stock critics drive a narrow passage like open floor: `PathAngleCritic` tolerates a large
heading error, `PathAlignCritic` and `PathFollowCritic` pull towards the path with the same weight
everywhere, and `CostCritic` reacts only once the footprint is close to an obstacle.

A differential-drive robot whose footprint reaches far from its rotation centre cannot correct its
heading inside a tight gap: every rotation swings the overhang into a wall. It has to arrive lined
up, stay on the line, and keep the heading until the body behind `base_link` is clear. A planner's
path often bends right at the entry or runs off the passage's centre, so a robot following it
arrives crooked and stalls at a jamb.

Use the critic for elongated robots, or robots with `base_link` away from the footprint's centre,
that pass gaps only a little wider than themselves. A round robot that turns in place inside the
passage does not need it. Inside a passage the critic deliberately dominates the path critics, so
it is not suited where the controller must leave the path there to avoid dynamic obstacles. It
accepts either direction of travel.

## How it works

Each cycle the critic turns the nearest passage into a **target line**: a polyline whose points
each have a position, a target heading and a weight from 0 to 1. Each evaluated trajectory point is
projected onto the line and pays for its heading error and lateral offset, scaled by the weight
there. The line has three parts:

- **Lead-in:** `approach_distance` before the passage, weight ramping from 0 to 1. Within
  `straight_lead_in` of the entry it lies straight on the entry axis; further out it blends over
  `lead_in_blend` into the plan's own points.
- **Passage:** the marker's line through the narrow stretch, weight 1.
- **Exit:** straight on along the exit axis for the [exit hold](#exit-hold), weight 1, then one
  point at weight 0.

![Target line. Top, with the defaults: the whole lead-in lies straight on the
passage's entry axis, off the plan where the plan bends before the entry. Bottom, with
straight_lead_in shorter than approach_distance: the lead-in is straight for straight_lead_in,
blends into the plan's points over lead_in_blend, and follows the plan beyond. The line's colour
is its weight, ramping from 0 at the far end of the lead-in to 1 at the entry, 1 through the
passage and the exit, and 0 at the last point; the arrows are the target
headings.](images/narrow_passage_target_line.svg)

*The target line. Top: the defaults, where the whole lead-in lies straight on the entry axis.
Bottom: a shorter `straight_lead_in`, where the lead-in blends from the plan's points onto the
entry axis. Colour is the weight; arrows are the target headings.*

A passage is used when the robot is within `global_activation_distance` of its line and not past
its end. Without one the critic adds no cost.

**Target repair.** Localization error can move the plan several centimetres against the real
passage. Where the robot on the line would come closer than `half_width + repair_margin` to a
lethal cell of the local costmap or the zone map (checked over `sweep_length` ahead and behind),
the line moves away from that wall as far as the other side allows. With both sides too close it
moves to the middle if the robot fits, otherwise it is left as it is.

**Passages.** The critic subscribes to `passages_topic`, transforms the passages into the local
costmap's frame each cycle, and warns at most every 30 s when nothing publishes the topic or no
message arrives within `marker_timeout` of path following (`SmoothPath` missing from the
behaviour tree).

### Per cycle

All functions are in `narrow_passage_critic.cpp`. `setPassages()` and `setZoneMap()` run on the
subscription thread and only store the latest message.

```mermaid
flowchart TD
  subgraph sc["score()"]
    S0{"Enabled and farther than threshold_to_consider from the goal?"}
    Z["No cost added"]
  end
  subgraph cm["checkMarker()"]
    M1["Log once when passages arrive; otherwise warn at most every 30 s: nothing publishes passages_topic, or none within marker_timeout"]
  end
  subgraph ut["updateTransform()"]
    U1["Take this cycle's passages and zone map"]
    U2{"Any passages?"}
    U3["Zone map in another frame: dropped, repair in the local costmap only"]
    U4{"Passages frame to costmap frame in TF?"}
  end
  subgraph tr["updateTravel()"]
    T1["Not bidirectional: forwards. Else robot heading vs the path direction at closestPathPoint(): under forwards_max_angle forwards, over reversing_min_angle reversing, else across"]
  end
  subgraph eh["exitHold()"]
    T2{"consider_footprint?"}
    T3["Hold = reach of the trailing end (footprintReach() of robotFootprint()) + exit_distance"]
    T4["Hold = exit_distance"]
  end
  subgraph fz["findZone()"]
    F1["Each passage: straight or curved line, useCurved()"]
    F2["Target line in the costmap frame: lead-in, passage, exit hold, weights: targetLine()"]
    F3{"Nearest line within global_activation_distance and not past its end? nearestOnLine()"}
    F4["Move points too close to a wall, probing the local costmap and zone map: repairTargets(), probe()"]
  end
  subgraph lp["score(): cost loop"]
    L1["Each trajectory, every trajectory_point_step-th point: projection on the line, nearestOnLine()"]
    L2["Weight there (capped with lead_in_weight_from_robot); weight 0 skipped"]
    L3["Heading error folded to 0..pi/2 (pi/2 beyond zone_radius) and lateral offset, less the tolerances"]
    L4["Weighted mean added to data.costs"]
  end
  S0 -->|no| Z
  S0 -->|yes| M1 --> U1 --> U2
  U2 -->|no| Z
  U2 -->|yes| U3 --> U4
  U4 -->|no| Z
  U4 -->|yes| T1 --> T2
  T2 -->|yes| T3 --> F1
  T2 -->|no| T4 --> F1
  F1 --> F2 --> F3
  F3 -->|no| Z
  F3 -->|yes| F4 --> L1 --> L2 --> L3 --> L4
```

### Cost

For trajectory $k$ with evaluated points $t \in T$ (every `trajectory_point_step`-th, $N = |T|$):
$d_t$ is the point's distance to the line, $w_t$ the line's weight at the projection, $\psi_t$ the
target heading and $\theta_t$ the trajectory's heading.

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
$\epsilon_h$ = `heading_tolerance` and $\epsilon_l$ = `lateral_tolerance`. The heading error is
folded into $[0, \pi/2]$, so driving through backwards counts the same as forwards. A point beyond
`zone_radius` pays the worst heading and the capped offset, so leaving the line sideways never
escapes the cost. `cost_power` applies to the heading term only.

## Parameters

All parameters are read once, in `initialize()`, under `<controller>.NarrowPassageCritic.`.

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `enabled` | bool | `true` | Enable the critic (common to all critics). |
| `cost_power` | int | `2` | Power of the heading error. |
| `cost_weight` | double | `40.0` | Weight of the heading term, per rad^`cost_power`. |
| `lateral_weight` | double | `10.0` | Weight of the lateral term, per (offset / 0.1 m)^2. At the defaults a 0.1 m offset costs as much as a 0.5 rad heading error. |
| `max_probe` | double | `0.6` | How far to each side the target repair looks for a wall, m. |
| `approach_distance` | double | `0.7` | Lead-in length before a passage over which the weight ramps 0 to 1, m. Same as the marker's. |
| `exit_distance` | double | `0.4` | Length after a passage still at full weight, m. At least the footprint's reach behind `base_link`. With `consider_footprint`, the margin added to that reach instead. |
| `consider_footprint` | bool | `false` | Size the exit hold each cycle from the footprint and the direction of travel (see [Exit hold](#exit-hold)). Same as the marker's (with `exit_distance`). |
| `bidirectional` | bool | `false` | The robot drives both ways: the direction of travel comes from its heading (below). `false`: always forwards, so the rear always trails. Sets the trailing end for the exit hold and the line used in curved passages. |
| `forwards_max_angle` | double | `1.2217` | With `bidirectional`: heading off the path's direction (0 to pi) below which the robot counts as driving forwards, rad (70°). |
| `reversing_min_angle` | double | `1.9199` | With `bidirectional`: heading off the path's direction above which the robot counts as reversing, rad (110°); in between it is across the path. |
| `zone_radius` | double | `0.4` | Lateral offset beyond which a point counts as off the line (worst heading, lateral offset capped), m. |
| `heading_tolerance` | double | `0.05` | Heading error not charged, rad. |
| `lateral_tolerance` | double | `0.02` | Lateral offset not charged, m. |
| `half_width` | double | `0.19` | Half the robot's width plus any footprint padding, m (target repair). |
| `repair_margin` | double | `0.01` | Extra clearance on top of `half_width` for the target repair, m. |
| `sweep_length` | double | `0.36` | Reach of the body ahead of / behind `base_link` along the line (the longer of the two), m. |
| `trajectory_point_step` | int | `4` | Evaluate every n-th trajectory point. |
| `threshold_to_consider` | double | `0.3` | Distance to the goal within which the critic is off, m, so the goal critics can finish a goal inside a passage. |
| `passages_topic` | string | `/narrow_passages` | `jeeves_mppi_critics/NarrowPassages` from `NarrowPassageMarker` (QoS reliable, transient local). |
| `marker_timeout` | double | `10.0` | Following a path this long (s) without a single passages message gives a warning (see below). |
| `zone_map_topic` | string | `""` | An occupancy grid in the passages' frame (usually the marker's zone map) whose lethal cells also count as walls for the target repair (QoS reliable, transient local). `""` = the local costmap only. |
| `zone_map_lethal` | int | `65` | Occupancy value (0 to 100) from which a zone map cell is a wall. |
| `global_activation_distance` | double | `1.6` | A passage is used when the robot is within this distance of its target line, m. |
| `straight_lead_in` | double | `1.2` | Length of the lead-in laid straight on the entry axis, m. At or above `approach_distance` the whole lead-in is straight. |
| `lead_in_blend` | double | `0.3` | Length over which the straight lead-in blends into the plan's points, m. |
| `lead_in_line_yaw` | bool | `false` | Take the lead-in's target yaw from the lead-in line's own direction instead of the blended yaw. Only with `straight_lead_in` < `approach_distance`. |
| `lead_in_max_offset` | double | `0.0` | Furthest a lead-in point may lie from the plan's own point at the same distance before the entry, m; the straight share is reduced to keep it within (0 = no cap). Only with `straight_lead_in` < `approach_distance`. |
| `lead_in_weight_from_robot` | bool | `false` | Cap each lead-in point's weight at the weight where the robot is, so driving on along the lead-in costs no more than waiting. |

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
        approach_distance: 0.7      # = the marker's
        exit_distance: 0.4          # = the marker's
        consider_footprint: false   # = the marker's
        bidirectional: false        # true for a robot that drives both ways
        zone_radius: 0.4
        heading_tolerance: 0.05
        lateral_tolerance: 0.02
        half_width: 0.19
        repair_margin: 0.01
        sweep_length: 0.36
        max_probe: 0.6
        trajectory_point_step: 4
        threshold_to_consider: 0.3
        passages_topic: /narrow_passages
        zone_map_topic: "/map"      # optional: also walls for the target repair
        zone_map_lethal: 65
        global_activation_distance: 1.6
        straight_lead_in: 1.2
        lead_in_blend: 0.3
        lead_in_line_yaw: false
        lead_in_max_offset: 0.0
        lead_in_weight_from_robot: false
```

plus `NarrowPassageMarker` in the smoother server and a `SmoothPath` after the planner in the
behaviour tree (see [its example](narrow_passage_marker.md#example-configuration)).

The subscriptions run on a private node (the controller's name plus `_narrow_passage`) spun by its
own thread, so the controller's node and executor are not touched.

## Exit hold

After a passage the line runs on straight so that the body trailing `base_link` leaves before the
robot turns. Which end trails depends on the direction of travel. With `consider_footprint: true`
the hold is computed every cycle (`updateTravel()` and `exitHold()` in the
[chart above](#per-cycle)) as the trailing end's reach from `base_link` plus `exit_distance`.

- **Forward-only robot** (`bidirectional: false`, the default): the rear always trails.
- **Bidirectional robot** (`bidirectional: true`): the robot's heading against the path's
  direction at the closest path point gives forwards (under `forwards_max_angle`, 70° by
  default), reversing (over `reversing_min_angle`, 110°) or across; the trailing end is then the
  rear, the front, or the longer of the two. The direction comes from the heading, not the
  velocity, so it holds while the robot is stopped, and the band between the two angles keeps it
  from flipping while the robot turns in place.

A footprint that changes at run time is followed. Without `consider_footprint` the hold is
`exit_distance`.

## Curved passages

The marker's straight line stays straight where a passage curves, which holds the body against
one side. With the marker's `curved_passages: true` each passage also has a
[curved line](narrow_passage_marker.md#curved-line), with the footprint's clearance along both
lines, forwards and reversing. Each cycle the critic takes the line that is clearer for the robot's
direction of travel (across the path: the line whose worse direction is clearer; a tie keeps the
straight one). On the curved line the target headings are the line's own direction; on the
straight line they are the plan's.

## Tuning notes

Change one parameter at a time, and check offline first where possible.

- **Geometry first.** `half_width` = half the robot's width plus the controller's footprint
  padding; `sweep_length` = the footprint's longest reach ahead of or behind `base_link`;
  `exit_distance` at least the reach behind `base_link`, or a small margin with
  `consider_footprint` (recommended for robots that drive both ways).
- **Direction of travel.** A forward-only robot needs no direction settings (`bidirectional`
  defaults to false):

  ```yaml
  NarrowPassageCritic:
    consider_footprint: true    # hold = reach behind base_link + exit_distance
    exit_distance: 0.03         # margin only
  ```

  Without `consider_footprint`, set `exit_distance` to the reach behind `base_link` plus a
  margin. A robot that drives both ways sets `bidirectional: true` and `consider_footprint:
  true`, so the hold follows whichever end trails; the default angles (70°, 110°) suit most such
  robots. In both cases the marker's `consider_footprint` and `exit_distance` must match.
- **`cost_weight`** must clearly outweigh `PathFollowCritic` and `PathAngleCritic` in the lead-in,
  or the robot turns with a plan that bends at the entry.
- **`lateral_weight`** too low lets the robot drift towards a jamb; too high, with the command
  delay, makes it oscillate around the line. Raise it in small steps.
- **`approach_distance`** must be long enough to correct the expected lateral offset before the
  entry.
- **Lead-in shape.** A long straight lead-in leaves the plan where the plan bends before the
  passage and can stall the robot. Then set `straight_lead_in` to about the robot's length and keep
  `approach_distance` longer. `lead_in_line_yaw` takes the target yaw from the blended line itself,
  which avoids stalls where the plan bends but pre-rotates less before a corner; test it first.
- **`threshold_to_consider`** lets the goal critics finish a goal inside a passage.
- The marker's `narrow_width` and `passage_centering` decide where the passages are and where
  their lines run.

## Interaction with other critics

- **CostCritic** stays responsible for collision avoidance; this critic does not look at the
  footprint cost of trajectories.
- **PathAlignCritic / PathFollowCritic / PathAngleCritic** pull towards the plan; inside a passage
  this critic should dominate them. Outside passages they act as usual.
- **GoalCritic / GoalAngleCritic** take over within `threshold_to_consider` of the goal.
- **PreferForwardCritic** is the place for a direction preference; this critic adds none.

## Dependency on the global planner

The critic never changes the plan, and beyond the exit hold MPPI follows it. It therefore needs a
plan along which the robot's **footprint**, not only its centre, stays clear. A planner for a round
robot (`SmacPlanner2D`, NavFn) often bends right at a passage's exit; when `base_link` reaches the
bend the rear is still inside, the exit hold and the path critics disagree, and `CostCritic` rejects
every rollout that turns. The robot rocks or stalls until a replan. Retuning the critics does not
fix this; a planner that checks the plan against the real footprint, turned along the path, does
(for example `jeeves_navigation`'s footprint repair planner, which moves such bends past the exit).
The plan's planner map should be the marker's zone map, so passages and plan agree.

## Limitations

- The critic sees only the passages the marker found (see the marker's
  [limitations](narrow_passage_marker.md#limitations)); walls only the local costmap sees affect
  the target repair, not which passages exist.
- Only one passage is used at a time.
- With `passage_centering`, target yaws on the straight line remain the plan's own.
- The straight and curved lines are compared on the zone map only, once per plan and map.
- Fixed shape constants: lateral normalisation 0.1 m, entry/exit axis averaging 0.2 m, lead-in yaw
  smoothing ±0.15 m, repair sampling step 0.05 m.
- The default `passages_topic` is absolute and not namespaced.
- Compute cost: about 0.05 ms per cycle away from passages. Near one, every evaluated trajectory
  point is matched to its nearest segment of the target line. That search is exact (the full
  scan's segment, ties to the lowest index) but starts from the segment the trajectory's previous
  point matched and skips groups of 8 segments, and single segments, by their bounding boxes and
  the distance to their infinite line. 2026-12-21, closed-loop sim near a doorway (800 rollouts,
  every 4th of 56 points, ~55-point line), back to back: 2.5-4 ms per cycle instead of 6.7-10.5 ms
  for the full scan; trajectory costs identical on 67 offline snapshots (53,600 rollouts).

## Offline harness

`test/critic_test.cpp` runs the critic on a snapshot (local costmap, path, robot pose, optionally a
zone map), with the passages found by `NarrowPassageFinder` as the marker does. It scores a fan of
constant `(vx, wz)` rollouts, drops those whose footprint hits a lethal cell, and prints the
ranking. Override critic parameters as `name=value` and the finder's with a `marker.` prefix;
the file's header comment describes the snapshot format.
