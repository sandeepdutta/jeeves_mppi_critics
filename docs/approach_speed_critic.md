# ApproachSpeedCritic

An MPPI critic (`mppi::critics::ApproachSpeedCritic`, a `mppi::critics::CriticFunction` plugin for
`nav2_mppi_controller`) that penalizes trajectory speed above a **speed limit profile built along
the path**: slowing down ahead of the goal, sharp turns, narrow passages and large heading errors
to the path ahead. It is the MPPI counterpart of the approach and curvature velocity regulation of
the Regulated Pure Pursuit controller.

## The problem it solves

The stock MPPI critics score *where* trajectories go, not *how fast* they get there:

- `GoalCritic` scores the distance of trajectory points to the goal,
- `PathAlignCritic` and `PathFollowCritic` score positions along the path,
- `PathAngleCritic` scores the heading to a point on the path.

None of them asks for less speed near the end of the path or ahead of a bend, and most of them
reward progress. The result:

- the robot arrives at the goal at cruise speed and overshoots it (e.g. reaching the goal at
  0.25 m/s and stopping 0.5 m past it);
- the robot takes sharp bends at full speed and swings wide of the path;
- the robot arrives at a narrow passage at cruise speed, where the sampled rollouts are all in
  collision and MPPI fails ("Controller patience exceeded");
- the robot enters a mild bend far off the path's direction (e.g. 35-50 deg after reversing out of
  a corner) and keeps its speed, swinging wide.

Lowering `vx_max` fixes all of these at the cost of slowing the robot everywhere. This critic
lowers the speed only where the path calls for it.

## When to use it

- The robot overshoots goals, or GoalCritic alone does not slow it down early enough.
- Bends are taken too fast and the robot swings wide.
- Controller failures happen when the robot reaches doorways or other narrow places at speed
  (enable the narrow passage term).
- Robots that drive in both directions: the critic uses `|vx|` and folds headings, so it has no
  forward bias.

## When not to use it

- A global speed reduction is all that is needed: use `vx_max` or the controller's speed limit
  (`speed_limit` topic, Nav2 Speed Filter).
- Speed zones that come from the map (e.g. slow areas): use the Speed Filter.
- The robot already slows down enough near the goal and in turns; this critic adds another
  weight to balance against the progress-rewarding critics.

## How it works

Every control cycle, `score()`:

1. **Projects the robot onto the path.** It finds the path point nearest the robot (`start`),
   computes the distance `s` along the path from it, and the path's direction at every point,
   taken between the path points within `tangent_window` either side (grid planner paths step
   between the 8 grid directions point to point, so neighbouring points give a noisy direction).
2. **Builds the speed limit profile** `L[k]` for every path point from `start` on, the minimum
   of the enabled path terms:
   - **Turns** (`turn_enabled`): for each point `k`, the net direction change `theta` between `k`
     and the first point `turn_window` further along. Above `turn_threshold`, every point of that
     window is limited to `max(turn_min_speed, turn_max_angular * turn_window / theta)`, the speed
     at which the turn needs at most `turn_max_angular`. A braking curve with deceleration
     `turn_decel` is then propagated backwards from the limited points.
   - **Narrow passages** (`narrow_enabled`, needs the costmap): at each point the costmap is
     probed perpendicular to the path, both ways, up to `narrow_probe`, for the first
     `LETHAL_OBSTACLE` cell. Where a wall is found on both sides and their distances add up to
     less than `narrow_width`, the points within `narrow_margin` of path either side are limited
     to `narrow_speed`, so the limit holds while any part of the robot is in the passage. A braking
     curve with deceleration `narrow_decel` is propagated backwards.
   - **Goal** (`goal_enabled`): only when the path's last point is within `goal_path_tolerance` of
     the goal (MPPI prunes the path to `prune_distance` ahead, so far from the goal the pruned path
     ends elsewhere). The limit is a braking curve to `goal_min_speed` at the goal with
     deceleration `goal_decel`.
3. **Prepares the heading gap term** (`heading_enabled`): for each path point, the index of the
   point `heading_lookahead` further along.
4. **Scores each trajectory.** Every `trajectory_point_step`-th point is matched to the path point
   at the same distance along the path (the distance travelled along the trajectory, measured
   from `start`, as `PathAlignCritic` matches them). Its limit is the profile value there,
   lowered by the heading gap term: if the trajectory's heading differs from the path's direction
   at the lookahead point by more than `heading_threshold` (folded to `[0, pi/2]`, so either
   direction of travel counts as aligned), the limit is at most
   `max(heading_min_speed, heading_max_angular * heading_lookahead / gap)`. The speed above the
   limit, less `speed_tolerance`, is added to the cost.

### score()

```mermaid
flowchart TD
    A["score(data)"] --> B{"enabled and any term enabled?"}
    B -- "no" --> Z["return, no cost"]
    B -- "yes" --> C{"path has 2 or more points?"}
    C -- "no" --> Z
    C -- "yes" --> D["find path point nearest the robot (start)"]
    D --> E["path distance s from start, path direction over tangent_window"]
    E --> F["build speed limit profile L along the path"]
    F --> G{"any limit in L, or heading term on?"}
    G -- "no" --> Z
    G -- "yes" --> H["heading term: path index heading_lookahead ahead of each point"]
    H --> I["for each trajectory"]
    I --> J["for every trajectory_point_step-th point"]
    J --> K["advance distance travelled, match path point k at that distance"]
    K --> L1["limit = L at k"]
    L1 --> M{"heading term on and heading gap above heading_threshold?"}
    M -- "yes" --> N["limit = min(limit, max(heading_min_speed, heading_max_angular * lookahead / gap))"]
    M -- "no" --> O["excess = abs(vx) - limit - speed_tolerance"]
    N --> O
    O --> P{"excess above 0?"}
    P -- "yes" --> Q["cost += excess ^ cost_power"]
    P -- "no" --> R["next point"]
    Q --> R
    R -- "more points" --> J
    R -- "last point" --> S["costs += cost_weight * cost / number of points"]
    S -- "next trajectory" --> I
```

### Speed limit profile

```mermaid
flowchart TD
    A["L = no limit at every path point"] --> B{"turn_enabled?"}
    B -- "yes" --> C["for each point k: theta = direction change over turn_window"]
    C --> D{"theta above turn_threshold?"}
    D -- "yes" --> E["raw = max(turn_min_speed, turn_max_angular * turn_window / theta) over the window"]
    D -- "no" --> F["next point"]
    E --> F
    F --> G["braking curve back from raw with turn_decel, L = min(L, raw)"]
    B -- "no" --> H{"narrow_enabled and costmap?"}
    G --> H
    H -- "yes" --> I["for each point k: probe left and right for lethal cells up to narrow_probe"]
    I --> J{"walls on both sides and width below narrow_width?"}
    J -- "yes" --> K["raw = narrow_speed within narrow_margin either side"]
    J -- "no" --> L1["next point"]
    K --> L1
    L1 --> M["braking curve back from raw with narrow_decel, L = min(L, raw)"]
    H -- "no" --> N{"goal_enabled and path ends within goal_path_tolerance of the goal?"}
    M --> N
    N -- "yes" --> O["L = min(L, sqrt(goal_min_speed^2 + 2 * goal_decel * distance to goal))"]
    N -- "no" --> P["profile done"]
    O --> P
```

### Cost

For trajectory $b$ with evaluated points $t \in \mathcal{T} = \{\Delta, 2\Delta, \dots\}$
($\Delta$ = `trajectory_point_step`, $N = |\mathcal{T}|$):

$$
C_b = \frac{w}{N} \sum_{t \in \mathcal{T}} \max\left(0,\ |v_{x,b,t}| - v_{lim}(b, t) - \epsilon\right)^{p}
$$

with $w$ = `cost_weight`, $p$ = `cost_power`, $\epsilon$ = `speed_tolerance` and

$$
v_{lim}(b, t) = \min\left(L[k_{b,t}],\ H_{b,t}\right), \qquad
H_{b,t} = \begin{cases}
\max\left(v_{h,min},\ \dfrac{\omega_h \, d_h}{\gamma_{b,t}}\right) & \gamma_{b,t} > \gamma_{th} \\
\infty & \text{otherwise}
\end{cases}
$$

where $k_{b,t}$ is the path point at the trajectory's travelled distance, $\gamma_{b,t}$ the
folded heading gap to the path direction `heading_lookahead` ($d_h$) further along, and
$\omega_h$ = `heading_max_angular`. The path profile is
$L[k] = \min(L_{turn}[k], L_{narrow}[k], L_{goal}[k])$ with

$$
L_{goal}[k] = \sqrt{v_{g,min}^2 + 2\, a_g\, (s_{end} - s_k)}, \qquad
L_{turn}^{raw}[k] = \max\left(v_{t,min},\ \frac{\omega_t\, W}{\theta}\right)
$$

and each raw term (turns, narrow passages) braked backwards along the path:

$$
v[k] \leftarrow \min\left(v[k],\ \sqrt{v[k+1]^2 + 2\, a\, (s_{k+1} - s_k)}\right)
$$

## Parameters

All parameters are read under the critic's namespace, e.g. `FollowPath.ApproachSpeedCritic.*`.
`enabled` is read by `CriticFunction` as for every critic.

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `enabled` | bool | `true` | Enable the critic. |
| `cost_weight` | double | `100.0` | Weight of the critic term. The cost is a mean speed excess in m/s, so the weight is high: it has to outweigh the progress-rewarding critics. |
| `cost_power` | int | `1` | Power applied to the speed excess. |
| `goal_enabled` | bool | `true` | Limit the speed on approach to the goal. |
| `goal_decel` | double | `0.1` | Deceleration of the braking curve to the goal, m/s^2. |
| `goal_min_speed` | double | `0.05` | Speed limit at the goal, m/s. Above zero so the robot still reaches the goal; the goal critics do the final convergence. |
| `goal_path_tolerance` | double | `0.1` | The goal term applies only when the path's last point is within this distance of the goal, m. |
| `turn_enabled` | bool | `true` | Limit the speed in turns of the path. |
| `turn_window` | double | `0.4` | Path distance a turn is measured over, m. |
| `turn_threshold` | double | `0.35` | Direction change over `turn_window` above which the speed is limited, rad (20 deg). |
| `turn_max_angular` | double | `0.5` | Angular velocity a turn may need; the limit is `turn_max_angular * turn_window / angle`, rad/s. |
| `turn_min_speed` | double | `0.08` | Lowest speed limit in a turn, m/s. Keep it above the drive's deadband. |
| `turn_decel` | double | `0.15` | Deceleration of the braking curve before a turn, m/s^2. |
| `narrow_enabled` | bool | `false` | Limit the speed in narrow passages (probes the costmap at every path point). |
| `narrow_width` | double | `0.75` | Lethal-to-lethal width across the path below which a passage is narrow, m. |
| `narrow_probe` | double | `0.6` | Distance searched for lethal cells on each side of the path, m. |
| `narrow_speed` | double | `0.12` | Speed limit in a narrow passage, m/s. |
| `narrow_decel` | double | `0.1` | Deceleration of the braking curve before a narrow passage, m/s^2. |
| `narrow_margin` | double | `0.36` | Path distance either side of a narrow point the limit holds for, m: the longer overhang of the footprint from the robot's origin. |
| `narrow_zones_topic` | string | `""` | `visualization_msgs/MarkerArray` topic whose `lead_in` and `passage` line strips are the narrow zones instead of costmap probing (e.g. NarrowPassageMarker's `/narrow_passages/markers` with `publish_markers`): `narrow_speed` over lead-ins and passages, held `narrow_margin` after each passage. Costmap probing until markers arrive or when their frame cannot be transformed. `""` = probing only. Needs `narrow_enabled`. |
| `narrow_zone_match` | double | `0.2` | With `narrow_zones_topic`: a path point within this distance of a zone line is in the zone, m. |
| `heading_enabled` | bool | `true` | Limit the speed of trajectory points whose heading is far off the path ahead. |
| `heading_lookahead` | double | `0.5` | Path distance ahead whose direction the trajectory heading is compared to, m. |
| `heading_threshold` | double | `0.35` | Heading gap (folded to [0, pi/2]) above which the speed is limited, rad. |
| `heading_max_angular` | double | `0.25` | Angular velocity at which the heading gap is to be closed over the lookahead; the limit is `heading_max_angular * heading_lookahead / gap`, rad/s. |
| `heading_min_speed` | double | `0.06` | Lowest speed limit from the heading gap, m/s. |
| `heading_subtract_path_turn` | bool | `false` | Take the heading gap net of the path's own turn over `heading_lookahead`. Measured against the path that far ahead, a robot following a bend exactly has a gap equal to the bend's turn there, and `heading_max_angular * heading_lookahead / gap` then caps the turn rate in every bend at `heading_max_angular` (often below `turn_max_angular`). With this on, only the heading's lag behind (or away from) the path counts, and bends are the turn term's job. On the robot this was developed on: open-bend speed 0.22-0.26 -> 0.30-0.34 m/s, wobble and turn reversals unchanged. |
| `tangent_window` | double | `0.15` | Path distance either side of a point its direction is taken over, m. |
| `speed_tolerance` | double | `0.02` | Speed above the limit that costs nothing, m/s. |
| `trajectory_point_step` | int | `2` | Evaluate every n-th trajectory point. |
| `debug` | bool | `false` | Publish, every cycle, which term limits the speed at the robot and ahead on `debug_topic` (`std_msgs/Float32MultiArray`, 13 values: robot speed, heading gap, heading limit, then the turn / narrow / goal limits over 0-0.3, 0.3-1.0 and 1.0-2.0 m of path ahead, then the path's own turn over `heading_lookahead`; -1 = no limit). |
| `debug_topic` | string | `/approach_speed_critic/debug` | Topic of the debug output. |

## Example configuration

```yaml
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      # ...
      critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                "PathAlignCritic", "PathFollowCritic", "PathAngleCritic", "ApproachSpeedCritic"]
      ApproachSpeedCritic:
        enabled: true
        cost_weight: 100.0
        cost_power: 1
        goal_enabled: true
        goal_decel: 0.1
        goal_min_speed: 0.05
        goal_path_tolerance: 0.1
        turn_enabled: true
        turn_window: 0.4
        turn_threshold: 0.35
        turn_max_angular: 0.5
        turn_min_speed: 0.08
        turn_decel: 0.15
        narrow_enabled: false
        narrow_width: 0.75
        narrow_probe: 0.6
        narrow_speed: 0.12
        narrow_decel: 0.1
        narrow_margin: 0.36
        narrow_zones_topic: ""
        narrow_zone_match: 0.2
        heading_enabled: true
        heading_lookahead: 0.5
        heading_threshold: 0.35
        heading_max_angular: 0.25
        heading_min_speed: 0.06
        tangent_window: 0.15
        speed_tolerance: 0.02
        trajectory_point_step: 2
```

The plugin library has to be exported for `nav2_mppi_controller`'s `CriticFunction` pluginlib
class (the critic manager loads `"ApproachSpeedCritic"` as `mppi::critics::ApproachSpeedCritic`).

## Narrow zones from markers

Costmap probing treats every gap under `narrow_width` alike, so a long corridor a little under it
is driven at `narrow_speed` from end to end, although the robot is lined up in it and only the
entry needs care. With `narrow_zones_topic` the zones are the passages another component already
treats as narrow, for example the markers of [`NarrowPassageMarker`](narrow_passage_marker.md)
(the narrow passages of the global plan, found in a persistent map, that `NarrowPassageCritic`
drives): the limit covers each passage's lead-in, so the robot is slow before it reaches the
entry, and the passage itself plus `narrow_margin` after it. Stretches of a corridor
that are not marked are driven at the other terms' limits. On a recorded corridor drive (a 2 m
corridor of 0.58-0.63 m gaps, held at 0.10-0.12 m/s end to end with probing) the limit with the
markers covered the marked entry and its lead-in, and ended about 0.7 m into the corridor.

## Tuning notes

- **Weight first.** GoalCritic (mean distance to the goal), PathFollowCritic and PathAlignCritic
  all reward progress and so favour keeping speed. If the robot still crosses the goal or takes
  turns above the limit, raise `cost_weight` (e.g. 100 to 300) until braking rollouts win. The
  printed cost is easy to compare: with `cost_power` 1 the term is `cost_weight` times the mean
  speed excess in m/s.
- **Start braking earlier, not harder.** The penalty is soft; near obstacles it competes with
  CostCritic and the collision cost, so the robot must already be slow when it gets there. Lower
  `goal_decel` / `narrow_decel` to start the braking curve further out. From 0.3 m/s to 0.05 m/s
  the braking distance is $(0.3^2 - 0.05^2) / (2a)$: 0.44 m at 0.1 m/s^2, 0.88 m at 0.05 m/s^2.
- **Decelerations below the robot's real limits.** MPPI's rollouts are noisy; gentle curves leave
  room for rollouts that follow them.
- **`narrow_width`** follows the robot's width: the width below which the robot needs to slow
  down to find collision-free rollouts. Set `narrow_margin` to the longer footprint overhang from
  the robot's origin (either end for a bidirectional robot).
- **`heading_max_angular`** lower than `turn_max_angular` makes a robot that is far off the path
  turn first and move on afterwards. Raising it makes turns faster but motion can become more
  erratic.
- **`turn_min_speed` / `heading_min_speed`** above the drive's velocity deadband, so the robot does
  not stall in sharp turns.
- Change one parameter at a time and compare the limit profile (`limit()`, e.g. printed by an
  offline harness such as `test/speed_test.cpp`) with the driven speed.

## Limitations

- **Soft constraint.** The critic does not change `vx_max` or the sampling; it only biases the
  choice between rollouts. It can lose to other critics, in particular close to obstacles.
- **Goal term follows the pruned path.** It is active only when the pruned path ends at the goal,
  i.e. once the goal is within the path handler's `prune_distance`. If the braking curve at that
  distance is below `vx_max`, the limit appears as a step.
- **Turn measure.** Only the net direction change between the ends of `turn_window` counts, so an
  S-bend within the window can cancel out. Near the path's end the window is shorter than
  `turn_window` but the limit still uses `turn_window`.
- **Narrow passage detection** uses `LETHAL_OBSTACLE` cells only (not inscribed or unknown cells),
  with cell resolution accuracy, and does not see walls beyond the edge of the costmap. It
  probes the costmap at every path point every cycle (cost grows with path length and
  `narrow_probe / resolution`).
- **Matching by distance travelled.** Trajectory points are matched to the path by the distance
  travelled along the trajectory from the path point nearest the robot, ignoring lateral offset
  (as PathAlignCritic does). Lateral motion makes the matched point run ahead.
- **vx only.** The speed is `|vx|`; `vy` of holonomic robots is not limited.
- **Path direction.** The path's direction is its geometric direction; path orientations from
  feasible planners are not used. A cusp counts as a sharp turn (limited to `turn_min_speed`).

## Interaction with the stock critics

- **GoalCritic / GoalAngleCritic:** this critic only shapes the approach speed; the goal critics
  still pull the robot onto the goal pose. `goal_min_speed` is above zero so the two do not fight
  in the last centimetres. GoalCritic rewards progress, so `cost_weight` has to be high enough to
  win against it in the approach.
- **PathFollowCritic / PathAlignCritic:** both reward progress along the path; same balance as
  GoalCritic. Trajectory points are matched to the path as PathAlignCritic matches them.
- **ConstraintCritic and the velocity limits:** `vx_max`, `vx_min` and the speed limit topic
  bound every rollout; this critic only lowers the preferred speed below them where the path calls
  for it, and never raises it.
- **CostCritic / ObstaclesCritic:** they keep the robot away from obstacles; near them their cost
  dominates, so the narrow-passage braking curve has to bring the speed down before the passage.
  Arriving slowly keeps collision-free rollouts available for them to choose from.
- **PathAngleCritic / PreferForwardCritic:** independent. This critic has no direction preference
  and can be combined with forward-preferring setups or used on bidirectional robots.
- **VelocityDeadbandCritic:** keep `turn_min_speed` and `heading_min_speed` above the deadband.
