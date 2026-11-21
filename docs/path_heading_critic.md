# PathHeadingCritic

An MPPI critic (`mppi::critics::PathHeadingCritic`) that keeps the robot's heading along the
path's local direction, in **either direction of travel**, so that turns start as the path bends
instead of after the robot has drifted past the corner.

## Purpose

The stock path critics mostly score *where* a trajectory goes, not *which way the robot points*
on the way:

- **PathAlignCritic** compares trajectory positions with the path. With `use_path_orientations`
  it also compares headings, but against the path's direction of travel (the path yaws), so a
  robot reversing along the path is 180 deg off at every point and MPPI stops choosing to reverse.
- **PathFollowCritic** pulls the trajectory end towards a path point ahead.
- **PathAngleCritic** acts only once the angle to a path point some distance ahead exceeds
  `max_angle_to_furthest`.

At a sharp bend these let the robot keep its old heading until it has drifted off the path and is
past the corner. It then turns late and pivots in the corner, or swings wide out of the bend.
PathHeadingCritic charges, at every evaluated trajectory point that is still on the path, the
heading error to the path's direction at the matching path point. Trajectories that turn with the
bend are cheaper than trajectories that hold the old heading, so the turn begins on time.

The heading error is folded so that driving the path forwards or in reverse both count as aligned.
The critic was written for a robot that drives in both directions; it adds no forward bias. A
direction preference, if wanted, is the job of PreferForwardCritic.

## When to use it

Use it when:

- the path is the intended route through tight geometry (bends, doorways, corridors) and the robot
  should face along it while driving;
- the robot is bidirectional, or the path has no reliable orientations (NavFn, Smac 2D), so
  PathAlign's `use_path_orientations` is not an option;
- the robot turns late or swings wide in bends with the stock critics.

Do not use it (or keep its weight low) when:

- the robot is meant to cut corners freely or deviate from the path a lot (the critic only acts on
  points near the path, but it still rewards following the path's direction);
- a holonomic robot should hold a heading unrelated to the path;
- the robot must drive a path segment in a particular direction (forwards / reverse): the critic
  cannot tell the two apart; use PathAlign with `use_path_orientations` or PathAngle mode 2 with a
  feasible planner instead.

## How it works

Every control cycle, `score()`:

1. Returns without cost if the critic is disabled, the robot is within `threshold_to_consider` of
   the goal (the goal critics take over), or the path has fewer than 2 points.
2. Finds the path point nearest the robot.
3. From that point on, integrates the distance along the path, $s_i$.
4. Computes the path's local direction $\varphi_i$ at each point as the direction of the chord
   between the outermost neighbours still within `tangent_window` (straight-line distance) of the
   point on each side. This smooths out the 45 deg steps of grid planners' paths. If no neighbour
   is within the window, the segment to the next point (or the last segment at the path end) is
   used. The path's own yaws are not used.
5. For each trajectory, walks every `trajectory_point_step`-th point, integrating the distance
   travelled $\sigma_t$ (direction-independent, so reversing advances along the path as well), and
   matches it to the last path point $k$ with $s_k \le \sigma_t$ (a monotonic search, as PathAlign
   matches points by integrated distance).
6. Skips the point if it is further than `max_lateral` from path point $k$: off the path, getting
   back is the job of PathFollow / PathAlign, and obstacle avoidance stays free of heading cost.
7. Otherwise takes the heading error to $\varphi_k$, folds it into $[0, \pi/2]$, subtracts
   `heading_tolerance` (clamped at 0) and raises it to `cost_power`.
8. Adds `cost_weight` times the mean over all evaluated points (skipped points count as 0) to the
   trajectory's cost.

```mermaid
flowchart TD
  A["score(data)"] --> B{"enabled and farther than threshold_to_consider from goal?"}
  B -- "no" --> Z["return, no cost"]
  B -- "yes" --> C{"path has at least 2 points?"}
  C -- "no" --> Z
  C -- "yes" --> D["find path point nearest the robot"]
  D --> E["integrate distance along the path from it"]
  E --> F["local path direction over +-tangent_window"]
  F --> G{"any trajectory point to evaluate?"}
  G -- "no" --> Z
  G -- "yes" --> H["for each trajectory"]
  H --> I["next point, every trajectory_point_step"]
  I --> J["add distance travelled, match path point at same distance"]
  J --> K{"within max_lateral of path point?"}
  K -- "no" --> M{"more points?"}
  K -- "yes" --> L["fold heading error to 0..pi/2, minus heading_tolerance, power"]
  L --> M
  M -- "yes" --> I
  M -- "no" --> N["cost += cost_weight * sum / evaluated points"]
  N --> O{"more trajectories?"}
  O -- "yes" --> H
  O -- "no" --> P["done"]
```

## Cost

For trajectory $b$ with yaws $\theta_{b,t}$, evaluated at the time steps
$t \in \mathcal{T} = \{q, 2q, \dots\} < T$ (with $q$ = `trajectory_point_step`, $T$ the number
of time steps and $N = |\mathcal{T}|$):

$$
\delta_{b,t} = \left|\operatorname{wrap}_{[-\pi,\pi)}\left(\theta_{b,t} - \varphi_{k(b,t)}\right)\right|,
\qquad
e_{b,t} = \max\left(0,\ \min\left(\delta_{b,t},\ \pi - \delta_{b,t}\right) - \tau\right)
$$

$$
C_b = \frac{w}{N} \sum_{t \in \mathcal{T}} \mathbb{1}\left[d_{b,t} \le d_{\max}\right]\, e_{b,t}^{\,p}
$$

where $\varphi_k$ is the local path direction at the matched path point $k(b,t)$, $d_{b,t}$ the
distance from the trajectory point to that path point, $\tau$ = `heading_tolerance`,
$d_{\max}$ = `max_lateral`, $w$ = `cost_weight` and $p$ = `cost_power`. Since
$e \le \pi/2$, the cost of one trajectory is at most $w\,(\pi/2 - \tau)^p$.

## Parameters

All parameters are read under the critic's namespace, e.g. `FollowPath.PathHeadingCritic.*`.

| Parameter               | Type   | Default | Description |
| ----------------------- | ------ | ------- | ----------- |
| `enabled`               | bool   | true    | Enable the critic (common to all critics). |
| `cost_weight`           | double | 5.0     | Weight to apply to the critic term. |
| `cost_power`            | int    | 1       | Power order applied to each point's heading error. |
| `threshold_to_consider` | double | 0.6     | Distance to the goal (m) within which the critic is off and the goal critics take over. |
| `heading_tolerance`     | double | 0.1     | Heading error that costs nothing (rad). |
| `max_lateral`           | double | 0.3     | Trajectory points further than this (m) from their matched path point are not scored. |
| `tangent_window`        | double | 0.15    | The path's local direction is taken over this much path (m, straight-line) either side of a point. |
| `trajectory_point_step` | int    | 4       | Evaluate every n-th trajectory point, to reduce compute. |

## Example configuration

```yaml
controller_server:
  ros__parameters:
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      # ...
      critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                "PathAlignCritic", "PathFollowCritic", "PathAngleCritic", "PathHeadingCritic"]
      # ...
      PathHeadingCritic:
        enabled: true
        cost_weight: 5.0
        cost_power: 1
        threshold_to_consider: 0.6
        heading_tolerance: 0.1
        max_lateral: 0.3
        tangent_window: 0.15
        trajectory_point_step: 4
```

## Tuning notes

- **`cost_weight`**: compare the critic's cost with PathFollow's and PathAlign's on a typical leg.
  If it is only a few percent of theirs it will not shape the bends; raise it until the robot
  starts turning as the path bends. Too high, and the robot follows the path direction so closely
  that it weaves or will not deviate around obstacles near the path.
- **`heading_tolerance`**: the dead zone. Smaller tracks the path direction more tightly in bends;
  larger lets small heading errors go, which reduces corrections on straight legs. If the robot
  swings about the path direction in narrow places (a limit cycle driven by control delay), a
  larger tolerance trades a little alignment for fewer reversals; it is rarely the whole cure.
- **`max_lateral`**: about the distance from the path at which the path's direction stops being
  the right heading, typically a fraction of the robot's width. Larger makes the critic act during
  obstacle avoidance too; smaller makes it drop out as soon as the robot leaves the path.
- **`tangent_window`**: a few costmap cells. Too small and the direction jumps with every grid step
  of the path; too large and it rounds off the bend and the turn starts early.
- **`cost_power`**: 1 keeps a steady pull for small errors; 2 lets small errors through and
  punishes large ones.
- **`threshold_to_consider`**: similar to the stock critics' value; inside it the final heading is
  the goal critics' job.

## Limitations

- **No direction of travel.** The fold makes forwards and reverse equally aligned. The critic cannot
  ask for a particular direction on a segment; pair it with PreferForward or a direction-aware
  critic if one is needed.
- **Points off the path are not scored.** A trajectory that leaves the path by more than
  `max_lateral` loses heading cost for those points, because the mean is taken over all evaluated
  points. The position critics must be strong enough that this is never the cheaper option.
- **Nearest-point search over the whole path.** If the local path passes near the robot twice (a
  loop or a hairpin within the costmap window), the nearest point may lie on the later pass.
- **No occupancy check.** Unlike PathAlign, the critic does not switch off when obstacles block the
  path; only `max_lateral` lets trajectories avoid them without heading cost.
- **Arc-length matching.** Like PathAlign, points are matched by distance travelled, not by nearest
  point, so a trajectory that is much slower or faster than the path geometry suggests is compared
  with the direction at a path point that may not be beside it (that is what `max_lateral` guards
  against).
- **Pivoting in place.** A trajectory that only rotates stays matched to the path point nearest the
  robot, so turning on the spot towards the local path direction is rewarded; this is usually
  desired but can add rotation at the start of a path.

## Interaction with the stock critics

- **PathAlignCritic**: complementary. Keep `use_path_orientations: false` on a bidirectional
  robot; PathAlign keeps the position, PathHeading the heading. Both match path points by
  integrated distance.
- **PathFollowCritic**: brings the robot back to the path when it is beyond `max_lateral`.
- **PathAngleCritic**: the coarse, far-ahead heading term; for a bidirectional robot use mode 1
  (`NO_DIRECTIONAL_PREFERENCE`). PathHeading is the fine, along-the-path one; they can run together,
  and the combined heading weight is what the robot feels.
- **PreferForwardCritic**: the place for a forward preference; PathHeading neither adds nor removes
  one.
- **GoalCritic / GoalAngleCritic**: take over within `threshold_to_consider` of the goal, where this
  critic is off.
- **ObstaclesCritic / CostCritic**: heading cost is only charged near the path, so avoiding an
  obstacle by leaving the path is not penalized by this critic beyond `max_lateral`.
