# HeadingDampingCritic

An MPPI critic for `nav2_mppi_controller` that damps the heading overshoot and the heading
limit cycle caused by the delay between a turn command and the turn itself.

Plugin class: `mppi::critics::HeadingDampingCritic` (critic name `HeadingDampingCritic`).

## The problem

MPPI rolls every sampled trajectory out from the **measured** pose. On a real base, a turn
command does not take effect at once: it passes through the velocity smoother, the motor
controller and the transport (a dead time), and the base then follows it with a roughly
first-order lag. When MPPI decides to stop turning, the robot keeps rotating for a while.

That rotation, already commanded but not yet carried out, is invisible to the heading critics
(PathAngle, PathAlign, GoalAngle, ...). They see a measured heading that is still short of
the path direction and keep asking for more turn until the measured heading has *crossed* the
path direction. By then the pending rotation carries the robot past it; MPPI turns back, the
same happens in the other direction, and the heading settles into a limit cycle around the path
direction: reversals of the angular velocity every second or two and a few degrees of overshoot
each time. It is most visible at low speed and in narrow places, where the heading critics are
stiff and the heading matters most.

On one differential-drive test robot (about 0.27 s from MPPI's command to the turn), the
swing had a 2.6 to 2.9 s period and 5 to 7 degrees of overshoot, and a simulation with the same
delay reproduced it.

Retuning the heading critics trades the swing against slower heading corrections but does not
remove its cause: the rollout starts from a state that does not include the commands still in
flight.

## What the critic does

The critic predicts the rotation still to come from the commands already sent (MPPI's own
previous commands passed through a dead time + first-order lag model), adds it to each
trajectory's heading, and compares that *predicted* heading with the path direction a little
further along the path. It then charges only the turn rate beyond what the path's curvature
needs, and only when that excess turn takes the predicted heading further from the path
direction (or anywhere within a small `deadband` of it).

Free (no cost):

- turning towards the path direction while the predicted heading is still short of it,
- turning back from an overshoot,
- following a bend (the turn rate the curvature needs at the current speed).

Charged:

- turning further past the predicted path direction,
- any turn beyond the curvature's needs while the predicted heading is within `deadband` of the
  path direction.

The heading error is folded into $[-\pi/2, \pi/2]$, so the path may be followed forwards or in
reverse; the critic has no directional preference. It is off within `threshold_to_consider` of
the goal (the goal critics' job) and for trajectory points further than `max_lateral` from the
path (PathFollow's job).

## When to use it

- The robot's heading swings around the path direction while following it, and the swing is
  not removed by retuning the heading critics.
- The base has a measurable command-to-turn delay (typically 0.1 to 0.4 s with a velocity
  smoother in the chain).
- The optimizer runs with **`open_loop: true`**. The critic reads MPPI's previous command from
  `state.speed`, which holds the previous command only in open-loop mode.

When not to use it:

- `open_loop: false`: `state.speed` is then the odometry twist, which is already the delayed
  output; the prediction would be wrong.
- A base that follows turn commands within one control period: the pending rotation is near
  zero and the critic only adds the deadband term.
- As a replacement for the heading critics: it adds no pull towards the path, it only removes
  their tendency to overshoot.

## How it works

### 1. Command history

Every `score()` call appends the previous cycle's command (`state.speed.angular.z`, i.e. what
MPPI sent at the previous call) to a history, time-stamped with the previous call's time. Each
command is held until the next one. A gap of more than 0.5 s starts a new history (the robot
was not being driven); entries older than 2 s are dropped (the lag has forgotten them). This is
done before the `enabled` and goal checks, so the history stays continuous.

### 2. Prediction model

The base is modelled as a dead time $d$ (`delay`), a first-order lag $\tau$ (`tau`) and a
steady-state gain $g$ (`gain`) from MPPI's command $\omega_c$ to the turn rate $\omega$:

$$
\tau \, \dot\omega(t) + \omega(t) = g \, \omega_c(t - d)
$$

The **pending rotation** $R$ is the rotation the robot would still make from now ($t_0$) on if
the command went to zero now. The commands still inside the dead time each pass on their full
integral (a first-order lag with unit gain preserves the integral of its input), and the lag
state $x$ (the predicted turn rate at $t_0$) decays to zero with integral $\tau x$:

$$
R = \int_{t_0 - d}^{t_0} g \, \omega_c(s) \, ds \; + \; \tau \, x(t_0)
$$

$x$ is computed exactly for the piecewise-constant history: for each held command
$u = g\,\omega_c$ over $[a, b]$, the part that has left the dead time, of length
$h = \min(b, t_0 - d) - a > 0$, updates

$$
x \leftarrow u + (x - u) \, e^{-h / \tau}
$$

and the part still in the dead time, $[\max(a, t_0 - d), b]$, adds $u$ times its length to the
integral term.

```mermaid
flowchart TD
    A["score() called at time now"] --> B{"previous call time known?"}
    B -- "no" --> F["remember now as the previous call time"]
    B -- "yes" --> C{"gap since last history entry above 0.5 s?"}
    C -- "yes" --> D["clear the history"]
    C -- "no" --> E["append the previous call time and state.speed.angular.z"]
    D --> E
    E --> E2["drop entries older than 2 s"]
    E2 --> F
    F --> G["for each held command u = gain * wz over the interval a to b"]
    G --> H["part before now - delay: x = u + (x - u) * exp(-h / tau)"]
    G --> I["part after now - delay: in_pipe += u * duration"]
    H --> J["pending rotation R = in_pipe + tau * x"]
    I --> J
```

### 3. Path preparation

From the path point closest to the robot on, the critic computes:

- the arc length $s_k$ of each point,
- the path direction $\theta_k$: the chord between the outermost points within
  `tangent_window` of point $k$ (at least the segment to the next point),
- the path curvature $\kappa_k$: the direction change over `curvature_window` of arc length
  either side, divided by that length (0 where less than 5 cm of path is available).

### 4. Lead distance

The pending rotation happens while the robot keeps moving, so the predicted heading is compared
with the path direction where the robot will be by then:

$$
s_{lead} = |v| \, (d + \tau)
$$

with $v$ the previous linear command (`state.speed.linear.x`). Without this a steady bend would
look like an overshoot.

### 5. Cost

For each trajectory $b$, at every `trajectory_point_step`-th point $t$ within `horizon`:

1. Match the path point $k$ at the arc length travelled along the trajectory; skip the point if
   it is further than `max_lateral` from it.
2. Take the path point $k_l$ that is $s_{lead}$ further on.
3. Predicted heading $\hat\psi = \psi_{b,t} + R$ and folded heading error
   $e = \mathrm{fold}(\mathrm{wrap}(\theta_{k_l} - \hat\psi))$, positive when the path
   direction is to the left.
4. Speed along the path $v_s = v_{b,t} \cos(\hat\psi - \theta_{k_l})$ (positive both forwards
   and in reverse) and the excess turn rate $\varepsilon = \omega_{b,t} - \kappa_{k_l} v_s$.
5. Penalty:

$$
p =
\begin{cases}
|\varepsilon| & \text{if } |e| \le \delta \\
\max(0, -\varepsilon) & \text{if } e > \delta \\
\max(0, \varepsilon) & \text{if } e < -\delta
\end{cases}
$$

with $\delta$ = `deadband`. The trajectory's cost is the weighted mean over the $N$ points
considered (points skipped for `max_lateral` count as 0), with $P$ = `cost_power` and $w$ =
`cost_weight`:

$$
C_b = \frac{w}{N} \sum_{t} p_{b,t}^{\,P}
$$

```mermaid
flowchart TD
    A["score(data)"] --> B["update the command history and predict the pending rotation R"]
    B --> C{"enabled and farther than threshold_to_consider from the goal?"}
    C -- "no" --> Z["return, no cost"]
    C -- "yes" --> D{"path has at least 2 points?"}
    D -- "no" --> Z
    D -- "yes" --> E["closest path point, arc length, direction and curvature"]
    E --> F["lead distance = abs(v) * (delay + tau)"]
    F --> G["for each trajectory and every n-th point within horizon"]
    G --> H["match path point by arc length travelled"]
    H --> I{"farther than max_lateral from it?"}
    I -- "yes" --> G
    I -- "no" --> J["path direction lead distance further on"]
    J --> K["predicted heading = yaw + R, folded error e"]
    K --> L["excess = wz - curvature * speed along path"]
    L --> M{"abs(e) within deadband?"}
    M -- "yes" --> N["penalty = abs(excess)"]
    M -- "no" --> O["penalty = excess turning further from the path, else 0"]
    N --> P["sum penalty ^ cost_power"]
    O --> P
    P --> G
    G --> Q["cost = cost_weight * sum / number of points, added to data.costs"]
```

## Parameters

All parameters are under the critic's namespace, e.g. `FollowPath.HeadingDampingCritic.*`.

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `enabled` | bool | true | Enable the critic (common to all critics). |
| `cost_power` | int | 1 | Power applied to each trajectory point's penalty. |
| `cost_weight` | double | 30.0 | Weight applied to the critic's cost. |
| `threshold_to_consider` | double | 0.6 | Distance to the goal (m) below which the critic is off; the goal critics take over. |
| `deadband` | double | 0.035 | Predicted heading error (rad) within which any turn beyond the path's curvature costs; outside it only turning further away does. 0 disables that part. |
| `delay` | double | 0.18 | Dead time (s) from MPPI's command to the start of the turn (velocity smoother + base). |
| `tau` | double | 0.16 | Time constant (s) of the first-order turn lag. |
| `gain` | double | 1.0 | Steady-state ratio of measured to commanded angular velocity. |
| `horizon` | double | 1.0 | Only trajectory points up to this far ahead (s) are scored. |
| `max_lateral` | double | 0.3 | Trajectory points further than this (m) from the matched path point are skipped. |
| `tangent_window` | double | 0.15 | The path direction at a point is taken from the path points this far (m) either side. |
| `curvature_window` | double | 0.3 | The path curvature at a point is its direction change over this much path (m) either side. |
| `trajectory_point_step` | int | 2 | Score every n-th trajectory point. |
| `debug` | bool | false | Log the last command, the pending rotation, the lead distance and the cheapest sample's cost once a second. |

The defaults for `delay`, `tau` and `gain` are typical of a differential-drive base behind a
velocity smoother. Measure your own (next section).

## Example configuration

```yaml
controller_server:
  ros__parameters:
    FollowPath:
      plugin: "nav2_mppi_controller::MPPIController"
      open_loop: true      # required: the critic reads the previous command from state.speed
      critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                "PathAlignCritic", "PathFollowCritic", "PathAngleCritic",
                "HeadingDampingCritic"]
      HeadingDampingCritic:
        enabled: true
        cost_power: 1
        cost_weight: 30.0
        threshold_to_consider: 0.6
        deadband: 0.035
        delay: 0.18
        tau: 0.16
        gain: 1.0
        horizon: 1.0
        max_lateral: 0.3
        tangent_window: 0.15
        curvature_window: 0.3
        trajectory_point_step: 2
        debug: false
```

## Measuring the dead time and the lag

The model runs from **MPPI's output** to the **turn rate**, so measure between the controller's
command (the topic the controller server publishes, before any velocity smoother) and the gyro
(IMU angular velocity z). Wheel odometry also works but may add its own filtering delay.

1. Record both topics (`ros2 bag record`) with the robot on its normal floor, at its normal load.
2. Command a few steps of the turn rate, for example 0 -> 0.5 -> 0 -> -0.5 -> 0 rad/s, each held
   for 2 s, through the same chain the controller uses (velocity smoother included).
3. For each step:
   - `delay` = time from the command step to the first visible gyro response,
   - `tau` = further time until the gyro has covered 63 % of the step,
   - `gain` = settled gyro rate / commanded rate.
4. Better: fit the model above to a normal drive by least squares (grid over `delay`, simulate
   the lag for each `tau`, compare with the gyro). This uses many small steps instead of a few
   large ones and averages the noise.

Use the median over several steps. If the base's acceleration limits are reached during the
step (a ramp rather than an exponential), use smaller steps; the critic's model is linear.

## Tuning notes

- Enable `debug` and check the logged pending rotation while the robot swings: it should be a
  few degrees and change sign with the command.
- Start with the default weight and compare the number of angular-velocity reversals per minute
  and the overshoot past the path direction with and without the critic. On one test robot, in
  a simulation with the measured delay, a weight of 20 reduced reversals by 22 to 35 % and the
  mean overshoot from about 5 to 1.4 degrees without changing route times.
- Too high a weight over-damps: the heading corrects slowly, and in narrow passages the robot
  can stall because every heading correction costs. On the same robot, 30 already corrected the
  heading too slowly when lining up for one tight passage, and 60 stalled in a narrow doorway. Lower the weight,
  or the `deadband`, if that happens.
- Overestimating `delay` / `tau` predicts too much rotation and over-damps; underestimating
  them leaves part of the overshoot. Measure rather than tune them.
- `horizon` of 2 to 4 times `delay + tau` is enough; the overshoot is a near-term effect.
- Change one parameter per test run; the swing is sensitive to the balance with the heading
  critics.

## Interaction with the stock critics

- **PathAngleCritic / PathAlignCritic**: keep them; they pull the robot towards the path. This
  critic only removes their tendency to keep turning past the path direction, and leaves turns
  towards the path free.
- **TwirlingCritic**: charges every angular velocity, so it also damps the swing, but it
  charges turns towards the path and turns that follow a bend, and can stall the robot at sharp
  corners. This critic charges only the excess turn that would overshoot the predicted path
  direction, so the two should not be needed together.
- **GoalAngleCritic / GoalCritic**: the critic is off within `threshold_to_consider` of the
  goal, so it does not interfere with the final alignment. Keep `threshold_to_consider` at
  least as large as the goal critics' own.
- **PathFollowCritic**: points further than `max_lateral` from the path are skipped, so getting
  back to the path is left to it.

## Limitations

- Requires `open_loop: true` (see above).
- The command is time-stamped with the previous `score()` call, not with the actual publish
  time; with `iteration_count > 1` the same command is appended once per iteration (harmless,
  the value is the same).
- The model is linear: acceleration limits in the velocity smoother or the base, and the
  direction-dependent friction of a real base, are not modelled.
- The pending rotation is the same for all trajectories and assumes the command goes to zero
  now; the sampled trajectory's own turn is added on top by the rollout.
- The path point matched to a trajectory point is the one at the same arc length from the point
  closest to the robot, not the perpendicular projection; `max_lateral` is the distance to that
  point. The closest point is a global search, so on a self-crossing path it can jump.
- `cost_power` is applied to each point's penalty before averaging, unlike the stock critics,
  which apply it to the weighted sum.
- Only `vx` and `wz` are used; the lateral velocity of a holonomic base is ignored.
- Fixed internal constants: 0.5 s history gap reset, 2 s history length, 5 cm minimum path
  length for the curvature.

## Offline test harness

`test/damping_test.cpp` builds synthetic cases (a fan of constant `(vx, wz)` rollouts on a
straight path or a 1 m radius bend, with a given command history) and prints the predicted
pending rotation and the cost of each turn rate. Parameters are passed as `name=value`, e.g.
`damping_test cost_weight=30.0 deadband=0.035`.
