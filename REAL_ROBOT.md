# Running on the real ANYmal C

Branch `real_robot`. Launch with

```bash
roslaunch haptiquad_nav navigation.launch            # platform:=robot, use_sim_time:=false
```

In simulation, use `platform:=sim use_sim_time:=true` (plus `eval_mode:=true` for
the `haptiquad_nav_eval` sweeps; `tools/run_sweep.sh` passes all three).

## Navigation frame: odom on the robot

`nav_frame` (launch arg) is the frame of both costmaps, every goal, contact
points and solid/movable marks. It defaults to `odom` with `platform:=robot`
and `map` in simulation.

- Why: on 2026-11-05 SLAM's `/slam/pose` wandered 0.72 x 0.44 m and 14.5 deg
  over two minutes with the robot standing, while `/odom` moved 3 cm. Each
  trial is a fresh launch from a repositioned robot, so odometry drift only
  builds up within one short trial.
- Localization doesn't have to run: with `odom` the supervisor skips
  `/slam/pose` and `map -> base` (`localization_inputs` /
  `localization_transforms` in `nav_supervisor.yaml`).
- Goals: the robot rviz config (`config/navigation_robot.rviz`, the default
  for `rviz:=true` on the robot) has fixed frame `odom`, so 2D Nav Goals
  arrive in `odom`. Goals in another frame are converted by
  `contact_probe_manager` when TF allows.
- `eval_mode` known-solid injection: give the corners in `odom` (or any frame
  with a TF path to it). The `odom` origin is wherever the state estimator
  started, not the start mark.
- `nav_frame:=map` brings SLAM back (and its checks).

The robot pose in `contact_probe_manager` and `debug_costmap` comes from TF
(`nav_frame -> base`), not from `/slam/pose`, which on the robot arrives at
1.4 Hz and 1.1-1.5 s after its stamp.

## Startup sequence

1. `navigation.launch` starts only `odom_bridge`, `wrench_bridge`,
   `anymal_motion_init` (e-stop clear + trekker/walk, immediately) and
   `nav_supervisor`.
2. `nav_supervisor` runs the preflight in `config/nav_supervisor.yaml`.
   - Every listed topic must publish at its minimum rate, with fresh and finite data.
   - The point cloud must not be empty.
   - `odom→base` TF must be available and recent (`map→base` and
     `/slam/pose` too when `nav_frame` is `map`).
   - `anymal_motion_init` must have reached walk mode, meaning the
     `execute_motion` action returned SUCCEEDED (within 30 s). If it doesn't,
     navigation never starts.

   All of this must hold continuously for 3 s. Until then nothing that can
   move the robot is running. The current reason is in
   `/haptiquad_nav/supervisor_status`.
3. It then starts `navigation_core.launch`: move_base, `contact_probe_manager`,
   `cmd_vel_gate`, `goal_relay`, `debug_costmap`, and rviz if requested.
4. `contact_probe_manager` stays in `CALIBRATING` for
   `wrench_bias_calibration_s` (5 s): the standing base-wrench bias (in base
   frame, so it stays valid after the robot turns) and the
   wrench rate are measured, and goals are rejected meanwhile. Samples only
   count while `/odom` says the base is still (`calibration_max_speed`,
   `calibration_max_yaw_rate`); moving it, e.g. with the joystick, restarts
   the 5 s. The log line `Calibrated: bias ... wrench rate ...` gives the
   numbers to check.

## Grass mode (untested)

`navigation.launch grass_mode:=true` is for passable clutter the lidar sees
all around, like tall grass: the robot then probes almost all the time. Off by
default, and off in every simulation sweep and hardware run so far. When on:

- probes head along the user goal's global plan (`grass_probe_lookahead`,
  1.0 m ahead), not along the robot's yaw, so repeated probes follow the route;
- a probe that reaches its goal with no contact resumes the user goal at once
  (otherwise the robot stands until `probe_timeout`, 20 s);
- the contact point is the robot pose at contact + `grass_contact_offset`
  (0.55 m) along the approach, not the lidar distance at probe entry;
- the solid mark starts at that point and is at most `grass_max_face_width`
  (1.0 m) wide, since most lidar returns near the obstacle are grass;
- `BACKING_UP` skips the rear lidar stop (`backup_min_clearance`): the grass
  behind is always closer. The rear is covered only by the collision stop, and
  only after `collision_backup_grace_s` (1.5 s, ~0.45 m at 0.3 m/s).

The contact and collision thresholds are unchanged: grass drag at probe speed
is expected to stay below them, but has not been measured.

## What stops the robot

Velocity commands reach twist_mux only through `cmd_vel_gate`. It forwards a
command only while all of these hold:

| Condition | Source |
|---|---|
| `/haptiquad_nav/health` is fresh and True | `nav_supervisor`: all inputs keep passing the preflight checks; move_base status and the probe manager heartbeat are alive |
| `/haptiquad_nav/motion_allowed` is fresh and True | `contact_probe_manager`: calibrated, not HALTED, joystick not in use, its own wrench/pose/cloud inputs fresh |
| `/odom` is fresh | needed for stuck detection |
| no latched fault | stuck controller, or a non-finite command |

When the gate closes, it sends one zero twist and then publishes nothing.
If the gate itself dies, nothing is published and twist_mux times out.

`contact_probe_manager` goes to **HALTED** in these cases:
- an input goes stale;
- the supervisor reports a problem;
- unexpected contact during a mission (`|F_xy|` > `collision_force_threshold_n`
  for `collision_hold_time` while not probing; the threshold is
  `classification_force_threshold_n` while pushing a known movable);
- `cmd_vel_gate` reports a fault.

**Operator takeover** (`operator_override_enabled`, on for the robot): moving
the radio joystick (`/joy_manager/twist`, beyond `operator_deadband_*`) during
a mission, i.e. from a user goal until move_base reports it reached, aborts
the mission without restarting anything:
- every move_base goal is cancelled and the user goal is forgotten (not
  replayed); a probe or classification in progress is dropped, a SOLID
  already decided during BACKING_UP keeps its costmap mark;
- the state machine returns to NORMAL_NAV and `motion_allowed` stays False
  while the stick is in use and for `operator_hold_time` (1 s) after, so the
  gate sends nothing;
- it is logged (`OPERATOR TAKEOVER in <state>`) and published on the latched
  `/haptiquad_nav/mission_event` (also `goal (x, y)` and `goal reached`).

Send a new goal to continue. Between missions the joystick only closes the
gate while in use, and the collision stop is off, so repositioning the robot
by hand never aborts or HALTs anything.

**Missions on the robot** (`contact_probe_robot.yaml`):
- No probing outside a mission (`probe_only_in_mission`): without a user goal
  the state machine stays in NORMAL_NAV, whatever is in front of the robot.
  Before this, a stack relaunched with the robot standing within 0.70 m of
  the box sent itself a probe goal and walked into it.
- `move_base` only runs goals a mission owns (`cancel_unowned_goals`): any
  other goal still active after 0.5 s is cancelled and logged on
  `mission_event`.
- A mission ends on SUCCEEDED, on operator takeover, and on ABORTED from
  `move_base` (no plan, e.g. a goal inside a marked solid).
- Solids and movables are remembered across goals, as in simulation
  (`forget_obstacles_on_new_goal: false`). Relaunch between trials when the
  objects are rearranged: a remembered MOVABLE is not slowed for, so moving
  more weight into it without a relaunch means hitting it at cruise speed.

Goals relative to the robot, instead of clicking:

```bash
rosrun haptiquad_nav send_goal_ahead.py 2          # 2 m ahead
rosrun haptiquad_nav send_goal_ahead.py 3 -1       # 3 m ahead, 1 m to the right
rosrun haptiquad_nav send_goal_ahead.py 2 --dry-run
```

It prints each step (master, `odom -> base` transform, subscribers). It
waits until every subscriber of `/move_base_simple/goal` the master knows
(move_base, contact_probe_manager, the bag recorder, rviz) has connected,
then checks that move_base turned it into an action goal and that
`contact_probe_manager` confirmed it on `mission_event`, and sends again
(up to 3 times) if move_base did not get it. Up to `7755f16` it waited for
any 2 connections, so with the recorder running the goal could reach only
`contact_probe_manager` (mission started, robot idle: hardware run 7).
Exit 0 means "OK: the robot is on its way", 1 that it could not send, 2 that
move_base or contact_probe_manager did not confirm.
Run it where the workspace is sourced and `/tf` is reachable.

rviz goals reach `/move_base_simple/goal` through `goal_relay.py`. The
`topic_tools/relay` used before advertised its output only on the first
message and lost it, so the first click after every launch was ignored.

A goal ends when the robot is within `xy_goal_tolerance` (0.15 m) and
`yaw_goal_tolerance` (0.10 rad). Up to `dd96d7b` the planner's
goal-reached flag was cleared by every new global plan (10 Hz, the controller
rate), so the robot often stood inside the tolerance with zero velocity and
the goal still active. It is now checked from the current pose. This is C++:
rebuild (`catkin_make --pkg haptiquad_nav`).

For a SOLID trial put the goal well past the obstacle and to one side: a goal
within about 1.4 m of the contact face (box depth 0.5 m + inflation 0.8 m)
has no plan.

HALTED cancels all goals and sets `speed_limit=0`. The reason is on
`/haptiquad_nav/halt_reason` (latched). Only a new goal resumes navigation,
and only once everything is healthy again.

Crashes: every core node is `required`, so a crash takes the core down.
`nav_supervisor` then reports health False permanently, and the stack must be
relaunched. If `nav_supervisor` itself dies, the whole launch goes down.

The joystick (twist_mux priority 20) and the hardware e-stop stay with the
operator and are independent of all of the above.

## Before the first tethered test

- `config/nav_supervisor.yaml`: measure real rates with `rostopic hz` and
  tighten the minimums (they are conservative placeholders). Check the topic
  names (`/lidar/point_cloud`, `/slam/pose`) on the robot.
- twist_mux on the robot: `cmd_vel_topic` must rank below the joystick and
  must not be shared with the native path follower.
- `config/contact_probe_robot.yaml`:
  - Check the lidar band (`cloud_height_min`, gravity-referenced) and
    `self_filter_box` against real returns in rviz, standing and walking.
    `probe_distance` (0.70), `slow_approach_distance` (0.90) and
    `backup_min_clearance` (0.70) must stay outside the box (±0.55 m),
    or obstacles vanish from the cloud right when they matter.
  - Re-derive `contact_force_threshold_n` (12 N) and
    `classification_force_threshold_n` (100 N). Both come from Gazebo with
    a generic URDF and no joint friction. First record the wrench noise
    floor standing and walking.
  - `collision_force_threshold_n` is 40 N on the robot: walking at 0.4-0.6 m/s
    peaked at 27.8 N in the 2026-11-05 bags, 2 N under the old 30 N.
- Probe timing (`probe_speed` 0.4, `contact_hold_time` 0.4, `classify_time` 0.6)
  comes from the Gazebo tuning sweep (`tuning_sweep_02`), not from hardware. For
  the first contact tests, a slower probe is the safer start and was equally
  accurate in that sweep: `probe_speed: 0.3` with `contact_hold_time: 0.6`
  gave 100% SOLID accuracy for every classify/settle value. Put both in
  `contact_probe_robot.yaml` if you want it. Below 0.3 m/s the 100 N
  classification misses solids (force still ramping when the window closes).
  On hardware that showed at 0.05-0.2 m/s (2026-11-05: the same box read
  59-118 N in the window depending on speed), so the robot config sets
  `classification_decision: event`: SOLID as soon as the force reaches the
  threshold, MOVABLE only once the robot advances again (>= half its approach
  speed) with the force below the threshold and no longer rising, SOLID after
  `classification_timeout` (4 s). Replayed on those bags it gives SOLID for
  all four pushes at any speed, and MOVABLE for a light sliding object under
  real walking noise. Simulation keeps `window`, as in the paper runs.
- Cruise speed: `normal_speed_fraction` (0.5 on the robot) caps NORMAL_NAV at
  that fraction of the planner's `max_vel_x` (0.6 -> 0.3 m/s); 1.0 = no cap,
  as in simulation. It is also the speed a MOVABLE object is pushed at after
  classification. Probing uses `slow_approach_speed` 0.15 / `probe_speed` 0.12
  from `slow_approach_distance` 1.20 m, back to cruise only beyond 1.45 m
  (`slow_approach_exit_margin` 0.25: lidar jitter at the threshold toggled
  the speed cap up to 3 times a second).
- Backing up always ends on `backup_time` in simulation (≈1.40 m from the
  solid, target 1.60 m): the planner's `slow_down_dist` (1.5 m) is longer than
  the backup. Expected; on the robot that also keeps the reverse slow.
- The global costmap is a 40×40 m rolling window (no map_server), so goals
  must be within ±20 m.
- The HaptiQuad model (`haptiquad_ros`) still uses the generic
  `anymal_c_simple_description` URDF with friction off. The bias calibration
  removes a constant offset, not model errors that depend on motion.

## Recording sessions

`rosrun haptiquad_nav record_robot.sh <profile> <name> [extra topics...]`
writes `<name>_<date>.bag` (in `$BAG_DIR`, default the current directory).
`record_robot.sh list` prints every topic per profile; `DRY_RUN=1` prints the
command only. Each profile includes the one before it:

| Profile | Adds | Use for |
|---|---|---|
| `haptiquad` | `anymal_state`, `/estimated_forces`, residuals, TF, diagnostics | estimator rate / noise / bias, offline replay |
| `push` | estimator input and wrench (no residuals), lidar, `/twist_mux/twist`, `/odom` | manual pushes without the nav stack |
| `nav` | `push` + `/slam/pose`, `/rosout`, `/haptiquad_nav/*` state, move_base goal/status/plan | autonomous runs |
| `debug` | `nav` + residuals, global/local/debug costmaps | planner problems (large bags) |

Record on the robot and `rsync` the bag afterwards: recording on a PC over
WiFi dropped messages and stalled 3-7 s at a time in the 2026-11-05 run-3
bags. The write buffer defaults to 1024 MB (`BAG_BUFFER_MB`); `COMPRESS=1`
adds `--lz4`. Keep free space on the robot's disk and stop with Ctrl-C so the
bag gets its index.
