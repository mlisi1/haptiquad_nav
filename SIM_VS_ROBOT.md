# Simulation vs real robot: what differs

`main` = simulation (paper sweeps `*_event2`), `real_robot` = hardware. Both use
the same HaptiQuad library (`haptiquad` 065ca2c) and wrapper (`haptiquad_ros`
d14771d), the same planner code and planner/costmap configs, and the same
classifier code (`classification_decision: event`). Keep this list current
whenever a parameter or behaviour is changed on only one branch.

## Classifier and timing parameters

Identical unless listed here (effective values: `contact_probe.yaml`, plus
`contact_probe_robot.yaml` on the robot).

| Parameter | Simulation | Robot | Why |
|---|---|---|---|
| `classification_force_threshold_n` | 100 N | 130 N | Each from its own reference pushes: Gazebo push limit ~134-154 N, mass/mu sweep boundary; robot: sliding 27 kg box 75-111 N vs wall 152-159 N (2026-11-05). |
| `probe_push_depth` | 1.5 m | 0.7 m | Sim: with 0.7 the planner's slow-down ramp cuts the push to ~0.87 x probe_speed (~0.10 m/s). 1.5 m was chosen because boxes seemed not to break free below ~0.1 m/s; the real cause was Gazebo ODE auto-disable (fixed in the eval harness, 2026-12-10), so 0.7 would probably work in sim too. Kept at 1.5 m because the final `*_event2` runs used it. Effect: sim pushes ~20% faster after contact. |
| Wrench filter | 50 samples | 0.125 s (samples from the measured rate) | Same window at the sim's 400 Hz. |
| Wrench bias | none | 5 s standing calibration, subtracted (base frame) | Real drive friction / model error gives a constant offset; the sim has none. |

## Perception

| | Simulation | Robot |
|---|---|---|
| Lidar height band | base frame, -0.10 to 1.20 m (~0.45 m above ground) | along gravity, from -0.45 m (~0.10 m above ground) |
| Self filter | range only (`cloud_range_min` 0.55 m) | plus a body/feet box [-0.55, 0.55] x [-0.35, 0.35] m |
| Navigation frame | `map` (SLAM pose, /slam/pose) | `odom` (pose from TF) |

## Robot only (safety and operation; not in any simulation run)

- `nav_supervisor` preflight + health topic; `cmd_vel_gate` instead of `twist_stamper`.
- Collision stop outside probing (40 N, 0.3 s hold; 1.5 s grace at backup start).
- Input staleness checks, `CALIBRATING`/`HALTED` states.
- Operator joystick takeover aborts the mission.
- Probing only during a mission; goals not owned by a mission are cancelled;
  obstacle memory kept across goals.
- `grass_mode` (off by default, untested).

## Simulation only

- `eval_mode` hooks (reset service, live parameter overrides, injected known
  solids for the classical baseline) used by `haptiquad_nav_eval`.
- Objects: Gazebo boxes/cylinders, ODE friction, 1 m tall; ground-truth
  movable/solid from mu*m*g.
