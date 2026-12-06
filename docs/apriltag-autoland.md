# AprilTag alignment and landing in PX4 SITL

Launch the dock simulator from an offset in one desktop terminal:

```bash
PX4_GZ_MODEL_POSE=0.45,0.25,0 bash scripts/launch_x500.sh dock
```

For an offset and a deliberate heading error, set the spawn yaw in Gazebo
ENU degrees. The tag's positive x-axis points east, which is ENU yaw 0°.

```bash
DOCK_SPAWN_YAW_DEG=60 PX4_GZ_MODEL_POSE=0.45,0.25,0 bash scripts/launch_x500.sh dock
```

When PX4 is ready, run the visual approach in a second terminal:

```bash
.venv/bin/python scripts/land_on_apriltag.py
```

The script expects a landed, disarmed simulator. It uses the local PX4
MAVLink ports 14550 for the ground heartbeat and 14540 for Offboard
commands and telemetry. The Gazebo pose overlay sends accepted AprilTag
observations over loopback UDP port 14660. The raw camera recorder can
run in a separate terminal.

## Approach behavior

1. PX4 takes off and holds position near 2.5 m. The script streams
   zero-velocity setpoints before asking PX4 for Offboard mode.
2. The controller combines the tag pose with the fixed camera mount and
   PX4 attitude near the image timestamp. The horizontal displacement
   in local NED becomes a velocity command with a 0.7 s⁻¹ gain and a
   0.45 m/s speed limit. The tag's positive x-axis gives the heading
   reference. Each yaw target is limited to 0.20 rad from the measured
   heading.
3. After 0.8 s within 0.11 m horizontal error and 12° heading error,
   the controller descends at 0.23 m/s while continuing alignment.
   A missing or stale observation sends a zero-velocity setpoint and
   resets the stability timer. Reacquisition requires another stable
   interval before descent resumes. Seven seconds without a valid
   observation, or an overall approach timeout, triggers a standard
   PX4 landing at the current location and reports a failed visual
   approach.
4. At a tag distance of 1.75 m or less below the body reference, the
   controller hands off to PX4's built-in landing for final touchdown
   and checks that PX4 disarmed. This final portion uses PX4 position
   hold and landing control.

The landing controller uses image-based observations and PX4 telemetry.
Gazebo ground truth is recorded separately for evaluation.

## Original offset flight

The X500 started 0.515 m from the tag center in Gazebo ground truth.
The experiment paused the pose publisher for 1.4 seconds after visual
descent began. The controller commanded zero downward velocity, then
reacquired the tag, realigned, and resumed descent. Further intermittent
pose losses caused additional holds during the approach.

With the original 0.95 m handoff threshold, the controller handed off to
PX4 landing at a measured tag distance of
0.939 m below the body and a measured horizontal error of 0.018 m.
Gazebo measured the settled drone 0.0165 m from the tag center. PX4
confirmed touchdown and automatic disarming, and its ULog recorded
no failsafe. The run started with heading already close to the tag
heading, so it did not validate a large yaw correction.

Local evidence is in `logs/apriltag-auto-03/`,
`logs/apriltag-auto-03-flight.log`, and
`logs/apriltag-auto-03-launch.log`. The run-specific ULog is
`external/PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-12-05/20_31_38.ulg`.

## 60° heading trial

The first run aligned and centered but timed out waiting for consistent
close-range poses at the original handoff height. PX4 performed a
standard landing. The revised 1.75 m threshold allows handoff while the
tag pose remains usable and retains the stable alignment checks.

The retest started 51.48 cm from center with a 60.0° heading error. It
handed off at 1.739 m above the tag and touched down after 21.61 simulated
seconds airborne. Gazebo measured 6.43 cm of lateral error and 0.09°
heading error at touchdown. PX4 disarmed automatically without a failsafe.
Evidence is in `logs/apriltag-yaw60-retest-flight.log` and
`logs/apriltag-yaw60-retest-score.json`.
