# Step 5 — Dock pose availability away from the center

Start the enlarged-camera X500 in the dock world, leave it landed and disarmed,
and run the benchmark from another terminal:

```bash
bash scripts/launch_x500.sh dock
bash scripts/benchmark_dock_offsets.sh logs/dock-offset-new
```

Use a new output directory for each benchmark. The script moves the disarmed
model between starts using Gazebo's pose service, lets the position estimator
settle, and records a PX4 takeoff, position hold, and standard landing. It
keeps the ArUco pad fixed and returns the disarmed model to the pad after
the final run.

The three starts are 0.45 m east at world yaw 0°, 0.65 m east and 0.65 m
north at yaw 45°, and 1.35 m west at yaw 90°. Yaws use the Gazebo ENU frame.
Each recording contains camera frames, calibration, and timestamped poses.
The evaluator reports accepted poses, missing markers, and rejected poses
across the entire recording and separately for frames matched to a model
height of at least 2 m.

The benchmark changes both offset and heading, so it measures the combined
effect of each tested start. The script requests PX4 position hold after
takeoff. The pose estimates are evaluated offline.

## Measured results

All three trials took off, hovered, landed, and disarmed. Pose counts
below include only frames with nearby Gazebo ground truth. Heights refer
to the model origin in the Gazebo world.

| Start offset and yaw | Accepted at 2 m or above | Accepted from 1 to 1.5 m | Accepted below 0.5 m |
| --- | ---: | ---: | ---: |
| 0.45 m east, 0° | 133/133 | 14/14 | 0/213 |
| 0.92 m northeast, 45° | 56/56 | 1/17 | 0/220 |
| 1.35 m west, 90° | 79/127 | 2/15 | 0/193 |

The first two trials had 95th-percentile position errors of 1.1 cm and
0.9 cm among accepted estimates. The third had 2.2 cm error at the
95th percentile. Its actual distance from the pad varied from 0.43 m to
2.38 m at 2 m height and above, so its availability is a result for that
flight path.

A separate run spawned the model directly at 1.35 m west with yaw 0°.
All 127 matched frames at 2 m or above had an accepted pose, and the
95th-percentile position error among all accepted estimates was 1.3 cm.
The flight ended landed and disarmed. The recorder reported a native
shutdown error after writing its output. The files were processed
successfully, and a short recording passed after releasing the Gazebo
transport node explicitly during recorder cleanup.

The lower-height results support aligning horizontally before descent
and holding or reacquiring when the marker is lost. A vision controller
still needs to demonstrate those behaviors in closed loop.

Raw data, flight transcripts, and per-frame results are in the local
`logs/dock-offset-baseline/` directory.
