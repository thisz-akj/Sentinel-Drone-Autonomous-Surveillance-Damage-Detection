# Step 3 — Downward camera and dock flight

The pinned PX4 downward-camera X500 flew a takeoff, hover, and landing in
Gazebo over a stationary pad centered at the world origin. The pad is 1.2 m
wide and carries a 0.90 m ArUco marker from `DICT_4X4_50`, ID 0. It is a
visual target painted on the ground plane. PX4 flew the same position hold
and landing used in Step 2. Camera processing was offline.

## Repeat the flight

Stop the previous simulator after it lands and disarms. From the project
root, launch the dock world in a desktop terminal:

```bash
bash scripts/launch_x500.sh dock
```

The launcher generates the dock world under `logs/` from the pinned PX4
default world and starts Gazebo separately before PX4 connects. The current
dock model is enlarged by 1.5× in all three dimensions. The launcher generates
its meshes' scale factors, collision dimensions, and component offsets from the
pinned model under `logs/dock-models/`. It retains the original masses, scales
inertias by 2.25×, and scales the motor reaction-moment coefficients by 1.5×.
The camera mount moves with the airframe, while its field of view and image
size stay the same. The pad and marker dimensions are unchanged. It uses the
system Python OpenCV ArUco bindings for world generation and the installed
Gazebo Harmonic Python bindings for recording.

When the camera topic is available, start recording in a second terminal.
Use a new recording directory for each run.

```bash
/usr/bin/python3 scripts/record_dock.py logs/dock-flight-new --seconds 55
```

Immediately start the flight from another terminal. The script maintains the
local ground-station heartbeat on port 14550, checks preflight, commands
takeoff, holds briefly, commands landing, and checks touchdown and disarming.
Keep UDP port 14550 available for this script.

```bash
set -o pipefail
.venv/bin/python scripts/fly_dock.py | tee logs/dock-flight-new/px4-telemetry.log
```

## Data and coordinate conventions

- `frames/` contains RGB camera images saved as JPEG. Each filename is a
  Gazebo simulation timestamp in nanoseconds. The recorder limits writes to
  10 frames per simulated second. The upstream sensor still renders
  1280×960 at a configured 30 Hz.
- `camera_info.json` holds Gazebo's camera calibration. This run reported
  focal lengths of approximately 539.94 px on both axes, a principal point of
  (640, 480), and zero distortion.
- `pose.jsonl` retains Gazebo's simulation timestamps and poses for the model
  and its base and camera links. The model pose is in the ENU world frame.
  The link poses are relative to the model. The camera link is approximately
  0.15 m above the current model origin (0.10 m in the original recordings)
  and rotated +90° about its y-axis.
- For pose estimation, OpenCV uses the optical axes x right, y down, z
  forward. Convert an optical vector to Gazebo camera-link axes as
  `(z, -x, -y)` before applying the link and model rotations. PX4 local
  position uses NED axes. A world ENU vector `(e, n, u)` maps to
  `(n, e, -u)`. Apply the appropriate origin offset when transforming
  positions. PX4 body vectors use FRD axes.
- The flight transcript contains sampled PX4 states with their boot-time
  timestamps. The SITL ULog contains higher-rate states and setpoints.
  Camera-to-pose matching uses Gazebo timestamps directly. The recorder
  does not align PX4 timestamps or interpolate poses.

## Results

The 1.5× model passed a separate takeoff, hover, touchdown, and automatic
disarm check with the existing PX4 tuning. The last two hover samples were
approximately 2.41 m and 2.43 m above the PX4 local reference.
See `logs/dock-large-flight.log` and `logs/dock-large-launch.log`.

The earlier recordings below used the original-size X500. The first recording
captured 551 frames over 55.0 simulated seconds and
2,776 pose messages. Matching frames to their nearest model pose within
30 ms, OpenCV detected ID 0 in all 128 matched images where the model was
at least 2 m above the world origin. Gazebo reported a real-time factor of
1.0007 in a spot check with recording active. Rendering frame rate was not
measured.

The repeat run with both project scripts captured 500 frames and 2,516 pose
messages. PX4 held approximately 2.53 m above its local reference and
confirmed touchdown and disarming. Its recording is in `logs/dock-flight-02/`
with telemetry in `logs/step-3-repeat-flight.log`.

Local evidence is in `logs/dock-flight-01/`, `logs/step-3-flight.log`,
`logs/step-3-launch.log`, and `logs/step-3-camera.jpg`. The first ULog is
`external/PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-12-05/19_55_21.ulg`.

Next, estimate the marker pose from its ordered image corners and compare it
against the recorded simulator poses before feeding it into landing control.
