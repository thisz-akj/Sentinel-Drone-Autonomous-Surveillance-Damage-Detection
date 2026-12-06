# Step 2: PX4 X500 in Gazebo

## Status

Verified on 6 December 2026 (Asia/Kolkata) with PX4 v1.16.0 and Gazebo Harmonic.
One PX4 instance and its Gazebo server and GUI launched successfully. The mapped
Gazebo window showed the X500 (`x500_0`), and the bridge provided valid horizontal
and vertical position estimates.

A local MAVLink ground station heartbeat cleared the reported ground-station
preflight failure. The simulated X500 took off and held position. Hover samples
5.09 simulated seconds apart showed heights of 2.45 m and 2.50 m above the local
NED origin and about 3.5 cm of horizontal displacement. After the land command,
PX4 reported touchdown and automatic disarming with no failsafe.

Gazebo reported a real-time factor of 1.0003 at 55.85 s simulation time. The
observed resident memory was about 22 MiB for PX4, 190 MiB for the Gazebo server,
and 533 MiB for the GUI. Mesa reported hardware-accelerated Intel rendering.
Frame rate was not measured.

Runtime evidence is local under `logs/` as `step-2-launch.log`,
`step-2-flight.log`, and `step-2-gazebo.png`. PX4 closed the flight ULog at
`external/PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-12-05/19_45_31.ulg`.

## Setup and launch

The scripts use PX4 v1.16.0 as a fixed initial baseline, Gazebo Harmonic already
installed on the machine, and a project-local Python virtual environment. This is
not a claim that v1.16.0 is the latest PX4 release. Hardware firmware toolchains
and ROS flight-control middleware are not needed for this initial SITL launch.

```bash
cd /home/azad/github/Corrosion_Inspection_Drone
bash scripts/launch_x500.sh
```

For a fresh setup, run `bash scripts/setup_px4.sh` once before launching.
It installs system build/media dependencies using sudo, downloads
PX4 and its submodules, and installs its Python requirements into `.venv`.
Gazebo and ROS are retained. Initial compilation uses two build jobs to reduce
memory pressure. Source and build downloads need internet access.

## Check the result

### Missing NuttX tags on an existing shallow checkout

If `px_update_git_header.py` fails with `IndexError` when computing
`nuttx_git_tag`, the shallow NuttX submodule has no release tags. The setup and
launch scripts now check and fetch these tags automatically. To repair separately:

```bash
bash scripts/ensure_px4_tags.sh
bash scripts/launch_x500.sh
```

This preserves the checked-out submodule commit and avoids modifying PX4 source.
An internet connection to GitHub is required. No clean rebuild is necessary for
this failure; the build can resume after fetching tags.

Expected: Gazebo opens with the X500 on the ground and the terminal reaches a
`pxh>` prompt. Compilation and model spawning alone do not demonstrate flight.

For a manual simulated flight, wait for the estimator to initialize, then enter
these commands individually at `pxh>` (not in Bash):

```text
commander check
commander takeoff
```

If takeoff is rejected, read the preflight messages; do not force arming. Once
the simulated drone has climbed and is holding position, enter:

```text
commander land
```

Observe touchdown and automatic disarming before stopping the simulation with
Ctrl+C. If PX4 reports a missing ground-control connection, connect a ground
station on UDP port 14550. The verification used the following minimal local
heartbeat in a separate terminal for the duration of the flight:

```bash
.venv/bin/python - <<'PY'
import time
from pymavlink import mavutil

link = mavutil.mavlink_connection(
    "udpin:127.0.0.1:14550", source_system=255, source_component=190
)
if link.wait_heartbeat(timeout=8) is None:
    raise SystemExit("No heartbeat received from PX4")
while True:
    link.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0, 0, 0,
    )
    time.sleep(0.5)
    link.recv_match()
PY
```

From another terminal in the project root, capture position, land detection,
and arming state during hover and after landing:

```bash
px4_bin=external/PX4-Autopilot/build/px4_sitl_default/bin
"$px4_bin/px4-listener" vehicle_local_position
"$px4_bin/px4-listener" vehicle_land_detected
"$px4_bin/px4-listener" vehicle_status
```

After the basic vehicle works, stop it and launch the downward-camera variant:

```bash
bash scripts/launch_x500.sh down
```

Do not run two instances concurrently in this initial setup. The camera variant
uses the default world here; adding the ArUco world is a subsequent configuration
step. Camera images and camera-enabled simulator performance remain unverified.

## References

- https://docs.px4.io/v1.16/en/dev_setup/dev_env_linux_ubuntu
- https://docs.px4.io/v1.16/en/sim_gazebo_gz/index
- https://docs.px4.io/v1.16/en/sim_gazebo_gz/vehicles
