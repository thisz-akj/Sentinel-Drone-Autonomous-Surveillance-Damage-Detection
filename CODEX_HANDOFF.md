# Sentinel Drone — terminal Codex handoff

Updated: 6 December 2026, Asia/Kolkata.

## Latest result

The basic X500 flight checkpoint passed. Gazebo was restarted visibly, and PX4
verified takeoff, hover at approximately 2.5 m, touchdown, and automatic
disarming. See [the Step 2 record](docs/step-2.md) for commands and evidence.
The downward-camera checkpoint also passed. See [the Step 3 record](docs/step-3.md)
for the dock world, camera recorder, and scripted flight. The live Gazebo
camera view and the first calibrated ArUco pose evaluation are documented in
[Step 4](docs/step-4.md). Pose availability across offset starts is documented
in [Step 5](docs/step-5.md). The dock now uses [AprilTag 36h11 with a live pose
overlay](docs/apriltag-landing.md). The first [closed-loop AprilTag landing
with hold and reacquisition](docs/apriltag-autoland.md) passed in SITL.
The first verification covered an offset start and brief pose loss. A
subsequent 60° heading retest landed successfully with the revised 1.75 m
PX4 handoff threshold. The [warehouse inspection baseline](docs/warehouse-inspection.md)
now records a fixed forward-camera pass, returns to its raised AprilTag
launch pad, and produces local location-tagged rust candidates. The
inspection capability includes a trained ONNX segmenter, an official
held-out benchmark, live confirmation capture, PX4-estimated finding
locations, and a local review report. See [the project README](README.md)
and [the segmentation record](docs/rust-segmentation.md). The ResNet-18
transfer model reached 0.779 test IoU and passed a full warehouse mission.
Use `INSPECTION_MODEL_DIR=models/rust-resnet18` to select it.
Video production
has been deferred at the user's request.
The restart
instructions and prior observations below are retained for reference.

## Your task now

Continue working in `/home/azad/github/Corrosion_Inspection_Drone`.
The user wants you to stop the existing project simulation, restart it, and show
the X500 running in a visible Gazebo window. Then verify takeoff, hover, and
landing. Do the work directly where your terminal permissions allow; explain
actual blockers instead of repeatedly asking the user to run commands.

Work step by step and explain what each stage achieves. Do not jump to neural
network training before the flight and camera baseline works. The wider roadmap
below is context; the immediate task is completing step 2 and verifying flight.

## Project objective

Build a simulated autonomous mission: a quadrotor takes off from a stationary
dock, follows a fixed route along steel panels, detects visible corrosion with
segmentation, pauses for a second image at suspect patches, returns, and lands
using a downward camera. Develop inspection and landing independently before
integrating them. Establish ArUco landing first, then replace the marker with
learned ordered dock keypoints and calibrated pose estimation.

Initial scope: one drone, one dock, a few panels, RGB cameras, offline training,
and one active low-resolution camera per mission phase. Corrosion means visible
surface appearance, not structural integrity or remaining material thickness.

## Machine and software

| Item | Verified information |
| --- | --- |
| CPU | Intel Core Ultra 5 225H, 14 logical CPUs |
| RAM | 16 GB nominal, approximately 14 GiB reported by Linux |
| Graphics | Intel Arrow Lake-P integrated graphics; no discrete GPU identified |
| OS | Ubuntu 24.04.5 LTS, x86_64 |
| ROS | ROS 2 Jazzy at `/opt/ros/jazzy` |
| Gazebo | Harmonic, Gazebo Sim 8.15.0 |
| Python | 3.12.3; project environment is `.venv` |
| Vision | System OpenCV 4.6.0 includes ArUco; NumPy and ROS cv_bridge available |
| Disk | Approximately 71 GiB free before PX4 downloads/build; recheck now |
| Swap | 4 GiB at initial audit |

System Python packages are not necessarily importable inside `.venv`. Check
before adding perception dependencies. ROS-Gazebo bridge packages, MAVSDK, and
Micro XRCE-DDS Agent were absent during the initial audit; recheck when needed.
Do not reinstall Ubuntu, ROS, or Gazebo. Benchmark performance before upgrades.

## Files already created

| Path | Purpose |
| --- | --- |
| `scripts/setup_px4.sh` | Installs SITL dependencies, downloads pinned PX4, creates `.venv` |
| `scripts/ensure_px4_tags.sh` | Fetches NuttX tags required by PX4 version generation |
| `scripts/launch_x500.sh` | Builds/launches basic X500; `down` selects downward-camera model |
| `docs/setup-audit.md` | Historical step-1 findings, before installation |
| `docs/step-2.md` | Initial launch instructions and missing-tag repair |
| `external/PX4-Autopilot/` | Downloaded PX4 checkout and build |
| `logs/` | Setup commit and Python environment records, when generated |

Important: the two existing documents describe earlier checkpoints and are now
partly stale. The current status below supersedes their statements that PX4 has
not been installed/built. Update them after observing the next successful run.

`.gitignore` excludes `external/`, `.venv/`, `logs/`, and Python caches.
At inspection, Git reported `/home/azad/github` as the repository root, rather
than this project directory. Inspect boundaries before staging or committing;
never stage or modify unrelated sibling projects. Do not create a new repository
or change the parent repository as part of this simulation task.

## Current verified state

- PX4 is pinned to **v1.16.0**, commit
  `6ea3539157ca358c70a515878b77077af7d4611d`. Keep this baseline during debugging.
- `external/PX4-Autopilot/build/px4_sitl_default/bin/px4` exists and is executable.
- The main SITL build completed. The last launch required only the simulation
  target, not a full compile.
- A previous run produced a PX4 ULog at
  `external/PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-12-05/19_29_20.ulg`.
- Parsing that ULog with `.venv/bin/python` and `pyulog` showed 85.1 seconds of
  data, valid local-position flags by the end, and `landed=1` throughout.
  Local z stayed approximately -0.069 to +0.161 m. This is evidence of a ground
  simulation run, **not evidence of takeoff or successful landing control**.
- `/home/azad/.gz/auto_default.log` showed Gazebo GUI plugins and Ogre2 rendering
  scene initialized, followed by GUI shutdown. This is not a visual inspection
  of the drone or a performance benchmark.
- The latest restart attempt printed:

  ```text
  INFO [px4] PX4 server already running for instance 0
  ```

- `/tmp/px4_lock-0` and `/tmp/px4-sock-0` existed. PX4 checks an actual `fcntl`
  lock, not just file existence. Do not delete these blindly to bypass an active
  instance.
- Process state may have changed since these observations. Reinspect it.

## Previous failures and fixes

### 1. Missing NuttX release tags — fixed

The initial setup used shallow submodules. NuttX had no release tags, and
`src/lib/version/px_update_git_header.py` crashed with `IndexError` when indexing
an empty regex result for `nuttx_git_tag`.

`scripts/ensure_px4_tags.sh` now fetches tags when missing, and both setup and
launch invoke it. NuttX release tags are now present, and header generation
passed. No upstream PX4 source patch or clean rebuild was needed.

### 2. OpticalFlow download — subsequently passed

The next build needed to clone `https://github.com/PX4/PX4-OpticalFlow.git` during
its CMake ExternalProject step. It failed in the restricted ChatGPT shell, but
the user's normal terminal completed the build afterward. Additional downloads
may still be needed for other targets; inspect errors rather than reinstalling.

### 3. Restrictions of the previous agent session

The previous ChatGPT shell could read project/host files but could not resolve
GitHub, elevate with sudo, access the desktop display, or see host processes.
`ps` listed only its own sandbox processes. `gz topic -l` failed with
`error in getifaddrs: Unknown error -1`. These were execution restrictions, not
proof that the user's machine lacked networking or graphics.

Terminal Codex may have different permissions. Check its actual capabilities.
Use the supported permission mechanism if required and available. Do not bypass
sandbox boundaries. If a privileged installation is genuinely needed, explain
the exact operation; do not ask for or store the user's sudo password.

## Immediate procedure: restart and show the simulation

1. Read applicable `AGENTS.md` instructions and the existing scripts. Confirm cwd.
2. Check available RAM/disk, display environment, and actual host processes:

   ```bash
   pwd
   free -h
   df -h .
   printenv DISPLAY WAYLAND_DISPLAY XDG_RUNTIME_DIR
   ps -eo pid,ppid,comm,args | grep -E '[p]x4|[g]z sim|[g]z-sim'
   ```

3. Identify this project's PX4 instance by executable path/cwd. The user explicitly
   authorized stopping the current simulation and restarting it. Prefer graceful
   shutdown using its existing terminal. Otherwise send SIGTERM to identified
   project processes, wait briefly, and inspect again. Stop related Gazebo
   processes only after identifying them. Avoid broad kills of unrelated apps,
   blind lock-file removal, or creating a second PX4 instance to evade the lock.
4. Relaunch in a persistent terminal attached to the user's desktop:

   ```bash
   cd /home/azad/github/Corrosion_Inspection_Drone
   bash scripts/launch_x500.sh
   ```

   The launcher activates `.venv`, checks NuttX tags, sets
   `CMAKE_BUILD_PARALLEL_LEVEL=2`, and runs `make -j2 px4_sitl gz_x500`.
   Avoid repeating `setup_px4.sh` unless dependencies are actually missing.
5. Confirm the visible Gazebo window contains the X500, physics is advancing,
   and PX4 reaches `pxh>`. Use an available supported screenshot/display tool to
   show the real simulator if possible. Do not substitute a generated drone
   image or claim visual confirmation based only on logs.
6. Verify preflight readiness. At the PX4 shell, not Bash:

   ```text
   commander check
   commander takeoff
   ```

   Check this release's command help if needed. If takeoff requires a separate
   arm command, follow the documented sequence only after checks pass. If a
   ground-station link is required, inspect the reported failure and connect a
   suitable ground station; do not force arming or disable checks indiscriminately.
7. Observe climb and hover; capture altitude/state evidence. Then:

   ```text
   commander land
   ```

   Confirm touchdown and disarming from telemetry/logs. Do not stop an airborne
   run simply to restart another variant. Leave a stable visible simulator when
   practical, and tell the user its state.
8. Record exact commands, results, any fixes, and log/screenshot paths in project
   docs. Report which criteria passed and which remain unverified.

### Acceptance criteria for step 2

- One project PX4 instance and its Gazebo simulation, without startup conflict.
- X500 visible in Gazebo; simulation time advancing.
- PX4/Gazebo bridge initialized and valid position estimates available.
- Takeoff, brief stable hover, and landing verified, or a specific preflight
  blocker diagnosed with evidence.
- Repeatable launch command documented. Capture simulator real-time factor,
  memory use, and rendering performance where accessible.

## Next stage after the user sees the basic model working

Stop the basic run cleanly before launching the downward camera:

```bash
bash scripts/launch_x500.sh down
```

This selects `gz_x500_mono_cam_down` but currently uses the default world. Inspect
the pinned release's supported world-selection mechanism before adding the ArUco
world. Start one camera at roughly 640x480 and 10–15 FPS, subject to measurement;
these are proposed settings, not verified current sensor settings.

Then build a Python takeoff/hover/land controller and recorder. Choose one control
interface (MAVSDK is a candidate) after checking compatibility. ROS 2 can handle
camera bridging and logging. Do not maintain multiple flight command paths
without need. Keep control heartbeat scheduling independent of image inference.

The first reusable deliverable is a repeatable short flight over the pad with
timestamped downward frames, camera intrinsics/extrinsics, vehicle ground-truth
pose, PX4 state, setpoints, and mission events. Use simulation timestamps and
document coordinate transforms, including camera optical frame, Gazebo/ROS ENU,
and PX4 NED/FRD. Ground truth is for labels/evaluation, not final docking control.

## Remaining roadmap

| Stage | Implementation | Evaluation |
| --- | --- | --- |
| ArUco landing | Detect ordered marker corners; calibrated planar pose estimation; transform camera estimate to control frame; acquire/align/descend/hold/reacquire/abort states | Touchdown error, completion rate, landing time over starting offsets/headings; stale-estimate and loss-of-view tests |
| Corrosion inspection | Forward RGB camera, textured panels, labeled masks and look-alikes; small segmenter trained offline; temporal confirmation and duplicate-stop suppression | Patch coverage, missed patches, false alerts, extra mission time against a fixed-route baseline |
| Markerless docking | Known-size asymmetric dock, consistently ordered learned keypoints, projected simulator labels, visibility checks, calibrated pose estimation | Compare against ArUco under matched starts, lighting, and brief loss of view; remove marker during markerless evaluation |
| Full mission | Takeoff, fixed-route inspection, confirmation stops, return, visual docking, report | Replayable images/predictions/state changes; flagged patches and touchdown result |

Reuse the same pose-estimate contract and landing controller for ArUco and learned
keypoints. Reject implausible/ambiguous planar pose estimates and stale messages.
Begin with conservative alignment/descent control. Every mission state needs a
timeout and a clear failure outcome.

For corrosion, keep altitude/standoff fixed using the known route/panel geometry
initially; detections request photos, not monocular distance estimates. Use train,
validation, and test splits by scene/flight, with held-out textures, lighting,
and backgrounds. Do not randomly split adjacent frames. Train on saved frames,
benchmark inference offline, then connect it to the mission. Use a cloud GPU if
training is too slow on this laptop.

## Official references

- https://docs.px4.io/v1.16/en/dev_setup/dev_env_linux_ubuntu
- https://docs.px4.io/v1.16/en/sim_gazebo_gz/index
- https://docs.px4.io/v1.16/en/sim_gazebo_gz/vehicles
- https://docs.px4.io/v1.16/en/sim_gazebo_gz/worlds
- https://docs.px4.io/v1.16/en/flight_modes/offboard
- https://gazebosim.org/docs/harmonic/ros_installation/
- https://github.com/PX4/PX4-gazebo-models

Use documentation matching the pinned PX4 release when choosing commands. Keep
user-facing explanations focused on what was observed, what changed, and what
remains to be verified.
