# Sentinel Drone

### Autonomous surveillance and visual damage detection in PX4 / Gazebo

Sentinel Drone is a simulation prototype of an indoor inspection drone. A PX4 X500
quadrotor takes off from an AprilTag landing pad. It surveys steel liquid-storage
tanks inside a 3D factory hall, finds visible surface rust with an ONNX
segmentation network and steers around moving forklifts using lidar. It then
returns and lands on the pad by camera. Each run produces a review report with
the tank ID, estimated rust location, original image and annotated evidence.

![Sentinel Drone inspecting a rust-textured tank in the factory simulation](docs/images/inspection-flight.jpg)

[Example inspection report](examples/warehouse-resnet18/inspection-report.html) ·
[Structured findings](examples/warehouse-resnet18/ml_findings.json) ·
[Landing score](examples/warehouse-resnet18/landing-score.json) ·
[Project status](PROJECT_NEXT_STEPS.md)

> **Status:** research prototype, simulation only (PX4 SITL v1.16.0 + Gazebo Harmonic).
> "Rust" means visible surface appearance in camera images. It is not an estimate
> of metal loss or structural condition. Every finding needs review by an inspector.

---

## Contents

- [Key results](#key-results)
- [Features in action](#features-in-action)
- [How it works](#how-it-works)
- [Repository layout](#repository-layout)
- [Requirements](#requirements)
- [Setup](#setup)
- [Running](#running)
- [Mission outputs](#mission-outputs)
- [Training the rust models](#training-the-rust-models)
- [Demo video](#demo-video)
- [Documentation](#documentation)
- [Current status and limitations](#current-status-and-limitations)
- [Credits and licences](#credits-and-licences)

---

## Key results

| Area | Result | Evidence |
| --- | --- | --- |
| Rust segmentation (ResNet-18 U-Net) | **0.779 IoU / 0.876 F1** on the 15-image official Ostrava test split, 224 × 224 | [`models/rust-resnet18/benchmark.json`](models/rust-resnet18/benchmark.json) |
| Rust segmentation (compact U-Net) | 0.509 IoU / 0.675 F1 | [`models/rust-segmentation/benchmark.json`](models/rust-segmentation/benchmark.json) |
| Inference latency | 32.1 ms median on CPU (ResNet-18), compared with 18.4 ms (compact). Runs through OpenCV DNN without PyTorch | [`docs/rust-segmentation.md`](docs/rust-segmentation.md) |
| Warehouse panel mission (ResNet-18) | Clean panel not flagged and both rusty panels flagged. Touchdown 5.94 cm from the pad centre with no failsafe | [`examples/warehouse-resnet18/`](examples/warehouse-resnet18/) |
| AprilTag landing, 60° heading error | Started 51 cm off centre. Touchdown error 6.43 cm and heading error 0.09° | [`docs/apriltag-autoland.md`](docs/apriltag-autoland.md) |
| Seven-tank factory test (14 stations) | All stations surveyed. No false alerts and no missed rusty tank. Landed 4.39 cm from the pad centre | `logs/seven-tank-test-01/` (local) |

Comparison of segmentation methods on the held-out test split:

| Method | Rust IoU | Precision | Recall | F1 |
| --- | ---: | ---: | ---: | ---: |
| Fixed HSV threshold | 0.473 | 0.523 | 0.833 | 0.643 |
| Compact U-Net (ONNX) | 0.509 | 0.532 | 0.924 | 0.675 |
| ResNet-18 U-Net (ONNX) | **0.779** | **0.852** | 0.902 | **0.876** |

---

## Features in action

These images come from the recent three-tank simulation recording. The drone completed six survey stops on TK-101, TK-103 and TK-104, returned to the pad, and landed with **2.28 cm horizontal touchdown error**.

### Rust detection and obstacle perception

| Rust segmentation | Lidar safety buffer |
| --- | --- |
| ![Live rust segmentation on TK-104 with the surveyed region and predicted mask](docs/images/rust-detection.jpg) | ![Lidar returns around the drone and the 1.11 m safety buffer](docs/images/lidar-buffer.jpg) |
| The forward camera marks a rust candidate and records location-tagged evidence for review. | Lidar supports predictive steering during inspection. The recorded route also uses altitude-separated transit above forklift lanes. |

### Recorded route following

![Planned and flown routes for the three-tank mission with tank IDs and the landing pad](docs/images/recorded-route.png)

The dashed line is the planned route. The green line comes from the recorded Gazebo vehicle poses and includes the inspection approaches and trip back to the launch pad.

### Full seven-container map and planned route

![Planned inspection route around all seven containers with transit legs, orbit direction, survey stops and the launch and landing pad](docs/images/seven-container-planned-route.png)

The planned route launches from the pad, inspects TK-101 → TK-103 → TK-104 → TK-105 → TK-107 → TK-106 → TK-102, then returns to the pad. Blue lines and arrows show inspection orbits with eight survey stops per container, while amber lines show transit and return legs. Transit is planned at 5.7 m and inspection at 2.65 m. This is a top-down projection of the planned waypoints, not a completed flight trace. The three-container recorded mission is shown separately above.

### Visual alignment and landing

| Following camera | Downward AprilTag camera |
| --- | --- |
| ![Sentinel Drone returning above the landing pad with moving forklifts visible nearby](docs/images/return-and-landing.jpg) | ![Downward camera detecting the AprilTag and displaying the estimated pad pose](docs/images/apriltag-alignment.jpg) |
| The following view shows the drone returning to the pad. | AprilTag pose feedback guides alignment and descent before PX4 handles touchdown and disarming. |

### All five views together

![Synchronized recording with the following camera, rust segmentation camera, downward camera, route map and lidar visible together](docs/images/mission-overview.jpg)

The continuous recording keeps all five views visible. The new capture uses simulation timestamps, with camera frame gaps of at most 36 ms and lidar updating at its native 12 Hz. The recorded three-tank run passed its conservative clearance check. Broader moving-obstacle reliability still needs repeated testing.

---

## How it works

```
 ┌───────────────────── Gazebo Harmonic (factory hall world) ─────────────────────┐
 │  X500 + forward RGB cam + downward cam + 360° lidar · 7 tanks · 3 forklifts    │
 └───────┬──────────────────────┬───────────────────────┬─────────────────────────┘
         │ forward image        │ downward image        │ lidar scan
         ▼                      ▼                       ▼
 show_rust_inspection.py   show_dock_pose.py      warehouse_traffic.py
 ONNX rust segmentation    AprilTag 36h11 pose    forklift motion + lidar relay
 + HSV colour fallback     (IPPE square)          │
         │ observations (UDP 14661)  │ tag pose (UDP 14660)   │ scan (UDP 14663)
         └────────────────┬─────────┴───────────────┬────────┘
                          ▼                         ▼
                 fly_inspection.py  ──MAVLink (14540 / 14550)──►  PX4 SITL v1.16.0
                 route · confirmation · lidar steering · AprilTag landing
                          │
                          ▼
     record_dock.py → index_inspection_frames.py → export_inspection_report.py
                    → score_apriltag_landing.py → evaluate_tank_inspection.py
```

A mission runs in four stages:

1. **Survey.** The X500 flies a planned route around each tank and stops at
   inward-facing survey stations at a fixed standoff (2.5 m nominal). PX4 handles
   stabilisation and position control. The controller sends Offboard setpoints.
2. **Detect and confirm.** The forward camera feed goes through the ONNX
   segmenter. Each mapped tank sector is projected into the image using the PX4
   pose estimate and the calibrated camera mount. An HSV colour check is labelled
   separately and catches subtle rust that the network misses. If several
   observations agree, the drone moves 23 cm closer for a confirmation burst,
   then returns to the route.
3. **Locate and document.** The confirmation frame is matched to the recording
   by its timestamp. The suspect pixel is cast as a ray onto the surveyed tank
   cylinder, which gives its position in local ENU metres. Gazebo ground truth is
   used only for offline evaluation, not for the live finding locations.
4. **Avoid and return.** During transit the drone samples a horizontal 360° lidar
   at 12 Hz. It checks a 1.11 m safety buffer (0.66 m rotor footprint plus 0.45 m
   padding) and detours or holds when the path is blocked. Over the pad, the
   downward camera measures the AprilTag pose, and the drone aligns and descends.
   It hands off to PX4 for touchdown and disarm at about 1.75 m.

The active world is an authored steel production hall with seven cylindrical tanks
(TK-101 to TK-107). Four tanks have simulated rust and three are clean. The hall
also has four fixed pipe or valve stands and three moving forklifts: two on
east–west lanes and one transfer forklift crossing the aisle. The full-circle
route has 8 survey stops per tank, 56 in total, and is about 279 m long.

---

## Repository layout

```
.
├── scripts/                 Simulation, flight control, perception and reporting
│   ├── setup_px4.sh             Install SITL deps, clone pinned PX4, create .venv
│   ├── ensure_px4_tags.sh       Fetch NuttX tags needed by PX4 version generation
│   ├── launch_x500.sh           Launch PX4 + Gazebo: basic | down | dock | inspection
│   ├── setup_factory_hall.sh    Download + verify factory/forklift GLBs, convert to Gazebo
│   ├── run_inspection_mission.sh  Record a full mission and build its report
│   ├── make_inspection_world.py   Generate the factory-hall inspection world + camera model
│   ├── make_dock_world.py         Generate the AprilTag dock world
│   ├── liquid_tanks.py            Tank geometry and survey stations
│   ├── fly_inspection.py          Inspection mission controller (MAVLink Offboard)
│   ├── land_on_apriltag.py        Visual AprilTag alignment and landing
│   ├── aisle_navigation.py        Reactive lidar steering
│   ├── predictive_navigation.py   Lidar cluster tracking and trajectory sampling
│   ├── show_rust_inspection.py    Live ONNX segmentation worker
│   ├── show_dock_pose.py          Live AprilTag pose overlay
│   ├── show_lidar.py / show_route_map.py   Lidar buffer and route map GUI panels
│   ├── record_dock.py             Record frames, calibration and Gazebo poses
│   ├── export_inspection_report.py  HTML review report + ml_findings.json
│   ├── score_apriltag_landing.py    Touchdown error from Gazebo poses + PX4 ULog
│   ├── evaluate_tank_inspection.py  Score detections against authored targets
│   └── train_rust_model.py          Train compact / ResNet-18 U-Net, export ONNX
├── models/
│   ├── rust-resnet18/       ResNet-18 U-Net ONNX (~12 MiB) + metadata + benchmarks
│   └── rust-segmentation/   Compact U-Net ONNX + metadata + benchmark
├── examples/                Committed sample mission outputs (reports, evidence, scores)
├── docs/                    Step-by-step development records and design notes
├── drone-demo-video/        Remotion project for the demo video
├── PROJECT_NEXT_STEPS.md    Current validation status and roadmap
└── CODEX_HANDOFF.md         Historical agent handoff notes and machine audit
```

The following are git-ignored and created locally: `external/` (PX4 checkout,
downloaded assets, datasets), `.venv/` and `logs/` (generated worlds, GUI configs
and all recordings).

---

## Requirements

Tested on this configuration:

| Component | Version |
| --- | --- |
| OS | Ubuntu 24.04 LTS, x86_64, desktop session (X11 or Wayland) |
| Simulator | Gazebo Harmonic (Gazebo Sim 8.x) |
| Autopilot | PX4-Autopilot **v1.16.0**, commit `6ea3539157ca358c70a515878b77077af7d4611d` |
| Python | 3.12 |
| System Python packages | `python3-gz-transport13`, `python3-gz-msgs10`, `python3-opencv` (4.6, includes ArUco/AprilTag), NumPy |
| Node.js | ≥ 18.18, only for the factory-mesh conversion and the demo video |
| Hardware | 16 GB RAM and an integrated Intel GPU were sufficient. No discrete GPU is required |

The project uses two Python interpreters:

- **`/usr/bin/python3`** (system) runs the Gazebo-side tools: world generation,
  camera workers, recorder and report scripts. Only the system interpreter can
  import the Gazebo Python bindings (`gz.transport13`, `gz.msgs10`).
- **`.venv/bin/python`** runs the flight-side tools: `fly_inspection.py`,
  `land_on_apriltag.py` and `score_apriltag_landing.py`. They need `pymavlink`
  and `pyulog`, which come from PX4's requirements. Training also runs here.

ROS 2 is not required.

---

## Setup

All commands run from the project root.

### 1. PX4 SITL and the Python environment

```bash
bash scripts/setup_px4.sh
```

This installs build and GStreamer dependencies with `sudo apt`, so run it as your
normal user. It then shallow-clones PX4 v1.16.0 with submodules into
`external/PX4-Autopilot`, fetches the NuttX tags and creates `.venv` with PX4's
Python requirements. The first build compiles with two jobs to limit memory use.

If a later build fails with `IndexError` in `px_update_git_header.py`, the NuttX
submodule has no tags. Fix it with `bash scripts/ensure_px4_tags.sh`. The launcher
also runs this script automatically.

### 2. Factory hall assets

```bash
bash scripts/setup_factory_hall.sh
```

This downloads the versioned factory-hall, forklift and cargo GLBs and verifies
their SHA-256 hashes. It then converts them to Gazebo meshes with matching visual
and collision geometry under `external/factory-hall/`.

### 3. Inspection surface textures

Download the ambientCG *Metal 020* and *Painted Metal 015* colour maps into
`external/inspection-materials/`:

```bash
mkdir -p external/inspection-materials
for material in Metal020 PaintedMetal015; do
  archive="external/inspection-materials/${material}_1K-JPG.zip"
  curl -fLsS "https://ambientcg.com/get?file=${material}_1K-JPG.zip" -o "$archive"
  unzip -o -j "$archive" '*_Color.jpg' -d external/inspection-materials
done
```

The older warehouse baseline also needs the AWS Small Warehouse port. Setup steps
are in [`docs/warehouse-inspection.md`](docs/warehouse-inspection.md#asset-setup).

### 4. Models

The trained ONNX models are already committed under `models/`. You only need
PyTorch to [retrain](#training-the-rust-models) them.

---

## Running

Run only one simulator at a time. Launch from a terminal inside your desktop
session, because the launcher refuses to start without `DISPLAY` or
`WAYLAND_DISPLAY`. Stop a run with Ctrl+C after the vehicle has landed and
disarmed.

### Launcher variants

```bash
bash scripts/launch_x500.sh [basic|down|dock|inspection]
```

| Variant | What it starts |
| --- | --- |
| `basic` (default) | Stock X500 in the PX4 default world |
| `down` | X500 with a downward mono camera, in the default world |
| `dock` | Enlarged X500 over an AprilTag 36h11 pad, with a live tag-pose panel |
| `inspection` | Factory hall with tanks, plus forward camera, AprilTag, lidar and route-map panels |

### Environment variables

| Variable | Effect |
| --- | --- |
| `INSPECTION_ML=1` | Run live ONNX rust segmentation and show the overlay panel |
| `INSPECTION_MODEL_DIR=models/rust-resnet18` | Choose the model. Defaults to `models/rust-segmentation` |
| `INSPECTION_TRAFFIC=1` | Add moving forklifts and relay the lidar to the flight controller |
| `INSPECTION_DEMO_TANKS=N` | Shorten the mission to the first *N* tanks, two stops each |
| `INSPECTION_RECORDING=1` | Raise camera rates to 30 Hz and add a 1280×720 chase camera for video capture |
| `PX4_GZ_MODEL_POSE=x,y,z` | Spawn offset, for example `0.45,0.25,0` for landing tests |
| `DOCK_SPAWN_YAW_DEG=60` | Spawn heading in Gazebo ENU degrees (dock world) |

### A. Basic flight check

```bash
bash scripts/launch_x500.sh
```

When `pxh>` appears, enter these commands in the PX4 shell, not in Bash:

```text
commander takeoff
commander land
```

If PX4 rejects arming because no ground station is connected, start a MAVLink
heartbeat on UDP 14550. A minimal one is in [`docs/step-2.md`](docs/step-2.md).

### B. AprilTag visual landing

```bash
# Terminal 1: dock world, spawned off-centre with a 60° heading error
DOCK_SPAWN_YAW_DEG=60 PX4_GZ_MODEL_POSE=0.45,0.25,0 bash scripts/launch_x500.sh dock

# Terminal 2: once PX4 is ready and the vehicle is landed and disarmed
.venv/bin/python scripts/land_on_apriltag.py
```

The script takes off, aligns using the tag pose and descends with hold and
reacquire logic. It hands off to PX4 for touchdown at a tag distance of about
1.75 m. MAVLink uses ports 14550 (heartbeat) and 14540 (Offboard). Tag
observations arrive on UDP 14660.

### C. Full inspection mission

```bash
# Terminal 1: factory hall, moving forklifts, ResNet-18 segmentation
INSPECTION_TRAFFIC=1 INSPECTION_ML=1 INSPECTION_MODEL_DIR=models/rust-resnet18 \
  bash scripts/launch_x500.sh inspection

# Terminal 2: after PX4 reaches pxh> and the camera panels show images
bash scripts/run_inspection_mission.sh logs/inspection-demo
```

`run_inspection_mission.sh` takes a recording directory that does not exist yet.
It runs these steps in order:

1. Starts `record_dock.py`, which records frames, calibration and Gazebo poses for
   up to 30 minutes.
2. Runs `fly_inspection.py --ml`, which flies the mission and logs to `flight.log`.
3. Indexes the frames against the survey stations and plots the forklift encounter
   when traffic is enabled.
4. Exports `inspection-report.html` and `ml_findings.json`.
5. Scores the landing from the latest PX4 ULog into `landing-score.json`.
6. Evaluates tank detections against the authored targets.

Leave out `INSPECTION_MODEL_DIR` to use the compact model. Set
`INSPECTION_DEMO_TANKS=2` for a short demo run.

---

## Mission outputs

A recording directory such as `logs/inspection-demo/` contains:

| File | Contents |
| --- | --- |
| `inspection-report.html` | Review report grouped by tank ID and liquid service. Lists ENU coordinates, model and colour signals labelled separately, and evidence images |
| `ml_findings.json` | Structured findings with status, location in ENU metres, mask fraction, detection method and evidence frame |
| `landing-score.json` | Touchdown and settled horizontal and heading error, airborne time, and disarm and failsafe flags |
| `flight.log`, `recorder.log` | Controller events, steering mode changes and recorder output |
| `frames/`, `camera_info.json`, `pose.jsonl` | Raw timestamped frames, camera calibration and Gazebo ground-truth poses |
| `inspection_scene.json` | Manifest of the tanks, stations and obstacles used for the run |

See [`examples/`](examples/) for committed sample outputs.

---

## Training the rust models

Both models use the [Corrosion in Industrial Complexes in Ostrava](https://doi.org/10.5281/zenodo.11235637)
dataset (105 image/mask pairs, CC BY 4.0) with its official 75 / 15 / 15 split.
The dataset is not included in this repository.

```bash
mkdir -p external/corrosion-data
curl -fL 'https://zenodo.org/records/11235637/files/corrosion-in-industrial-complexes-in-ostrava.zip?download=1' \
  -o external/corrosion-data/ostrava.zip
unzip -d external/corrosion-data external/corrosion-data/ostrava.zip

.venv/bin/python -m pip install 'torch==2.5.1' 'torchvision==0.20.1' --index-url https://download.pytorch.org/whl/cpu
.venv/bin/python -m pip install 'opencv-python-headless==4.11.0.86' 'onnx==1.17.0'

# ResNet-18 U-Net (recommended)
TORCH_HOME="$PWD/external/torch-cache" .venv/bin/python scripts/train_rust_model.py \
  external/corrosion-data/corrosion-in-industrial-complexes-in-ostrava \
  --architecture resnet18 --epochs 28 --threads 6

# Compact U-Net
.venv/bin/python scripts/train_rust_model.py \
  external/corrosion-data/corrosion-in-industrial-complexes-in-ostrava --epochs 24 --threads 4
```

Training runs on the CPU. The checkpoint and probability threshold are chosen by
validation IoU. The exporter checks that PyTorch and OpenCV ONNX outputs match.
Details on the method and its limitations are in
[`docs/rust-segmentation.md`](docs/rust-segmentation.md).

---

## Demo video

`drone-demo-video/` is a [Remotion](https://www.remotion.dev/) project. It builds
a 37-second, 1080 × 1350, 30 fps video from recorded simulator footage, sensor
views and a route replay generated from the logged flight.

```bash
cd drone-demo-video
npm install
npm run dev -- --no-open   # Studio at http://localhost:3000/DroneDemo
```

See [`drone-demo-video/README.md`](drone-demo-video/README.md) for how the
footage was sourced and processed.

---

## Documentation

| Document | Topic |
| --- | --- |
| [`docs/setup-audit.md`](docs/setup-audit.md) | Initial machine audit (historical) |
| [`docs/step-2.md`](docs/step-2.md) | PX4 X500 in Gazebo: launch, takeoff, hover and land |
| [`docs/step-3.md`](docs/step-3.md) | Downward camera, dock world and recorder |
| [`docs/step-4.md`](docs/step-4.md) | Live camera view and calibrated ArUco pose evaluation |
| [`docs/step-5.md`](docs/step-5.md) | Dock pose availability from offset starts |
| [`docs/apriltag-landing.md`](docs/apriltag-landing.md) | AprilTag pose estimation and the live overlay |
| [`docs/apriltag-autoland.md`](docs/apriltag-autoland.md) | Closed-loop AprilTag landing controller |
| [`docs/warehouse-inspection.md`](docs/warehouse-inspection.md) | Inspection world, traffic, lidar steering and full-circle route |
| [`docs/rust-segmentation.md`](docs/rust-segmentation.md) | Dataset, training, benchmark and flight integration |
| [`PROJECT_NEXT_STEPS.md`](PROJECT_NEXT_STEPS.md) | Latest validation results and the work plan |

Several docs give the absolute path `/home/azad/github/Corrosion_Inspection_Drone`,
which was the project's earlier location. Read it as the project root.

---

## Current status and limitations

What works:

- PX4 SITL flight, visual AprilTag landing from offset and rotated starts, and
  ONNX rust segmentation in the flight loop with confirmation stops.
- Localised findings and an HTML review report.
- A 14-station seven-tank mission that returned to the pad, landed and disarmed.

Still open:

- **Full-circle 56-stop route.** It is implemented but has not completed end to
  end. Test runs finished up to five circles before position jumps near traffic
  and an unconfirmed landing.
- **Moving-obstacle safety.** The measured drone-to-forklift clearance checks
  still fail in traffic runs. The predictive lidar controller needs a feasible
  bypass for the transfer forklift and repeated encounter tests.
- **Domain shift.** The network misses the subtle rust-spotted texture in
  simulation. The colour fallback covers it and is labelled separately. The
  simulated tank textures have no labelled evaluation set of their own.
- **Coverage.** Only the surveyed shell sectors are inspected. Roofs, rear
  surfaces and the tank interiors are not.
- **Scope.** The project has no field hardware testing, no real-world collision
  testing and no alarm or maintenance-system integration. Navigation around
  people is out of scope.

See [`PROJECT_NEXT_STEPS.md`](PROJECT_NEXT_STEPS.md) for the detailed plan.

---

## Credits and licences

- [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot) (BSD-3-Clause) and
  [Gazebo](https://gazebosim.org/) (Apache-2.0).
- [Factory Hall](https://tevy.dev/models/factory-hall) and
  [Forklift](https://tevy.dev/models/forklift) by Tevy,
  [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/).
- [Metal 020](https://ambientcg.com/view?id=Metal020) and
  [Painted Metal 015](https://ambientcg.com/view?id=PaintedMetal015) textures by ambientCG, CC0.
- [AWS Small Warehouse port](https://github.com/homerquan/ros2-amr-blueprint/tree/94983bcb493a4a766510d68c2e3ae049871f5304),
  used for the earlier warehouse baseline.
- *Corrosion in Industrial Complexes in Ostrava* dataset by Matej Frič,
  [CC BY 4.0](https://doi.org/10.5281/zenodo.11235637).
- ResNet-18 encoder weights from torchvision (ImageNet-1K V1).

The project's own code does not have a licence yet.
