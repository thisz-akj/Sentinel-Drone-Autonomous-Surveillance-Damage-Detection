# Warehouse corrosion-inspection baseline

The original inspection baseline brought the roofless AWS Small Warehouse layout into
the existing Gazebo Harmonic and PX4 SITL setup. It adds a row of three
1.8 m by 1.5 m panels with clean steel, rust-spotted steel, and weathered
painted steel surfaces. Gazebo displays the forward RGB camera and the
downward AprilTag pose beside the 3D scene. The X500 launches from a
raised yellow pad with AprilTag 36h11 ID 0 at the beginning of the aisle.

## Asset setup

The warehouse port is pinned to revision
`94983bcb493a4a766510d68c2e3ae049871f5304`. Only its worlds and
warehouse model directories are required. The two material color maps
come from ambientCG's Metal 020 and Painted Metal 015 CC0 sets.

```bash
# Historical warehouse baseline only
warehouse=external/warehouse-assets
git init "$warehouse"
git -C "$warehouse" remote add origin https://github.com/homerquan/ros2-amr-blueprint.git
git -C "$warehouse" fetch --depth 1 origin 94983bcb493a4a766510d68c2e3ae049871f5304
git -C "$warehouse" sparse-checkout init --cone
git -C "$warehouse" sparse-checkout set tb_worlds/worlds
git -C "$warehouse" checkout --detach FETCH_HEAD
git -C "$warehouse" ls-tree --name-only HEAD tb_worlds/models/ |
  rg '^tb_worlds/models/aws_robomaker_warehouse_' |
  git -C "$warehouse" sparse-checkout add --stdin

mkdir -p external/inspection-materials
for material in Metal020 PaintedMetal015; do
  archive="external/inspection-materials/${material}_1K-JPG.zip"
  curl -fLsS "https://ambientcg.com/get?file=${material}_1K-JPG.zip" -o "$archive"
  unzip -o -j "$archive" '*_Color.jpg' -d external/inspection-materials
done
```

These files are already downloaded in the current workspace. Sources
are the [warehouse port](https://github.com/homerquan/ros2-amr-blueprint/tree/94983bcb493a4a766510d68c2e3ae049871f5304),
[Metal 020](https://ambientcg.com/view?id=Metal020), and
[Painted Metal 015](https://ambientcg.com/view?id=PaintedMetal015).

## Run and record

After parking and stopping any previous simulator, run in separate
terminals from the project root:

```bash
# Terminal 1
bash scripts/launch_x500.sh inspection

# Terminal 2, after the forward camera starts publishing
/usr/bin/python3 scripts/record_dock.py logs/warehouse-pass-new --inspection --seconds 75

# Terminal 3, shortly after starting the recorder
set -o pipefail
.venv/bin/python scripts/fly_inspection.py | tee logs/warehouse-pass-new/flight.log
```

After the recorder completes, index the completed capture windows:

```bash
/usr/bin/python3 scripts/index_inspection_frames.py logs/warehouse-pass-new
/usr/bin/python3 scripts/report_inspection_findings.py logs/warehouse-pass-new
```

The X500 takes off near panel 01, holds approximately 2.5 m altitude, and
moves 4.4 m north along the row while facing east. It stabilizes in front
of each panel, records a capture window, and returns along the same
clear path. Above the pad the downward camera acquires the AprilTag
and the visual controller aligns and descends. PX4 handles touchdown
after the visual handoff. If acquisition or approach times out, PX4
lands at the current position and the mission reports the visual
approach failure.
The camera sits 0.56 m forward on the airframe, with approximately 2 m
nominal camera-to-panel standoff. It publishes 640 by 480 images at 12 Hz.

## Verified output

The first pass recorded 901 camera frames and 3,801 Gazebo pose samples.
The indexing step matched 18 frames to the clean panel, 18 to the
rust-spotted panel, and 17 to the weathered painted panel. PX4 completed
the return, landing, and disarm with no failsafe reported.

A second pass after a fresh launch completed all three capture windows
and landed and disarmed again. Its flight log is
`logs/warehouse-pass-retest.log`. The [Gazebo camera
view](../logs/warehouse-camera-view.png) shows the rust-spotted panel
during that pass.

The recording at `logs/warehouse-pass-01/` includes timestamped JPEGs,
camera calibration, Gazebo poses, the panel manifest, the PX4 flight log,
and `panel_frames.csv` with image paths, panel IDs, surface labels, and
nearest vehicle positions. Representative frames are in its `samples/`
directory. Capture labels refer to the target panel at each stop. Nearby
panels may also appear in the image. Pixel-level rust masks and
segmentation are the next data and perception steps.

## From a flight to a maintenance finding

The route uses mapped panel locations and a fixed inspection standoff.
The current planner assumes a clear aisle. A deployment in changing
aisles would need indoor localization, an occupancy map, and the
ability to stop or replan around unexpected obstacles.

After landing, the local report script projects each mapped panel into
the camera frames and checks pixels inside the panel for rust-like
colors. The script requires repeated observations and projects a
representative candidate pixel onto the known panel plane. The
`findings.json` output contains the target panel ID, warehouse ENU
location, simulation timestamp, and evidence image. The prototype uses
simulator ground truth for localization and prints the findings locally.
Each candidate needs review. A color filter can confuse rust with
similarly colored coatings, stains, and grime.

An operational system would use mapped asset IDs and onboard localization.
An inspector can review the evidence and request a closer visual check
or a thickness measurement. Live confirmation capture and dispatch to a
maintenance system are future integrations.

## Integrated pad test

The raised-pad mission completed all three capture windows and returned to
the launch pad. The downward AprilTag system guided the descent to a
1.64 m handoff. PX4 landed and disarmed with no failsafe recorded. Gazebo
measured 2.85 cm of horizontal error from the pad center at touchdown.

The local report flagged panels 02 and 03 for review and did not flag
panel 01. The recording, indexed frames, findings, and landing scores are
in `logs/warehouse-dock-pass-02/`. The two live camera views are shown
in `logs/warehouse-tag-landing.png`.

## Moving obstacles and local steering

Start the traffic course from the project directory. In another terminal, run the mission with a fresh recording directory.

```bash
INSPECTION_TRAFFIC=1 INSPECTION_ML=1 INSPECTION_MODEL_DIR=models/rust-resnet18 bash scripts/launch_x500.sh inspection
```

```bash
bash scripts/run_inspection_mission.sh logs/traffic-demo
```

The default environment uses Tevy's authored steel production hall, approximately 24 × 40 m internally. Its full asset envelope is 46.35 m long, 25.30 m wide and 12.40 m high. Run `bash scripts/setup_factory_hall.sh` once to download both versioned GLBs and verify their SHA-256 hashes. The converter decodes compressed meshes, preserves the node hierarchy's transforms, extracts the base-color maps and exports Gazebo-compatible geometry with normals. The visual and collision models use the same triangles. [Factory Hall, v1](https://tevy.dev/models/factory-hall) · [Forklift, v1](https://tevy.dev/models/forklift) · [CC0 license](https://creativecommons.org/publicdomain/zero/1.0/)

The active scenario places seven cylindrical steel liquid-storage tanks in the hall. Each has a coated shell, roof manway, vent, outlet valve and fill-level indicator. Facing east from the dock, TK-101 stands in the left bay and TK-102 stands in the right bay. Both have weathered patches. The first survey position is about 0.81 m horizontally from the launch point, and the camera turns north to inspect TK-101. The center aisle stays open. Four shells carry simulated rust and three are clean. Detections come from camera images. A camera ray intersects the surveyed cylinder to estimate the location of a detected patch. Two surveyed sectors per tank are sampled; roofs, rear surfaces and internal condition are outside this test.

The active traffic course includes two east–west forklifts and a third north–south transfer forklift on synchronized routes. The two long lanes cover 21 m from east −12.5 to +8.5 m. The transfer forklift crosses 9.8 m of the front aisle at east −8.8 m. The hall also has four fixed pipe or valve stands with collision geometry. The offline evaluator compares the measured drone track with the footprints of each forklift and stand. The mission report records elapsed simulation time from the takeoff command to the first candidate, the tank ID, liquid, sector, coordinates and evidence images.

During panel transit and the trip home, the X500 samples a horizontal 360° lidar at 12 Hz while its camera turns toward the next inspection surface. The controller checks a 1.11 m radius along the desired velocity for up to 2.6 m. If blocked, it tests angled velocities, keeps its chosen side during the detour, and slows to at most 0.43 m/s. A clear line to the waypoint restores direct tracking. After the north-west station, the drone returns to the surveyed dock. A blocked set of candidates or a stale scan commands zero horizontal velocity. The flight log records each steering mode change. Takeoff and final tagged descent use their existing controllers.

This is local steering at inspection altitude. It has a short sensing horizon and can wait or time out in a dead end. The carrier's motion is controlled independently of the flight controller.

## Lidar safety display and braking

The inspection launcher opens three image panels for forward rust segmentation, downward AprilTag pose, and a body-frame lidar view. The lidar image uses forward-up orientation and shows the 0.66 m rotor footprint and 0.45 m padding, giving a 1.11 m buffer radius. Red returns lie within this buffer. The overlay topic is `/warehouse_inspection/lidar/overlay`.

The local controller uses measured horizontal velocity, a 0.5 s reaction allowance and an assumed 0.7 m/s² braking deceleration to check its stopping path. It commands zero horizontal velocity before selecting an obstructed-path detour. Candidate turns cover both sides and retreat directions. Invalid or stale scans command a hold. These constants need validation against measured simulator clearances and braking performance. A horizontal scan provides obstacle information at its scan height.

Validation recordings are saved under `logs/lidar-safety-validation-01/`. Earlier eight-tank attempts timed out at TK-107, leading to revised survey bearings of −18° and 0°. The earlier controller also breached its configured clearance margin. A completed eight-tank mission and repeat-run reliability remain acceptance criteria.

The live route map publishes `/warehouse_inspection/route/map` and opens as a fourth GUI panel. Gray lines show planned waypoints, green lines show the actual Gazebo track, and yellow marks show the drone and dock. Position and heading use simulator ground truth. TK-108 was removed because it was beyond the north factory boundary. The current course has seven tanks and fourteen survey stations.

## Full-circle inspection route

The revised layout widens the factory footprint, spaces tanks in two rows, and relocates four pipe stands away from the flight loops. Each tank has eight inward-facing survey stops, with intermediate waypoints every 22.5 degrees. The nominal shell standoff is 2.5 m. The flight completes each circle at 2.65 m, climbs to 5.7 m before entering the aisle, and descends at the next tank’s entry point. The pad is at east −17 m, beyond the west end of the forklift lanes. The order is TK-101, TK-103, TK-104, TK-105, TK-107, TK-106, TK-102, followed by the launch pad. A fresh mission has 56 survey stops. The recorder allows up to 30 minutes for the longer flight.

The factory mesh is scaled 1.2× east–west and 1.4× north–south. The two tank rows sit 8.8 m north and south of the aisle. The transfer forklift shuttles at east −9.4 m. On the planned route, the closest horizontal approach to a forklift’s swept footprint below 4.7 m is 1.23 m. Segments that pass within 1.11 m horizontally of a forklift footprint are at 5.7 m, above the forklift’s 3.59 m bounding height. Sectioning the factory geometry at flight heights gave a minimum horizontal gap of 1.93 m within 0.45 m of the route altitude.

The clearance report measures the drone center against each oriented three-dimensional forklift bounding box and retains horizontal footprint distance for comparison with earlier runs. The configured margin is 1.11 m.
