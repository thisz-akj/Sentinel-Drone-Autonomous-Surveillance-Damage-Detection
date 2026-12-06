# Sentinel Drone

### Autonomous Surveillance & Damage Detection

Sentinel Drone is a PX4/Gazebo prototype for autonomous surveillance and visual damage inspection. Its current trained detector targets visible surface rust.

The X500 inspects seven cylindrical steel liquid-storage tanks inside an authored 3D steel production hall. It takes a closer
photo when the inspection camera repeatedly sees a candidate, and returns
to an AprilTag landing pad. The output is an inspection record with a panel
ID, estimated location, original image, and annotated evidence for review.

[Open the ResNet-18 inspection report locally](examples/warehouse-resnet18/inspection-report.html) ·
[Structured findings](examples/warehouse-resnet18/ml_findings.json) ·
[Landing score](examples/warehouse-resnet18/landing-score.json)

![Predicted rust mask on the weathered steel panel](examples/warehouse-resnet18/evidence/panel_03.jpg)

In the earlier warehouse baseline, the clean panel remained unflagged, the color
check flagged the rust-spotted panel, and the trained model flagged the
weathered painted panel. The drone took closer images of both candidates
and touched down 5.94 cm from the pad center in Gazebo.
[Compact-model comparison run](examples/warehouse-inspection/inspection-report.html)

The hall includes steel frames, an overhead bridge crane, shutter doors, lighting and painted walkways. The moving forklifts use the same authored geometry for rendering and collision detection. The rusted rinse-water tank is on the left of the launch aisle and the coolant tank is on the right. Two forklifts travel along the hall and a third shuttles across it. The route circles each of seven tanks with eight inward-facing survey stops, around three moving forklifts and four fixed pipe or valve stands. [Factory Hall by Tevy](https://tevy.dev/models/factory-hall) · [Forklift by Tevy](https://tevy.dev/models/forklift) · [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/)

## What runs end to end

1. **Survey.** The X500 patrols a modeled factory interior and turns toward the aisle-facing sectors of six steel liquid tanks. It holds a measured
   standoff at each section. PX4 handles flight stabilization.
2. **Detect and confirm.** A ResNet-18 U-Net runs on the forward RGB feed
   via OpenCV DNN, with a compact model available for comparison. The
   inspection process projects each panel into the
   image using PX4 pose estimates and the calibrated camera mount.
   A separate color check can flag candidates missed by the model. The
   route requires repeated observations before moving 23 cm closer for
   confirmation and returning to its original standoff.
3. **Locate and document.** The confirmation image and its timestamp are
   matched to the run recording. Each suspect region is projected onto
   the surveyed tank cylinder in warehouse ENU coordinates.
4. **Return.** A downward camera measures the AprilTag pose to align
   and descend. PX4 handles the final touchdown and disarm.

## Segmentation benchmark

On the 15-image official Ostrava test split at 224 × 224 resolution,
the ResNet-18 U-Net achieved **0.779 rust IoU and 0.876 F1**, up from
0.509 IoU and 0.675 F1 for the compact model. Precision improved from
0.532 to 0.852, while recall changed from 0.924 to 0.902. Median standalone
CPU latency increased from 18.4 ms to 32.1 ms. The 12 MiB ONNX export
runs without PyTorch. The subtle warehouse rust example still requires
the labeled color fallback.
[ResNet-18 benchmark](models/rust-resnet18/benchmark.json) ·
[Compact benchmark](models/rust-segmentation/benchmark.json)

[Model and benchmark methodology](docs/rust-segmentation.md) ·
[Warehouse setup and camera baseline](docs/warehouse-inspection.md) ·
[AprilTag controller](docs/apriltag-autoland.md)

## Run the inspection mission

Set up the [pinned PX4 stack](docs/step-2.md), download the [inspection surface textures](docs/warehouse-inspection.md#asset-setup), and run `bash scripts/setup_factory_hall.sh` to prepare the factory mesh. On a
Gazebo Harmonic desktop, use two terminals from the project root:

```bash
# Terminal 1
INSPECTION_TRAFFIC=1 INSPECTION_ML=1 INSPECTION_MODEL_DIR=models/rust-resnet18 bash scripts/launch_x500.sh inspection

# Terminal 2, after PX4 and the camera views are ready
bash scripts/run_inspection_mission.sh logs/inspection-demo
```

The first command enables moving forklifts and onboard lidar steering.
[Traffic course and steering algorithm](docs/warehouse-inspection.md#moving-obstacles-and-local-steering)

Open `logs/inspection-demo/inspection-report.html` for the review report
and `ml_findings.json` in the same directory for structured results.
The report groups findings by tank ID and liquid service, lists patch coordinates in local east/north/up metres, and links the source images. The report labels the model and color signals separately. Raw images,
camera calibration, navigation events, and simulator pose samples stay in
the recording directory. Gazebo ground truth is used for evaluation and
does not feed the live finding locations. Omit `INSPECTION_MODEL_DIR` to
run the original compact model.

This is a simulation prototype for surveyed steel surfaces. The inspection
mask covers the panel interior with a margin for pose error. Suspected
surface corrosion requires inspector review. Navigation around people and field corrosion validation remain future work.

The current full-circle layout increases the factory mesh footprint by 1.2× east–west and 1.4× north–south, arranges seven tanks in two rows, and keeps the pipe stands outside the inspection loops. The route is approximately 279 m long, with 56 survey stops and intermediate waypoints around each circle. The GUI includes both cameras, the lidar buffer, and the live route map. Flight validation is recorded in `logs/tank-orbits-01/`.
