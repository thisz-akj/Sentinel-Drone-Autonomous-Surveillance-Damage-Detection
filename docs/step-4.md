# Step 4 — Live camera and ArUco pose

`bash scripts/launch_x500.sh dock` opens the 3D scene beside the live
**Downward camera** panel. The panel subscribes directly to the same Gazebo
image topic used by the recorder.

## Estimate the dock pose

```bash
/usr/bin/python3 scripts/evaluate_dock_pose.py logs/dock-camera-pose-01
```

The estimator finds the ordered corners of ArUco ID 0 and uses the
0.90 m marker side and recorded camera calibration to solve pose with
OpenCV IPPE Square. It checks positive corner depths, front-face orientation,
and reprojection error. It rejects estimates when two solutions have
similar reprojection errors but differ by more than 5° in orientation.
The current reprojection cutoffs are 1 px for acceptance and 0.1 px for
distinguishing competing solutions.

The output `dock-pose.csv` records each simulation timestamp, the outcome,
and the accepted marker-to-camera optical transform as translation in
metres and a Rodrigues rotation vector in radians. For evaluation, the
nearest Gazebo pose within 30 ms provides a reference transform. The detector
and pose solver use only the image, calibration, and known marker dimensions.

## Enlarged-X500 flight result

The recorded flight included takeoff, hover, landing, and disarming.
Of 521 recorded frames, 158 produced accepted estimates, 334 had no
detected marker, 20 had ambiguous poses, and 9 exceeded the reprojection
limit. Among accepted estimates, median translation error was 0.8 cm and
the 95th percentile was 1.1 cm. Median orientation error was 1.79° and the
95th percentile was 3.65°. The errors describe accepted estimates from
one centered flight.

Evidence is in `logs/dock-camera-pose-01/`, including `dock-pose.csv`,
and in `logs/dock-camera-pose-flight.log`. The live view is shown in
`logs/dock-camera-panel.png`.

Before visual landing, measure pose availability across starting offsets
and heights, then use fresh valid observations for alignment and descent.
The flight in this step used PX4 position hold and its standard land command.
