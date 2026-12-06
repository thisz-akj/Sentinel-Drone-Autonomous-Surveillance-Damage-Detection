# Live AprilTag pose and landing alignment

`bash scripts/launch_x500.sh dock` opens the 3D scene alongside the live
**Camera and tag pose** panel. The dock uses AprilTag 36h11, ID 0, with a
0.90 m black square. The raw camera topic is still available for recording.

When the estimator accepts a detection, the panel outlines the tag, draws
its 3D axes, and shows translation in metres, orientation in degrees, and
reprojection error in pixels. These values describe the **tag relative to
the camera**. The optical axes are x right, y down, and z forward from the
lens. The camera faces down, so z is approximately the distance below the
lens in level hover. The panel replaces the numbers with the current
status whenever the tag is missing or its pose is rejected.

## What aligns the drone

The live panel remains diagnostic. The separate [visual landing
controller](apriltag-autoland.md) now uses the same pose observations to
command PX4 and has completed an offset landing in SITL.

OpenCV detects the four ordered AprilTag corners. IPPE Square combines
those corners, the known tag size, and the camera calibration to estimate
the tag's position and orientation.

The visual landing controller rotates the tag position from camera
axes into the aircraft body frame using the measured camera mounting
transform, then into PX4's local NED frame using vehicle attitude at the
image timestamp. It uses the north/east components as lateral
alignment errors and the horizontal projection of a tag axis as the yaw
reference. It sends PX4 bounded horizontal velocity commands and
a yaw setpoint while holding altitude. Descent begins after the
position and heading errors have stayed within tolerance on fresh,
consistent detections. If the tag drops out during visual descent, the
controller commands a hold while waiting for a new pose.

The earlier offset benchmark used ArUco. Its visibility findings motivate
hold and reacquisition. They do not establish an AprilTag landing envelope.

The centered demonstration showed the tag axes and live pose approximately
2.64 m below the camera with a 0.25 px reprojection error.
See [the captured Gazebo view](../logs/apriltag-pose-panel.png).
The same flight recorded 481 frames. At model heights of at least 2 m, 111
of 133 matched frames passed the pose checks. Across all accepted poses,
the 95th-percentile translation error was 1.0 cm against Gazebo ground truth.
The drone landed and disarmed. The local recording and per-frame evaluation
are in `logs/apriltag-center-01/`.
