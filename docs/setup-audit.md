# Step 1: setup audit

Checked on 2026-12-06 (Asia/Kolkata). No software was installed or upgraded.

This records the initial audit. The subsequent PX4 installation, desktop
rendering check, and verified X500 flight are documented in [Step 2](step-2.md).

## Verified hardware and software

| Item | Observed |
| --- | --- |
| OS | Ubuntu 24.04.5 LTS, x86_64 |
| CPU | Intel Core Ultra 5 225H, 14 logical CPUs |
| Graphics | Intel Arrow Lake-P integrated graphics (PCI detection) |
| RAM | Approximately 14 GiB reported; 6.6 GiB available at inspection |
| Swap | 4 GiB |
| Free disk | Approximately 71 GiB on the project filesystem |
| ROS | ROS 2 Jazzy at `/opt/ros/jazzy`; Python rclpy import discoverable |
| Gazebo | Harmonic; Gazebo Sim 8.15.0 |
| Python | 3.12.3 |
| Build tools | Git 2.43.0, CMake 3.28.3, build-essential installed |
| Python vision packages | OpenCV and NumPy import discoverable |

## Gaps and limitations

- No project source files existed at inspection.
- Git reports `/home/azad/github` as the repository root. Avoid staging or modifying unrelated sibling projects. Confirm repository boundaries before creating commits.
- No PX4 checkout was found in the shallow home/project-parent search; this is not an exhaustive disk search.
- MAVSDK is not available in the inspected Python environment.
- OpenCV 4.6.0 imports successfully and includes ArUco support. ROS `cv_bridge` and sensor message packages are available.
- ROS Gazebo bridge/image packages were not found in the sourced ROS package inventory. No `MicroXRCEAgent` executable was found on PATH.
- `python3-pip` and `python3-venv` are not installed according to the package status query; virtual-environment support has not yet been exercised.
- `ninja` is not on PATH; `ninja-build` and `python3-venv` did not report installed versions in the initial package query.
- Graphics acceleration and rendering performance are unverified: `glxinfo -B` could not open display `:0` from this execution session.
- Neither a simulator flight nor camera rendering was tested in this audit.

## Next stage

1. Keep Ubuntu 24.04, ROS 2 Jazzy, and Gazebo Harmonic. Official Gazebo documentation recommends Jazzy with Harmonic.
2. Choose and pin a PX4 release/commit, then inspect its setup requirements before installing missing dependencies. PX4 documents Ubuntu 24.04 support.
3. Create the PX4 checkout and an isolated Python environment for mission dependencies; avoid changing the system Python environment.
4. Launch the basic X500, verify rendering and simulator performance, then use the downward-camera model and ArUco world.
5. Start with one low-resolution camera; benchmark before enabling neural inference or adding the inspection camera.

## References

- https://gazebosim.org/docs/harmonic/ros_installation/
- https://docs.px4.io/main/en/dev_setup/dev_env_linux_ubuntu
- https://docs.px4.io/main/en/sim_gazebo_gz/vehicles
