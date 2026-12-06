# Sentinel Drone — demo recording

Open the editable 37-second, 1080 × 1350, 30 fps composition at http://localhost:3000/DroneDemo while Studio is running. Start Studio with `npm run dev -- --no-open`.

The composition includes the following Gazebo camera, rust segmentation evidence, forward camera, downward AprilTag camera, lidar buffer, live route map, and the return to the landing pad. Captions are designed for silent viewing. The following footage is accelerated. Sensor highlights are edited excerpts from the same demonstration and are independently timed.

## Flight evidence

The sources come from the two-stop demonstration recorded in `../logs/video-demo-01/`. The flight completed both stops, returned, landed and disarmed. Touchdown horizontal error was 0.0422 m. PX4 recorded no failsafe. The conservative recorded clearance check passed. This clip illustrates a simulation prototype. The complete seven-tank mission and moving-obstacle reliability still require validation.

The source flight was shortened to two stops for capture. The full mission manifest was restored afterward. The simulator's built-in following-camera screenshots provide the main shot. Raw desktop captures are excluded from the authored composition.

## Files

- `src/Composition.tsx` contains the editable six-scene timeline.
- `public/photos/` contains extracted simulator images, segmentation evidence, and designed feature images.
- `public/follow-web.mp4` contains clean Gazebo render frames.
- The other MP4s contain live sensor views.

The video uses no music and no voiceover. No LinkedIn post has been published.

Preview media uses H.264 with yuv420p pixels and fast-start MP4 metadata for browser playback.

## Revised export

Version 2 replaces the screenshot sequence with a continuous Gazebo screen capture cropped to exclude desktop overlays. Repeated source frames are removed and optical-flow interpolation supplies 30 fps motion. This processing is disclosed in the on-screen following-shot label.

The route gets a dedicated large scene. It is generated from the actual recorded vehicle poses and the two-stop demonstration manifest. Planned and flown paths, the vehicle marker, altitude and flight time are visible. It is labeled as an accelerated flight-log replay. Sensor excerpts remain independently edited highlights.

The revised MP4 is saved as `out/drone-inspection-linkedin-v2.mp4`.
