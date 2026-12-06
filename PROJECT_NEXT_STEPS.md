# Sentinel Drone — project status and next steps

## Current project

The project is a PX4 SITL drone demo in a modeled factory hall. It combines a
forward RGB camera, a ResNet-18 U-Net rust segmenter, repeated-observation
confirmation, cylinder-based location estimates, lidar steering around moving
forklifts, and AprilTag-guided return and landing. The six-tank scenario has
prior end-to-end mission evidence. The current layout has seven tanks after removing TK-108, which was outside the factory. The seven-tank return and landing still need verification.

## Latest validation

The inspection controller now tracks lidar clusters in the local horizontal frame and samples three-second, acceleration-limited velocity trajectories against moving returns. It uses PX4 velocity and position, with scan-time yaw compensation in the current source. Synthetic checks covered crossing, approaching, receding and reversing obstacles and missing data. The first live test, before scan-time yaw compensation, completed nine of 56 stations. Its recorded horizontal center-to-footprint minima were 0.00 m for the north and transfer forklifts. Touchdown and disarming were unconfirmed. See `logs/predictive-orbits-01/predictive-evaluation.json`. The transfer forklift's swept footprint permanently covers the planned aisle centerline at its crossing. The baseline needs a feasible bypass and repeatable encounter validation. The three-second horizon, acceleration, delay and uncertainty allowances are provisional.

The full-circle layout is implemented with 56 camera stops, a widened factory footprint, repositioned tanks and stands, and an aisle return. The planned route clears the factory mesh at flight height by at least 2.15 m and conservative tank-fitting envelopes by at least 1.63 m. `logs/tank-orbits-01/` completed five circles before a position jump near traffic and an unconfirmed landing. The five-layer lidar retry in `logs/tank-orbits-02/` completed one circle before another position jump and unconfirmed landing. Full-route flight validation and moving-obstacle safety remain incomplete. Dynamic obstacle tracking, closing-speed prediction and feasible trajectory selection are the next control improvements.

The subsequent seven-tank test in `logs/seven-tank-test-01/` completed all fourteen stations, returned to the pad, landed and disarmed. Touchdown horizontal error was 0.0439 m, airborne time was 354.78 s, and PX4 recorded no failsafe. Completed clean targets produced zero false alerts and no rusty tank was missed. The conservative footprint clearance check still failed. The user has requested a cleaner route that circles each tank and returns to the pad. Full-circle layout changes are pending the user's layout preference.

The buffered lidar controller recorded all fourteen stations on TK-101 through TK-107 in `logs/lidar-safety-validation-01/`, then timed out at the now-removed TK-108. It landed and disarmed away from the pad. No false alerts were recorded on the completed clean targets and no completed rusty target was missed. The measured traffic clearance check failed, including a 0.14 m minimum drone-to-forklift center distance. The buffered controller needs further moving-obstacle work and validation before collision avoidance can be considered successful.

The GUI now includes forward and downward cameras, the lidar buffer view, and a live route map. TK-107 survey bearings were changed to −18° and 0° to keep both stations accessible. TK-108 and its stations have been removed from the live world and generator.

## Immediate work

1. **Regenerate and inspect the seven-tank world.** Confirm TK-107
   appear in Gazebo, have usable camera-facing survey stations, and do not
   overlap tanks, stands, forklift paths, or the launch area.
2. **Run the seven-tank mission.** Record all fourteen survey stations, verify
   the drone reaches each one, returns, and disarms on the AprilTag pad. Save
   the flight log, recorded poses, camera frames, and landing score.
3. **Review detections for all seven tanks.** Check rusty and clean surfaces,
   inspect false positives and missed rust, and verify estimated coordinates
   against the known simulated patch locations. The remaining new tank entry has a rust-textured target.
4. **Evaluate route safety.** Use recorded poses to report minimum clearance
   from the forklift footprints, fixed stands, tank shells and fittings. Note
   any blocked station or navigation timeout.
5. **Update documentation from measured results.** Synchronize the README and
   warehouse guide with the seven-tank layout, mission status, and evidence.

## Remaining project improvements

- Add realistic variation in rust size, severity, lighting, distance and
  viewpoint, then evaluate rust detection separately by tank and surface.
- Measure full-mission completion rate, false-alert rate, missed-patch rate,
  first-alert time, total flight time, and landing error across repeat runs.
- Test obstacle avoidance with varied starting phases and denser traffic. The
  current forklifts follow prescribed trajectories and the drone uses local
  lidar steering, not a global traffic planner.
- Test recovery cases such as stale lidar, lost camera observations, a blocked
  route, missed AprilTag detection, and safe mission abort.
- Add a repeatable run command or script that regenerates the world, records a
  flight, scores the landing and clearances, and exports a report.
- Prepare a short project demo and clear setup instructions after the expanded
  scenario has repeatable results.

## Scope and limitations

This is a simulation demonstration. Rust refers to visible surface appearance
in camera images. It does not estimate metal loss or certify structural
condition. The trained segmentation benchmark uses a small held-out public
dataset, and the simulated tank textures need their own labeled evaluation.
The current mission samples two sectors per tank, not every surface. Field
hardware validation, industrial deployment, production alarm integration and
real-world collision testing remain future work.
