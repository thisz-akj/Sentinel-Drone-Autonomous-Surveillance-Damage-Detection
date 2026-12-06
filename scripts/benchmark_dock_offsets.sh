#!/usr/bin/env bash
# Run repeatable PX4 position-hold flights at offset starts in the dock world.
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
if [[ $# != 1 ]]; then
  echo 'Usage: bash scripts/benchmark_dock_offsets.sh OUTPUT_DIRECTORY' >&2
  exit 2
fi
output="$1"
mkdir -p -- "$(dirname -- "$output")"
mkdir -- "$output"
px4_bin=external/PX4-Autopilot/build/px4_sitl_default/bin
pose_service=/world/inspection_dock/set_pose

move_disarmed_model() {
  local x="$1" y="$2" qz="$3" qw="$4"
  local landed status
  landed="$("$px4_bin/px4-listener" vehicle_land_detected)"
  status="$("$px4_bin/px4-listener" vehicle_status)"
  if [[ "$landed" != *"landed: True"* || "$status" != *"arming_state: 1"* ]]; then
    echo 'The dock drone must be landed and disarmed before repositioning.' >&2
    return 1
  fi
  gz service -s "$pose_service" --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
    --timeout 4000 --req "name: \"x500_mono_cam_down_0\" position { x: $x y: $y z: 0 } orientation { z: $qz w: $qw }" |
    grep -Fx 'data: true'
}

run_case() {
  local name="$1" x="$2" y="$3" qz="$4" qw="$5"
  local recording="$output/$name"
  echo "Starting $name at Gazebo ENU ($x, $y)"
  move_disarmed_model "$x" "$y" "$qz" "$qw"
  sleep 8
  /usr/bin/python3 scripts/record_dock.py "$recording" --seconds 42 > "$output/$name-recorder.log" 2>&1 &
  local recorder_pid=$!
  sleep 2
  if ! kill -0 "$recorder_pid" 2>/dev/null; then
    cat "$output/$name-recorder.log" >&2
    return 1
  fi
  local flight_status=0
  .venv/bin/python scripts/fly_dock.py > "$output/$name-flight.log" 2>&1 || flight_status=$?
  wait "$recorder_pid"
  cat "$output/$name-recorder.log"
  if (( flight_status != 0 )); then
    cat "$output/$name-flight.log" >&2
    return "$flight_status"
  fi
  /usr/bin/python3 scripts/evaluate_dock_pose.py "$recording" | tee "$output/$name-evaluation.log"
}

run_case near 0.45 0 0 1
run_case diagonal 0.65 0.65 0.3826834324 0.9238795325
run_case far -1.35 0 0.7071067812 0.7071067812
move_disarmed_model 0 0 0 1
