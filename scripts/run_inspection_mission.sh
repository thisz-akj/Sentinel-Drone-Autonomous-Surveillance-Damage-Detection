#!/usr/bin/env bash
# Record a warehouse ML mission and generate its local review report.
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
if [[ $# != 1 ]]; then
  echo 'Usage: bash scripts/run_inspection_mission.sh RECORDING_DIRECTORY' >&2
  exit 2
fi
recording="$1"
mkdir -p -- "$(dirname -- "$recording")"
mkdir -- "$recording"
/usr/bin/python3 scripts/record_dock.py "$recording" --inspection --seconds 1800 \
  > "$recording/recorder.log" 2>&1 &
recorder_pid=$!
trap 'kill -TERM "$recorder_pid" 2>/dev/null || true' EXIT
for attempt in {1..20}; do
  if [[ -s "$recording/camera_info.json" && -s "$recording/pose.jsonl" ]]; then
    break
  fi
  if ! kill -0 "$recorder_pid" 2>/dev/null; then break; fi
  sleep 0.5
done
if [[ ! -s "$recording/camera_info.json" || ! -s "$recording/pose.jsonl" ]]; then
  cat "$recording/recorder.log" >&2
  echo 'No forward camera recording. Start the inspection simulator first.' >&2
  exit 1
fi
flight_status=0
ulog=$( .venv/bin/python -c 'from pathlib import Path; files=list(Path("external/PX4-Autopilot/build/px4_sitl_default/rootfs/log").rglob("*.ulg")); print(max(files, key=lambda p: p.stat().st_mtime) if files else "")' )
.venv/bin/python scripts/fly_inspection.py --ml | tee "$recording/flight.log" || flight_status=$?
sleep 1
kill -TERM "$recorder_pid" 2>/dev/null || true
wait "$recorder_pid"
trap - EXIT
cat "$recording/recorder.log"
if (( flight_status != 0 )); then
  echo 'Flight failed; partial data are saved in the recording directory.' >&2
  exit "$flight_status"
fi
/usr/bin/python3 scripts/index_inspection_frames.py "$recording"
if /usr/bin/python3 -c 'import json, sys; sys.exit(not json.load(open(sys.argv[1])).get("moving_obstacles"))' "$recording/inspection_scene.json"; then
  /usr/bin/python3 scripts/plot_carrier_test.py "$recording"
fi
/usr/bin/python3 scripts/export_inspection_report.py "$recording"
if [[ -n "$ulog" ]]; then
  .venv/bin/python scripts/score_apriltag_landing.py "$recording" "$ulog" > "$recording/landing-score.json"
fi
if /usr/bin/python3 -c 'import json, sys; sys.exit(json.load(open(sys.argv[1])).get("target_type") != "liquid_tank")' "$recording/inspection_scene.json"; then
  /usr/bin/python3 scripts/evaluate_tank_inspection.py "$recording"
fi
