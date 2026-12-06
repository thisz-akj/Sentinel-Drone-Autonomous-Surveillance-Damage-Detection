#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
px4_dir="$project_dir/external/PX4-Autopilot"
variant="${1:-basic}"
case "$variant" in
  basic) target=gz_x500 ;;
  down|dock|inspection) target=gz_x500_mono_cam_down ;;
  *) echo 'Usage: bash scripts/launch_x500.sh [basic|down|dock|inspection]' >&2; exit 2 ;;
esac
if [[ ! -f "$px4_dir/Makefile" || ! -f "$project_dir/.venv/bin/activate" ]]; then
  echo 'Run bash scripts/setup_px4.sh first.' >&2
  exit 1
fi
if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
  echo 'Run this from a terminal in your Ubuntu desktop session.' >&2
  exit 1
fi
bash "$project_dir/scripts/ensure_px4_tags.sh"
source "$project_dir/.venv/bin/activate"
export CMAKE_BUILD_PARALLEL_LEVEL=2
cd "$px4_dir"
if [[ "$variant" == dock || "$variant" == inspection ]]; then
  if gz topic -l | grep -E '^/world/[^/]+/clock$' >/dev/null; then
    echo 'Stop the running Gazebo world before launching another world.' >&2
    exit 1
  fi
  gui_fragment="$project_dir/scripts/dock-camera.gui.config"
  gui_config="$project_dir/logs/$variant.gui.config"
  export GZ_SIM_SYSTEM_PLUGIN_PATH="$px4_dir/build/px4_sitl_default/src/modules/simulation/gz_plugins${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
  export GZ_SIM_SERVER_CONFIG_PATH="$px4_dir/src/modules/simulation/gz_bridge/server.config"
  sed -E '/<plugin filename="(ComponentInspector|EntityTree)"/,/<\/plugin>/d' \
    /usr/share/gz/gz-sim8/gui/gui.config > "$gui_config"
  if [[ "$variant" == inspection ]]; then
    if [[ "${INSPECTION_ML:-0}" == 1 ]]; then
      model_dir="${INSPECTION_MODEL_DIR:-models/rust-segmentation}"
      if [[ "$model_dir" != /* ]]; then
        model_dir="$project_dir/$model_dir"
      fi
      [[ -s "$model_dir/rust.onnx" && -s "$model_dir/model.json" ]] ||
        { echo "No ONNX model and metadata under $model_dir." >&2; exit 1; }
      export INSPECTION_MODEL_DIR="$model_dir"
    fi
    sed -i -E 's|<camera_pose>[^<]*</camera_pose>|<camera_pose>-20 -8 6 0 0.16 0.31</camera_pose>|' "$gui_config"
    /usr/bin/python3 "$project_dir/scripts/make_inspection_world.py"
    world=warehouse_inspection
    export PX4_GZ_MODELS="$project_dir/logs/inspection-models"
    export PX4_GZ_MODEL_NAME=x500_inspection_0
    camera_topic="/world/$world/model/$PX4_GZ_MODEL_NAME/link/camera_link/sensor/imager/image"
    camera_title="Forward inspection camera"
    if [[ "${INSPECTION_ML:-0}" == 1 ]]; then
      camera_topic=/warehouse_inspection/camera/rust_overlay
      camera_title="Rust segmentation"
    fi
    sed -e "s|Camera and tag pose|$camera_title|g" \
      -e 's|name="Downward camera"|name="Forward camera"|' \
      -e "s|/inspection_dock/camera/pose_overlay|$camera_topic|" "$gui_fragment" >> "$gui_config"
    cat "$gui_fragment" >> "$gui_config"
    sed -e 's|Camera and tag pose|Lidar safety buffer|g' \
      -e 's|name="Downward camera"|name="Lidar view"|' \
      -e 's|/inspection_dock/camera/pose_overlay|/warehouse_inspection/lidar/overlay|' \
      "$gui_fragment" >> "$gui_config"
    dock_camera="/world/$world/model/$PX4_GZ_MODEL_NAME/link/base_link/sensor/dock_imager"
    sed -e 's|Camera and tag pose|Live route map|g' \
      -e 's|name="Downward camera"|name="Route map"|' \
      -e 's|/inspection_dock/camera/pose_overlay|/warehouse_inspection/route/map|' \
      "$gui_fragment" >> "$gui_config"
  else
    /usr/bin/python3 "$project_dir/scripts/make_large_x500.py"
    /usr/bin/python3 "$project_dir/scripts/make_dock_world.py"
    world=inspection_dock
    export PX4_GZ_MODELS="$project_dir/logs/dock-models"
    if [[ -v DOCK_SPAWN_YAW_DEG ]]; then
      export PX4_GZ_MODEL_NAME=x500_mono_cam_down_0
    fi
    camera_topic=/inspection_dock/camera/pose_overlay
    cat "$gui_fragment" >> "$gui_config"
  fi
  export GZ_SIM_RESOURCE_PATH="$PX4_GZ_MODELS:$px4_dir/Tools/simulation/gz/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
  gz sim -r -s "$project_dir/logs/$world.sdf" &
  server_pid=$!
  simulation_pids=("$server_pid")
  if [[ "$variant" == dock ]]; then
    /usr/bin/python3 "$project_dir/scripts/show_dock_pose.py" &
  else
    /usr/bin/python3 "$project_dir/scripts/show_dock_pose.py" --camera "$dock_camera" &
  fi
  simulation_pids+=("$!")
  if [[ "$variant" == inspection ]]; then
    /usr/bin/python3 "$project_dir/scripts/show_lidar.py" &
    simulation_pids+=("$!")
    /usr/bin/python3 "$project_dir/scripts/show_route_map.py" &
    simulation_pids+=("$!")
  fi
  if [[ "$variant" == inspection && "${INSPECTION_TRAFFIC:-0}" == 1 ]]; then
    /usr/bin/python3 -u "$project_dir/scripts/warehouse_traffic.py" &
    simulation_pids+=("$!")
  fi
  if [[ "$variant" == inspection && "${INSPECTION_ML:-0}" == 1 ]]; then
    /usr/bin/python3 -u "$project_dir/scripts/show_rust_inspection.py" &
    simulation_pids+=("$!")
  fi
  (
    for attempt in {1..30}; do
      topics="$(gz topic -l)"
      if grep -Fx "$camera_topic" <<< "$topics" >/dev/null &&
        grep -Fx '/inspection_dock/camera/pose_overlay' <<< "$topics" >/dev/null; then
        break
      fi
      sleep 1
    done
    exec gz sim -g --gui-config "$gui_config"
  ) &
  simulation_pids+=("$!")
  trap 'kill "${simulation_pids[@]}" 2>/dev/null || true' EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  export PX4_GZ_STANDALONE=1
  make -j2 px4_sitl "$target"
  exit
fi
exec make -j2 px4_sitl "$target"
