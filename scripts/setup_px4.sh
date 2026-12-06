#!/usr/bin/env bash
# Run in a normal Ubuntu terminal with internet and sudo access.
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
px4_dir="$project_dir/external/PX4-Autopilot"
px4_tag=v1.16.0

if [[ $EUID -eq 0 ]]; then
  echo 'Run this script as your normal user, not with sudo.' >&2
  exit 1
fi
if [[ -e "$px4_dir" && ! -d "$px4_dir/.git" ]]; then
  echo "Existing non-checkout directory: $px4_dir" >&2
  exit 1
fi
if [[ -d "$px4_dir/.git" ]]; then
  if [[ "$(git -C "$px4_dir" describe --tags --exact-match HEAD)" != "$px4_tag" ]]; then
    echo "Existing PX4 checkout must be at $px4_tag; refusing to change it." >&2
    exit 1
  fi
  if [[ -n "$(git -C "$px4_dir" status --porcelain --untracked-files=no)" ]]; then
    echo 'Existing PX4 checkout has changes; inspect them before setup.' >&2
    exit 1
  fi
fi

echo 'Installing SITL build dependencies; your sudo password may be requested.'
sudo apt-get update
sudo apt-get install -y build-essential cmake ninja-build git curl zip unzip \
  python3-venv python3-dev pkg-config libeigen3-dev libxml2-utils \
  libssl-dev libprotobuf-dev protobuf-compiler \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly

mkdir -p "$project_dir/external"
if [[ ! -d "$px4_dir/.git" ]]; then
  git clone --branch "$px4_tag" --depth 1 --recurse-submodules --shallow-submodules \
    https://github.com/PX4/PX4-Autopilot.git "$px4_dir"
else
  git -C "$px4_dir" submodule update --init --recursive --depth 1
fi
bash "$project_dir/scripts/ensure_px4_tags.sh"
python3 -m venv "$project_dir/.venv"
source "$project_dir/.venv/bin/activate"
python -m pip install --upgrade pip
python -m pip install -r "$px4_dir/Tools/setup/requirements.txt"
mkdir -p "$project_dir/logs"
git -C "$px4_dir" rev-parse HEAD > "$project_dir/logs/px4-commit.txt"
python -m pip freeze > "$project_dir/logs/python-environment.txt"
echo 'Setup finished. Launch with: bash scripts/launch_x500.sh'
