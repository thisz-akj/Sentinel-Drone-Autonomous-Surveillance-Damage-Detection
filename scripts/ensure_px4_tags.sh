#!/usr/bin/env bash
# PX4 v1.16's version generator requires NuttX release tags even for SITL.
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
nuttx_dir="$project_dir/external/PX4-Autopilot/platforms/nuttx/NuttX/nuttx"
if [[ ! -e "$nuttx_dir/.git" ]]; then
  echo 'NuttX submodule is missing; run scripts/setup_px4.sh first.' >&2
  exit 1
fi
has_release_tags() {
  git -C "$nuttx_dir" tag --list | grep -E '^nuttx-[0-9]+\.[0-9]+\.[0-9]+' > /dev/null
}
if ! has_release_tags; then
  echo 'Fetching NuttX release tags required by PX4 version generation...'
  if ! git -C "$nuttx_dir" fetch --tags --depth=1 origin; then
    echo 'Tag download failed. Run bash scripts/ensure_px4_tags.sh from a terminal with GitHub access.' >&2
    exit 1
  fi
fi
if ! has_release_tags; then
  echo 'No NuttX release tags found after fetching; inspect the submodule remote.' >&2
  exit 1
fi
