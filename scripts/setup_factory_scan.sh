#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p external/factory-scan
if [[ ! -f external/factory-scan/berlin.glb ]]; then
  curl -fL --retry 3 https://huggingface.co/datasets/allenai/objaverse/resolve/main/glbs/000-000/b7866279b7224c48a31b85fe7cedae59.glb -o external/factory-scan/berlin.part
  echo 'a77befb97671f791a71dcea1f004f17cc6fd2795e9a1a440ba0bbe1ef04ebf09  external/factory-scan/berlin.part' | sha256sum -c -
  mv external/factory-scan/berlin.part external/factory-scan/berlin.glb
fi
/usr/bin/python3 scripts/factory_scan.py
