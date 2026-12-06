#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
assets=external/factory-hall
mkdir -p "$assets"
fetch() {
  local name="$1" href="$2" sha="$3"
  if [[ ! -f "$assets/$name.glb" ]]; then
    curl -fLsS --retry 3 "$href" -o "$assets/$name.part"
    echo "$sha  $assets/$name.part" | sha256sum -c -
    mv "$assets/$name.part" "$assets/$name.glb"
  fi
  echo "$sha  $assets/$name.glb" | sha256sum -c -
}
fetch hall https://tevy.dev/models/factory-hall/v1/lod0.glb eae18e00e97e17b09357a32b55802f965c93f48888cdc2e619a4c9dddf93107d
fetch forklift https://tevy.dev/models/forklift/v1/lod1.glb a6b052adcf5129b4a3216bc1e48f37a311b7929ce8c18d977de6123b0b0901d2
fetch freight20 https://tevy.dev/models/shipping-container-20ft/v1/lod0.glb 54118cd808231ad256109d05c8c97ed4faee5a3cffe05cba9299bcb04686b901
fetch freight40 https://tevy.dev/models/shipping-container-40ft/v1/lod0.glb 6b5bf23a6a2c5b13f5ce6e260797ace71cc7ebcd81f8f6e7e322adabedc2775b
fetch cargo https://tevy.dev/models/wrapped-pallet-load/v1/lod0.glb ff9e08ec5c601301703b2f50d05f35b9bb8515101d0b98a60fdf7876c4773799
npm install --prefix "$assets" --no-audit --no-fund --ignore-scripts meshoptimizer@0.23.0 basis_universal@1.16.4-1 @gltf-transform/core@4.2.1 @gltf-transform/extensions@4.2.1
chmod u+x "$assets/node_modules/basis_universal/bin/basisu"
node scripts/convert_factory_model.cjs
