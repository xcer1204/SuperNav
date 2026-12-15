#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
export PYTHONPATH="$project_dir/src${PYTHONPATH:+:$PYTHONPATH}"
exec /home/ubuntu/miniconda3/envs/supernav/bin/python -m supernav.backends.isaac.annotations \
  --regions configs/local/isaac-three-mcdonalds-cake.regions.json "$@"
