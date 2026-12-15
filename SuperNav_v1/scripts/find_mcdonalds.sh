#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_dir"
# Codex inherits the local user's provider and authentication configuration.
export PYTHONPATH="$project_dir/src${PYTHONPATH:+:$PYTHONPATH}"
task_slug="find-mcdonalds-$(date +%Y%m%d-%H%M%S)-$$"
exec /home/ubuntu/miniconda3/envs/supernav/bin/python scripts/run_isaac_task.py \
  --config configs/experiments/isaac-three-mcdonalds-codex.json \
  --task-file configs/tasks/isaac-tasks.json \
  --task-id three-mcdonalds-cake \
  --slug "$task_slug" \
  "$@"
