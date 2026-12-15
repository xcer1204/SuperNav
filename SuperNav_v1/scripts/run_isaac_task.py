"""Select Isaac scenes/tasks and run single episodes or sequential sweeps."""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import sys

from supernav.runtime.config import load_instruction_manifest, slugify

PROJECT_DIR = Path(__file__).resolve().parents[1]


def task_rows(path):
    rows = load_instruction_manifest(path)["instructions"]
    known = set()
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError("Each task must be a JSON object")
        task_id = row.get("task_id")
        if not isinstance(task_id, str) or not task_id or slugify(task_id) != task_id:
            raise ValueError("Each task needs a lowercase task_id using letters, numbers, '.', '_' or '-'")
        if task_id in known:
            raise ValueError(f"Duplicate task_id: {task_id}")
        known.add(task_id)
        for key in ("slug", "text"):
            if not isinstance(row.get(key), str) or not row[key].strip():
                raise ValueError(f"Task {task_id} needs {key}")
        targets = row.get("targets")
        if targets is not None:
            if (not isinstance(targets, list) or not targets
                    or any(not isinstance(t, dict) for t in targets)
                    or [t.get("index") for t in targets] != list(range(1, len(targets) + 1))):
                raise ValueError(f"Task {task_id}: targets must have consecutive indexes starting at 1")
            if not isinstance(row.get("ordered", True), bool):
                raise ValueError(f"Task {task_id}: ordered must be a boolean")
            if any(not isinstance(t.get("instruction") or t.get("description"), str)
                   or not (t.get("instruction") or t.get("description")).strip() for t in targets):
                raise ValueError(f"Task {task_id}: every target needs a description")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--config", default=str(PROJECT_DIR / "configs/experiments/isaac-tasks-codex.json"))
    parser.add_argument("--task-file", default=str(PROJECT_DIR / "configs/tasks/isaac-tasks.json"))
    parser.add_argument("--task-id")
    parser.add_argument("--task-ids", help="Comma-separated task IDs; requires --batch")
    parser.add_argument("--scene", help="Scene ID; defaults to its short inspection task")
    parser.add_argument("--scenes", help="Comma-separated scene IDs or 'all'; requires --batch")
    parser.add_argument("--batch", action="store_true", help="Run selected tasks sequentially")
    parser.add_argument("--list-scenes", action="store_true")
    parser.add_argument("--slug")
    parser.add_argument("--list", action="store_true", help="List tasks without starting navigation")
    args, extra = parser.parse_known_args()
    try:
        rows = task_rows(args.task_file)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    scene_id = lambda row: row.get("scene_id") or Path(row.get("scene") or "default").stem
    scenes = sorted({scene_id(row) for row in rows})
    if args.scene and args.scenes:
        parser.error("Use either --scene or --scenes")
    if args.task_id and args.task_ids:
        parser.error("Use either --task-id or --task-ids")
    if (args.scenes or args.task_ids) and not args.batch:
        parser.error("--scenes and --task-ids require --batch")
    if args.batch and args.slug:
        parser.error("Use --run-tag instead of --slug for a batch")
    selected = rows
    requested_scenes = None
    if args.scene or args.scenes:
        raw = args.scene or args.scenes
        requested_scenes = scenes if args.scenes == "all" else [s.strip() for s in raw.split(",") if s.strip()]
        if not requested_scenes or set(requested_scenes) - set(scenes):
            parser.error(f"Unknown scene selection: {raw}. Available: {', '.join(scenes)}")
        selected = [r for r in selected if scene_id(r) in requested_scenes]
    if args.list_scenes:
        for name in scenes:
            scene_rows = [r for r in rows if scene_id(r) == name]
            entry = next((r for r in scene_rows if r.get("scene")), {})
            print(f"{name}\t{entry.get('scene', '(experiment default)')}\t{len(scene_rows)} 个任务")
        return 0
    if args.list or not (args.task_id or args.task_ids or args.scene or args.batch):
        for row in selected:
            count = len(row.get("targets") or [None])
            order = "有序" if row.get("ordered", True) else "无序"
            scoring = "已关联标注" if row.get("isaac_evaluation_file") else "未关联几何评分"
            print(f"{row['task_id']}\t场景 {scene_id(row)}\t{count} 个目标 / {order}\t{scoring}\n  {row['text'].splitlines()[0]}")
        if not args.list:
            print("使用 --task-id <任务ID> 运行；可追加 --dry-run 先检查配置。")
        return 0
    if args.task_id or args.task_ids:
        requested = [s.strip() for s in (args.task_id or args.task_ids).split(",") if s.strip()]
        available = {r["task_id"] for r in selected}
        if not requested or set(requested) - available:
            parser.error(f"Unknown task_id or task outside selected scenes: {args.task_id or args.task_ids}")
        selected = [r for r in selected if r["task_id"] in requested]
    elif requested_scenes:
        # Scene switching has a short, scene-neutral default; existing semantic
        # tasks must be selected explicitly, never transplanted into another USD.
        selected = [r for r in selected if r["task_id"] == f"{scene_id(r)}-inspect"]
        missing = set(requested_scenes) - {scene_id(r) for r in selected}
        if missing:
            parser.error(f"No default inspection task for {sorted(missing)}; select --task-id explicitly")
    if not selected:
        parser.error("No tasks selected")
    if args.batch:
        command = [sys.executable, "-m", "supernav", "run", "--config", args.config,
                   "--instructions", args.task_file, "--arms", "default", "--task-ids",
                   ",".join(r["task_id"] for r in selected)]
        if not any(flag == "--run-tag" or flag.startswith("--run-tag=") for flag in extra):
            command += ["--run-tag", f"{datetime.now().strftime('%Y%m%d-%H%M%S')}-{os.getpid()}"]
        os.execv(sys.executable, command + extra)
        return 0
    if len(selected) != 1:
        parser.error("Select one task, or use --batch for multiple tasks")
    row = selected[0]
    slug = args.slug or f"{row['slug']}-{datetime.now().strftime('%Y%m%d-%H%M%S')}-{os.getpid()}"
    command = [sys.executable, "-m", "supernav", "run-one", "--config", args.config,
               "--arm", "default", "--slug", slug, "--task-id", row["task_id"],
               "--instruction", row["text"], "--metadata", json.dumps(row, ensure_ascii=False),
               *extra]
    os.execv(sys.executable, command)


if __name__ == "__main__":
    raise SystemExit(main())
