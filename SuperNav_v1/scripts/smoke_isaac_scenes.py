"""Check catalog scenes with real rendering and visual-point navigation, without an LLM.

Run with the normal SuperNav Python. Each scene gets a separate Isaac process,
a timeout, a log and a report; failures do not prevent checking later scenes.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import sys

from supernav.runtime.config import load_instruction_manifest

ROOT = Path(__file__).resolve().parents[1]
CATALOG = ROOT / "configs/tasks/isaac-scene-inspections.json"


def check_scene(row, output):
    import numpy as np
    from supernav.backends.habitat.experiment import _global_task_init_defaults
    from supernav.backends.isaac.adapter import IsaacAdapter

    os.environ["SUPERNAV_ISAAC_RUNTIME_MODULE"] = "supernav.backends.isaac.scene_runtime"
    os.environ["SUPERNAV_ISAAC_COLLISION_MESH"] = row["isaac_collision_mesh"]
    adapter = IsaacAdapter()
    report = {"scene_id": row["scene_id"], "scene": row["scene"], "passed": False, "checks": {}}

    def call(action, payload=None, sid=None):
        response = adapter.handle_request({"action": action, "payload": payload or {}, "session_id": sid})
        if not response["ok"]:
            raise RuntimeError(response)
        return response["result"]

    try:
        payload = _global_task_init_defaults(scene=row["scene"], scene_dataset_config_file="", spawn=row["spawn"])
        payload.update(output_dir=str(output), width=480, height=360)
        init = call("init_scene", payload)
        sid = init["session_id"]
        images = init["panorama_images"]
        assert len(images) == 4 and all(Path(i["path"]).is_file() for i in images)
        report["checks"]["four_view_rgb"] = [i["path"] for i in images]
        report["start"] = init["agent_state"]
        session = adapter.navigation_session(sid)
        depths = [session.last_visual_image_refs[i["image_ref"]]["depth"] for i in images]
        assert all(isinstance(d, np.ndarray) and np.count_nonzero(d) > d.size * 0.1 for d in depths)
        report["checks"]["collision_depth"] = [float(np.mean(d > 0)) for d in depths]
        snap = adapter.navigation_pathfinder(session).snap_point(session.position)
        assert np.linalg.norm(np.array(snap) - session.position) < 0.1
        report["checks"]["navmesh_snap"] = snap
        attempts = []
        # Always use current image references: even an unsuccessful move can
        # advance the capture generation and invalidate earlier references.
        for direction in ("front", "right", "back", "left"):
            for point in ([0.5, 0.8], [0.5, 0.65], [0.35, 0.8], [0.65, 0.8]):
                fresh = call("get_observation", sid=sid)["panorama_images"]
                image = next(i for i in fresh if i["direction"] == direction)
                result = call("navigate_visual_point", {"image_ref": image["image_ref"], "point": point,
                              "geo_based_executor": True, "max_steps": 40, "output_dir": str(output)}, sid)
                attempts.append({"view": direction, "point": point, "status": result.get("status"),
                                 "steps": result.get("steps_executed"), "error": result.get("error")})
                if session.cumulative_path_length > 0.1:
                    break
            if session.cumulative_path_length > 0.1:
                break
        report["checks"]["visual_point_attempts"] = attempts
        assert session.cumulative_path_length > 0.1, attempts
        report["checks"]["visual_point_path_m"] = session.cumulative_path_length
        turn = call("step_and_capture", {"action": "turn_right", "angle": 30}, sid)
        assert len(turn["panorama_images"]) == 4
        report["checks"]["turn_right"] = turn["agent_state"]
        report["checks"]["final_rgb"] = [i["path"] for i in turn["panorama_images"]]
        report["metrics"] = call("get_metrics", sid=sid)
        report["checks"]["close"] = call("close_session", sid=sid)
        report["passed"] = True
    except Exception as exc:
        report["error"] = repr(exc)
    finally:
        (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
        adapter.close_all()
        adapter._runtime.shutdown()
    return 0 if report["passed"] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenes", default="all", help="Comma-separated IDs, or all")
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--isaac-python", default="/home/ubuntu/miniconda3/envs/isaacsim6/bin/python")
    parser.add_argument("--timeout", type=float, default=600)
    parser.add_argument("--worker", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    rows = load_instruction_manifest(CATALOG)["instructions"]
    names = {r["scene_id"] for r in rows}
    selected = names if args.scenes == "all" else {s.strip() for s in args.scenes.split(",") if s.strip()}
    if not selected or selected - names:
        parser.error(f"Unknown scene selection; available: {sorted(names)}")
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    rows = [r for r in rows if r["scene_id"] in selected]
    output = (args.output_dir or ROOT / "data/runs/isaac-scenes-smoke" /
              f"{datetime.now().strftime('%Y%m%d-%H%M%S')}-{os.getpid()}").resolve()
    output.mkdir(parents=True, exist_ok=True)
    if args.worker:
        if len(rows) != 1:
            parser.error("Worker requires exactly one scene")
        return check_scene(rows[0], output)
    summary = {"output_dir": str(output), "scenes": [], "passed": False}
    for row in rows:
        name = row["scene_id"]
        destination = output / name
        destination.mkdir(exist_ok=False)
        command = [args.isaac_python, str(Path(__file__).resolve()), "--worker", "--scenes", name,
                   "--output-dir", str(destination)]
        env = dict(os.environ, SUPERNAV_ISAAC_HEADLESS="1")
        # Smoke captures must not replace an active task's live viewer feed.
        env.pop("SUPERNAV_LIVE_DIR", None)
        print(f"Checking {name} ...", flush=True)
        with (destination / "runtime.log").open("w") as log:
            try:
                result = subprocess.run(command, cwd=ROOT, env=env, stdout=log,
                                        stderr=subprocess.STDOUT, timeout=args.timeout)
                code = result.returncode
                error = None
            except subprocess.TimeoutExpired:
                code, error = -1, f"Timed out after {args.timeout}s"
        report_path = destination / "report.json"
        report = json.loads(report_path.read_text()) if report_path.exists() else {"passed": False}
        entry = {"scene_id": name, "passed": bool(report.get("passed") and code == 0),
                 "returncode": code, "report": str(report_path), "log": str(destination / "runtime.log")}
        if error or report.get("error"):
            entry["error"] = error or report["error"]
        summary["scenes"].append(entry)
        summary["passed"] = len(summary["scenes"]) == len(rows) and all(s["passed"] for s in summary["scenes"])
        (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(f"{name}: {'PASS' if entry['passed'] else 'FAIL'}", flush=True)
    print(output / "summary.json")
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
