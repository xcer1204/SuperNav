"""Independent, local geometry checks for annotated Isaac multi-goal runs.

This is a scene-specific engineering rubric, not HabitatGS benchmark SR/SPL.
Coordinates use SuperNav [x, y-up, z]. Semantic identity remains an agent claim.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path


def scene_digest(path: str) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def template(scene: str, task_id: str) -> dict:
    return {
        "schema_version": 1, "status": "needs_annotation",
        "coordinate_system": "supernav_x_y_z", "scene": str(Path(scene).resolve()),
        "scene_sha256": scene_digest(scene), "task_id": task_id,
        "goals": [
            {"index": index, "label": label, "entrance": None, "outside": None,
             "min_distance_m": 0.5, "max_distance_m": 1.5,
             "lateral_tolerance_m": 0.5, "height_tolerance_m": 0.75}
            for index, label in [(1, "麦当劳"), (2, "三与叁山")]
        ],
        "route": {"after_goal": 1, "before_goal": 2, "checkpoints": [
            {"label": "环岛通行区域近端", "center": None, "radius_m": 2.0, "height_tolerance_m": 1.0},
            {"label": "环岛通行区域远端", "center": None, "radius_m": 2.0, "height_tolerance_m": 1.0},
        ]},
    }


def _point(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError("Expected a three-dimensional coordinate")
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in value):
        raise ValueError("Coordinates must be finite numbers")
    return value


def _number(value, name, *, zero=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    if value < 0 or (not zero and value == 0):
        raise ValueError(f"{name} must be {'nonnegative' if zero else 'positive'}")
    return value


def validate_regions(regions: dict) -> None:
    if not isinstance(regions, dict):
        raise ValueError("Annotations must be an object")
    if regions.get("schema_version") != 1 or regions.get("coordinate_system") != "supernav_x_y_z":
        raise ValueError("Expected schema 1 and SuperNav coordinates [x, y-up, z]")
    goals = regions.get("goals", [])
    if not isinstance(goals, list) or any(not isinstance(g, dict) for g in goals):
        raise ValueError("Goals must be a list of objects")
    if [g.get("index") for g in goals] != [1, 2]:
        raise ValueError("Annotate goals 1 and 2 in order")
    for goal in goals:
        if not isinstance(goal.get("label"), str) or not goal["label"].strip():
            raise ValueError("Each goal needs a label")
        entrance = goal.get("entrance")
        if not isinstance(entrance, list) or len(entrance) != 2:
            raise ValueError(f"Annotate both ends of {goal['label']}'s entrance")
        a, b = map(_point, entrance)
        outside = _point(goal.get("outside"))
        dx, dz = b[0] - a[0], b[2] - a[2]
        length = math.hypot(dx, dz)
        if length < 0.2:
            raise ValueError("Entrance width must be at least 0.2 m")
        side = (outside[0] - a[0]) * -dz + (outside[2] - a[2]) * dx
        if abs(side) / length < 0.1:
            raise ValueError("Choose an outside point clearly in front of the entrance")
        for key in ["min_distance_m", "max_distance_m", "lateral_tolerance_m", "height_tolerance_m"]:
            _number(goal.get(key), key, zero=key in {"min_distance_m", "lateral_tolerance_m"})
        if goal["min_distance_m"] >= goal["max_distance_m"]:
            raise ValueError("Entrance distance interval is empty")
    route = regions.get("route", {})
    if not isinstance(route, dict):
        raise ValueError("Route must be an object")
    if (route.get("after_goal"), route.get("before_goal")) != (1, 2):
        raise ValueError("The route must be crossed between goals 1 and 2")
    checkpoints = route.get("checkpoints", [])
    if not isinstance(checkpoints, list) or any(not isinstance(c, dict) for c in checkpoints):
        raise ValueError("Checkpoints must be a list of objects")
    if len(checkpoints) != 2:
        raise ValueError("Annotate near and far roundabout checkpoints")
    for checkpoint in checkpoints:
        if not isinstance(checkpoint.get("label"), str) or not checkpoint["label"].strip():
            raise ValueError("Each checkpoint needs a label")
        _point(checkpoint.get("center"))
        _number(checkpoint.get("radius_m"), "radius_m")
        _number(checkpoint.get("height_tolerance_m"), "height_tolerance_m")
    a, b = checkpoints
    if math.hypot(a["center"][0]-b["center"][0], a["center"][2]-b["center"][2]) <= a["radius_m"] + b["radius_m"]:
        raise ValueError("Roundabout checkpoint regions must not overlap")


def entrance_check(position, goal):
    p = _point(position)
    a, b = goal["entrance"]
    dx, dz = b[0] - a[0], b[2] - a[2]
    length = math.hypot(dx, dz)
    ux, uz = dx / length, dz / length
    nx, nz = -uz, ux
    outside = goal["outside"]
    if (outside[0]-a[0])*nx + (outside[2]-a[2])*nz < 0:
        nx, nz = -nx, -nz
    along = (p[0]-a[0])*ux + (p[2]-a[2])*uz
    distance = (p[0]-a[0])*nx + (p[2]-a[2])*nz
    height = abs(p[1] - (a[1] + b[1]) / 2)
    margin = goal["lateral_tolerance_m"]
    return {
        "passed": (-margin <= along <= length + margin
                   and goal["min_distance_m"] <= distance <= goal["max_distance_m"]
                   and height <= goal["height_tolerance_m"]),
        "outward_distance_m": round(distance, 4), "along_entrance_m": round(along, 4),
        "height_error_m": round(height, 4),
    }


def _inside(point, checkpoint):
    center = checkpoint["center"]
    return (math.hypot(point[0]-center[0], point[2]-center[2]) <= checkpoint["radius_m"]
            and abs(point[1]-center[1]) <= checkpoint["height_tolerance_m"])


def evaluate(regions: dict, trajectory: dict, *, scene: str, task_id: str) -> dict:
    report = {"rubric": "isaac_ordered_entrances_and_route_v1", "success": None,
              "semantic_verification": "agent_visual_claim_only", "spl": None}
    if not isinstance(regions, dict):
        return {**report, "status": "invalid_annotation", "reason": "Annotations must be an object"}
    if regions.get("status") != "ready":
        return {**report, "status": "needs_annotation", "reason": "Entrance and roundabout annotations are pending"}
    try:
        validate_regions(regions)
    except (ValueError, TypeError, KeyError) as exc:
        return {**report, "status": "invalid_annotation", "reason": str(exc)}
    if regions.get("scene") != str(Path(scene).resolve()) or regions.get("task_id") != task_id:
        return {**report, "status": "annotation_mismatch", "reason": "Scene or task does not match annotation"}
    if not isinstance(trajectory, dict):
        return {**report, "status": "incomplete_evidence", "reason": "Trajectory must be an object"}
    dense = trajectory.get("dense_trajectory", {})
    if not isinstance(dense, dict) or not isinstance(dense.get("points"), list):
        return {**report, "status": "incomplete_evidence", "reason": "Dense trajectory points must be a list"}
    points = dense.get("points", [])
    if (trajectory.get("scene") != scene or trajectory.get("capture_status") != "complete"
            or dense.get("integrity") != "complete" or not points):
        return {**report, "status": "incomplete_evidence", "reason": "A complete matching dense trajectory is required"}
    try:
        for p in points:
            _point(p)
        final = _point(trajectory.get("final_position"))
    except ValueError as exc:
        return {**report, "status": "incomplete_evidence", "reason": str(exc)}
    marks = trajectory.get("goal_marks", [])
    if not isinstance(marks, list) or any(not isinstance(m, dict) for m in marks):
        return {**report, "status": "incomplete_evidence", "reason": "Goal marks must be a list of objects"}
    if [m.get("target_index") for m in marks] != [1, 2]:
        return {**report, "status": "scored", "success": False,
                "reason": "Both goal declarations must exist exactly once in order",
                "marked_goals": [m.get("target_index") for m in marks],
                "pending_goals": [g["index"] for g in regions["goals"]
                                  if g["index"] not in [m.get("target_index") for m in marks]]}
    boundaries, checks = [], []
    for goal, mark in zip(regions["goals"], marks):
        count = mark.get("dense_point_count")
        if isinstance(count, bool) or not isinstance(count, int) or not 1 <= count <= len(points):
            return {**report, "status": "incomplete_evidence", "reason": "Goal mark lacks a valid dense trajectory boundary"}
        try:
            position = _point(mark.get("position"))
        except ValueError as exc:
            return {**report, "status": "incomplete_evidence", "reason": str(exc)}
        if math.dist(position, points[count-1]) > 0.05:
            return {**report, "status": "incomplete_evidence", "reason": "Goal mark pose disagrees with recorded trajectory"}
        boundaries.append(count)
        checks.append({"index": goal["index"], "label": goal["label"], **entrance_check(position, goal)})
    if boundaries[0] > boundaries[1]:
        return {**report, "status": "incomplete_evidence", "reason": "Goal boundaries are out of order"}
    if math.dist(final, points[-1]) > 0.05:
        return {**report, "status": "incomplete_evidence", "reason": "Final pose disagrees with recorded trajectory"}
    cursor = boundaries[0]  # Exclude any crossing before the first goal mark.
    route_checks = []
    for checkpoint in regions["route"]["checkpoints"]:
        hit = next((i for i in range(cursor, boundaries[1]) if _inside(points[i], checkpoint)), None)
        route_checks.append({"label": checkpoint["label"], "passed": hit is not None, "trajectory_index": hit})
        cursor = boundaries[1] if hit is None else hit + 1
    final_check = entrance_check(final, regions["goals"][-1])
    return {**report, "status": "scored",
            "success": all(g["passed"] for g in checks) and all(c["passed"] for c in route_checks) and final_check["passed"],
            "goals": checks, "route": route_checks, "final_stop": final_check}


def score_run(run_dir: Path, regions_path: Path | None = None) -> dict:
    regions_path = regions_path or run_dir / "isaac_regions.json"
    if not regions_path.is_file():
        return {"status": "needs_annotation", "success": None, "reason": "No region annotations provided"}
    regions = json.loads(regions_path.read_text(encoding="utf-8"))
    if regions.get("status") != "ready":
        return {"status": "needs_annotation", "success": None, "reason": "Entrance and roundabout annotations are pending"}
    task = json.loads((run_dir / "task.resolved.json").read_text(encoding="utf-8"))
    config = json.loads((run_dir / "experiment.resolved.json").read_text(encoding="utf-8"))
    expected_hash = config.get("isaac_scene_sha256")
    if not expected_hash or regions.get("scene_sha256") != expected_hash:
        return {"status": "annotation_mismatch", "success": None, "reason": "Annotation and run scene hashes do not match"}
    trajectory_path = run_dir / "trajectory.json"
    if not trajectory_path.is_file():
        return {"status": "incomplete_evidence", "success": None, "reason": "No trajectory.json was collected"}
    trajectory = json.loads(trajectory_path.read_text(encoding="utf-8"))
    return evaluate(regions, trajectory, scene=task["scene"], task_id=task["task_id"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--regions", type=Path)
    args = parser.parse_args()
    report = score_run(args.run_dir, args.regions)
    path = args.run_dir / "isaac_geometry_score.json"
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if report["status"] == "scored" else 2


if __name__ == "__main__":
    raise SystemExit(main())
