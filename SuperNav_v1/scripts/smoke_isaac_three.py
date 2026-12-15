"""Real-rendering smoke test; run with the Isaac Sim Python interpreter."""
from pathlib import Path
import json
import os

os.environ["SUPERNAV_ISAAC_RUNTIME_MODULE"] = "supernav.backends.isaac.scene_runtime"

from supernav.backends.isaac.adapter import IsaacAdapter


def main():
    output = Path(os.environ.get("SUPERNAV_ISAAC_SMOKE_OUTPUT", "data/runs/isaac-three-smoke")).resolve()
    output.mkdir(parents=True, exist_ok=True)
    adapter = IsaacAdapter()
    report = {"scene": "/home/ubuntu/scene/three/three.usd", "checks": {}}
    def call(action, payload=None, sid=None):
        response = adapter.handle_request({"action": action, "payload": payload or {}, "session_id": sid})
        if not response["ok"]:
            raise RuntimeError(response)
        return response["result"]
    try:
        init = call("init_scene", {"scene": report["scene"], "output_dir": str(output), "width": 480, "height": 360})
        sid = init["session_id"]
        images = init["panorama_images"]
        assert len(images) == 4 and all(Path(i["path"]).is_file() for i in images)
        report["checks"]["four_view_rgb"] = [i["path"] for i in images]
        report["start"] = init["agent_state"]
        session = adapter.navigation_session(sid)
        import numpy as np
        depths = [session.last_visual_image_refs[i["image_ref"]]["depth"] for i in images]
        assert all(isinstance(d, np.ndarray) and np.count_nonzero(d) > d.size * 0.1 for d in depths)
        report["checks"]["collision_depth"] = [float(np.mean(d > 0)) for d in depths]
        start = session.position
        snap = adapter.navigation_pathfinder(session).snap_point(start)
        assert np.linalg.norm(np.array(snap)-start) < 0.1
        report["checks"]["navmesh_snap"] = snap
        # Use the same shared visual-point implementation the agent will call.
        attempts = []
        for image in images:
            for point in ([0.5, 0.8], [0.5, 0.65], [0.35, 0.8], [0.65, 0.8]):
                result = call("navigate_visual_point", {"image_ref": image["image_ref"], "point": point,
                              "geo_based_executor": True, "max_steps": 40, "output_dir": str(output)}, sid)
                attempts.append({"view": image["direction"], "point": point, "status": result.get("status"),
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
        report["metrics"] = call("get_metrics", sid=sid)
        report["checks"]["close"] = call("close_session", sid=sid)
        report["passed"] = True
    except BaseException as exc:
        report["passed"] = False
        report["error"] = repr(exc)
        raise
    finally:
        (output / "report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
        adapter.close_all()
        adapter._runtime.shutdown()


if __name__ == "__main__":
    main()
