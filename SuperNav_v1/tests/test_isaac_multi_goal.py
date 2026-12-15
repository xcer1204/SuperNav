"""Synthetic geometry and ledger tests; coordinates are not scene annotations."""
import copy
import http.client
import json
from pathlib import Path
import threading
from types import SimpleNamespace

import pytest

from supernav.backends.isaac.evaluation import entrance_check, evaluate, score_run, validate_regions
from supernav.backends.isaac.annotations import make_server, pixel_to_nav
from supernav.methods.navigation.nav_goals_ledger import NavGoalsLedger
from supernav.runtime.streams import session_id_from_events, tool_result_payload


@pytest.fixture
def regions():
    return {
        "schema_version": 1, "status": "ready", "coordinate_system": "supernav_x_y_z",
        "scene": "/synthetic.usd", "task_id": "synthetic",
        "goals": [
            {"index": i, "label": f"goal-{i}", "entrance": [[x-1, 0, 0], [x+1, 0, 0]],
             "outside": [x, 0, 2], "min_distance_m": .5, "max_distance_m": 1.5,
             "lateral_tolerance_m": .5, "height_tolerance_m": .75}
            for i, x in [(1, 0), (2, 10)]
        ],
        "route": {"after_goal": 1, "before_goal": 2, "checkpoints": [
            {"label": "near", "center": [3, 0, 1], "radius_m": .5, "height_tolerance_m": .75},
            {"label": "far", "center": [7, 0, 1], "radius_m": .5, "height_tolerance_m": .75},
        ]},
    }


@pytest.fixture
def trajectory():
    points = [[0, 0, 3], [0, 0, 1], [3, 0, 1], [7, 0, 1], [10, 0, 1]]
    return {"scene": "/synthetic.usd", "capture_status": "complete", "final_position": points[-1],
            "dense_trajectory": {"points": points, "integrity": "complete"},
            "goal_marks": [{"target_index": 1, "position": points[1], "dense_point_count": 2},
                           {"target_index": 2, "position": points[-1], "dense_point_count": 5}]}


def score(regions, trajectory):
    return evaluate(regions, trajectory, scene="/synthetic.usd", task_id="synthetic")


def test_valid_ordered_route(regions, trajectory):
    validate_regions(regions)
    report = score(regions, trajectory)
    assert report["success"] is True
    assert [r["trajectory_index"] for r in report["route"]] == [2, 3]


@pytest.mark.parametrize("position", [[0, 0, -1], [4, 0, 1], [0, 2, 1], [0, 0, 3]])
def test_entrance_rejects_inside_side_wrong_floor_and_distant(position, regions):
    assert entrance_check(position, regions["goals"][0])["passed"] is False


def test_crossing_before_first_goal_does_not_count(regions, trajectory):
    trajectory["dense_trajectory"]["points"] = [[3,0,1],[7,0,1],[0,0,1],[10,0,1]]
    trajectory["goal_marks"][0]["dense_point_count"] = 3
    trajectory["goal_marks"][1]["dense_point_count"] = 4
    assert score(regions, trajectory)["success"] is False


def test_reverse_crossing_does_not_count(regions, trajectory):
    trajectory["dense_trajectory"]["points"][2:4] = [[7,0,1],[3,0,1]]
    assert score(regions, trajectory)["success"] is False


def test_crossing_after_second_mark_does_not_count(regions, trajectory):
    points = [[0,0,1],[10,0,1],[3,0,1],[7,0,1],[10,0,1]]
    trajectory["dense_trajectory"]["points"] = points
    trajectory["goal_marks"][0]["dense_point_count"] = 1
    trajectory["goal_marks"][1]["dense_point_count"] = 2
    assert score(regions, trajectory)["success"] is False


def test_missing_goal_and_wrong_order_fail(regions, trajectory):
    trajectory["goal_marks"].reverse()
    assert score(regions, trajectory)["success"] is False
    trajectory["goal_marks"] = trajectory["goal_marks"][:1]
    assert score(regions, trajectory)["success"] is False


def test_pending_and_incomplete_are_not_success(regions, trajectory):
    regions["status"] = "needs_annotation"
    assert score(regions, trajectory)["success"] is None
    regions["status"] = "ready"
    trajectory["dense_trajectory"]["integrity"] = "partial"
    assert score(regions, trajectory)["status"] == "incomplete_evidence"


def test_unknown_mark_boundary_never_guessed(regions, trajectory):
    del trajectory["goal_marks"][0]["dense_point_count"]
    assert score(regions, trajectory)["success"] is None


def test_invalid_regions(regions):
    regions["route"]["checkpoints"][1]["center"] = [3.1, 0, 1]
    with pytest.raises(ValueError, match="overlap"):
        validate_regions(regions)
    regions["goals"][0]["entrance"][0][0] = float("nan")
    with pytest.raises(ValueError, match="finite"):
        validate_regions(regions)


def test_mark_boundary_is_written_to_sidecar(tmp_path):
    from supernav.backends.habitat.trajectory import McpTrajectoryLog
    log = McpTrajectoryLog(tmp_path)
    p = log.start(session_id="abc", scene="test", pose={"position":[0,0,0]},
                  source_tool="init_scene", trajectory_points=[[0,0,0],[1,0,0]])
    log.mark_goal(session_id="abc", target_index=1, pose={"position":[1,0,0]})
    d = json.loads(p.read_text())
    assert d["goal_marks"][0]["dense_point_count"] == 2
    assert d["events"][-1]["dense_point_count"] == 2


def configured_ledger(monkeypatch, strict=True):
    monkeypatch.setenv("HAB_MCP_NAV_GOALS_JSON", json.dumps({
        "ordered": True, "targets": [{"index":1,"description":"a"},{"index":2,"description":"b"}]}))
    monkeypatch.setenv("SUPERNAV_NAV_GOALS_ENFORCE_ORDER", "1" if strict else "0")
    ledger = NavGoalsLedger()
    ledger.reset_from_env("synthetic-session")
    return ledger


def test_strict_order_and_legacy_order(monkeypatch):
    ledger = configured_ledger(monkeypatch)
    with pytest.raises(ValueError, match="goal 1 before goal 2"):
        ledger.mark(2)
    assert ledger.status()["found"] == 0
    ledger.mark(1)
    assert ledger.mark(2)["found"] == 2
    assert configured_ledger(monkeypatch, strict=False).mark(2)["found"] == 1


def test_achieved_cannot_close_with_pending_goals(monkeypatch):
    from supernav.methods.navigation.tools.session import CloseSessionTool
    ledger = configured_ledger(monkeypatch)
    monkeypatch.setattr("supernav.methods.navigation.tools.session.get_nav_goals_ledger", lambda: ledger)
    calls = []
    bridge = SimpleNamespace(session_id="synthetic-session", call=lambda *a: calls.append(a) or {"closed":True})
    ctx = SimpleNamespace(bridge=bridge, session_id=bridge.session_id)
    assert not CloseSessionTool().execute({"outcome":"achieved"}, ctx).ok
    assert not calls
    ledger.mark(1)
    ledger.mark(2)
    assert CloseSessionTool().execute({"outcome":"achieved"}, ctx).ok


def test_blocked_close_remains_available(monkeypatch):
    from supernav.methods.navigation.tools.session import CloseSessionTool
    ledger = configured_ledger(monkeypatch)
    monkeypatch.setattr("supernav.methods.navigation.tools.session.get_nav_goals_ledger", lambda: ledger)
    bridge = SimpleNamespace(session_id="synthetic-session", call=lambda *a: {"closed":True})
    assert CloseSessionTool().execute({"outcome":"blocked"}, SimpleNamespace(bridge=bridge)).ok


def test_isaac_session_id_from_nested_text():
    sid = "74fbedc20ab449cc8de9980bd979d4d8"
    text = json.dumps({"session_id":sid,"closed":True})
    for _ in range(2):
        text = json.dumps({"content":[{"type":"text","text":text}]})
    event = {"type":"tool_result","name":"hab_close_session","content":text}
    assert session_id_from_events([event]) == sid
    assert tool_result_payload(event)["closed"] is True


def test_topdown_projection_uses_ground_height_and_y_up():
    metadata = {"projection":"orthographic","resolution":[3200,3200],
                "camera_eye":[14.280045359099567,42.5,1426.6478478312854],
                "camera_target":[-10.5,42.5,7.0],"view_width_m":473.04,"view_height_m":473.04}
    nav = pixel_to_nav(metadata, [1372.09,1268.563], -1.790719)
    assert nav == pytest.approx([-59.65558,-1.790719,-8.809204], abs=1e-4)


def test_annotation_save_validates_and_persists_only_valid_geometry(tmp_path, regions):
    scene = tmp_path / "scene.usd"
    scene.write_text("synthetic scene")
    image = tmp_path / "map.png"
    image.write_bytes(b"synthetic image")
    camera = tmp_path / "camera.json"
    camera.write_text(json.dumps({"projection": "orthographic", "camera_eye": [1, 0, 100],
                                 "camera_target": [0, 0, 0], "resolution": [100, 100],
                                 "view_width_m": 20, "view_height_m": 20}))
    path = tmp_path / "regions.json"
    server = make_server(port=0, regions_path=path, image_path=image, metadata_path=camera,
                         scene=str(scene), task_id="synthetic")
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    conn = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=5)
    try:
        conn.request("GET", "/state")
        response = conn.getresponse()
        state = json.loads(response.read())
        assert response.status == 200 and state["regions"]["status"] == "needs_annotation"
        original = path.read_bytes()
        invalid = copy.deepcopy(regions)
        invalid["route"]["checkpoints"][1]["center"] = [3, 0, 1]
        for document in [None, [], {"schema_version": 1}, invalid]:
            conn.request("POST", "/save", json.dumps(document), {"Content-Type": "application/json"})
            response = conn.getresponse()
            assert response.status == 400, response.read()
            response.read()
            assert path.read_bytes() == original
        conn.request("POST", "/save", json.dumps(regions),
                     {"Content-Type": "application/json", "Origin": "http://unrelated.invalid"})
        response = conn.getresponse()
        assert response.status == 403
        response.read()
        conn.request("POST", "/save", json.dumps(regions), {"Content-Type": "application/json"})
        response = conn.getresponse()
        assert response.status == 200, response.read()
        response.read()
        saved = json.loads(path.read_text())
        assert saved["status"] == "ready" and saved["scene"] == str(scene)
        assert saved["scene_sha256"] and saved["annotated_at"]
        assert saved["goals"] == regions["goals"]
    finally:
        conn.close()
        server.shutdown()
        server.server_close()
        thread.join(timeout=5)


@pytest.mark.parametrize("returncode,outcome,success", [(0, "achieved", True), (1, "achieved", False),
                                                       (0, "blocked", False)])
def test_backend_collects_and_scores_real_sidecar(tmp_path, regions, trajectory, returncode, outcome, success):
    from supernav.backends.habitat.trajectory import McpTrajectoryLog
    from supernav.backends.isaac.evaluation import scene_digest
    from supernav.backends.isaac.experiment import IsaacBackend

    scene = tmp_path / "scene.usd"
    scene.write_text("synthetic scene")
    regions.update(scene=str(scene), scene_sha256=scene_digest(str(scene)))
    path = tmp_path / "regions.json"
    path.write_text(json.dumps(regions))
    run = tmp_path / "run"
    run.mkdir()
    config = {"benchmark_profile": "global_task", "isaac_evaluation_file": str(path)}
    task = SimpleNamespace(scene=str(scene), task_id="synthetic")
    backend = IsaacBackend()
    backend.configure_agent(config, {}, task, tmp_path, run)
    (run / "experiment.resolved.json").write_text(json.dumps(config))
    (run / "task.resolved.json").write_text(json.dumps(vars(task)))
    # Later annotation edits cannot change the immutable snapshot used by this run.
    path.write_text('{}')
    sid = "1234567890abcdef1234567890abcdef"
    log = McpTrajectoryLog(config["visuals_root"])
    points = trajectory["dense_trajectory"]["points"]
    log.start(session_id=sid, scene=str(scene), pose={"position": points[0]},
              source_tool="init_scene", trajectory_points=points[:1])
    for index, count in [(1, 2), (2, 5)]:
        pose = {"position": points[count-1]}
        log.sample(session_id=sid, tool_name="visual_point_navigate", pose=pose,
                   body={}, trajectory_points=points[:count])
        log.mark_goal(session_id=sid, target_index=index, pose=pose)
    log.finish(session_id=sid, pose={"position": points[-1]}, reason=outcome, trajectory_points=points)
    payload = {"session_id": sid, "closed": True, "terminal_claim": {"outcome": outcome}}
    events = [{"type": "tool_call", "name": "hab_close_session", "arguments": {"outcome": outcome}},
              {"type": "tool_result", "name": "hab_close_session", "content": json.dumps({
                  "content": [{"type": "text", "text": json.dumps(payload)}]})}]
    metrics = backend.collect(config=config, root=tmp_path, run_dir=run, task=task,
                              args=SimpleNamespace(arm="default", slug="synthetic", rep=None),
                              result=SimpleNamespace(returncode=returncode), events=events, session=None)
    assert metrics["session_id"] == sid
    assert metrics["isaac_geometry"]["success"] is True
    assert metrics["independent_success"] is success
    assert (run / "trajectory.json").is_file()
    assert json.loads((run / "isaac_geometry_score.json").read_text())["success"] is True
    regions["scene_sha256"] = "different scene"
    path.write_text(json.dumps(regions))
    assert score_run(run, path)["status"] == "annotation_mismatch"
    with pytest.raises(ValueError, match="do not match"):
        backend.configure_agent(config, {}, task, tmp_path, run)
