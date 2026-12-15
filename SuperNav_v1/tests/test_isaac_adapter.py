from __future__ import annotations

from dataclasses import dataclass

from supernav.backends.isaac.adapter import IsaacAdapter
from supernav.backends import BACKENDS, get_backend


@dataclass
class FakeRuntime:
    closed: int = 0

    def open_scene(self, payload):
        return {
            "runtime_state": {"scene": payload["scene"]},
            "position": [0.0, 0.0, 0.0],
            "rotation": [0.0, 0.0, 0.0, 1.0],
            "forward": [0.0, 0.0, -1.0],
            "panorama_images": [],
        }

    def handle(self, action, payload, session):
        if action == "find_shortest_path":
            return {"path_points": [[0, 0, 0], payload["end"]], "geodesic_distance": 2.0}
        if action == "snap_point":
            return {"point": payload["point"]}
        if action == "is_navigable":
            return {"is_navigable": True}
        if action == "cast_ray":
            return {"distances": [1.5]}
        if action == "step_and_capture":
            return {
                "steps_executed": 1,
                "position": [0.25, 0.0, 0.0],
                "path_length_m": 0.25,
                "panorama_images": [{"direction": "front", "path": "/tmp/front.png"}],
            }
        if action == "get_scene_info":
            return {"position": session.position}
        return {}

    def close_scene(self, session):
        self.closed += 1


def call(adapter, action, session_id=None, payload=None):
    request = {"request_id": action, "action": action, "payload": payload or {}}
    if session_id:
        request["session_id"] = session_id
    response = adapter.handle_request(request)
    assert response["ok"], response
    return response["result"]


def test_isaac_backend_is_registered():
    assert "isaac" in BACKENDS
    assert get_backend({"environment": {"backend": "isaac"}}).name == "isaac"


def test_isaac_adapter_protocol_and_navigation_surface():
    runtime = FakeRuntime()
    adapter = IsaacAdapter(runtime=runtime)
    init = call(adapter, "init_scene", payload={"scene": "/tmp/scene.usd"})
    session_id = init["session_id"]
    assert init["is_gaussian"] is True

    session = adapter.navigation_session(session_id)
    path = adapter.navigation_pathfinder(session).shortest_path([0, 0, 0], [1, 0, 0])
    assert path is not None
    assert path.geodesic_distance == 2.0
    assert adapter.navigation_pathfinder(session).is_navigable([1, 0, 0])
    assert adapter.navigation_scene(session).cast_ray([0, 0, 0], [0, 0, -1], max_distance=10) == [1.5]

    denied = adapter.handle_request({"action": "get_audit_metrics", "session_id": session_id, "payload": {}})
    assert denied["ok"] is False
    assert denied["error"]["type"] == "PermissionError"
    unknown = adapter.handle_request({"action": "not_an_action", "session_id": session_id, "payload": {}})
    assert unknown["ok"] is False
    assert unknown["error"]["type"] == "ValueError"
    audit_response = adapter.handle_request({
        "action": "get_audit_metrics",
        "session_id": session_id,
        "payload": {},
        "_audit_internal_authorized": True,
    })
    assert audit_response["ok"] is True
    assert audit_response["result"]["session_id"] == session_id

    moved = call(adapter, "step_and_capture", session_id, {"action": "move_forward", "distance": 0.25})
    assert moved["step_count"] == 1
    assert moved["path_length_m"] == 0.25
    metrics = call(adapter, "get_metrics", session_id)
    assert metrics["agent_state"]["position"] == [0.25, 0.0, 0.0]
    closed = call(adapter, "close_session", session_id)
    assert closed["closed"] is True
    assert runtime.closed == 1
