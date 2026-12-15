"""Geometry boundary tests; no Isaac startup is required."""
import json
import numpy as np

from supernav.backends.isaac.scene_runtime import to_isaac, to_nav
from supernav.backends.isaac.adapter import IsaacAdapter


def test_coordinate_roundtrip_and_camera_handedness():
    point = np.array([12.0, -7.0, 1.5])
    np.testing.assert_allclose(to_isaac(to_nav(point)), point)
    np.testing.assert_allclose(to_nav([0, 0, 1]), [0, 1, 0])
    # Front is +Y in Isaac and -Z in the protocol. Right cross forward = up.
    right, forward = to_nav([1, 0, 0]), to_nav([0, 1, 0])
    np.testing.assert_allclose(np.cross(right, forward), [0, 1, 0])


def test_depth_stays_private_but_point_executor_keeps_numpy_arrays():
    class Driver:
        def open_scene(self, payload):
            return {"position": [0,0,0], "panorama_images": [
                {"path": "/tmp/front.png", "direction": "front",
                 "depth": np.ones((8,8), dtype=np.float32), "camera_position": [0,1,0]}]}
        def handle(self, action, payload, session):
            return {}
        def close_scene(self, session):
            pass
    adapter = IsaacAdapter(runtime=Driver())
    response = adapter.handle_request({"action": "init_scene", "payload": {"scene": "test"}})
    assert response["ok"]
    json.dumps(response)  # Public HTTP response must not contain NumPy depth.
    image = response["result"]["panorama_images"][0]
    assert "depth" not in image and "camera_position" not in image
    session = adapter.navigation_session(response["session_id"])
    assert isinstance(session.last_visual_image_refs[image["image_ref"]]["depth"], np.ndarray)


def test_init_tool_passes_the_mcp_artifact_root(tmp_path):
    from types import SimpleNamespace
    from supernav.methods.navigation.tools.session import InitSceneTool
    calls = []
    def call(action, payload):
        calls.append((action, payload))
        return {"session_id": "test-session", "is_gaussian": True}
    context = SimpleNamespace(bridge=SimpleNamespace(call=call), output_dir=str(tmp_path),
                              session_id="", is_gaussian=False)
    result = InitSceneTool().execute({"scene": "three.usd"}, context)
    assert result.ok
    assert calls[0][1]["output_dir"] == str(tmp_path)


def test_isaac_opencode_tool_names_are_canonical():
    from supernav.runtime.streams import _clean_tool_name
    assert _clean_tool_name("isaac-sim_hab_close_session") == "hab_close_session"
    assert _clean_tool_name("isaac-sim_hab_visual_point_navigate") == "hab_visual_point_navigate"
