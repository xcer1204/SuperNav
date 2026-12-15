"""Isaac Sim implementation of SuperNav's simulator bridge protocol."""

from __future__ import annotations

from dataclasses import dataclass, field
import importlib
import logging
import math
import os
import time
import uuid
from pathlib import Path
from typing import Any, Mapping, Optional

from habitat_contract.navigation import NavigationPath

from supernav.backends.isaac.runtime import load_runtime
from supernav.backends.isaac.live import IsaacLiveView


API_VERSION = "isaac-sim/v1"
SUPPORTED_ACTIONS = (
    "describe_api", "init_scene", "get_scene_info", "set_agent_state",
    "reset_agent_pose", "sample_navigable_point", "find_shortest_path",
    "get_topdown_map", "navigate_oracle_local", "navigate_visual_ground_preview",
    "navigate_visual_overlay", "navigate_visual_point", "get_oracle_local_map",
    "navigate_step", "step_action", "step_and_capture", "get_observation",
    "get_visuals", "export_video_trace", "get_metrics", "get_audit_metrics",
    "get_runtime_status", "get_collision_profile", "close_session", "get_panorama",
    "analyze_depth", "query_depth", "depth_grid", "side_depth_grid",
    "get_scene_graph", "navigate_with_localnav",
)


@dataclass
class IsaacSession:
    session_id: str
    scene: str
    runtime_state: Any = None
    settings: dict[str, Any] = field(default_factory=dict)
    step_count: int = 0
    capture_counter: int = 0
    last_action: str | None = None
    last_activity_s: float = field(default_factory=time.monotonic)
    created_at_s: float = field(default_factory=time.monotonic)
    mapless: bool = False
    is_gaussian: bool = True
    position: list[float] | None = None
    rotation_xyzw: list[float] | None = None
    forward: list[float] | None = None
    heading_degrees: float | None = None
    cumulative_path_length: float = 0.0
    trajectory: list[list[float]] = field(default_factory=list)
    audit_trajectory: list[list[float]] = field(default_factory=list)
    last_visual_image_refs: dict[str, dict[str, Any]] = field(default_factory=dict)
    latest_visual_capture_seq: int | None = None
    last_panorama_images: list[dict[str, Any]] = field(default_factory=list)
    last_visible_nav_target_refs: set[str] = field(default_factory=set)
    last_visible_nav_targets: list[dict[str, Any]] = field(default_factory=list)
    pending_visual_point_preview: dict[str, Any] | None = None
    pending_visual_ground_preview: dict[str, Any] | None = None
    scene_graph: Mapping[str, Any] | None = None


class IsaacPathfinder:
    """Protocol adapter over runtime pathfinding methods."""

    def __init__(self, adapter: "IsaacAdapter", session: IsaacSession):
        self._adapter = adapter
        self._session = session

    @property
    def is_loaded(self) -> bool:
        return bool(self._adapter._runtime_call("pathfinder_is_loaded", {}, self._session, default=True))

    def shortest_path(self, start: Any, end: Any) -> NavigationPath | None:
        value = self._adapter._runtime_call(
            "find_shortest_path",
            {"start": self._adapter._vector(start), "end": self._adapter._vector(end)},
            self._session,
        )
        if not isinstance(value, Mapping) or value.get("reachable", True) is False:
            return None
        points = value.get("points")
        if points is None:
            points = value.get("path")
        if points is None:
            points = value.get("path_points")
        if points is None:
            return None
        return NavigationPath(
            geodesic_distance=float(value.get("geodesic_distance", value.get("distance", 0.0)) or 0.0),
            points=[self._adapter._vector(point) for point in points],
        )

    def snap_point(self, point: Any) -> list[float]:
        value = self._adapter._runtime_call("snap_point", {"point": self._adapter._vector(point)}, self._session)
        if isinstance(value, Mapping):
            value = value.get("point", value.get("position"))
        return self._adapter._vector(value if value is not None else point)

    def get_topdown_view(self, meters_per_pixel: float, height: float) -> Any:
        return self._adapter._runtime_call(
            "get_topdown_map",
            {"meters_per_pixel": float(meters_per_pixel), "height": float(height)},
            self._session,
        )

    def get_bounds(self) -> Any:
        return self._adapter._runtime_call("get_bounds", {}, self._session)

    def seed(self, seed: int) -> None:
        self._adapter._runtime_call("seed", {"seed": int(seed)}, self._session)

    def get_random_navigable_point(self) -> Any:
        value = self._adapter._runtime_call("sample_navigable_point", {}, self._session)
        return value.get("point", value) if isinstance(value, Mapping) else value

    def is_navigable(self, point: Any) -> bool:
        value = self._adapter._runtime_call("is_navigable", {"point": self._adapter._vector(point)}, self._session)
        return bool(value.get("is_navigable", value.get("navigable", value)) if isinstance(value, Mapping) else value)


class IsaacRaycastScene:
    def __init__(self, adapter: "IsaacAdapter", session: IsaacSession):
        self._adapter = adapter
        self._session = session

    def cast_ray(self, origin: Any, direction: Any, *, max_distance: float):
        value = self._adapter._runtime_call(
            "cast_ray",
            {"origin": self._adapter._vector(origin), "direction": self._adapter._vector(direction), "max_distance": float(max_distance)},
            self._session,
        )
        if isinstance(value, Mapping):
            value = value.get("distances", value.get("hits", []))
        return [float(item) for item in value or []]


class IsaacAdapter:
    """Application-owned sessions over an Isaac Sim runtime driver.

    The driver is intentionally duck-typed.  Existing Isaac scene scripts can
    expose a thin ``create_runtime`` module without importing SuperNav, while
    tests can inject a pure-Python fake runtime.
    """

    SUPPORTED_ACTIONS = SUPPORTED_ACTIONS

    def __init__(self, runtime: Any = None, config: Mapping[str, Any] | None = None, logger: logging.Logger | None = None):
        self._config = dict(config or {})
        self._runtime = runtime or load_runtime(self._config)
        self._logger = logger or logging.getLogger("supernav.isaac.adapter")
        self._sessions: dict[str, IsaacSession] = {}
        self._started_at_s = time.monotonic()
        self._action_ring: list[dict[str, Any]] = []
        self._live_views: dict[str, IsaacLiveView] = {}

    def handle_request(self, request: Mapping[str, Any]) -> dict[str, Any]:
        request_id = request.get("request_id")
        action = request.get("action")
        session_id = request.get("session_id")
        payload = request.get("payload", {})
        if not isinstance(action, str):
            return self._error(request_id, "unknown", session_id, "ValueError", 'Missing or invalid "action" field')
        if not isinstance(payload, Mapping):
            return self._error(request_id, action, session_id, "ValueError", 'Field "payload" must be a JSON object')
        if action not in self.SUPPORTED_ACTIONS:
            return self._error(request_id, action, session_id, "ValueError", f"Unsupported action: {action}")
        if action == "get_audit_metrics" and not bool(request.get("_audit_internal_authorized", False)):
            return self._error(
                request_id,
                action,
                session_id,
                "PermissionError",
                "get_audit_metrics is bridge-internal only",
            )
        try:
            if isinstance(session_id, str) and session_id in self._sessions and action not in {"get_metrics", "get_runtime_status"}:
                self._live_views[session_id].event(action, "started") if session_id in self._live_views else None
            result = self._dispatch(action, session_id, payload)
            response_sid = result.get("session_id", session_id) if isinstance(result, Mapping) else session_id
            if isinstance(response_sid, str) and response_sid in self._sessions:
                view = self._live_views.get(response_sid)
                if view is not None:
                    view.update(self._sessions[response_sid], result, force=True)
                    if action not in {"get_metrics", "get_runtime_status"}:
                        view.event(action, "finished", ok=True)
                    if action == "close_session":
                        view.finish()
                        self._live_views.pop(response_sid, None)
            self._action_ring.append({"t": time.time(), "action": action, "ok": True, "session_id": response_sid})
            self._action_ring = self._action_ring[-200:]
            return {"ok": True, "action": action, "request_id": request_id, "session_id": response_sid, "result": dict(result or {})}
        except Exception as exc:  # noqa: BLE001
            self._logger.exception("Isaac bridge action failed: %s", action)
            self._action_ring.append({"t": time.time(), "action": action, "ok": False, "session_id": session_id, "error": str(exc)[:120]})
            self._action_ring = self._action_ring[-200:]
            return self._error(request_id, action, session_id, type(exc).__name__, str(exc))

    def _dispatch(self, action: str, session_id: str | None, payload: Mapping[str, Any]) -> dict[str, Any]:
        if action == "describe_api":
            return self._describe_api()
        if action == "init_scene":
            return self._init_scene(payload)
        if action == "get_runtime_status":
            return self.get_runtime_status()
        if action == "close_session":
            return self._close_session(session_id)
        session = self._require_session(session_id)
        if action == "get_scene_info":
            result = self._runtime_call(action, payload, session, default={})
            return {**self._session_info(session), **dict(result or {})}
        if action == "get_metrics" or action == "get_audit_metrics":
            result = self._runtime_call(action, payload, session, default={})
            return {**self._metrics(session), **dict(result or {})}
        if action in {"navigate_visual_point", "navigate_visual_ground_preview", "navigate_visual_overlay", "navigate_oracle_local", "get_oracle_local_map"}:
            # Keep the existing method implementations available when the
            # driver exposes the NavigationBackend surface; otherwise let the
            # driver own the action as a native Isaac operation.
            module_name = {
                "navigate_visual_point": "supernav.methods.navigation.oracle_local_nav.visual_point",
                "navigate_visual_ground_preview": "supernav.methods.navigation.oracle_local_nav.visual_ground_preview",
                "navigate_visual_overlay": "supernav.methods.navigation.oracle_local_nav.visual_overlay",
                "navigate_oracle_local": "supernav.methods.navigation.oracle_local_nav",
                "get_oracle_local_map": "supernav.methods.navigation.oracle_local_nav",
            }[action]
            module = importlib.import_module(module_name)
            handler = getattr(module, action, None)
            if handler is not None and self._has_navigation_surface(session):
                return dict(handler(self, session.session_id, payload) or {})
        result = self._runtime_call(action, payload, session)
        return self._normalize_result(session, action, result)

    def _init_scene(self, payload: Mapping[str, Any]) -> dict[str, Any]:
        scene = str(payload.get("scene") or "").strip()
        if not scene:
            raise ValueError("init_scene requires payload.scene")
        if self._sessions:
            self.close_all()
        runtime_result = self._runtime.open_scene(dict(payload))
        result = dict(runtime_result or {})
        session_id = str(result.pop("session_id", "") or uuid.uuid4().hex)
        session = IsaacSession(
            session_id=session_id,
            scene=scene,
            runtime_state=result.pop("runtime_state", None),
            settings=dict(payload),
            mapless=bool(result.pop("mapless", False)),
            is_gaussian=bool(result.pop("is_gaussian", True)),
        )
        self._sessions[session_id] = session
        self._live_views[session_id] = IsaacLiveView(session)
        self._update_session(session, result)
        panorama = result.get("panorama_images") or result.get("images")
        if isinstance(panorama, list):
            result["panorama_images"] = self._register_images(session, panorama)
        return {"session_id": session_id, "scene": scene, "is_gaussian": session.is_gaussian, "mapless": session.mapless, **result}

    def _close_session(self, session_id: str | None) -> dict[str, Any]:
        session = self._require_session(session_id)
        self._runtime.close_scene(session)
        view = self._live_views.get(session.session_id)
        if view is not None:
            view.finish()
            self._live_views.pop(session.session_id, None)
        self._sessions.pop(session.session_id, None)
        return {"session_id": session.session_id, "closed": True, "step_count": session.step_count}

    def _runtime_call(self, action: str, payload: Mapping[str, Any], session: IsaacSession, default: Any = None) -> Any:
        value = self._runtime.handle(action, dict(payload), session)
        if value is None:
            return default
        return value

    def _normalize_result(self, session: IsaacSession, action: str, result: Any) -> dict[str, Any]:
        body = dict(result or {}) if isinstance(result, Mapping) else {"value": result}
        self._update_session(session, body)
        if action in {"set_agent_state", "reset_agent_pose"} and session.position is not None:
            # A teleport must not turn the next physical step into an artificial
            # segment from the pre-teleport pose.
            pose = list(session.position)
            session.trajectory = [pose]
            session.audit_trajectory = [pose]
        if action in {"navigate_with_localnav", "get_panorama", "step_and_capture", "get_observation", "get_visuals", "navigate_step", "step_action", "set_agent_state", "reset_agent_pose"}:
            images = body.get("panorama_images") or body.get("images")
            if isinstance(images, list):
                body["panorama_images"] = self._register_images(session, images)
        body.setdefault("session_id", session.session_id)
        body.setdefault("step_count", session.step_count)
        body.setdefault("path_length_m", round(session.cumulative_path_length, 6))
        body.setdefault("agent_state", self._metrics(session)["agent_state"])
        body.setdefault("state_summary", self._metrics(session)["state_summary"])
        return body

    def _update_session(self, session: IsaacSession, result: Mapping[str, Any]) -> None:
        state = result.get("agent_state") if isinstance(result.get("agent_state"), Mapping) else result.get("state_summary")
        if isinstance(state, Mapping):
            if isinstance(state.get("position"), (list, tuple)):
                session.position = self._vector(state["position"])
            if isinstance(state.get("rotation"), (list, tuple)):
                session.rotation_xyzw = self._vector(state["rotation"])
            if isinstance(state.get("forward"), (list, tuple)):
                session.forward = self._vector(state["forward"])
            if state.get("heading_degrees") is not None:
                session.heading_degrees = float(state["heading_degrees"])
        for key, attr in (("position", "position"), ("rotation", "rotation_xyzw"), ("forward", "forward")):
            if isinstance(result.get(key), (list, tuple)):
                setattr(session, attr, self._vector(result[key]))
        if result.get("step_count") is not None:
            session.step_count = int(result["step_count"])
        elif result.get("steps_executed") is not None:
            session.step_count += int(result["steps_executed"])
        if result.get("path_length_m") is not None:
            session.cumulative_path_length = float(result["path_length_m"])
        if isinstance(result.get("trajectory_points"), list):
            session.audit_trajectory = [self._vector(p) for p in result["trajectory_points"] if isinstance(p, (list, tuple))]
            session.trajectory = session.audit_trajectory[-100:]
        if session.position is not None and not session.trajectory:
            session.trajectory = [list(session.position)]
            session.audit_trajectory = [list(session.position)]
        session.last_action = str(result.get("action") or session.last_action or "") or session.last_action
        session.last_activity_s = time.monotonic()

    def _register_images(self, session: IsaacSession, images: list[Any]) -> list[dict[str, Any]]:
        session.capture_counter += 1
        session.latest_visual_capture_seq = session.capture_counter
        normalized: list[dict[str, Any]] = []
        session.last_visual_image_refs = {}
        for index, raw in enumerate(images):
            item = dict(raw) if isinstance(raw, Mapping) else {"path": str(raw)}
            direction = str(item.get("direction") or ("front", "right", "back", "left")[index % 4])
            image_ref = str(item.get("image_ref") or f"isaac-{session.capture_counter}-{direction}")
            item.update({"image_ref": image_ref, "direction": direction, "capture_seq": session.capture_counter})
            session.last_visual_image_refs[image_ref] = item
            # Depth and camera geometry remain bridge-private; the shared point
            # executor consumes NumPy depth directly from this registry.
            normalized.append({key: value for key, value in item.items()
                               if key not in {"depth", "camera_position", "camera_right", "camera_up", "camera_forward"}})
        session.last_panorama_images = normalized
        return normalized

    def _metrics(self, session: IsaacSession) -> dict[str, Any]:
        return {
            "session_id": session.session_id,
            "scene": session.scene,
            "step_count": session.step_count,
            "path_length_m": round(session.cumulative_path_length, 6),
            "trajectory_points": session.audit_trajectory,
            "agent_state": {"position": session.position, "rotation": session.rotation_xyzw, "forward": session.forward, "heading_degrees": session.heading_degrees},
            "state_summary": {"position": session.position, "rotation": session.rotation_xyzw, "forward": session.forward, "heading_degrees": session.heading_degrees},
            "last_action": session.last_action,
        }

    def _session_info(self, session: IsaacSession) -> dict[str, Any]:
        return {"session_id": session.session_id, "scene": session.scene, "is_gaussian": session.is_gaussian, "mapless": session.mapless, "step_count": session.step_count, "agent_state": self._metrics(session)["agent_state"]}

    def _describe_api(self) -> dict[str, Any]:
        return {"api_version": API_VERSION, "backend": "isaac-sim", "actions": {action: {"session_required": action not in {"describe_api", "init_scene"}} for action in SUPPORTED_ACTIONS}, "runtime_driver": os.environ.get("SUPERNAV_ISAAC_RUNTIME_MODULE") or None}

    def get_runtime_status(self) -> dict[str, Any]:
        now = time.monotonic()
        return {"api_version": API_VERSION, "service": "isaac-sim", "active_sessions": len(self._sessions), "uptime_s": round(now - self._started_at_s, 3), "sessions": [{"session_id": s.session_id, "scene": s.scene, "step_count": s.step_count, "age_s": round(now - s.created_at_s, 3), "idle_s": round(now - s.last_activity_s, 3)} for s in self._sessions.values()], "action_ring": self._action_ring[-50:]}

    def reap_idle_sessions(self, idle_timeout_s: float) -> list[str]:
        if idle_timeout_s <= 0:
            return []
        expired = [sid for sid, session in self._sessions.items() if time.monotonic() - session.last_activity_s >= idle_timeout_s]
        for sid in expired:
            session = self._sessions.pop(sid)
            self._runtime.close_scene(session)
        return expired

    def close_all(self) -> None:
        for session in list(self._sessions.values()):
            try:
                self._runtime.close_scene(session)
            finally:
                self._sessions.pop(session.session_id, None)

    def navigation_session(self, session_id: str | None) -> IsaacSession:
        return self._require_session(session_id)

    def navigation_pathfinder(self, session: IsaacSession) -> IsaacPathfinder:
        return IsaacPathfinder(self, session)

    def navigation_scene(self, session: IsaacSession) -> IsaacRaycastScene:
        return IsaacRaycastScene(self, session)

    def agent_position(self, session: IsaacSession):
        if session.position is None:
            self._update_session(session, self._runtime_call("get_scene_info", {}, session, default={}) or {})
        if session.position is None:
            raise RuntimeError("Isaac runtime did not return agent position")
        return session.position

    def agent_rotation_wxyz(self, session: IsaacSession):
        rotation = session.rotation_xyzw or [0.0, 0.0, 0.0, 1.0]
        return [rotation[3], rotation[0], rotation[1], rotation[2]]

    def agent_forward(self, session: IsaacSession):
        if session.forward is not None:
            return session.forward
        heading = math.radians(session.heading_degrees or 0.0)
        return [math.sin(heading), 0.0, -math.cos(heading)]

    def agent_heading_degrees(self, session: IsaacSession):
        if session.heading_degrees is not None:
            return session.heading_degrees
        forward = self.agent_forward(session)
        return math.degrees(math.atan2(float(forward[0]), -float(forward[2])))

    def sensor_observations(self, session: IsaacSession):
        return self._runtime_call("get_observation", {}, session, default={})

    def observations_at(self, session: IsaacSession, position: Any, rotation_xyzw: Any):
        return self._runtime_call("observations_at", {"position": self._vector(position), "rotation": self._vector(rotation_xyzw)}, session, default={})

    def navigate_step(self, session_id: str, payload: Mapping[str, Any]):
        return self._normalize_result(self._require_session(session_id), "navigate_step", self._runtime_call("navigate_step", payload, self._require_session(session_id)))

    def step_action(self, session_id: str, payload: Mapping[str, Any]):
        session = self._require_session(session_id)
        return self._normalize_result(session, "step_action", self._runtime_call("step_action", payload, session))

    def get_panorama(self, session_id: str, payload: Mapping[str, Any]):
        session = self._require_session(session_id)
        return self._normalize_result(session, "get_panorama", self._runtime_call("get_panorama", payload, session))

    def step_and_capture(self, session_id: str, payload: Mapping[str, Any]):
        session = self._require_session(session_id)
        return self._normalize_result(session, "step_and_capture", self._runtime_call("step_and_capture", payload, session))

    def set_agent_state(self, session_id: str, payload: Mapping[str, Any]):
        session = self._require_session(session_id)
        return self._normalize_result(session, "set_agent_state", self._runtime_call("set_agent_state", payload, session))

    def publish_live_overlay(self, session: IsaacSession, overlay: Any, **metadata: Any) -> None:
        self._runtime_call("publish_live_overlay", {"overlay": overlay, **metadata}, session, default=None)

    def session_output_dir(self, output_dir: str, session_id: str) -> str:
        path = Path(output_dir).expanduser().resolve() / session_id
        path.mkdir(parents=True, exist_ok=True)
        return str(path)

    def write_png_image(self, **kwargs: Any) -> dict[str, Any]:
        session = kwargs.get("session")
        if isinstance(session, IsaacSession):
            result = self._runtime_call("write_png_image", kwargs, session, default=None)
            if isinstance(result, Mapping):
                return dict(result)
        path = kwargs.get("path") or kwargs.get("output_path")
        image = kwargs.get("image")
        if image is None:
            image = kwargs.get("rgb")
        if path and image is not None:
            from PIL import Image
            import numpy as np

            array = np.asarray(image)
            Image.fromarray(array).save(str(path))
            return {"path": str(path)}
        raise RuntimeError("Isaac runtime must implement write_png_image for this operation")

    def to_rgb_topdown(self, raw_map: Any) -> Any:
        return raw_map

    def draw_topdown_marker(self, *args: Any, **kwargs: Any) -> None:
        del args, kwargs

    def draw_topdown_arrow(self, *args: Any, **kwargs: Any) -> None:
        del args, kwargs

    def topdown_xy(self, pathfinder: IsaacPathfinder, point: Any, meters_per_pixel: float):
        bounds = pathfinder.get_bounds()
        if not isinstance(bounds, Mapping):
            return (0, 0)
        minimum = bounds.get("min", bounds.get("lower", [0.0, 0.0, 0.0]))
        return (int((float(point[0]) - float(minimum[0])) / meters_per_pixel), int((float(point[2]) - float(minimum[2])) / meters_per_pixel))

    def _has_navigation_surface(self, session: IsaacSession) -> bool:
        return all(hasattr(self._runtime, name) for name in ("handle",))

    def _require_session(self, session_id: str | None) -> IsaacSession:
        if not session_id or session_id not in self._sessions:
            raise RuntimeError("No active Isaac session; call init_scene first")
        return self._sessions[session_id]

    @staticmethod
    def _vector(value: Any) -> list[float]:
        if value is None:
            return []
        return [float(item) for item in list(value)[:4]]

    @staticmethod
    def _error(request_id: Any, action: str, session_id: Any, error_type: str, message: str) -> dict[str, Any]:
        return {"ok": False, "action": action, "request_id": request_id, "session_id": session_id, "error": {"type": error_type, "message": message}}


__all__ = ["IsaacAdapter", "IsaacSession", "IsaacPathfinder", "IsaacRaycastScene", "SUPPORTED_ACTIONS"]
