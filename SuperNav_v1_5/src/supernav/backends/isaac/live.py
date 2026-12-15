"""Optional read-only live telemetry adapter for Isaac sessions.

The adapter deliberately uses duck-typed session fields so it can be used by
Isaac Sim bridges without importing Isaac packages into the SuperNav process.
It never raises into the navigation/action path when spectator publishing fails.
"""
from __future__ import annotations

import json
import logging
import math
import os
from pathlib import Path
from typing import Any, Mapping
import uuid

from supernav.runtime.live import LivePublisher, atomic_write

LOGGER = logging.getLogger(__name__)
_VIEWS = ("front", "right", "back", "left")


def _first(obj: Any, *names: str, default=None):
    for name in names:
        value = obj.get(name) if isinstance(obj, Mapping) else getattr(obj, name, None)
        if value is not None:
            return value
    return default


class IsaacLiveView:
    """Publish Isaac RGB, panorama, pose, action and trajectory state."""

    def __init__(self, session_id: str | None = None, *, scene: str = "Isaac Sim",
                 metadata: Mapping[str, Any] | None = None):
        self.publisher: LivePublisher | None = None
        self._last_capture = None
        self._last_position: list[float] | None = None
        self._path_length = 0.0
        directory = os.environ.get("SUPERNAV_LIVE_DIR")
        if not directory:
            return
        try:
            context = json.loads(os.environ.get("SUPERNAV_LIVE_CONTEXT", "{}"))
            if not isinstance(context, dict):
                context = {}
            sid = session_id or f"isaac-{uuid.uuid4().hex}"
            publisher = LivePublisher(Path(directory), sid, scene=scene,
                                      fps=float(os.environ.get("SUPERNAV_LIVE_FPS", "5")))
            publisher.state.update({"backend": "isaac", "observation_permissions": "Isaac RGB"})
            publisher.state.update({k: str(v) for k, v in context.items()
                                    if k in {"instruction", "agent", "run_id", "task_id"}})
            if metadata:
                publisher.state.update(dict(metadata))
            self.publisher = publisher
            publisher.publish()
        except Exception:
            LOGGER.warning("Isaac live view disabled", exc_info=True)

    def _call(self, callback) -> None:
        if self.publisher is None:
            return
        try:
            callback(self.publisher)
        except Exception:
            LOGGER.warning("Isaac live capture disabled after publisher failure", exc_info=True)
            self.publisher = None

    @staticmethod
    def _position(session) -> list[float] | None:
        value = _first(session, "position", "agent_position", "pose", default=None)
        if isinstance(value, Mapping):
            value = _first(value, "position", "translation", "xyz", default=value)
        if isinstance(value, (list, tuple)) and len(value) >= 3:
            return [float(value[i]) for i in range(3)]
        return None

    @staticmethod
    def _heading(session) -> float:
        value = _first(session, "heading", "heading_deg", "yaw", default=0.0)
        if isinstance(value, Mapping):
            value = _first(value, "yaw", "heading_deg", default=0.0)
        return float(value or 0.0)

    @staticmethod
    def _rgb(session):
        return _first(session, "last_rgb", "rgb", "color", "color_sensor", default=None)

    def sample(self, session, *, force: bool = False) -> None:
        """Publish the latest observation and append a bounded trajectory sample."""
        position = self._position(session)
        if position is None:
            return
        if self._last_position is not None:
            self._path_length += math.dist(position, self._last_position)
        self._last_position = position
        capture_id = _first(session, "capture_seq", "capture", "observation_id", default=None)
        step = int(_first(session, "step", "step_count", "actions", default=0) or 0)
        self._call(lambda p: p.sample(position=position, heading=self._heading(session), step=step,
                                     path_length=self._path_length, capture=lambda: self._rgb(session),
                                     force=force))
        self._publish_panorama(session, capture_id)

    def _publish_panorama(self, session, capture_id) -> None:
        frames = _first(session, "view_frames", "panorama", "panorama_images", default=None)
        if not isinstance(frames, Mapping) or capture_id == self._last_capture:
            return
        rows, paths = [], []
        try:
            for view in _VIEWS:
                image = frames.get(view)
                if image is None:
                    continue
                path = self.publisher.directory / f".{self.publisher.session_id}.{view}.png"
                from PIL import Image
                data = image
                if hasattr(data, "save"):
                    data.save(path, format="PNG")
                else:
                    Image.fromarray(data).save(path, format="PNG")
                rows.append({"direction": view, "path": str(path),
                             "image_ref": f"{capture_id}:{view}", "heading_deg": self._heading(session)})
                paths.append(path)
            if rows:
                self._call(lambda p: p.panorama(rows, int(capture_id or 0)))
                self._last_capture = capture_id
        finally:
            for path in paths:
                path.unlink(missing_ok=True)

    def event(self, action: str, phase: str, *, ok: bool | None = None) -> None:
        self._call(lambda p: p.event(action, phase, ok=ok))

    def finish(self, status: str = "closed") -> None:
        self._call(lambda p: p.finish(status))
        self.publisher = None
