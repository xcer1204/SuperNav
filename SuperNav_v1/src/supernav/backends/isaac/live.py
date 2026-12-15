"""Read-only live publishing hooks for the Isaac bridge."""
from __future__ import annotations

import json
import logging
import os
from pathlib import Path
from typing import Any, Mapping

from supernav.runtime.live import LivePublisher

LOGGER = logging.getLogger(__name__)


class IsaacLiveView:
    def __init__(self, session, *, metadata: Mapping[str, Any] | None = None):
        self.publisher = None
        directory = os.environ.get("SUPERNAV_LIVE_DIR")
        if not directory:
            return
        try:
            fps = float(os.environ.get("SUPERNAV_LIVE_FPS", "5"))
            context = json.loads(os.environ.get("SUPERNAV_LIVE_CONTEXT", "{}"))
            context = context if isinstance(context, dict) else {}
            self.publisher = LivePublisher(Path(directory), session.session_id,
                                           scene=session.scene, fps=fps)
            self.publisher.state.update({"backend": "isaac", **context})
            if metadata:
                self.publisher.state.update(dict(metadata))
            self.publisher.publish()
        except Exception:
            LOGGER.warning("Isaac live publishing disabled", exc_info=True)

    def _call(self, fn) -> None:
        if self.publisher is None:
            return
        try:
            fn(self.publisher)
        except Exception:
            LOGGER.warning("Isaac live publishing failed; disabling spectator", exc_info=True)
            self.publisher = None

    def update(self, session, result: Mapping[str, Any] | None = None, *, force=True) -> None:
        result = result or {}
        position = session.position
        if position is None:
            return
        self._call(lambda p: p.sample(
            position=[float(v) for v in position],
            heading=float(session.heading_degrees or 0.0),
            step=int(session.step_count),
            path_length=float(session.cumulative_path_length),
            capture=lambda: self._front_rgb(result), force=force))
        images = result.get("panorama_images") or result.get("images")
        if isinstance(images, list):
            self._call(lambda p: p.panorama(images, int(session.latest_visual_capture_seq or 0)))

    @staticmethod
    def _front_rgb(result):
        # The bridge's normalized result contains file-backed PNGs. LivePublisher
        # accepts an array, so use Pillow only for the optional latest RGB frame.
        images = result.get("panorama_images") or result.get("images") or []
        row = next((item for item in images if item.get("direction") == "front"), None)
        if not row or not row.get("path"):
            return None
        try:
            from PIL import Image
            import numpy as np
            return np.asarray(Image.open(row["path"]).convert("RGB"))
        except Exception:
            return None

    def event(self, action: str, phase: str, *, ok: bool | None = None) -> None:
        self._call(lambda p: p.event(action, phase, ok=ok))

    def finish(self, status: str = "closed") -> None:
        self._call(lambda p: p.finish(status))
        self.publisher = None
