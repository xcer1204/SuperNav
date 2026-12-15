"""One independent LightNav VLN WebSocket session per selected visual goal."""
import base64
import io
import json
import math
import os
import time

import numpy as np
from PIL import Image


class HopFinished(Exception):
    def __init__(self, status, reason):
        super().__init__(reason)
        self.status = status
        self.reason = reason


class LightNavClient:
    def __init__(self, url, deadline, cancelled):
        self.url = url
        self.deadline = deadline
        self.cancelled = cancelled
        self.seq = 0

    def remaining(self):
        if self.cancelled():
            raise HopFinished("needs_agent", "cancelled_by_agent")
        remaining = self.deadline - time.monotonic()
        if remaining <= 0:
            raise HopFinished("timeout", "deadline")
        return remaining

    def _request(self, action, data):
        self.remaining()
        self.ws.send(json.dumps({"action": action, "data": data}))
        while True:
            try:
                response = json.loads(self.ws.recv(timeout=min(0.5, self.remaining())))
                break
            except TimeoutError:
                continue
        body = response["data"]
        if response.get("action") != action or body.get("rc") != 0:
            raise ValueError(f"LightNav {action} failed: {body.get('msg')}")
        return body

    def __enter__(self):
        from websockets.sync.client import connect
        self.ws = connect(self.url, open_timeout=min(4, self.remaining()), close_timeout=1)
        try:
            self._request("login", {"clientId": "supernav-go2", "processId": os.getpid()})
            self._request("reset", {})
        except BaseException:
            self.ws.close()
            raise
        return self

    def __exit__(self, *args):
        self.ws.close()

    def predict(self, rgb, opos_id, instruction):
        jpeg = io.BytesIO()
        Image.fromarray(rgb).save(jpeg, format="JPEG", quality=90)
        result = self._request("next", {
            "seq": self.seq, "image": base64.b64encode(jpeg.getvalue()).decode("ascii"),
            "instruction": instruction, "prompt_pointing": {"opos_id": opos_id},
        })
        if result.get("seq") != self.seq:
            raise ValueError("LightNav response sequence mismatch")
        self.seq += 1
        return result


def first_waypoint(result):
    actions = result.get("actions")
    if isinstance(actions, dict):
        actions = actions.get("actions")
    rows = np.asarray(actions, dtype=float).reshape(-1, 3)
    if not len(rows) or not np.isfinite(rows[0]).all():
        raise ValueError("LightNav returned no valid WP0")
    return rows[0]


def velocity_command(waypoint, gain=3.0):
    forward, lateral, yaw = waypoint
    return np.clip([gain * forward / 0.375, gain * lateral / 0.25,
                    yaw / (math.pi / 20)], -1., 1.).tolist()
