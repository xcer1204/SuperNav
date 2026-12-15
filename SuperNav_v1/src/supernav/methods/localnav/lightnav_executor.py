"""Run a single front-camera LightNav hop to a four-view selection."""
import json
import math
import os
from pathlib import Path
import time

import numpy as np
from websockets.exceptions import WebSocketException

from supernav.methods.navigation.oracle_local_nav.visual_point import _unproject_pixel
from supernav.methods.navigation.tools.navigation_localnav import _localnav_ctl_dir
from .lightnav_client import HopFinished, LightNavClient, first_waypoint, velocity_command


def ground_selection(session, payload):
    image = session.last_visual_image_refs.get(payload.get("image_ref"))
    if not image or image["capture_seq"] != session.latest_visual_capture_seq:
        raise HopFinished("needs_agent", "invalid_or_stale_image_ref")
    point = np.asarray(payload.get("point"), dtype=float)
    if point.shape != (2,) or not np.all((point >= 0) & (point <= 1)):
        raise HopFinished("needs_agent", "invalid_normalized_point")
    u, v = point * [image["width"]-1, image["height"]-1]
    depth = float(image["depth"][round(v), round(u)])
    if not math.isfinite(depth) or depth <= 0.05:
        raise HopFinished("needs_agent", "no_depth_at_selection")
    return _unproject_pixel(image, u, v, depth)


def project_target(target, basis, width, height, hfov):
    origin, right, up, forward = basis
    ray = target - origin
    depth = np.dot(ray, forward)
    if depth <= 0.05:
        return None
    focal = width / (2 * math.tan(math.radians(hfov) / 2))
    u = (width - 1) / 2 + np.dot(ray, right) * focal / depth
    v = (height - 1) / 2 - np.dot(ray, up) * focal / depth
    if not (0 <= u < width and 0 <= v < height):
        return None
    # LightNav's fine-grid OPOS vocabulary is row-major, IDs 1..1296.
    return 1 + int(v / height * 27) * 48 + int(u / width * 48)


def navigate(robot, session, payload):
    start = time.monotonic()
    before = robot.step_count
    deadline = start + float(payload.get("deadline_s", 270))
    budget = min(1000, max(1, int(payload.get("max_steps", 100))))
    radius = float(os.environ.get("SUPERNAV_ISAAC_LIGHTNAV_RADIUS_M", "0.8"))
    directory = Path(_localnav_ctl_dir(session.session_id))
    directory.mkdir(parents=True, exist_ok=True)
    cancel = directory / "localnav.cancel"
    cancel.unlink(missing_ok=True)
    records = []
    target = None

    def progress(status, reason=None):
        body = dict(status=status, reason=reason, steps_executed=robot.step_count-before,
                    replans=len(records), elapsed_s=round(time.monotonic()-start, 3))
        tmp = directory / "localnav.progress.tmp"
        tmp.write_text(json.dumps(body))
        tmp.replace(directory / "localnav.progress.json")
        return body

    status, reason = "timeout", "step_budget"
    try:
        progress("running")
        target = ground_selection(session, payload)
        instruction = (payload.get("instruction") or json.loads(os.environ.get(
            "SUPERNAV_LIVE_CONTEXT", "{}")).get("instruction") or "Approach the selected point.")
        best = robot.distance(target)
        stale = 0
        url = os.environ.get("SUPERNAV_ISAAC_LIGHTNAV_SERVER", "ws://127.0.0.1:8050")
        with LightNavClient(url, deadline, cancel.exists) as client:
            for _ in range(budget):
                client.remaining()
                if robot.distance(target) <= radius:
                    status, reason = "reached", "within_goal_radius"
                    break
                rgb, basis = robot.front_frame()
                opos = project_target(target, basis, robot.width, robot.height, robot.hfov)
                if opos is None:
                    error = robot.bearing_error(target)
                    if abs(error) < 8:
                        raise HopFinished("needs_agent", "target_outside_front_view")
                    client.remaining()
                    robot.drive(robot.turn_command(error))
                    progress("running")
                    continue
                if not robot.visible(basis[0], target):
                    raise HopFinished("needs_agent", "target_occluded")
                result = client.predict(rgb, opos, instruction)
                client.remaining()
                record = dict(seq=result["seq"], opos_id=opos, pointing=result.get("pointing"),
                              position=robot.position.tolist(), distance_m=robot.distance(target))
                records.append(record)
                if result.get("stop") is True:
                    raise HopFinished("needs_agent", "policy_stop_outside_goal_radius")
                wp = first_waypoint(result)
                command = velocity_command(wp)
                record.update(wp0=wp.tolist(), command=command)
                robot.drive(command)
                distance = robot.distance(target)
                if distance < best - 0.05:
                    best, stale = distance, 0
                else:
                    stale += 1
                    if stale >= 10:
                        raise HopFinished("blocked", "no_measured_progress")
                progress("running")
    except HopFinished as exc:
        status, reason = exc.status, exc.reason
    except (OSError, WebSocketException, ValueError, KeyError, TypeError) as exc:
        status, reason = "needs_agent", f"LightNav: {exc}"
    finally:
        robot.stop()
    distance = robot.distance(target) if target is not None else None
    if distance is not None and distance <= radius and reason in ("within_goal_radius", "step_budget"):
        status, reason = "reached", "within_goal_radius"
    elif status == "reached":
        status, reason = "needs_agent", "outside_goal_radius_after_stop"
    return robot._result(capture=True, **progress(status, reason), replan_records=records,
                         target_world=None if target is None else target.tolist(),
                         distance_to_goal=distance, goal_radius=radius)
