import math
from types import SimpleNamespace

import numpy as np
import pytest

from supernav.methods.localnav.lightnav_client import HopFinished, first_waypoint, velocity_command
from supernav.methods.localnav.lightnav_executor import ground_selection, project_target


def test_ground_back_selection_and_reproject_after_turn():
    basis = tuple(np.array(a) for a in ([1, 0.6, 0], [-1, 0, 0], [0, 1, 0], [0, 0, 1]))
    image = dict(zip(("camera_position", "camera_right", "camera_up", "camera_forward"), basis))
    image.update(width=101, height=101, hfov=90, capture_seq=4, depth=np.full((101, 101), 3.0))
    session = SimpleNamespace(latest_visual_capture_seq=4, last_visual_image_refs={"back": image})
    target = ground_selection(session, {"image_ref": "back", "point": [0.5, 0.5]})
    assert np.allclose(target, [1, 0.6, 3])
    forward_basis = (basis[0], -basis[1], basis[2], -basis[3])
    assert project_target(target, forward_basis, 101, 101, 90) is None
    assert project_target(target, basis, 101, 101, 90) == 1 + 13 * 48 + 23
    session.latest_visual_capture_seq += 1
    with pytest.raises(HopFinished, match="stale"):
        ground_selection(session, {"image_ref": "back", "point": [0.5, 0.5]})


def test_wp0_velocity_matches_scene_bridge():
    response = {"actions": {"actions": [0.1875, -0.025, math.pi / 40, 0, 0, 0]}}
    assert np.allclose(velocity_command(first_waypoint(response)), [1, -0.3, 0.5])
    with pytest.raises(ValueError):
        first_waypoint({"actions": [[math.nan, 0, 0], [1, 1, 1]]})
