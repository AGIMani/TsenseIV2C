"""Thumb motion and recovery on each side of the calibrated A3.2."""
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
from hand_profiles import load_hand_profile


def bend(points, ids=(2, 3, 4)):
    a, b, c = points[list(ids)]
    u, v = b-a, c-b
    return np.arccos(np.clip(u @ v / np.linalg.norm(u) / np.linalg.norm(v), -1, 1))


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("joint,stationary,angle_ids", [
    ("thumb_PIP", [0, 1, 2], (2, 3, 4)),
    ("thumb_MCP", [0, 1], (1, 2, 3)),
])
def test_flexion_moves_only_downstream_markers_and_changes_bone_angle(side, joint, stationary, angle_ids):
    fk = load_hand_profile().create_retargeter(side).fk
    a = fk.compute({f"{side}_hand_{joint}_joint": .5})
    b = fk.compute({f"{side}_hand_{joint}_joint": 1.})
    np.testing.assert_allclose(a[stationary], b[stationary], atol=1e-14)
    assert .4 < bend(b, angle_ids) - bend(a, angle_ids) < .6
    assert np.linalg.norm(b[4] - a[4]) > .01


@pytest.mark.parametrize("side", ["left", "right"])
def test_recover_bent_thumb(side):
    solver = load_hand_profile().create_retargeter(side)
    target = {f"{side}_hand_thumb_{name}": value for name, value in (
        ("rota_block_joint", .8), ("rotaback_joint2", 1.6), ("MCP_joint", .45), ("PIP_joint", .75))}
    source = solver.fk.compute(target)
    for _ in range(120):
        result = solver.retarget(source)
    assert abs(result.joint_values[f"{side}_hand_thumb_PIP_joint"] - .75) < .1
    assert abs(result.joint_values[f"{side}_hand_thumb_rotaback_joint2"] - 1.6) < .1
    assert abs(bend(solver.fk.compute(result.joint_values)) - bend(source)) < np.radians(5)
