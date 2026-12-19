from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src"), str(ROOT / "tools")]
from hand_profiles import HandModelSession


@pytest.mark.parametrize("side", ["left", "right"])
def test_profile_retarget_and_hardware_placeholder(side):
    session = HandModelSession(hand_side=side)
    solver = session.ensure_retargeter()
    assert len(solver.joint_names) == 20
    assert solver.config.backend == "tsensei-retarget"
    assert solver.config.pinch_enabled is True
    assert solver.display_kinematics is not None
    points = solver.fk.compute()
    assert points.shape == (21, 3)
    pose = session.retarget(points)
    assert set(pose) == set(session.limits)
    assert np.isfinite(list(pose.values())).all()
    filtered = session.set_pose(pose, collision=True)
    assert np.isfinite(list(filtered.values())).all()
    with pytest.raises(RuntimeError, match="hardware adapter"):
        session.send_to_hardware()
    with pytest.raises(ValueError, match="do not belong"):
        session.set_pose({"left_hand_pinky_rota_joint": 0})
    with pytest.raises(ValueError, match="finite"):
        session.set_pose({next(iter(session.limits)): float("nan")})
