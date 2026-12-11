"""The web skeleton follows solved FK, including V2's shared-left right hand."""
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
from hand_profiles import A30_MODEL_IDS, A32_MODEL_IDS
from online_control.online_motion_track.main import WebSession
from online_control.online_motion_track.optimized_skeleton import optimized_skeleton
from test_web_v3_2 import packet


@pytest.mark.parametrize("model", ("TsenseI_v3_2_withid",))
@pytest.mark.parametrize("side", ["left", "right"])
def test_web_frame_exposes_solved_points_and_clears_on_loss(model, side):
    session = WebSession(side, recording=False, model_id=model)
    solver = session.pipeline.session.retargeter
    world = solver.fk.compute({n: .7*lo + .3*hi for n, (lo, hi) in session.pipeline.session.limits.items()})
    try:
        result = session.process(packet(world, side))
        assert result["tracking"]
        expected = solver.fk.compute(result["retarget_joint_angles_rad"])
        expected -= expected[0].copy()
        np.testing.assert_allclose(result["optimized_points"], expected, atol=1e-10)
        assert not np.allclose(result["optimized_points"], world)
        # Display evaluation must use explicit solved angles, not seeded history.
        solver.retarget(solver.fk.compute())
        np.testing.assert_allclose(optimized_skeleton(solver, result["retarget_joint_angles_rad"]), expected)
        lost = packet(world, side, 1)
        lost["hand"] = None
        assert session.process(lost)["optimized_points"] is None
        wrong = packet(world, "right" if side == "left" else "left", 2)
        assert session.process(wrong)["optimized_points"] is None
    finally:
        session.close()
