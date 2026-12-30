"""The glove provides points and recording metadata to the common solver."""
from contextlib import closing
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
from online_control.online_motion_track.main import WebSession


@pytest.mark.parametrize("side", ["left", "right"])
def test_raw_glove_landmarks_use_common_solver(side):
    with closing(WebSession(side, recording=False, input_source="manus_glove")) as glove, \
            closing(WebSession(side, recording=False, input_source="webxr")) as other:
        solver = glove.pipeline.session.retargeter
        assert solver.config.backend == "tsensei-retarget"
        opened = solver.fk.compute()
        fist = np.loadtxt(ROOT / "assets/retarget" / f"{side}_fist.xyz")
        for frame, points in enumerate((opened, fist, opened), 1):
            packet = dict(sequence=frame, timestamp_ms=frame * 20, capture_unix_ms=1000 + frame * 20,
                          hand=dict(label=side.title(), world=points.tolist()))
            result = glove.process(dict(packet, raw_manus={"sequence": frame}))
            reference = other.process(packet)
            assert result["tracking"] and reference["tracking"]
            assert len(result["retarget_joint_angles_rad"]) == 20
            assert result["retarget_joint_angles_rad"] == pytest.approx(
                reference["retarget_joint_angles_rad"], abs=1e-9)
