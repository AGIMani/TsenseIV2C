"""PIP295 has mirrored geometry and per-side drafts, with the shared A3.2 controller."""
from contextlib import closing
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
from a32_driver import A32Device
from online_control.online_motion_track.feedback import feedback_pose
from online_control.online_motion_track.main import Application, model_description
from online_control.online_motion_track.package import files
from hand_profiles import MODEL_ID, PIP295_MODEL_ID, load_hand_profile


def test_pip295_mirrors_kinematics_without_sharing_calibration():
    profile = load_hand_profile(PIP295_MODEL_ID)
    assert load_hand_profile().model_id == MODEL_ID
    assert profile.path("keypoints", "left") != profile.path("keypoints", "right")
    rng = np.random.default_rng(295)
    with closing(profile.create_retargeter("left")) as left, closing(profile.create_retargeter("right")) as right:
        assert left.config.sdk_revision == right.config.sdk_revision
        assert left.joint_names == tuple(n.replace("right_", "left_") for n in right.joint_names)
        lo, hi = np.array(list(profile.joint_limits("left").values())).T
        for q in [np.zeros(20), *rng.uniform(lo, hi, size=(32, 20))]:
            # The two YAML files can later be edited independently. Check the
            # link frames rather than assuming user-edited markers stay mirrored.
            lhs = left.fk.model.forward_kinematics(dict(zip(left.joint_names, q)))
            rhs = right.fk.model.forward_kinematics(dict(zip(right.joint_names, q)))
            mirror = np.diag([1., -1., 1., 1.])
            for name, frame in lhs.items():
                np.testing.assert_allclose(rhs[name.replace("left_", "right_")],
                                           mirror @ frame @ mirror, atol=1e-10)


@pytest.mark.parametrize("side", ["left", "right"])
def test_pip295_track_and_bundle(side, tmp_path):
    profile = load_hand_profile(PIP295_MODEL_ID)
    description = model_description(side, PIP295_MODEL_ID)
    assert len(description["joints"]) == 20
    assert description["calibration"]["point_count"] == 21
    paths = {name for _, name in files()}
    for key in ("urdf", "keypoints", "mjcf"):
        assert "app/" + profile.path(key, side).relative_to(ROOT).as_posix() in paths
    for link in description["links"]:
        for visual in link["visuals"]:
            assert "app/assets/hands/A3.2_PIP295/" + visual["mesh"].split("/", 2)[2] in paths

    with closing(Application(log_dir=tmp_path)) as app:
        result = app.create(dict(side=side, model_id=PIP295_MODEL_ID, input_source="manus_glove",
                                 recording=False, pinch_enabled=True))
        session = app.get(result["session"])
        assert result["hardware"]["model_id"] == PIP295_MODEL_ID
        assert not result["hardware"]["armed"] and not result["hardware"]["connected"]
        assert result["actuation"]["model_id"] == PIP295_MODEL_ID
        assert len(result["actuation"]["channels"]) == 20
        assert session.control.device.model_id == PIP295_MODEL_ID
        points = np.loadtxt(ROOT / "assets/retarget" / f"{side}_fist.xyz")
        for n, enabled in enumerate((True, False, True), 1):
            session.update_pinch(enabled)
            update = session.process(dict(sequence=n, timestamp_ms=n * 30, capture_unix_ms=1000 + n * 30,
                hand=dict(label=side.title(), world=points.tolist()), raw_manus={"sequence": n}))
            assert update["tracking"] and update["pinch_enabled"] == enabled
            angles = update["retarget_joint_angles_rad"]
            assert len(angles) == 20 and np.isfinite(list(angles.values())).all()
            flex = [q for name, q in angles.items() if name.endswith(("_MCP_joint", "_PIP_joint", "_DIP_joint"))]
            assert len(flex) == 14 and min(flex) >= 0 and max(flex) <= np.deg2rad(75) + 1e-9


@pytest.mark.parametrize("side", ["left", "right"])
def test_pip295_shares_sdk_commands_and_feedback(side):
    original = A32Device(side, model_id=MODEL_ID)
    pip = A32Device(side, model_id=PIP295_MODEL_ID)
    assert original.channels == pip.channels
    assert original.joint_limits() == pip.joint_limits()
    for fraction in (0., 1., .4):
        pose = {name: lo + fraction * (hi - lo)
                for name, (lo, hi) in original.joint_limits().items()}
        expected = original.prepare_targets(pose, clamp=False)
        targets = pip.prepare_targets(pose, clamp=False)
        for group in ("self", "mit_pos"):
            assert targets[group] == expected[group]
    state = {"model_id": PIP295_MODEL_ID, "hand_side": side, "connected": True,
             "telemetry_age_ms": 1,
             "self": [{"online": True, "position": v if i in (6, 7, 14, 15) else -v}
                      for i, v in enumerate(targets["self"])],
             "mit": [{"online": True, "valid": True, "fault": 0, "position": v}
                     for v in targets["mit_pos"]]}
    measured = feedback_pose({"model_id": PIP295_MODEL_ID, "side": side, "telemetry": state})
    assert measured["pose"] == pytest.approx(pose, abs=2e-7)


@pytest.mark.parametrize("model", [MODEL_ID, PIP295_MODEL_ID])
@pytest.mark.parametrize("side", ["left", "right"])
def test_both_pinch_modes_limit_only_flexion(model, side):
    profile = load_hand_profile(model)
    limits = profile.joint_limits(side)
    flex = [name for name in limits if name.endswith(("_MCP_joint", "_PIP_joint", "_DIP_joint"))]
    assert len(flex) == 14
    cap = np.deg2rad(75)
    with closing(profile.create_retargeter(side)) as solver:
        points = solver.fk.compute({name: high for name, (_, high) in limits.items()})
        for enabled in (True, False):
            solver.set_pinch_enabled(enabled)
            # The first solve can be rate-limited. Hold the pose through convergence.
            for _ in range(16):
                angles = solver.retarget(points).joint_values
                assert all(0 <= angles[name] <= cap + 1e-9 for name in flex)
                assert all(lo - 1e-9 <= angles[name] <= hi + 1e-9 for name, (lo, hi) in limits.items())
            assert max(angles[name] for name in flex) == pytest.approx(cap)
            assert max(angle for name, angle in angles.items() if "rota" in name) > cap
