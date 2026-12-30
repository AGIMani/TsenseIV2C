"""Offline smoke test of the staged C++ solver and its web ABI on both hands."""
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]

from a32_driver import A32Device
from hand_profiles import load_hand_profile
from online_control.online_motion_track.a32.motion import progress_curve, rest_states
from online_control.online_motion_track.a32.native_mink import NativeMinkGuard, NativeMinkMotion


def verify(side):
    profile = load_hand_profile()
    guard = NativeMinkGuard(profile, side)
    assert len(guard.pairs) == 160
    start = profile.init_pose(side)
    close = dict(start)
    close[f"{side}_hand_ring_swing_joint"] = .695
    close[f"{side}_hand_pinky_swing_joint"] = .005
    result = guard.project(close, confirmed_pose=start)
    assert guard.diagnostics["iterations"] == 1
    assert np.all(guard.margins == 1e-5)
    assert guard.diagnostics["margin_mm"] == .01
    assert guard.distances(result).min() >= 1e-5

    # Two neighbouring ring/pinky poses straddle 10 micrometres.
    seed = dict(start)
    for finger, bend in (("ring", .12), ("pinky", .1)):
        for joint in ("MCP", "PIP", "DIP"):
            seed[f"{side}_hand_{finger}_{joint}_joint"] = bend
    near = dict(seed)
    for ring, pinky, expected in ((.1037887163, .0014866639, .011),
                                  (.1038191258, .0014870994, .009)):
        near[f"{side}_hand_ring_swing_joint"] = ring
        near[f"{side}_hand_pinky_swing_joint"] = pinky
        np.testing.assert_allclose(guard.distances(near).min()*1000, expected, atol=1e-5)
        projected = guard.project(near, confirmed_pose=seed)
        assert (projected == near) == (expected > .01)
        assert guard.distances(projected).min() >= 1e-5
    device = A32Device(side, model_id=profile.model_id)
    planner = NativeMinkMotion(guard, device)
    zero = dict.fromkeys(start, 0.)
    anchor = dict(parent=1, tick=0, finish=0, pose=start, goal=start,
                  velocity=zero, acceleration=zero)
    target = dict(start)
    target[f"{side}_hand_index_MCP_joint"] = .2
    end, path = planner.replan(anchor, target, {})
    names = device.mapper.joint_names
    q, goal = (np.array([pose[n] for n in names]) for pose in (start, end))
    assert np.max(np.abs(goal - q)) > .01
    expected = rest_states(q, goal, progress_curve(goal - q))
    np.testing.assert_allclose(path.rows, expected, atol=1e-9, rtol=0.)
    assert guard.diagnostics["backend"] == "cpp"
    assert guard.diagnostics["trajectory_mode"] == "rest"
    assert guard.diagnostics["horizon_limited"]
    assert guard.diagnostics["braking_samples"] > 0

    q, v, a = (dict(zip(names, row)) for row in path.rows[8])
    forecast = dict(parent=2, tick=8, finish=len(path.rows)-1,
                    pose=q, velocity=v, acceleration=a, goal=end, deadline_ns=2**63-1)
    _, splice = planner.replan(forecast, target, {})
    assert not splice.retain_previous and guard.diagnostics["trajectory_mode"] == "rolling"
    assert 0 < guard.diagnostics["tracking_samples"] <= 16
    np.testing.assert_array_equal(splice.rows[0], path.rows[8])
    assert not splice.rows[-1, 1:].any()
    _, late = planner.replan(dict(forecast, deadline_ns=0), start, {})
    assert late.retain_previous and len(late.rows) == 1
    assert guard.diagnostics["trajectory_samples"] == 0


if __name__ == "__main__":
    for hand in ("left", "right"):
        verify(hand)
