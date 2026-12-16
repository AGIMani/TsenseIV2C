"""Contact-local projection: free fingers track, touching chains can articulate."""
import json
from pathlib import Path
from types import SimpleNamespace
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
mujoco = pytest.importorskip("mujoco")
pytest.importorskip("mink")
from hand_profiles import load_hand_profile
from online_control.online_motion_track.mink_guard import MinkCollisionGuard
from online_control.online_motion_track.pipeline_v3_2.pipeline import MediaPipeHandPipeline


def assert_safe_motion(guard, before, output):
    """Check the final clearance and a separate MuJoCo contact pipeline."""
    after = np.array([output[n] for n in guard.names])
    assert np.all(guard.distances(output) >= guard.margins - 1e-7)
    data = mujoco.MjData(guard.model)
    for t in np.linspace(0, 1, 51):
        data.qpos[guard.qadr] = before + t * (after - before)
        mujoco.mj_forward(guard.model, data)
        assert not any(c.dist < -1e-7 for c in data.contact)


def converging_pose(profile, side):
    pose = profile.init_pose(side)
    pose[f"{side}_hand_ring_swing_joint"] = .695
    pose[f"{side}_hand_pinky_swing_joint"] = .005
    return pose


@pytest.mark.parametrize("failed_qp", [False, True])
def test_wuji_proximal_contact_does_not_freeze_distal_or_other_joints(monkeypatch, failed_qp):
    # Left-hand frame 5840: a slow thumb/index query used to freeze the
    # whole hand, leaving the little PIP 33.74 degrees behind its target.
    case = json.loads((ROOT / "tests/fixtures/wuji_a32_mink_free_joints.json").read_text())
    anchor, target = case["anchor"], case["target"]
    # Inject QP failure only in the Python reference. The normal case
    # exercises the actual native web pipeline.
    guard = (MinkCollisionGuard(load_hand_profile(), "left", single_step=True)
             if failed_qp else MediaPipeHandPipeline("left", "mink").mink_guard)
    assert guard.search_budget_ms is None
    if failed_qp:
        monkeypatch.setattr(guard, "solve_qp", lambda *args, **kwargs: None)
    # Simulate a slow native call deterministically without sleeping.
    import online_control.online_motion_track.mink_guard as module
    ticks = iter(range(10000))
    monkeypatch.setattr(module, "time", SimpleNamespace(perf_counter=lambda: next(ticks) * .03))
    result = guard.project(target, confirmed_pose=anchor)
    assert guard.diagnostics["blocking_pairs"] == [
        ["surface_thumb_distal_phalanx_1", "surface_index_proximal_phalanx_1"]]
    assert not guard.diagnostics["search_budget_exhausted"]
    assert guard.diagnostics["iterations"] == 1
    for name in target:
        if "_thumb_" not in name and name not in ("left_hand_index_MCP_joint", "left_hand_index_swing_joint"):
            assert result[name] == target[name]
    assert result != target
    assert_safe_motion(guard, guard._vector(anchor), result)


@pytest.mark.parametrize("side", ["left", "right"])
def test_free_fingers_track_while_touching_fingers_bend_together(side):
    profile = load_hand_profile("A3.2_v1.2")
    guard = MinkCollisionGuard(profile, side)
    target = converging_pose(profile, side)
    for _ in range(3):
        guard.project(target)
    flexion = [f"{side}_hand_{finger}_{link}_joint"
               for finger in ("ring", "pinky") for link in ("MCP", "PIP", "DIP")]
    free = [n for n in guard.names if not any(f in n for f in ("ring", "pinky"))]
    for name in flexion:
        target[name] = .3
    # Retain the colliding lateral target while flexing the contacting fingers
    # and changing all unrelated targets. A whole-finger stop cannot pass this.
    for thumb in (.25, .4, .1, .35, .2):
        for name in free:
            if "thumb" in name:
                target[name] = thumb
        target[f"{side}_hand_index_MCP_joint"] = .1
        target[f"{side}_hand_mid_MCP_joint"] = .075
        before = guard.q.copy()
        result = guard.project(target)
        np.testing.assert_allclose([result[n] for n in free], [target[n] for n in free], atol=1e-12)
        assert_safe_motion(guard, before, result)
        assert all(guard.diagnostics["correction_by_finger_deg"][f] < 1e-8
                   for f in ("thumb", "index", "mid"))
    assert all(result[n] > .27 for n in flexion)
    # The lateral collision remains constrained; both fingers share the change.
    assert result[f"{side}_hand_ring_swing_joint"] < guard._vector(target)[guard.names.index(
        f"{side}_hand_ring_swing_joint")] - .01
    assert result[f"{side}_hand_pinky_swing_joint"] > target[f"{side}_hand_pinky_swing_joint"] + .01
    assert guard.diagnostics["blocking_pairs"]
    # Moving away releases immediately, without a sticky collision state.
    opened = profile.init_pose(side)
    before = guard.q.copy()
    assert guard.project(opened) == opened
    assert_safe_motion(guard, before, opened)


@pytest.mark.parametrize("side", ["left", "right"])
def test_solver_failure_holds_only_blocked_chains(side, monkeypatch):
    profile = load_hand_profile("A3.2_v1.2")
    guard = MinkCollisionGuard(profile, side)
    target = converging_pose(profile, side)
    for name in target:
        if "thumb" in name:
            target[name] = .4
    target[f"{side}_hand_index_MCP_joint"] = .2
    target[f"{side}_hand_mid_MCP_joint"] = .1
    before = guard.q.copy()
    monkeypatch.setattr(guard, "solve_qp", lambda *a, **kw: None)
    result = guard.project(target)
    for i, name in enumerate(guard.names):
        expected = before[i] if any(f in name for f in ("ring", "pinky")) else target[name]
        assert result[name] == expected
    assert guard.diagnostics["status"] == "held_solver_failure"
    assert_safe_motion(guard, before, result)


@pytest.fixture
def crossing_profile(tmp_path):
    # Two tiny spheres cross between the original .025-rad samples; a third
    # independent chain remains far away. Primitive distances are deterministic
    # and do not depend on the hand mesh revision or GJK degeneracies.
    path = tmp_path / "crossing.xml"
    path.write_text(f'''<mujoco>
      <compiler angle="radian"/>
      <default><joint type="hinge" axis="0 0 1" range="-1 1"/>
        <geom type="sphere" size=".0001"/></default>
      <worldbody>
        <body name="index"><joint name="left_hand_index_swing_joint"/>
          <inertial pos="0 0 0" mass=".1" diaginertia=".01 .01 .01"/>
          <geom name="index_contact" pos="1 0 0"/></body>
        <body name="mid"><joint name="left_hand_mid_swing_joint"/>
          <inertial pos="0 0 0" mass=".1" diaginertia=".01 .01 .01"/>
          <geom name="mid_contact" pos="{np.cos(.004)} {np.sin(.004)} 0"/></body>
        <body name="thumb" pos="0 0 1"><joint name="left_hand_thumb_swing_joint"/>
          <inertial pos="0 0 0" mass=".1" diaginertia=".01 .01 .01"/>
          <geom name="thumb_contact" pos=".1 0 0"/></body>
      </worldbody></mujoco>''', encoding="utf-8")
    initial = {"left_hand_index_swing_joint": -.012, "left_hand_mid_swing_joint": 0.,
               "left_hand_thumb_swing_joint": 0.}
    return SimpleNamespace(model_id="crossing", path=lambda *args: path,
                           joint_limits=lambda side: {n: (-1., 1.) for n in initial},
                           init_pose=lambda side: dict(initial))


@pytest.mark.parametrize("budget", [1, 128])
def test_swept_collision_and_exhausted_budget_leave_free_finger_moving(crossing_profile, budget):
    guard = MinkCollisionGuard(crossing_profile, "left", max_path_refinements=budget)
    start = guard.q.copy()
    target = dict(zip(guard.names, start))
    target["left_hand_index_swing_joint"] = .012
    target["left_hand_thumb_swing_joint"] = .02
    # Test the crossing without the thumb first, so the coarse grid has no
    # interior samples that could accidentally catch the small sphere contact.
    crossing = start.copy()
    crossing[0] = .012
    assert guard._feasible(start) and guard._feasible(crossing)
    assert not guard._path_feasible(start, crossing)
    if budget == 1:
        assert guard._path_budget_exhausted
    spent = guard._path_refinements
    assert not guard._path_feasible(start, crossing)
    assert guard._path_refinements == spent
    result = guard.project(target)
    assert result["left_hand_thumb_swing_joint"] == .02
    assert guard.diagnostics["path_refinements"] <= budget
    if budget == 1:
        assert guard.diagnostics["path_budget_exhausted"]
    assert_safe_motion(guard, start, result)


@pytest.mark.parametrize("side", ["left", "right"])
def test_combined_finger_paths_remain_safe_for_fast_targets(side):
    profile = load_hand_profile("A3.2_v1.2")
    guard = MinkCollisionGuard(profile, side)
    rng = np.random.default_rng(9017)
    for _ in range(30):
        target = {n: rng.uniform(lo, hi) for n, (lo, hi) in profile.joint_limits(side).items()}
        before = guard.q.copy()
        output = guard.project(target)
        assert_safe_motion(guard, before, output)


def test_expired_short_step_keeps_only_the_last_certified_combination(crossing_profile, monkeypatch):
    guard = MinkCollisionGuard(crossing_profile, 'left', search_budget_ms=1000.)
    anchor = dict(zip(guard.names, guard.q))
    target = {**anchor, 'left_hand_index_swing_joint': .012, 'left_hand_thumb_swing_joint': .02}

    def expire_before_contact_step(*args):
        guard._deadline = 0.
        guard._check_deadline()

    monkeypatch.setattr(guard, '_contact_step', expire_before_contact_step)
    result = guard.project(target, confirmed_pose=anchor)
    assert guard.diagnostics['search_budget_exhausted']
    assert result['left_hand_thumb_swing_joint'] == target['left_hand_thumb_swing_joint']
    assert result['left_hand_index_swing_joint'] == anchor['left_hand_index_swing_joint']
    assert_safe_motion(guard, np.array([anchor[k] for k in guard.names]), result)

    # A discarded solver result must never become the origin for the next sweep.
    captured = []
    check = guard._check_path
    def observe(start, end):
        captured.append(start.copy())
        return check(start, end)
    monkeypatch.setattr(guard, '_check_path', observe)
    departing = {**anchor, 'left_hand_index_swing_joint': -.04}
    assert guard.project(departing, confirmed_pose=anchor) == departing
    np.testing.assert_array_equal(captured[0], [anchor[k] for k in guard.names])


@pytest.mark.parametrize('side', ['left', 'right'])
def test_short_step_releases_after_touching(side):
    profile = load_hand_profile('A3.2_v1.2')
    guard = MinkCollisionGuard(profile, side, search_budget_ms=1000.)
    target = converging_pose(profile, side)
    initial = profile.init_pose(side)
    previous = initial
    for _ in range(4):
        result = guard.project(target, confirmed_pose=previous)
        assert guard.diagnostics['iterations'] <= 1
        assert_safe_motion(guard, guard._vector(previous), result)
        previous = result
    released = guard.project(initial, confirmed_pose=previous)
    assert released == initial
    assert_safe_motion(guard, guard._vector(previous), released)


@pytest.mark.parametrize("side", ["left", "right"])
def test_mink_ruckig_samples_keep_clearance_when_pinch_target_changes(side):
    from a32_driver import A32Device
    from online_control.online_motion_track.a32.motion import MinkMotion
    from online_control.online_motion_track.command_compensation import active_gains, compensation_settings

    # The independent finger trajectories produced a 0.076 mm thumb/index
    # gap just before Wuji frame 177, invalidating its next solver anchor.
    case = json.loads((ROOT / "tests/fixtures/a32_mink_segment.json").read_text().replace("left_hand_", side + "_hand_"))
    profile = load_hand_profile()
    guard = MinkCollisionGuard(profile, side, single_step=True)
    device = A32Device(side, model_id=profile.model_id)
    motion = MinkMotion(guard, device)
    check = MinkCollisionGuard(profile, side, single_step=True)
    data = mujoco.MjData(check.model)
    if side == "left":
        with pytest.raises(ValueError, match="最小间距"):
            motion.plan(case["unsafe"], case["next_target"], {})
    start = case["start"]
    gains = active_gains(compensation_settings({"enabled": True}), side)
    for target, scales in [(case["pose"], {}), (case["next_target"], gains), (profile.init_pose(side), {})]:
        end, progress = motion.plan(start, target, scales)
        assert 0 < progress[0] <= progress[-1] == 1.
        assert np.all(np.diff(progress) >= 0)
        assert end == device.constrain_pose(end)
        check._begin_frame()
        for s in progress:
            sample = end if s == 1. else {n: q + (end[n] - q) * s for n, q in start.items()}
            assert min(check.distances(sample)) >= .0005
            data.qpos[check.qadr] = [sample[n] for n in check.names]
            mujoco.mj_forward(check.model, data)
            assert not any(c.dist < -1e-7 for c in data.contact)
        start = end
    assert start != case["start"]


@pytest.mark.parametrize("native", [False, True])
def test_rolling_splice_checks_actual_curved_samples_and_late_fallback(native):
    from a32_driver import A32Device
    from online_control.online_motion_track.a32.motion import MinkMotion, rest_states

    case = json.loads((ROOT / "tests/fixtures/a32_mink_segment.json").read_text())
    profile = load_hand_profile()
    guard = MinkCollisionGuard(profile, "left", single_step=True)
    device = A32Device("left", model_id=profile.model_id)
    motion = MinkMotion(guard, device)
    end, fractions = motion.plan(case["start"], case["pose"], {})
    path = rest_states(guard._vector(case["start"]), guard._vector(end), fractions)
    q, v, a = [dict(zip(guard.names, row)) for row in path[16]]
    forecast = dict(parent=176, tick=16, finish=len(fractions), pose=q, velocity=v,
                    acceleration=a, goal=end, deadline_ns=10**20)
    if native:
        from online_control.online_motion_track.a32.native_mink import NativeMinkGuard, NativeMinkMotion
        guard = NativeMinkGuard(profile, "left")
        motion = NativeMinkMotion(guard, device)
    _, planned = motion.replan(forecast, case["next_target"], {})
    assert planned.tick == 16 and guard.diagnostics["trajectory_mode"] == "rolling"
    names = device.mapper.joint_names
    np.testing.assert_array_equal(planned.rows[0], [[r[n] for n in names] for r in (q, v, a)])
    assert np.max(np.abs(planned.rows[0, 1])) > 0
    check = MinkCollisionGuard(profile, "left", single_step=True)
    check._begin_frame()
    samples = [check._vector(dict(zip(names, row))) for row in planned.rows[:, 0]]
    assert all(check._distances(row).min() >= .0005 for row in samples)
    assert all(check._path_feasible(x, y) for x, y in zip(samples, samples[1:]))
    _, late = motion.replan({**forecast, "deadline_ns": 0}, case["next_target"], {})
    assert guard.diagnostics["trajectory_mode"] == "fallback_late"
    assert late.tick == len(fractions)
    np.testing.assert_array_equal(late.rows[0, 0], [end[n] for n in names])
    assert not late.rows[0, 1:].any()


@pytest.mark.parametrize("side", ["left", "right"])
def test_native_projection_matches_reference_and_rejects_bad_anchor(side):
    from online_control.online_motion_track.a32.native_mink import NativeMinkGuard
    profile = load_hand_profile()
    guard = NativeMinkGuard(profile, side)
    reference = MinkCollisionGuard(profile, side, single_step=True)
    assert set(guard.pairs) == set(reference.pairs)
    case = json.loads((ROOT / "tests/fixtures/wuji_a32_mink_free_joints.json").read_text()
                      .replace("left_hand_", side + "_hand_"))
    expected = reference.project(case["target"], confirmed_pose=case["anchor"])
    actual = guard.project(case["target"], confirmed_pose=case["anchor"])
    np.testing.assert_allclose([actual[n] for n in guard.names],
                               [expected[n] for n in guard.names], atol=1e-9, rtol=0)
    assert guard.diagnostics["backend"] == "cpp"
    with pytest.raises(ValueError, match="最小间距"):
        guard.project(case["anchor"], confirmed_pose=case["target"])
    np.testing.assert_array_equal(guard.q, [actual[n] for n in guard.names])
