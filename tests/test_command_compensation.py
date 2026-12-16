"""Compensation scales SDK slots without altering IK or planning."""
from pathlib import Path
from types import SimpleNamespace
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'src')]
from a32_driver import A32Device
from online_control.online_motion_track.command_compensation import active_gains, compensation_settings
from online_control.online_motion_track.main import StaleFrameError, WebSession
from test_web_v3_2 import packet


def test_no_slot_compensation_without_explicit_opt_in():
    for settings in (compensation_settings(), compensation_settings({"gains": {"index_MCP_joint": 1.5}})):
        assert settings["enabled"] is False
        for side in ("left", "right"):
            assert active_gains(settings, side) == {}


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("gain", [0., .8, 1., 1.2, 2.])
def test_gains_apply_once_after_conversion_and_clamp_slots(side, gain):
    device = A32Device(side, model_id="A3.2_v1.2")
    pose = {n: (-.22 if "swing" in n else .95) for n in device.joint_limits()}
    before = dict(pose)
    options = {"enabled": True, "gains": dict.fromkeys(compensation_settings()["gains"], gain), "fingers": {"ring": False}}
    scales = active_gains(compensation_settings(options), side)
    raw = device.prepare_targets(pose, clamp=False)
    out = device.prepare_targets(pose, clamp=False, control=True, motor_scales=scales)
    assert out["applied_pose"] == pose == before
    for c in device.channels:
        slot = "mit_pos" if c["channel"] == "mit" else "self"
        lo, hi = c["limits"]
        value = raw[slot][c["index"]] * (1 if "_ring_" in c["joint"] else gain)
        assert out[slot][c["index"]] == pytest.approx(min(hi, max(lo, value)))


@pytest.mark.parametrize("direct", [True, False])
def test_in_process_writes_scale_slots_without_changing_trajectory(direct):
    from hand_profiles import load_hand_profile
    from online_control.online_motion_track.a32.control import A32Control
    from test_a32_driver import connected_device

    profile = load_hand_profile("A3.2_v1.2")
    device, backend = connected_device(profile.model_id)
    control = A32Control(profile, "left", "off" if direct else "mink", device=device, start=False)
    try:
        control.start_tracking()
        control.set_direct_mode(direct)
        control.arm(True)
        joint = "left_hand_index_PIP_joint"
        target = {**control.pose, joint: .5}
        assert control.push(target, 1, motor_scales={joint: 1.1})
        for _ in range(8):
            control.step(.002)
            assert control.armed, control.last_error
            assert control.target == target
            raw = device.prepare_targets(control.pose, clamp=False)
            assert control.last_sent["applied_pose"] == control.pose
            assert backend.calls[-2][0] == "targets"
            assert backend.calls[-2][1][12] == pytest.approx(raw["self"][12] * 1.1)
        assert control.pose[joint] > 0
        assert (control.pose[joint] == .5) == direct
    finally:
        control.close()


@pytest.mark.parametrize('options', [
    {'enabled': 1}, {'fingers': {'index': 'false'}}, {'fingers': {'other': True}},
    {'gains': {'index': 1.2}}, {'gains': {'index_DIP_joint': False}},
    {'gains': {'index_DIP_joint': float('nan')}}, {'gains': {'mid_PIP_joint': -1}},
    {'gains': {'thumb_MCP_joint': 2.1}}, {'gain': {}},
])
def test_invalid_compensation_rejected(options):
    with pytest.raises(ValueError):
        compensation_settings(options)


@pytest.mark.parametrize('side', ['left', 'right'])
def test_all_joint_gains_are_session_local_and_bounded(side, monkeypatch):
    defaults = compensation_settings()
    options = {'enabled': True, 'gains': dict.fromkeys(defaults['gains'], 2.), 'fingers': {'index': False}}
    session = WebSession(side, recording=False, command_compensation=options)
    try:
        model = session.pipeline.session
        assert {f'{side}_hand_{name}' for name in options['gains']} == model.limits.keys()
        raw = {name: lo + .75 * (hi - lo) for name, (lo, hi) in model.limits.items()}
        monkeypatch.setattr(model, 'retarget', lambda *args, **kwargs: dict(raw))
        world = model.retargeter.fk.compute(raw)
        result = session.process(packet(world, side))
        assert result['retarget_joint_angles_rad'] == raw
        assert result['pose'] == raw
        assert compensation_settings() == defaults
    finally:
        session.close()


def test_sdk_solver_keeps_raw_pose_across_live_slot_edits(tmp_path, monkeypatch):
    from online_control.online_motion_track import main
    from online_control.online_motion_track.a32 import session as sdk
    from online_control.online_motion_track.a32.control import A32Control
    from test_a32_tracking_control import FakeDevice

    def fake_control(profile, side, mode, **kwargs):
        return A32Control(profile, side, mode, device=FakeDevice(profile.model_id), **kwargs)

    monkeypatch.setattr(main, 'a32_control_available', lambda: True)
    monkeypatch.setattr(sdk, 'A32Control', fake_control)
    app = main.Application(log_dir=tmp_path)
    try:
        created = app.create(dict(side='left', input_source='wuji_glove', direct_mode=True,
                                  command_compensation={'enabled': False}, recording=False))
        session = app.get(created['session'])
        assert session.solver and not created['command_compensation']['enabled']
        name = 'left_hand_index_PIP_joint'
        pose = {**session.pipeline.session.pose, name: .7}
        world = session.pipeline.session.retargeter.fk.compute(pose)
        request = {**packet(world), 'source': 'wuji_glove'}
        disabled = session.process(request)
        assert disabled['tracking'] and disabled['pose'] == disabled['retarget_joint_angles_rad']
        app.a32_command(dict(session=created['session'], action='tracking_start',
                             command_compensation={'enabled': True, 'gains': {'index_PIP_joint': .5}}))
        session.reset_metric_source()
        updated = session.process(request)
        assert updated['tracking'] and updated['retarget_joint_angles_rad'][name] > .1
        assert updated['pose'] == updated['retarget_joint_angles_rad']
        assert not session.control.device.writes
        session.command("arm", {"enabled": True})
        generation = session.control.generation
        solver_pid = session.solver.process_handle.pid
        for i, (change, gain) in enumerate([
                ({"gains": {"index_PIP_joint": .75}}, .75),
                ({"enabled": False}, 1.),
                ({"enabled": True, "fingers": {"index": False}}, 1.),
                ({"fingers": {"index": True}}, .75)], start=1):
            response = session.update_compensation(change, i)
            assert response["revision"] == i
            result = session.process({**packet(world, sequence=i), "source": "wuji_glove"})
            assert result["tracking"] and result["control_accepted"]
            expected = result["retarget_joint_angles_rad"][name]
            assert session.control.motor_scales.get(name, 1.) == gain
            assert result["direct_joint_angles_rad"][name] == pytest.approx(expected)
            assert session.control.target[name] == pytest.approx(expected)
            assert session.control.armed and session.control.generation == generation
            assert session.solver.process_handle.pid == solver_pid
        with pytest.raises(StaleFrameError):
            session.process(request)
    finally:
        app.close()


def test_live_compensation_preserves_frame_order_and_rejects_stale_edits(tmp_path, monkeypatch):
    session = WebSession("right", recording=True, log_dir=tmp_path)
    try:
        model = session.pipeline.session
        name = "right_hand_index_MCP_joint"
        world = model.retargeter.fk.compute()
        raw = {**model.pose, name: .5}
        monkeypatch.setattr(model, "retarget", lambda *a, **kw: dict(raw))
        assert session.process(packet(world, "right"))["pose"][name] == pytest.approx(.5)
        edit = {"enabled": True, "gains": {"index_MCP_joint": .8}}
        response = session.update_compensation(edit, 2)
        assert session.update_compensation(edit, 2) == response
        for options, revision in [({"enabled": False}, 1), ({"enabled": False}, 2),
                                  ({"gains": {"index_MCP_joint": -1}}, 3), (edit, True)]:
            with pytest.raises(ValueError):
                session.update_compensation(options, revision)
        assert session.compensation_revision == 2
        with pytest.raises(StaleFrameError):
            session.process(packet(world, "right"))
        assert session.process(packet(world, "right", 1))["pose"][name] == pytest.approx(.5)
        assert session.recorder.path.read_text().count('"type": "command_compensation"') == 1
    finally:
        session.close()
    with pytest.raises(ValueError, match="已停止"):
        session.update_compensation(edit, 3)


@pytest.mark.parametrize('model', ('A3.2_v1.2',))
@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('direct', [False, True])
def test_a3_collision_and_direct_modes_receive_unscaled_angles(model, side, direct, monkeypatch):
    session = WebSession(side, recording=False, model_id=model, collision_mode='off',
                         command_compensation={'enabled': True})
    try:
        session.direct_mode = direct
        session.pipeline.collision_bypass = direct
        pipeline = session.pipeline
        name = f'{side}_hand_index_PIP_joint'
        expected = active_gains(session.pipeline.command_compensation, side)
        raw = {**pipeline.session.pose, **dict.fromkeys(expected, .5)}
        monkeypatch.setattr(pipeline.session, 'retarget', lambda *a, **kw: dict(raw))
        seen = []
        def project(pose):
            seen.append(dict(pose))
            # Simulate collision protection adjusting the raw target.
            return {**pose, name: .52}
        if not direct:
            pipeline.mink_guard = SimpleNamespace(project=project, diagnostics={})
        world = pipeline.session.retargeter.fk.compute(raw)
        for frame in range(2):
            result = session.process(packet(world, side, frame))
            assert result['tracking'], result['message']
            assert result['retarget_joint_angles_rad'] == raw
            assert result['pose'] == (raw if direct else {**raw, name: .52})
        assert seen == ([] if direct else [raw, raw])
    finally:
        session.close()
