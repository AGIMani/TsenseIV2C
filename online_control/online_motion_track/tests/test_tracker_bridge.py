"""Exercise the web control adapter and real C++ writer against a local pseudo-TTY."""
import os
from pathlib import Path
import struct
import sys
import threading
import time

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
from hand_profiles import TRACK_MODEL_IDS, load_hand_profile
from online_control.online_motion_track.a32.control import A32Control


def telemetry():
    # A valid but entirely offline 0x02 packet. Existing arm policy seeds
    # missing channels from the bounded software pose.
    data = b"\xaa\x55" + struct.pack("<HBB", 484, 3, 2) + bytes(484)
    checksum = 0xffff
    for byte in data:
        checksum ^= byte
        for _ in range(8):
            checksum = (checksum >> 1) ^ (0xa001 if checksum & 1 else 0)
    return data + struct.pack("<H", checksum)


def wait_until(check):
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        if check():
            return
        time.sleep(.005)
    assert check()


@pytest.mark.parametrize("side,direct", [("left", False), ("right", True)])
@pytest.mark.parametrize("model_id", TRACK_MODEL_IDS)
def test_native_tracking_lifecycle(tmp_path, side, direct, model_id):
    profile = load_hand_profile(model_id)
    control = A32Control(profile, side, "mink", recording_dir=tmp_path)
    master, slave = os.openpty()
    try:
        control.device.connect_usb(os.ttyname(slave))
        os.write(master, telemetry())
        wait_until(lambda: control.device.get_state()["telemetry_age_ms"] >= 0)
        control.set_direct_mode(direct)
        control.start_tracking()
        control.arm(True)
        generation, seed = control.solver_anchor()
        pose = dict(seed)
        joint = f"{side}_hand_index_PIP_joint"
        pose[joint] += .04
        assert control.push(pose, 123, generation=generation)
        assert not control.push(pose, 124, generation=generation, captured_monotonic=time.monotonic()-1)
        # The writer publishes status and history on separate IPC channels.
        wait_until(lambda: control.snapshot().get("last_sent_frame_id") == 123)
        wait_until(lambda: any(row["frame_id"] == 123
                               for row in control.snapshot(after_tick=0)["command_samples"]))
        snapshot = control.snapshot(after_tick=0)
        assert snapshot["control_process"] == "cpp" and snapshot["armed"]
        assert snapshot["collision_protection_enabled"] == (not direct)
        assert not snapshot["sample_collision_ready"]
        assert not snapshot["sample_collision"]["checked"]
        assert "limited_joint_mask" not in control.native.status()
        assert snapshot["accepted_frame_id"] == 123
        written = [sample for sample in snapshot["command_samples"] if sample["frame_id"] == 123]
        assert written and written[-1]["joints"][joint] > seed[joint]
        motors = control.device.prepare_targets(written[-1]["joints"], clamp=False)
        for key in ("self", "mit_pos"):
            assert written[-1][key] == pytest.approx(motors[key], abs=3e-4)
        control.reset_source()
        assert control.armed
        assert not control.push(pose, 124, generation=generation)
        generation, _ = control.solver_anchor()
        assert control.push(pose, 0, generation=generation)
        wait_until(lambda: control.snapshot().get("last_sent_frame_id") == 0)
        # A stalled UI/telemetry response may hold its own IPC lane while a
        # STOP is acknowledged over the dedicated command lane.
        stopped = threading.Event()
        def stop():
            control.stop()
            stopped.set()
        with control.native._obs_lock:
            stop_thread = threading.Thread(target=stop)
            stop_thread.start()
            assert stopped.wait(.5)
        stop_thread.join()
        last_tick = control.native.status()["tick"]
        assert not control.push(pose, 125, generation=generation)
        time.sleep(.015)
        assert control.native.status()["tick"] == last_tick
        assert control.solver_anchor()[1] is None
    finally:
        control.close()
        os.close(slave)
        os.close(master)


def test_late_solver_result_cannot_rearm_stopped_native_session(tmp_path, monkeypatch):
    from online_control.online_motion_track.a32.session import A32WebSession

    session = A32WebSession(side="left", collision_mode="mink", log_dir=tmp_path)
    control = session.control
    master, slave = os.openpty()
    entered, resume = threading.Event(), threading.Event()
    worker = None
    try:
        control.device.connect_usb(os.ttyname(slave))
        os.write(master, telemetry())
        wait_until(lambda: control.device.get_state()["telemetry_age_ms"] >= 0)
        control.start_tracking()
        control.arm(True, prepare_seed=session._prepare_seed)
        result = []

        def stalled_solver(packet, *, confirmed_pose, motor_scales):
            entered.set()
            assert resume.wait(2.)
            return {"tracking": True, "pose": confirmed_pose, "sequence": packet["sequence"]}

        monkeypatch.setattr(session.solver, "process", stalled_solver)
        packet = {"sequence": 100, "timestamp_ms": time.monotonic() * 1000,
                  "capture_unix_ms": time.time_ns() / 1e6}
        worker = threading.Thread(target=lambda: result.append(session.process(packet)))
        worker.start()
        assert entered.wait(1.)
        response = session.command("emergency_stop", {})
        assert not response["armed"] and response["driver_off_sent"]
        final_tick = control.native.status()["tick"]
        resume.set()
        worker.join(timeout=2.)
        assert result[0]["control_skip_reason"] == "retired_generation"
        assert not result[0]["control_accepted"]
        assert control.native.status()["tick"] == final_tick
    finally:
        resume.set()
        if worker:
            worker.join(timeout=2.)
        session.close()
        os.close(slave)
        os.close(master)


def test_live_angle_log_records_child_solver_output_without_arming(tmp_path):
    from online_control.online_motion_track.a32.session import A32WebSession
    import json
    session = A32WebSession(recording=True, log_dir=tmp_path, input_source='webxr')
    try:
        assert session.solver.process_handle.pid != os.getpid()
        world = session.pipeline.session.retargeter.fk.compute().tolist()
        packet = dict(sequence=1, source='webxr', timestamp_ms=1, capture_unix_ms=time.time()*1000,
                      hand=dict(label='Left', world=world))
        result = session.process(packet)
        assert result['tracking'] and '_angle_record' not in result
        assert session.recorder.frame_count == 1
        assert not session.control.native.started
    finally:
        session.close()
    rows = [json.loads(line) for line in session.recorder.path.read_text().splitlines()]
    assert any(row.get('frame_id') == 1 for row in rows)


@pytest.mark.parametrize("reset", [False, True])
def test_stop_retires_remaining_homing_slots(tmp_path, monkeypatch, reset):
    """STOP must take effect while the batch still owns A32Device._lock."""
    control = A32Control(load_hand_profile(), "left", "off", recording_dir=tmp_path)
    master, slave = os.openpty()
    waiting, resume = threading.Event(), threading.Event()
    thread, errors = None, []
    try:
        control.device.connect_usb(os.ttyname(slave))
        os.write(master, telemetry())
        wait_until(lambda: control.device.get_state()["telemetry_age_ms"] >= 0)
        method = "home_reset_slot" if reset else "home_slot"
        send = getattr(control.native, method)

        def pause_before_second_slot(slot, *args):
            if slot == 1:
                waiting.set()
                assert resume.wait(2.)
            send(slot, *args)

        def home():
            try:
                control.home(reset=reset, expected_generation=control.generation)
            except Exception as exc:
                errors.append(str(exc))

        monkeypatch.setattr(control.native, method, pause_before_second_slot)
        thread = threading.Thread(target=home)
        thread.start()
        assert waiting.wait(1.)
        # Drain the initial firmware query, enable (for home), and first slot.
        os.set_blocking(master, False)
        assert os.read(master, 65536)
        control.stop()
        epoch = control.native.epoch
        resume.set()
        thread.join(timeout=2.)
        assert errors and "obsolete homing generation" in errors[0]
        assert control.native.epoch == epoch
        with pytest.raises(BlockingIOError):
            os.read(master, 65536)
    finally:
        resume.set()
        if thread:
            thread.join(timeout=2.)
        control.close()
        os.close(slave)
        os.close(master)


@pytest.mark.parametrize("model_id", TRACK_MODEL_IDS)
def test_armed_web_solver_sends_only_its_planned_samples(tmp_path, model_id):
    from a32_driver.native_linux.tests.test_offline import frame
    from online_control.online_motion_track.a32.session import A32WebSession
    from online_control.online_motion_track.a32.motion import progress_curve
    import numpy as np

    session = A32WebSession(side="left", model_id=model_id, collision_mode="mink", input_source="webxr", log_dir=tmp_path)
    control = session.control
    master, slave = os.openpty()
    try:
        control.device.connect_usb(os.ttyname(slave))
        os.write(master, frame(1, bytes((1, 0, 1, 0, 0, 0, 2, 1))) + telemetry())
        wait_until(lambda: control.device.get_state()["firmware"].get("rot_abs"))
        control.start_tracking()
        control.arm(True, prepare_seed=session._prepare_seed)
        _, start = control.solver_anchor()
        target = {**start, "left_hand_index_PIP_joint": .6}
        packet = dict(sequence=1, timestamp_ms=1, capture_unix_ms=time.time()*1000, source="webxr",
                      hand=dict(label="Left", world=session.pipeline.session.retargeter.fk.compute(target).tolist()))
        response = session.process(packet)
        assert response["tracking"] and response["control_accepted"], response["message"]
        assert "_checked_path" not in response
        assert response["collision"]["backend"] == "cpp"
        end = response["mink_joint_angles_rad"]
        names = control.native.names
        a, b = (np.array([pose[n] for n in names]) for pose in (start, end))
        fractions = progress_curve(b - a)
        assert len(fractions) == response["collision"]["trajectory_samples"] > 1
        wait_until(lambda: control.native.status()["pose"] == list(b))
        wait_until(lambda: control.snapshot()["command_joint_angles_rad"] == end)
        def first_segment():
            return [s for s in control.snapshot(after_tick=0)["command_samples"] if s["frame_id"] == 1]

        wait_until(lambda: len(first_segment()) >= len(fractions))
        rows = first_segment()
        assert len(rows) >= len(fractions)
        guard = session.pipeline.mink_guard
        for i, s in enumerate(rows):
            q = s["joints"]
            expected = b if i >= len(fractions)-1 else a + (b-a)*fractions[i]
            np.testing.assert_array_equal([q[n] for n in names], expected)
            assert min(guard.distances(q)) >= 1e-5
            # Gains are already reflected in the guarded endpoint.
            motors = control.device.prepare_targets(q, clamp=False)
            for slot in ("self", "mit_pos"):
                assert s[slot] == pytest.approx(motors[slot], abs=3e-4)
        # A plan calculated against an outdated mailbox state must not splice.
        rejected = control.native.status()["rejected_targets"]
        from online_control.online_motion_track.a32.motion import CheckedPath, rest_states
        stale = CheckedPath(-1, 0, rest_states(a, b, fractions))
        assert control.native.publish_path(stale, 2, time.monotonic_ns())
        wait_until(lambda: control.native.status()["rejected_targets"] > rejected)
        assert control.native.status()["pose"] == list(b)
        assert control.native.status()["armed"]
    finally:
        session.close()
        os.close(slave)
        os.close(master)


@pytest.mark.parametrize("side", ["left", "right"])
def test_native_reversal_splices_before_old_goal_and_rejects_stale_state(side):
    """Close the loop on the real writer, without any physical transport."""
    import numpy as np
    from a32_driver import A32Device
    from a32_driver.tracker import TrackerClient
    from a32_driver.native_linux.tests.test_offline import Device
    from online_control.online_motion_track.a32.native_mink import NativeMinkGuard, NativeMinkMotion

    profile = load_hand_profile("A3.2_v1.2")
    device = A32Device(side, model_id=profile.model_id)
    guard = NativeMinkGuard(profile, side)
    motion = NativeMinkMotion(guard, device)
    native = TrackerClient(device)
    peer = Device("tcp", reply=False)
    try:
        native.connect_eth("127.0.0.1", peer.port)
        seed = profile.init_pose(side)
        native.arm(seed, False, native.epoch, segmented=True)
        joint = f"{side}_hand_index_PIP_joint"
        goal = {**seed, joint: .4}
        _, outbound = motion.replan(native.forecast(10), goal, {})
        assert native.publish_path(outbound, 1, time.monotonic_ns())
        wait_until(lambda: native.status()["frame_id"] == 1)
        anchor = native.forecast(20)
        assert anchor["tick"] < anchor["finish"] and anchor["velocity"][joint] > 0
        _, returning = motion.replan(anchor, seed, {})
        assert guard.diagnostics["trajectory_mode"] == "rolling"
        assert native.publish_path(returning, 2, time.monotonic_ns())
        # The next solve must see a reserved splice even before its first
        # write, otherwise sufficiently fast inputs invalidate one another.
        wait_until(lambda: native.forecast(30)["parent"] == 2)
        future = native.forecast(30)
        assert future["parent"] == 2
        offset = future["tick"] - returning.tick
        for i, field in enumerate(("pose", "velocity", "acceleration")):
            np.testing.assert_array_equal([future[field][n] for n in native.names],
                                          returning.rows[offset, i])
        wait_until(lambda: native.status()["frame_id"] == 2)
        rows = []
        while not rows or rows[-1]["frame_id"] != 2:
            batch = native.samples(rows[-1]["tick"] if rows else 0)["samples"]
            assert batch
            rows.extend(batch)
        first = next(i for i, row in enumerate(rows) if row["frame_id"] == 2)
        assert rows[first]["tick"] == anchor["tick"] + 1 < anchor["finish"]
        np.testing.assert_array_equal(rows[first-1]["pose"], returning.rows[0, 0])
        np.testing.assert_array_equal(rows[first]["pose"], returning.rows[1, 0])
        assert 0 < rows[first]["pose"][native.names.index(joint)] < goal[joint]
        # Both a stale parent and a mismatched derivative must leave the
        # currently checked trajectory running.
        rejects = native.status()["rejected_targets"]
        assert native.publish_path(returning, 3, time.monotonic_ns())
        wait_until(lambda: native.status()["rejected_targets"] > rejects)
        wait_until(lambda: native.status()["pose"] == list(returning.rows[-1, 0]))
        _, stale = motion.replan(native.forecast(10), goal, {})
        stale.rows[0, 1, 0] += .01
        rejects = native.status()["rejected_targets"]
        assert native.publish_path(stale, 4, time.monotonic_ns())
        wait_until(lambda: native.status()["rejected_targets"] > rejects)
        assert native.status()["frame_id"] == 2 and native.status()["armed"]
    finally:
        native.close()
        peer.close()


@pytest.mark.parametrize("side", ["left", "right"])
def test_horizon_stops_without_fresh_input_and_never_replays_late_target(side):
    """After a mid-motion splice, drop all input and inspect every writer sample."""
    import numpy as np
    from a32_driver import A32Device
    from a32_driver.tracker import TrackerClient
    from a32_driver.native_linux.tests.test_offline import Device
    from online_control.online_motion_track.a32.native_mink import NativeMinkGuard, NativeMinkMotion
    from online_control.online_motion_track.a32.motion import _consistent
    from online_control.online_motion_track.mink_guard import MinkCollisionGuard

    profile = load_hand_profile()
    device = A32Device(side, model_id=profile.model_id)
    guard = NativeMinkGuard(profile, side)
    motion = NativeMinkMotion(guard, device)
    check = MinkCollisionGuard(profile, side, single_step=True)
    native = TrackerClient(device)
    peer = Device("tcp", reply=False)
    try:
        native.connect_eth("127.0.0.1", peer.port)
        seed = profile.init_pose(side)
        native.arm(seed, False, native.epoch, segmented=True)
        joint = f"{side}_hand_index_PIP_joint"
        goal = {**seed, joint: 1.2}
        stop, first = motion.replan(native.forecast(4), goal, {})
        assert guard.diagnostics["horizon_limited"] and seed[joint] < stop[joint] < goal[joint]
        assert guard.diagnostics["correction_deg"] == pytest.approx(0.)
        assert native.publish_path(first, 1, time.monotonic_ns())
        wait_until(lambda: native.status()["frame_id"] == 1)
        forecast = native.forecast(12)
        end, path = motion.replan(forecast, goal, {})
        info = guard.diagnostics
        assert info["trajectory_mode"] == "rolling"
        assert 0 < info["tracking_samples"] <= 16 and info["braking_samples"] > 0
        assert info["tracking_samples"] + info["braking_samples"] == len(path.rows)-1
        assert stop[joint] < end[joint] < goal[joint]
        assert _consistent(path.rows)
        assert not path.rows[-1, 1:].any()
        assert native.publish_path(path, 2, time.monotonic_ns())
        wait_until(lambda: native.status()["frame_id"] == 2)
        expired = dict(native.forecast(3), deadline_ns=0)
        _, missed = motion.replan(expired, seed, {})
        assert missed.retain_previous and guard.diagnostics["trajectory_mode"] == "fallback_late"
        assert not native.publish_path(missed, 3, time.monotonic_ns())
        wait_until(lambda: native.status()["tick"] >= path.tick + len(path.rows) + 4)
        assert native.status()["frame_id"] == 2 and native.status()["armed"]
        actual = []
        tick = path.tick
        while len(actual) < len(path.rows)+2:
            batch = native.samples(tick)
            assert not batch["dropped"] and batch["samples"]
            actual.extend(row["pose"] for row in batch["samples"])
            tick = batch["samples"][-1]["tick"]
        np.testing.assert_array_equal(actual[:len(path.rows)-1], path.rows[1:, 0])
        assert np.all(np.array(actual[len(path.rows)-1:]) == path.rows[-1, 0])
        check._begin_frame()
        states = [check._vector(dict(zip(native.names, q))) for q in path.rows[:, 0]]
        assert all(check._distances(q).min() >= 1e-5 for q in states)
        assert all(check._path_feasible(a, b) for a, b in zip(states, states[1:]))
    finally:
        native.close()
        peer.close()


def test_busy_web_solver_coalesces_waiting_frames(tmp_path):
    from online_control.online_motion_track.a32.session import A32WebSession
    from online_control.online_motion_track.main import StaleFrameError
    from a32_driver.native_linux.tests.test_offline import frame

    session = A32WebSession(side="left", collision_mode="mink", input_source="webxr", log_dir=tmp_path)
    master, slave = os.openpty()
    control = session.control
    threads, results = [], {}

    def send(sequence):
        try:
            results[sequence] = session.process(dict(sequence=sequence, timestamp_ms=sequence,
                capture_unix_ms=time.time()*1000, source="webxr", hand=dict(label="Left", world=world)))
        except StaleFrameError:
            results[sequence] = "superseded"

    try:
        control.device.connect_usb(os.ttyname(slave))
        os.write(master, frame(1, bytes((1, 0, 1, 0, 0, 0, 2, 1))) + telemetry())
        wait_until(lambda: control.device.get_state()["firmware"].get("rot_abs"))
        control.start_tracking()
        control.arm(True, prepare_seed=session._prepare_seed)
        _, seed = control.solver_anchor()
        world = session.pipeline.session.retargeter.fk.compute(seed).tolist()
        # Suspend solve admission, not the hardware loop.
        with session.lock:
            for seq in range(1, 4):
                thread = threading.Thread(target=send, args=(seq,))
                threads.append(thread)
                thread.start()
                wait_until(lambda: session._pending_solve == (control.generation, seq))
            before = control.native.status()["tick"]
            wait_until(lambda: control.native.status()["tick"] >= before + 5)
        for thread in threads:
            thread.join(timeout=2.)
        assert results[1] == results[2] == "superseded"
        assert results[3]["control_accepted"]
        wait_until(lambda: control.native.status()["frame_id"] == 3)
        assert not any(row["frame_id"] in (1, 2) for row in control.native.samples(0)["samples"])
    finally:
        session.close()
        os.close(slave)
        os.close(master)


def test_slow_local_replan_does_not_hold_stop_lock(tmp_path, monkeypatch):
    control = A32Control(load_hand_profile(), "left", "mink", recording_dir=tmp_path)
    master, slave = os.openpty()
    pause, resume, stopped = threading.Event(), threading.Event(), threading.Event()
    accepted = []
    worker = stopper = None
    try:
        control.device.connect_usb(os.ttyname(slave))
        os.write(master, telemetry())
        wait_until(lambda: control.device.get_state()["telemetry_age_ms"] >= 0)
        control.start_tracking()
        control.arm(True)
        _, seed = control.solver_anchor()
        solve = control._local_motion.replan

        def slow(*args):
            pause.set()
            assert resume.wait(2.)
            return solve(*args)

        def stop():
            control.stop()
            stopped.set()

        monkeypatch.setattr(control._local_motion, "replan", slow)
        worker = threading.Thread(target=lambda: accepted.append(control.push(seed, 1)))
        worker.start()
        assert pause.wait(1.)
        stopper = threading.Thread(target=stop)
        stopper.start()
        assert stopped.wait(1.) and not control.armed
        resume.set()
        worker.join(timeout=2.)
        assert accepted == [False]
    finally:
        resume.set()
        for thread in (worker, stopper):
            if thread:
                thread.join(timeout=2.)
        control.close()
        os.close(slave)
        os.close(master)
