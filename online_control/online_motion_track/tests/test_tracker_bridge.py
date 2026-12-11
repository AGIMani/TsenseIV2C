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
from hand_profiles import load_hand_profile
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
def test_native_tracking_lifecycle(tmp_path, side, direct):
    profile = load_hand_profile("TsenseI_v3_2_withid")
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
        wait_until(lambda: control.snapshot().get("last_sent_frame_id") == 123)
        snapshot = control.snapshot(after_tick=0)
        assert snapshot["control_process"] == "cpp" and snapshot["armed"]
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

        def stalled_solver(packet, *, confirmed_pose):
            entered.set()
            assert resume.wait(2.)
            return {"tracking": True, "pose": confirmed_pose, "sequence": packet["sequence"]}

        monkeypatch.setattr(session.solver, "process", stalled_solver)
        packet = {"sequence": 100, "timestamp_ms": time.monotonic() * 1000,
                  "capture_unix_ms": time.time_ns() / 1e6}
        worker = threading.Thread(target=lambda: result.append(session.process(packet)))
        worker.start()
        assert entered.wait(1.)
        assert not session.command("emergency_stop", {})["armed"]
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
