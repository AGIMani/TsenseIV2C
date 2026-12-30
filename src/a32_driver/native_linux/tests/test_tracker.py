"""Exercise the complete control process with a loopback H7 protocol peer."""
import json
import os
import queue
from pathlib import Path
import struct
import sys
import time
import unittest

from test_offline import Device, ENABLE, HOME17, RESET17, HOST_QUERY, frame

ROOT = Path(__file__).resolve().parents[4]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
from a32_driver import A32Device
from a32_driver.native import A32DriverError
from a32_driver.tracker import TrackerClient
from hand_profiles import load_hand_profile


def wait_for(condition):
    deadline = time.monotonic() + 1.
    while time.monotonic() < deadline:
        value = condition()
        if value:
            return value
        time.sleep(.002)
    raise AssertionError("tracker did not reach the expected state")


class TrackerTest(unittest.TestCase):
    def exercise(self, side, direct):
        profile = load_hand_profile("A3.2_v1.2")
        device = A32Device(side, model_id=profile.model_id)
        client = TrackerClient(device)
        peer = Device("tcp", reply=False)
        self.addCleanup(peer.close)
        self.addCleanup(client.close)
        client.connect_eth("127.0.0.1", peer.port)
        self.assertEqual(peer.next(), HOST_QUERY)
        # A second service cannot open a competing connection or emit a
        # handshake to the same physical endpoint.
        other = TrackerClient(device)
        try:
            with self.assertRaisesRegex(A32DriverError, "already owned"):
                other.connect_eth("127.0.0.1", peer.port)
        finally:
            other.close()
        seed = profile.init_pose(side)
        # The loopback peer withholds all telemetry throughout arming and streaming.
        self.assertLess(client.get_state()["telemetry_age_ms"], 0)
        epoch_before_arm = client.epoch
        client.arm(seed, direct, epoch_before_arm)
        physical = device.prepare_targets(seed, clamp=False)
        sample = client.samples(0)["samples"][0]
        for name in ("self", "mit_pos"):
            for actual, expected in zip(sample[name], physical[name], strict=True):
                self.assertAlmostEqual(actual, expected, places=4)
        self.assertNotEqual(peer.next(), ENABLE)
        self.assertEqual(peer.next(), ENABLE)
        self.assertTrue(client.publish(seed, 5, time.monotonic_ns()-500_000_000))
        self.assertTrue(client.publish(seed, 6, time.monotonic_ns()))
        wait_for(lambda: client.status()["frame_id"] == 6)
        self.assertTrue(client.publish(seed, 5, time.monotonic_ns()))
        wait_for(lambda: client.status()["rejected_targets"] >= 2)
        tick = client.status()["tick"]
        # The worker writes independently of new targets or UI polling.
        time.sleep(.025)
        self.assertGreater(client.status()["tick"], tick)
        rows = client.samples(0)["samples"]
        ages = [sample["target_first_write_age_ms"] for sample in rows if sample["frame_id"] == 6]
        self.assertGreaterEqual(len(ages), 2)
        self.assertIsNotNone(ages[0])
        self.assertGreaterEqual(ages[0], 0.)
        self.assertTrue(all(value is None for value in ages[1:]))
        self.assertTrue(all(sample["target_first_write_age_ms"] is None for sample in rows
                            if sample["frame_id"] == -1))
        previous_generation = client.epoch
        pre_reset_capture = time.monotonic_ns()
        client.command("RESET_SOURCE")
        self.assertGreater(client.epoch, previous_generation)
        resumed = client.status()
        self.assertTrue(resumed["armed"])
        self.assertEqual(resumed["accepted_frame_id"], -1)
        self.assertEqual(resumed["frame_id"], 6)
        # A frame can still be younger than the 400 ms camera timeout but
        # belong to the preceding capture session despite its new IPC epoch.
        rejected_at_reset = resumed["rejected_targets"]
        self.assertTrue(client.publish(seed, 0, pre_reset_capture))
        wait_for(lambda: client.status()["rejected_targets"] > rejected_at_reset)
        self.assertEqual(client.status()["accepted_frame_id"], -1)
        wait_for(lambda: client.status()["tick"] > resumed["tick"])
        self.assertTrue(client.publish(seed, 0, time.monotonic_ns()))
        wait_for(lambda: client.status()["frame_id"] == 0)
        self.assertEqual(client.status()["applied_epoch"], client.epoch)
        client.stop()
        stopped = client.status()
        self.assertFalse(stopped["armed"])
        time.sleep(.025)
        self.assertEqual(client.status()["tick"], stopped["tick"])
        with self.assertRaises(A32DriverError):
            client.arm(seed, direct, epoch_before_arm)
        # A late answer from the old solver generation must not restart motion.
        client._offer("TARGET " + " ".join(map(str, [stopped["epoch"]-1, 8, time.monotonic_ns(),
                                                    *(seed[n] for n in client.names)])))
        time.sleep(.012)
        self.assertEqual(client.status()["tick"], stopped["tick"])
        self.assertTrue(client.get_state()["connected"])
        client.arm(seed, direct, client.epoch)
        if direct:
            # A live peer and status queries do not renew the explicit UI lease.
            time.sleep(2.05)
            self.assertFalse(client.status()["armed"])
            self.assertIn("heartbeat", client.status()["error"])
        else:
            # A transport loss revokes the clock even while the UI is asleep.
            peer.peer.shutdown(2)
            wait_for(lambda: not client.status()["armed"])
            self.assertTrue(client.status()["error"])

    def test_explicit_estop_sends_driver_off_and_retires_writer(self):
        profile = load_hand_profile("A3.2_v1.2")
        client = TrackerClient(A32Device("left", model_id=profile.model_id))
        peer = Device("tcp", reply=False)
        self.addCleanup(peer.close)
        self.addCleanup(client.close)
        client.connect_eth("127.0.0.1", peer.port)
        self.assertEqual(peer.next(), HOST_QUERY)
        seed = profile.init_pose("left")
        client.arm(seed, False, client.epoch)
        self.assertEqual(peer.next()[5], 0x20)
        self.assertEqual(peer.next(), ENABLE)
        epoch = client.epoch
        client.command("ESTOP")
        disabled = frame(0x21, bytes([0xff, 0xff, 2, 3]))
        for _ in range(100):
            packet = peer.next()
            if packet[5] != 0x20:
                break
        self.assertEqual(packet, disabled)
        self.assertFalse(client.status()["armed"])
        self.assertTrue(client.get_state()["connected"])
        with self.assertRaises(A32DriverError):
            client.arm(seed, False, epoch)
        client.stop()
        with self.assertRaises(queue.Empty):
            peer.frames.get(timeout=.03)
        # Explicit stop also works after regular disarm, e.g. during homing.
        client.command("ESTOP")
        self.assertEqual(peer.next(), disabled)

    def test_stop_cancels_remaining_homing_slot_requests(self):
        profile = load_hand_profile("A3.2_v1.2")
        client = TrackerClient(A32Device("left", model_id=profile.model_id))
        peer = Device("tcp", reply=False)
        self.addCleanup(peer.close)
        self.addCleanup(client.close)
        client.connect_eth("127.0.0.1", peer.port)
        self.assertEqual(peer.next(), HOST_QUERY)
        for op, args, wire in (("HOME", " 17 80", HOME17), ("RESET", " 17", RESET17),
                               ("ENABLE_HOME", "", ENABLE)):
            generation = client.epoch
            client.command(f"{op} {generation}{args}")
            self.assertEqual(peer.next(), wire)
            client.stop()
            for late, remaining in (("HOME", " 0 80"), ("RESET", " 0"), ("ENABLE_HOME", "")):
                with self.assertRaisesRegex(A32DriverError, "obsolete homing generation"):
                    client.command(f"{late} {generation}{remaining}")
            with self.assertRaises(queue.Empty):
                peer.frames.get(timeout=.03)

    def test_segmented_writer_keeps_forecasting_without_firmware_reply(self):
        profile = load_hand_profile("A3.2_v1.2")
        device = A32Device("left", model_id=profile.model_id)
        client = TrackerClient(device)
        peer = Device("tcp", reply=False)
        self.addCleanup(peer.close)
        self.addCleanup(client.close)
        client.connect_eth("127.0.0.1", peer.port)
        self.assertEqual(peer.next(), HOST_QUERY)
        pose = profile.init_pose("left")
        pose.update(left_hand_thumb_rotaback_joint2=.2, left_hand_thumb_rota_block_joint=.4)
        expected = device.prepare_targets(pose, clamp=False)["mit_pos"]
        self.assertTrue(all(expected))
        client.arm(pose, False, client.epoch, segmented=True)
        for actual, degrees in zip(struct.unpack_from("<2f", peer.next(), 79), expected, strict=True):
            self.assertAlmostEqual(actual, degrees * 50, places=3)
        self.assertEqual(peer.next(), ENABLE)
        wait_for(lambda: client.status()["tick"] > 51)
        self.assertFalse(client.get_state()["firmware"]["valid"])
        self.assertTrue(client.forecast(4)["pose"])
        self.assertTrue(client.status()["armed"])
        client.stop()

    def test_slot_gains_follow_accepted_frames_only(self):
        profile = load_hand_profile("A3.2_v1.2")
        for side, direct in (("left", False), ("right", True)):
            with self.subTest(side=side, direct=direct):
                device = A32Device(side, model_id=profile.model_id)
                client = TrackerClient(device)
                peer = Device("tcp", reply=False)
                self.addCleanup(peer.close)
                self.addCleanup(client.close)
                client.connect_eth("127.0.0.1", peer.port)
                self.assertEqual(peer.next(), HOST_QUERY)
                peer.send(frame(1, bytes((1, 0, 1, 0, 0, 0, 2, 1))))
                wait_for(lambda: client.get_state()["firmware"].get("rot_abs"))
                q = {n: (-.22 if "swing" in n else .95) for n in client.names}
                gains = {n: (i % 5) * .5 for i, n in enumerate(client.names)}
                client.arm(q, direct, client.epoch)
                for frame_id, scales in ((-1, {}), (1, gains), (2, {})):
                    cursor = 0 if frame_id < 0 else client.status()["tick"]
                    if frame_id >= 0:
                        self.assertTrue(client.publish(q, frame_id, time.monotonic_ns(), motor_scales=scales))
                        wait_for(lambda: client.status()["frame_id"] == frame_id)
                        if frame_id == 1:
                            # A late packet with different gains cannot rescale a held target.
                            self.assertTrue(client.publish(q, 0, time.monotonic_ns()))
                            wait_for(lambda: client.status()["rejected_targets"] > 0)
                        tick = client.status()["tick"]
                        wait_for(lambda: client.status()["tick"] > tick)
                    expected = device.prepare_targets(q, clamp=False, control=True, motor_scales=scales)
                    samples = [row for row in client.samples(cursor)["samples"] if row["frame_id"] == frame_id]
                    self.assertGreaterEqual(len(samples), 1 if frame_id < 0 else 2)
                    for row in samples:
                        for actual, nominal in zip(row["pose"], q.values(), strict=True):
                            self.assertAlmostEqual(actual, nominal, places=6)
                        for slot in ("self", "mit_pos"):
                            for actual, value in zip(row[slot], expected[slot], strict=True):
                                self.assertAlmostEqual(actual, value, places=4)
                client.stop()

    def test_native_pinch_keeps_nominal_pose_and_maps_slot_gains(self):
        profile = load_hand_profile("A3.2_v1.2")
        device = A32Device("left", model_id=profile.model_id)
        client = TrackerClient(device)
        peer = Device("tcp", reply=False)
        self.addCleanup(peer.close)
        self.addCleanup(client.close)
        client.connect_eth("127.0.0.1", peer.port)
        self.assertEqual(peer.next(), HOST_QUERY)
        peer.send(frame(1, bytes((1, 0, 1, 0, 0, 0, 2, 1))))
        wait_for(lambda: client.get_state()["firmware"].get("rot_abs"))
        # Pinch with a small gap between the thumb and index pads.
        q = dict(zip(profile.init_pose("left"), [
            1.38944, .81622, .39213, .18306, .59121, -.23249, .91488, .71452,
            0., -.08186, .43866, 0., 0., .08995, .27557, .23930, 0., .34906, .52896, .41477,
        ], strict=True))
        client.arm(q, False, client.epoch)
        self.assertTrue(client.publish(q, 1, time.monotonic_ns(), motor_scales={"left_hand_pinky_DIP_joint": .8}))
        wait_for(lambda: client.status()["frame_id"] == 1)
        gains = {"left_hand_thumb_MCP_joint": 1.1, "left_hand_index_MCP_joint": 1.2,
                 "left_hand_index_PIP_joint": 1.1, "left_hand_index_DIP_joint": 1.2}
        self.assertTrue(client.publish(q, 2, time.monotonic_ns(), motor_scales=gains))
        wait_for(lambda: client.status()["frame_id"] == 2)
        self.assertTrue(client.status()["armed"])
        expected = device.prepare_targets(q, clamp=False, control=True, motor_scales=gains)
        sample = next(row for row in client.samples(0)["samples"] if row["frame_id"] == 2)
        for slot in ("self", "mit_pos"):
            for actual, value in zip(sample[slot], expected[slot], strict=True):
                self.assertAlmostEqual(actual, value, places=4)
        self.assertEqual(sample["pose"], [q[name] for name in client.names])
        client.stop()

    def test_soft_power_requires_matching_reply_and_never_enables_motors(self):
        profile = load_hand_profile()
        for kind in ("tcp", "usb"):
            with self.subTest(kind=kind):
                device = A32Device("left", model_id=profile.model_id)
                client = TrackerClient(device)
                peer = Device(kind, reply=False)
                try:
                    peer.connect(client)
                    self.assertEqual(peer.next(), HOST_QUERY)
                    self.assertEqual(client.get_state()["load_state"], "unknown")

                    def request(op, cmd):
                        client.command(f"{op} {client.epoch}")
                        self.assertEqual(peer.next(), frame(0x2D, bytes([cmd])))
                        state = client.get_state()
                        self.assertEqual(state["pending_load"], "off" if cmd == 1 else "on")
                        self.assertEqual(state["load_state"], "unconfirmed")

                    def confirmed():
                        state = client.get_state()
                        return state if not state["pending_load"] else None

                    request("SOFT_OFF", 1)
                    peer.send(frame(0x2D, bytes([0])))
                    client.stop()
                    if kind == "tcp":
                        # The firmware may reply after the former 800 ms deadline.
                        time.sleep(.95)
                        state = client.get_state()
                        self.assertEqual(state["pending_load"], "off")
                        self.assertFalse(state["last_error"])
                    peer.send(frame(0x2D, bytes([0, 1])), fragmented=True)
                    self.assertEqual(wait_for(confirmed)["load_state"], "off")
                    with self.assertRaises(A32DriverError):
                        client.command(f"ENABLE_HOME {client.epoch}")
                    request("RESTORE_LOAD", 2)
                    peer.send(frame(0x2D, bytes([3, 1])))
                    self.assertIn("尚未完成", wait_for(confirmed)["last_error"])
                    self.assertEqual(client.get_state()["load_state"], "unconfirmed")
                    request("RESTORE_LOAD", 2)
                    peer.send(frame(0x2D, bytes([0, 1])))
                    wait_for(lambda: "不符" in client.get_state()["last_error"])
                    self.assertEqual(client.get_state()["load_state"], "off")
                    peer.send(frame(0x2D, bytes([0, 0])))
                    restored = wait_for(confirmed)
                    self.assertEqual(restored["load_state"], "on")
                    self.assertTrue(restored["connected"])
                    self.assertFalse(restored["last_error"])
                    self.assertFalse(client.status()["armed"])
                    request("SOFT_OFF", 1)
                    client.disconnect()
                    self.assertFalse(client.get_state()["pending_load"])
                    with self.assertRaises(queue.Empty):
                        peer.frames.get(timeout=.05)
                finally:
                    client.close()
                    peer.close()

    def test_right_direct(self):
        self.exercise("right", True)

    def test_left_ruckig(self):
        self.exercise("left", False)


if __name__ == "__main__":
    os.environ["A32_TRACKER_BINARY"] = sys.argv.pop(1)
    unittest.main()
