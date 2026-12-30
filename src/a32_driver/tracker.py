"""IPC client for the Linux A3.2 tracking controller. Only the child owns hardware."""
from __future__ import annotations

from contextlib import contextmanager
import json
import os
from pathlib import Path
import socket
import subprocess
import threading

from .device import A32Device
from .native import A32DriverError, annotate_rotary_mode


class TrackerClient:
    def __init__(self, device):
        self.names = device.mapper.joint_names
        self.epoch = 0
        self._homing = threading.local()
        self._process = None
        self._command = self._target = self._observation = None
        self._life_lock = threading.RLock()
        self._cmd_lock = threading.Lock()
        self._obs_lock = threading.Lock()
        self._observation_pending = False
        config = []
        limits = device.joint_limits()
        channels = {c["joint"]: c for c in device.channels}
        for joint in device.mapper.description()["channels"]:
            if joint["source_sign"] != 1:
                raise A32DriverError("Unsupported source axis in native A3.2 tracker")
            name = joint["joint"]
            channel = channels[name]
            slot = channel["index"] + (18 if channel["channel"] == "mit" else 0)
            config.extend(map(str, (name, *limits[name], channel["direction"], channel["offset"],
                                   *channel["limits"], slot)))
        self._config = "CONFIG_JOINTS " + " ".join(config)

    @property
    def started(self):
        return self._process is not None

    @property
    def process_id(self):
        return self._process.pid if self._process else None

    def _launch(self):
        with self._life_lock:
            if self.started:
                return
            binary = os.environ.get("A32_TRACKER_BINARY") or Path(__file__).with_name("bin") / "a32_tracker"
            pairs = []
            try:
                for _ in range(3):
                    pairs.append(socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET))
                children = [child.fileno() for parent, child in pairs]
                self._process = subprocess.Popen([binary, *map(str, children)], pass_fds=children,
                                                 stdin=subprocess.DEVNULL)
                self._command, self._target, self._observation = [parent for parent, child in pairs]
                self._observation_pending = False
                self._command.settimeout(4.)
                self._observation.settimeout(2.)
                self._target.setblocking(False)
                self.command(self._config)
            except Exception as exc:
                self._shutdown()
                for parent, _ in pairs:
                    parent.close()
                raise A32DriverError(
                    f"Cannot start A3.2 tracker ({binary}): {exc}. "
                    "Build with bash src/a32_driver/build_native_linux.sh.") from exc
            finally:
                for _, child in pairs:
                    child.close()

    @staticmethod
    def _response(channel):
        data, _, flags, _ = channel.recvmsg(256 * 1024)
        if not data or flags & socket.MSG_TRUNC:
            raise OSError("incomplete tracker response")
        return json.loads(data)

    def _request(self, command, observation=False):
        lock = self._obs_lock if observation else self._cmd_lock
        with lock:
            channel = self._observation if observation else self._command
            if channel is None:
                raise A32DriverError("A3.2 tracker is closed")
            try:
                # Drain an expired observation before reusing its ordered reply
                # stream. Slow observation must not close the command owner's fd.
                if observation and self._observation_pending:
                    self._response(channel)
                    self._observation_pending = False
                channel.sendall(command.encode())
                if observation:
                    self._observation_pending = True
                response = self._response(channel)
                if observation:
                    self._observation_pending = False
            except (OSError, ValueError) as exc:
                if not observation or (self._process and self._process.poll() is not None):
                    self._shutdown()
                raise A32DriverError(f"A3.2 tracker IPC failed: {exc}") from exc
            if not observation and "epoch" in response:
                self.epoch = response["epoch"]
            if response.get("ok") is False:
                raise A32DriverError(response.get("error", "A3.2 tracker command failed"))
            return response

    def command(self, command):
        return self._request(command)

    def arm(self, pose, direct, epoch, *, segmented=False):
        self.command("ARM_IF " + " ".join(map(str, (epoch, int(direct), int(segmented),
                                                    *(pose[n] for n in self.names)))))

    def publish(self, pose, frame_id, captured_ns, *, motor_scales=None):
        packet = "TARGET " + " ".join(map(str, (self.epoch, frame_id, captured_ns,
                                               *(pose[n] for n in self.names))))
        # Carry gains with the target so a late edit cannot rescale a held pose.
        if motor_scales:
            packet += " " + " ".join(str(motor_scales.get(name, 1.)) for name in self.names)
        return self._offer(packet)

    def forecast(self, lead):
        result = self._request(f"FORECAST {lead}", True)
        for key in ("pose", "velocity", "acceleration", "goal"):
            result[key] = dict(zip(self.names, result[key], strict=True))
        result["deadline_ns"] = result["stamp"] + lead * 2_000_000
        return result

    def publish_path(self, path, frame_id, captured_ns):
        if path.retain_previous:
            return False
        rows = path.rows
        if (rows.dtype != "float64" or rows.shape[1:] != (3, 20)
                or not 2 <= len(rows) <= 257):
            raise ValueError("invalid native trajectory layout")
        header = f"PATH {self.epoch} {frame_id} {captured_ns} {path.parent} {path.tick} {len(rows)-1}\n"
        return self._offer(header.encode("ascii") + rows.tobytes())

    def heartbeat(self):
        if self.started:
            self._offer(f"HEARTBEAT {self.epoch}")

    def _offer(self, message):
        channel = self._target
        if channel is None:
            return False
        try:
            channel.send(message.encode() if isinstance(message, str) else message)
        except BlockingIOError:
            return False
        except OSError as exc:
            raise A32DriverError(f"A3.2 tracker target channel failed: {exc}") from exc
        return True

    def connect_usb(self, port):
        self._launch()
        self.command("USB " + json.dumps(port, ensure_ascii=False))

    def connect_eth(self, host, port):
        self._launch()
        self.command("TCP " + json.dumps(host, ensure_ascii=False) + " " + str(port))

    @contextmanager
    def homing_batch(self, epoch):
        # The device's existing homing monitor and seed checks remain shared
        # with play. Bind its per-slot transport calls to one immutable epoch,
        # even if a STOP is acknowledged from a different thread mid-batch.
        self._homing.epoch = epoch
        try:
            yield
        finally:
            del self._homing.epoch

    def enable_all(self, on=True):
        if on:
            self.command(f"ENABLE_HOME {self._homing.epoch}")
        else:
            self.stop()

    def home_slot(self, slot, iq_counts):
        self.command(f"HOME {self._homing.epoch} {slot} {float(iq_counts)}")

    def home_reset_slot(self, slot):
        self.command(f"RESET {self._homing.epoch} {slot}")

    def stop(self):
        if self.started:
            self.command("STOP")

    def disconnect(self):
        if self.started:
            self.command("DISCONNECT")

    def status(self):
        return self._request("STATUS", True) if self.started else None

    def samples(self, after):
        return self._request(f"SAMPLES {after}", True)

    def get_state(self):
        if not self.started:
            return {"connected": False, "streaming": False, "telemetry_age_ms": -1,
                    "self": [], "mit": [], "firmware": {}, "last_error": ""}
        state = self._request("STATE", True)
        annotate_rotary_mode(state)
        return state

    def _shutdown(self):
        with self._life_lock:
            for name in ("_command", "_target", "_observation"):
                channel = getattr(self, name)
                if channel:
                    channel.close()
                    setattr(self, name, None)
            process, self._process = self._process, None
            if process:
                try:
                    process.wait(timeout=.35)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()

    def close(self):
        try:
            if self.started:
                self.command("CLOSE")
        finally:
            self._shutdown()


class TrackingDevice(A32Device):
    """Use the existing calibration and feedback inversion with the daemon's transport."""
    def __init__(self, side, profile):
        super().__init__(side, model_id=profile.model_id)
        self.tracker = TrackerClient(self)
        self._backend = self.tracker
        self._tracking_revoked = threading.Event()

    def arm_tracking(self, pose, direct, epoch, *, segmented=False):
        with self._lock:
            self._permit_hardware()
            self._tracking_revoked.clear()
            self.tracker.arm(pose, direct, epoch, segmented=segmented)
            self._enabled = True
            self._last_error = ""

    def revoke_tracking(self):
        # The periodic writer has already revoked its generation. Defer
        # book-keeping to the next SDK snapshot if telemetry holds its lock.
        self._tracking_revoked.set()

    def soft_power(self, *, restore, epoch):
        with self._lock:
            self._stop_commands()
            self._home_reset_pending = False
            self.tracker.command(f"{'RESTORE_LOAD' if restore else 'SOFT_OFF'} {epoch}")
            self._last_error = ""

    def disable_drivers(self):
        # Use the command lane even if a telemetry read holds the device lock.
        try:
            self.tracker.command("ESTOP")
        except Exception:
            # An older daemon may not recognize ESTOP. Still cancel its writer,
            # but never report successful driver-off in that case.
            self.tracker.stop()
            raise
        finally:
            self.revoke_tracking()

    def stop_tracking(self):
        self.tracker.stop()
        self.revoke_tracking()

    def get_state(self):
        with self._lock:
            if self._tracking_revoked.is_set():
                self._stop_commands()
                self._tracking_revoked.clear()
            state = super().get_state()
            if state.get("load_state") in ("off", "unconfirmed"):
                state.update(ready=False, command_ready=False, feedback_valid=False)
            return state

    status = get_state

    def home(self, slot=None, iq_counts=80., *, epoch=None):
        with self.tracker.homing_batch(self.tracker.epoch if epoch is None else epoch):
            return super().home(slot, iq_counts)

    def reset_home(self, slot=None, *, epoch=None):
        with self.tracker.homing_batch(self.tracker.epoch if epoch is None else epoch):
            return super().reset_home(slot)

    def emergency_stop(self):
        if not hasattr(self.tracker._homing, "epoch"):
            self.tracker.stop()
        # A failed batch has stopped issuing one-shot commands. Its error
        # handler cannot revoke or otherwise mutate a newer daemon epoch.
        return super().emergency_stop()

    stop = emergency_stop
