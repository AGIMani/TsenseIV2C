"""Offline transport shared by the Play device and feedback tests."""
import copy

from a32_driver import A32Device, A32DriverError


class SimulatedNativeHand:
    def __init__(self):
        self.calls = []
        self.state = {
            "connected": False, "streaming": False, "telemetry_age_ms": 0,
            "rx_ok": 1, "rx_mask": (1 << 18) - 1, "rx_hz": 100., "tx_hz": 0.,
            "firmware": {"valid": True, "proto_major": 1}, "last_error": "",
            "self": [{"slot": i, "online": True, "homing": 2, "position": 0.,
                      "target": 0., "iq": 0.} for i in range(18)],
            "mit": [{"index": i, "valid": True, "online": True, "fault": 0,
                     "position": 0., "velocity_rpm": 0., "iq": 0.} for i in range(2)],
        }
        self.fail_send = False

    def get_state(self):
        return copy.deepcopy(self.state)

    def connect_usb(self, port):
        self.calls.append(("usb", port))
        self.state["connected"] = True

    def connect_eth(self, host, port):
        self.calls.append(("eth", host, port))
        self.state["connected"] = True

    def set_targets(self, own, mit):
        self.calls.append(("targets", list(own), list(mit)))

    def send_once(self):
        self.calls.append(("send",))
        if self.fail_send:
            raise A32DriverError("simulated link loss")

    def enable_all(self, on):
        self.calls.append(("enable", on))

    def home_slot(self, slot, iq):
        self.calls.append(("home", slot, iq))
        if slot < len(self.state["self"]):
            self.state["self"][slot]["homing"] = 1

    def home_reset_slot(self, slot):
        self.calls.append(("home_reset", slot))
        if slot < len(self.state["self"]):
            self.state["self"][slot]["homing"] = 0

    def estop(self):
        self.calls.append(("estop",))

    def disconnect(self):
        self.calls.append(("disconnect",))
        self.state["connected"] = False

    def close(self):
        self.calls.append(("close",))


def connected_device(model_id):
    backend = SimulatedNativeHand()
    device = A32Device(model_id=model_id, backend=backend)
    device.connect_usb("SIM_ONLY")
    return device, backend
