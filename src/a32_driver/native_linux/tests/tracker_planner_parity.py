"""Compare native 20-channel conversion and Ruckig samples with the track controller offline."""
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]

from a32_driver import A32Device
from hand_profiles import load_hand_profile
from online_control.online_motion_track.a32.control import A32Control
from online_control.online_motion_track.a32.motion import progress_curve, rest_states


def run_probe(executable, profile, side):
    # No device connection. This exercises both actual hardware calibrations.
    device = A32Device(side, model_id=profile.model_id)
    names = device.mapper.joint_names
    limits = device.joint_limits()
    channels = {row["joint"]: row for row in device.channels}
    header = []
    for name in names:
        row = channels[name]
        slot = row["index"] + (18 if row["channel"] == "mit" else 0)
        header.append([name, *limits[name], row["direction"], row["offset"], *row["limits"], slot])

    def execute(rows):
        stream = "".join(" ".join(map(str, row)) + "\n" for row in header + rows)
        result = subprocess.run([executable], input=stream,
                                text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=45)
        if result.returncode:
            raise AssertionError(result.stderr)
        return np.array([[float(value) for value in line.split()] for line in result.stdout.splitlines()])

    rng = np.random.default_rng(12345)
    poses = [{name: limits[name][edge] for name in names} for edge in (0, 1)]
    poses += [{name: rng.uniform(*limits[name]) for name in names} for _ in range(600)]
    expected = [device.prepare_targets(pose, clamp=False) for pose in poses]
    actual = execute([["encode", *[pose[name] for name in names]] for pose in poses])
    np.testing.assert_allclose(actual, [r["self"] + r["mit_pos"] for r in expected], rtol=0., atol=1e-5)

    control = A32Control(profile, side, "off", device=device, start=False)
    seed = profile.init_pose(side)
    control._seed(seed)
    control.armed = True
    requests = [["seed", *[seed[name] for name in names]]]
    samples = []
    for tick in range(1000):
        if tick % 100 == 0:
            target = poses[2 + tick // 100]
            control.push(target, tick)
            requests.append(["target", *[target[name] for name in names]])
        dt = (.002, .002, .004, .003)[tick % 4]
        candidate = control._checked_step(dt)
        control.pose = candidate
        control.output.pass_to_input(control.input)
        control.input.current_position = [candidate[name] for name in control.names]
        requests.append(["sample", dt])
        samples.append([candidate[name] for name in names])

    # With protection off, retain the original independent Ruckig planners.
    result = execute(requests)
    np.testing.assert_allclose(result, samples, rtol=0., atol=1e-7)
    print(f"{side}: {len(samples)} samples match the reference trajectory")

    # A delayed writer must not skip any part of a prechecked segment.
    start = np.array([seed[name] for name in names])
    end = np.array([poses[2][name] for name in names])
    curve = progress_curve(end - start)
    rows = rest_states(start, end, curve)

    def splice(states):
        return ["splice", len(states)-1, *states.ravel()]

    ticks = [["sample", (.002, .004, .003)[i % 3]] for i in range(len(curve) + 1)]
    output = execute([["seed", *start], splice(rows), *ticks])
    expected = [start + (end - start) * s for s in curve[:-1]] + [end, end]
    np.testing.assert_array_equal(output, expected)
    cut = len(curve)//3
    output = execute([["seed", *start], splice(rows), *ticks[:cut], splice(rows[cut:]), *ticks[cut:]])
    np.testing.assert_array_equal(output, expected)
    mismatch = rows.copy()
    mismatch[0, 1, 0] += .1
    for bad, message in [
        (splice(mismatch), "start mismatch"),
        (splice(rows[[0, -1]]), "exceeds motion limits"),
        (splice(rows[:-1]), "invalid trajectory length or endpoint"),
    ]:
        try:
            execute([["seed", *start], bad])
        except AssertionError as error:
            assert message in str(error), error
        else:
            raise AssertionError("invalid segment accepted")


if __name__ == "__main__":
    model = load_hand_profile("A3.2_v1.2")
    for hand_side in ("left", "right"):
        run_probe(sys.argv[1], model, hand_side)
