"""Compare native 20-channel conversion and verified samples with the track controller offline."""
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path[:0] = [str(ROOT), str(ROOT / "src")]

from a32_driver import A32Device
from hand_profiles import load_hand_profile
from online_control.online_motion_track.a32.control import A32Control
from online_control.online_motion_track.mink_guard import MinkCollisionGuard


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

    def execute(rows, *, reject_seed=False):
        stream = "".join(" ".join(map(str, row)) + "\n" for row in header + rows)
        result = subprocess.run([executable, str(profile.path("mjcf", side))], input=stream,
                                text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=45)
        if reject_seed:
            assert result.returncode and "seed pose violates collision clearance" in result.stderr
            return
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
    samples, holds = [], []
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
        mask = sum(1 << ("thumb", "index", "mid", "ring", "pinky").index(f) for f in control.finger_holds)
        holds.append(mask)

    unguarded = execute([["unguarded", *r[1:]] if r[0] == "sample" else r for r in requests])
    np.testing.assert_array_equal(unguarded[:, 0], holds)
    np.testing.assert_allclose(unguarded[:, 1:], samples, rtol=0., atol=1e-7)

    # The guarded native command now maintains the upstream Mink margin,
    # in addition to rejecting penetration of each final trajectory sample.
    # Old penetration-only output is intentionally different near contact.
    result = execute(requests)
    guarded_poses = result[:, 1:]
    blocks = np.flatnonzero(result[:, 0])
    assert len(blocks) and blocks[0] > 0, "fixture must exercise near-contact holds"
    np.testing.assert_allclose(guarded_poses[:blocks[0]], samples[:blocks[0]], rtol=0., atol=1e-7)
    validator = MinkCollisionGuard(profile, side)
    for sample in samples:
        validator._begin_frame()
        gap = min(validator.distances(dict(zip(names, sample))))
        if 1e-5 < gap < .00045:
            execute([["seed", *sample]], reject_seed=True)
            break
    else:
        raise AssertionError("fixture must include a separated but unsafe seed below 0.5 mm")
    min_clearance = []
    independent_moves = 0
    for i, row in enumerate(guarded_poses):
        validator._begin_frame()
        min_clearance.append(float(min(validator.distances(dict(zip(names, row))))))
        for finger in range(5):
            moved = np.max(abs(row[4*finger:4*finger+4] - guarded_poses[i-1,4*finger:4*finger+4]))
            if i and result[i, 0] and not (int(result[i, 0]) & (1 << finger)) and moved > 1e-5:
                independent_moves += 1
    assert min(min_clearance) >= .0005 - 1e-10, min(min_clearance)
    assert independent_moves, "a blocked finger must not freeze all other fingers"
    print(f"{side}: {len(blocks)} held samples, min Mink clearance {min(min_clearance)*1000:.6f} mm")


if __name__ == "__main__":
    model = load_hand_profile("TsenseI_v3_2_withid")
    for hand_side in ("left", "right"):
        run_probe(sys.argv[1], model, hand_side)
