"""Exercise the web adapter against the binary SDK's C API."""
from contextlib import closing
from copy import deepcopy
import ctypes as ct
from dataclasses import replace
import os
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'src')]
from a32_kinematics import native_retarget
from a32_kinematics.native_retarget import NativeRetargeter

# Input poses from upstream 370ad3f. The binary SDK does not ship examples.
POSES = ROOT / "tests/fixtures/retarget"
from hand_profiles import HandModelSession, load_hand_profile


@pytest.mark.parametrize(('side', 'pose', 'pinch'), [
    ('left', 'fist', True), ('right', 'fist', True), ('right', 'pinch', False),
])
def test_native_joint_angles_match_the_sdk_c_api(side, pose, pinch):
    profile = load_hand_profile()
    profile = replace(profile, retarget_options={**profile.retarget_options, 'pinch_enabled': pinch})
    points = np.loadtxt(POSES / f"{side}_{pose}.xyz")
    # Independent handle and explicit TSR_WRIST input as defined by the public header.
    lib = native_retarget._library()
    handle = ct.c_void_p()
    assert lib.tsr_create_urdf(int(side == "right"), os.fsencode(profile.path("urdf", side)),
                               os.fsencode(profile.path("keypoints", side)), ct.byref(handle)) == 0
    try:
        assert lib.tsr_set_pinch_enabled(handle, int(pinch)) == 0
        angles = np.empty(lib.tsr_joint_count(handle), dtype=np.float64)
        assert lib.tsr_solve(handle, 0, points, 63, angles, angles.size) == 0
        expected = {lib.tsr_joint_name(handle, i).decode(): a for i, a in enumerate(angles)}
    finally:
        lib.tsr_destroy(handle)
    with closing(NativeRetargeter(profile, side)) as solver:
        actual = solver.retarget(points).joint_values
    assert len(expected) == 20
    assert expected.keys() == actual.keys() == profile.joint_limits(side).keys()
    for name, angle in expected.items():
        assert actual[name] == pytest.approx(angle, rel=1e-10, abs=1e-12), name


@pytest.mark.parametrize("side", ["left", "right"])
def test_retarget_preserves_metric_input_scale(side):
    # Older 1.2.0 builds normalized palm width and returned identical angles.
    points = np.loadtxt(POSES / f"{side}_fist.xyz")
    with closing(NativeRetargeter(load_hand_profile(), side)) as solver:
        reference = solver.retarget(points).joint_values
        solver.reset()
        smaller = solver.retarget(points * .8).joint_values
    assert max(abs(smaller[name] - angle) for name, angle in reference.items()) > .001


def test_live_pinch_switch_changes_native_solve_and_resets_history():
    profile = replace(load_hand_profile(), retarget_options={"pinch_enabled": False})
    points = np.loadtxt(POSES / "right_pinch.xyz")
    with closing(NativeRetargeter(profile, "right")) as solver:
        off = solver.retarget(points).joint_values
        solver.set_pinch_enabled(True)
        on = solver.retarget(points).joint_values
        assert max(abs(on[k] - off[k]) for k in on) > .01
        solver.set_pinch_enabled(False)
        assert solver.retarget(points).joint_values == pytest.approx(off)


def test_failed_calibration_preserves_history_and_handles_reset_independently():
    profile = load_hand_profile()
    points = np.loadtxt(POSES / 'left_fist.xyz')
    with closing(NativeRetargeter(profile, 'left')) as first, closing(NativeRetargeter(profile, 'left')) as second:
        cold = first.retarget(points).joint_values
        warm = first.retarget(points).joint_values
        assert any(abs(cold[n] - warm[n]) > .01 for n in cold)
        assert second.retarget(points).joint_values == cold
        assert second.retarget(points).joint_values == warm
        rejected = deepcopy(first.fk.keypoints)
        rejected.keypoints[8] = replace(rejected.keypoints[8], weight=-1.)
        with pytest.raises(RuntimeError, match='calibration|weight'):
            first.reload_keypoints(rejected)
        assert first.fk.keypoints.keypoints[8].weight > 0
        assert first.retarget(points).joint_values == second.retarget(points).joint_values
        first.reset()
        assert first.retarget(points).joint_values == cold
        assert second.retarget(points).joint_values != cold


def test_web_session_reports_a_missing_native_library(monkeypatch, tmp_path):
    # This must work even after another session in this process has loaded the SDK.
    native_retarget._library.cache_clear()
    monkeypatch.setattr(native_retarget, 'SDK_ROOT', tmp_path)
    try:
        with pytest.raises(RuntimeError, match='install-retarget-sdk.sh'):
            HandModelSession().ensure_retargeter()
    finally:
        native_retarget._library.cache_clear()


@pytest.mark.parametrize('side', ['left', 'right'])
def test_native_reads_active_urdf_and_calibration(side, tmp_path):
    import xml.etree.ElementTree as ET

    profile = load_hand_profile()
    with closing(profile.create_retargeter(side)) as installed:
        target = installed.fk.compute({k: lo + .45*(hi-lo) for k, (lo, hi) in profile.joint_limits(side).items()})
        original = installed.retarget(target).joint_values

    # A new session must honor changes to an actual joint frame, not a compiled shell table.
    tree = ET.parse(profile.path('urdf', side))
    thumb = tree.find(f"./joint[@name='{side}_hand_thumb_rotaback_joint2']/origin")
    roll, pitch, yaw = map(float, thumb.get('rpy').split())
    thumb.set('rpy', f'{roll} {pitch + .12} {yaw}')
    path = tmp_path / f'{side}.urdf'
    tree.write(path)
    sides = deepcopy(profile.sides)
    sides[side]['urdf'] = str(path)
    edited = replace(profile, sides=sides)
    with closing(edited.create_retargeter(side)) as native:
        assert isinstance(native, NativeRetargeter)
        assert native.config.sdk_version == '1.2.0'
        assert native.config.urdf_path == path
        cold = native.retarget(target).joint_values
        native.retarget(native.fk.compute())
        native.reset()
        fresh = native.retarget(target).joint_values
        assert fresh == pytest.approx(cold, abs=1e-10)
        assert max(abs(fresh[k] - original[k]) for k in fresh) > .001
