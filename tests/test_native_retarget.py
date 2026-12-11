"""Exercise the web adapter against the publisher's independent C example."""
from contextlib import closing
from copy import deepcopy
import csv
from dataclasses import replace
import io
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / 'src')]
from a32_kinematics import native_retarget
from a32_kinematics.native_retarget import NativeRetargeter, SDK_ROOT
from a32_kinematics.retarget_calibration import CalibrationMapping
from hand_profiles import HandModelSession, load_hand_profile


@pytest.mark.parametrize(('side', 'pose', 'pinch'), [
    ('left', 'fist', True), ('right', 'fist', True), ('right', 'pinch', False),
])
def test_native_joint_angles_match_the_sdk_example(side, pose, pinch, tmp_path):
    profile = load_hand_profile()
    profile = replace(profile, retarget_options={**profile.retarget_options, 'pinch_enabled': pinch})
    points_path = SDK_ROOT / 'examples' / f'{side}_{pose}.xyz'
    with closing(NativeRetargeter(profile, side)) as solver:
        mapping = CalibrationMapping(profile, side, SDK_ROOT / 'models' / f'{side}.urdf')
        calibration = tmp_path / 'active.yaml'
        calibration.write_text(yaml.safe_dump(mapping.convert(solver.fk.keypoints)))
        example = subprocess.run([
            SDK_ROOT / 'bin' / 'retarget_example', side, calibration, 'wrist', points_path,
            'default' if pinch else 'off',
        ], capture_output=True, text=True, check=True)
        rows = list(csv.DictReader(io.StringIO(example.stdout)))
        actual = solver.retarget(np.loadtxt(points_path)).joint_values
    # The CAD import manifest defines the web/hardware channel names. Read it
    # independently of the adapter and compare named angles, including signs.
    aliases = yaml.safe_load((profile.root / 'source_mapping.yaml').read_text())['name_mapping'][side]['joints']
    expected = {aliases[row['joint_name']]: float(row['angle_rad']) for row in rows}
    assert len(expected) == 20
    assert expected.keys() == actual.keys() == profile.joint_limits(side).keys()
    # The C example prints each result to 12 significant digits.
    for name, angle in expected.items():
        assert actual[name] == pytest.approx(angle, rel=1e-10, abs=1e-12), name


def test_failed_calibration_preserves_history_and_handles_reset_independently():
    profile = load_hand_profile()
    points = np.loadtxt(SDK_ROOT / 'examples' / 'left_fist.xyz')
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
def test_piano_native_reads_active_urdf_and_calibration(side, tmp_path):
    import xml.etree.ElementTree as ET
    from hand_profiles import PIANO_MODEL_ID

    profile = load_hand_profile(PIANO_MODEL_ID)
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
    reference = edited.create_reference_retargeter(side)
    with closing(edited.create_retargeter(side)) as native:
        assert isinstance(native, NativeRetargeter)
        assert native.config.sdk_version.endswith('-piano')
        for xyz in (target, native.fk.compute(), target):
            actual = native.retarget(xyz).joint_values
            expected = reference.retarget(xyz, include_artifacts=False).joint_values
            np.testing.assert_allclose([actual[k] for k in expected], list(expected.values()), atol=1e-7, rtol=0)
        native.reset()
        fresh = native.retarget(target).joint_values
        assert max(abs(fresh[k] - original[k]) for k in fresh) > .001
