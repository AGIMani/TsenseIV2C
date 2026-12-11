"""A3.2 with ID wrist-frame IK using the TsenseIRetarget C ABI."""
from __future__ import annotations

from contextlib import contextmanager, nullcontext
import ctypes as ct
from dataclasses import dataclass
from functools import cache
import os
from pathlib import Path
import tempfile
import threading
from weakref import finalize

import numpy as np
import yaml

from TsenseI_retargeting.fk import RobotKeypointFK
from TsenseI_retargeting.fk.types import RobotKeypointSet
from TsenseI_retargeting.fk.numpy_kinematics import NumpyKeypointKinematics
from hand_profiles import PIANO_MODEL_ID
from .retarget_calibration import CalibrationMapping

SDK_ROOT = Path(__file__).resolve().parents[2] / "vendor" / "tsensei-retarget"
SDK_VERSION = "1.1.0"
_INSTALL = "请运行 bash migration/ubuntu/install-retarget-sdk.sh"
_JOINT_COUNT = 20
_WRIST_FRAME = 0


@cache
def _library(piano=False):
    if piano:
        path = Path(__file__).with_name("piano_sdk") / "libtsensei_retarget_piano.so"
    else:
        path = SDK_ROOT / "lib" / f"libtsensei_retarget.so.{SDK_VERSION}"
    try:
        lib = ct.CDLL(str(path))
    except OSError as exc:
        if piano:
            raise RuntimeError(f"无法加载钢琴手 SDK {path}：{exc}。请检查钢琴手动态库和原版 SDK 的 BLAS 依赖") from exc
        raise RuntimeError(f"无法加载 TsenseIRetarget {SDK_VERSION} ({path})，{_INSTALL}：{exc}") from exc

    handle = ct.c_void_p
    xyz = np.ctypeslib.ndpointer(dtype=np.float64, shape=(21, 3), flags="C_CONTIGUOUS")
    angles = np.ctypeslib.ndpointer(dtype=np.float64, shape=(_JOINT_COUNT,), flags="C_CONTIGUOUS")
    signatures = {
        "tsr_set_pinch_enabled": (ct.c_int, [handle, ct.c_int]),
        "tsr_reload_calibration": (ct.c_int, [handle, ct.c_char_p]),
        "tsr_reset": (ct.c_int, [handle]),
        "tsr_destroy": (None, [handle]),
        "tsr_solve": (ct.c_int, [handle, ct.c_int, xyz, ct.c_size_t, angles, ct.c_size_t]),
        "tsr_joint_name": (ct.c_char_p, [handle, ct.c_size_t]),
        "tsr_last_error": (ct.c_char_p, []),
    }
    if piano:
        signatures["tsr_create_urdf"] = (ct.c_int, [ct.c_int, ct.c_char_p, ct.c_char_p, ct.POINTER(handle)])
    else:
        signatures["tsr_create"] = (ct.c_int, [ct.c_int, ct.c_char_p, ct.POINTER(handle)])
    for name, (restype, argtypes) in signatures.items():
        fn = getattr(lib, name)
        fn.restype = restype
        fn.argtypes = argtypes
    return lib


def _check(lib, status):
    if status:
        detail = (lib.tsr_last_error() or b"").decode("utf-8", errors="replace")
        raise RuntimeError(f"TsenseIRetarget ({status}): {detail}")


@contextmanager
def _calibration_file(document):
    # The C ABI reads the complete YAML during create/reload.
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", suffix=".yaml") as stream:
        yaml.safe_dump(document, stream, sort_keys=False, allow_unicode=True)
        stream.flush()
        yield os.fsencode(stream.name)


@dataclass(frozen=True)
class NativeRetargetConfig:
    urdf_path: Path
    keypoints_path: Path
    pinch_enabled: bool
    backend: str = "tsensei-retarget"
    sdk_version: str = SDK_VERSION


@dataclass(frozen=True)
class JointSolution:
    joint_values: dict[str, float]
    success: bool = True


class NativeRetargeter:
    """Own one hand's SDK history and the matching display calibration."""

    def __init__(self, profile, side, *, keypoints=None):
        if profile.model_id not in ("TsenseI_v3_2_withid", PIANO_MODEL_ID) or side not in ("left", "right"):
            raise ValueError(f"Unsupported TsenseIRetarget model/side: {profile.model_id}/{side}")
        piano = profile.model_id == PIANO_MODEL_ID
        self._lib = _library(piano)
        # These constants are compiled into this SDK version. Catch edits to
        # reference-solver tuning that the native ABI cannot apply.
        defaults = yaml.safe_load((SDK_ROOT / "models/hand_profile.yaml").read_text(encoding="utf-8"))["retarget"]
        unsupported = [key for key, value in profile.retarget_options.items()
                       if key != "pinch_enabled" and (key not in defaults or value != defaults[key])]
        if unsupported:
            raise ValueError("TsenseIRetarget 仅支持配置 pinch_enabled，无法应用参数：" + ", ".join(unsupported))
        pinch = profile.retarget_options.get("pinch_enabled", defaults["pinch_enabled"])
        if not isinstance(pinch, bool):
            raise ValueError("pinch_enabled must be a boolean")
        self.config = NativeRetargetConfig(profile.path("urdf", side), profile.path("keypoints", side), pinch,
                                           sdk_version=f"{SDK_VERSION}-piano" if piano else SDK_VERSION)
        self._lock = threading.Lock()
        self.fk = RobotKeypointFK(self.config.urdf_path, self.config.keypoints_path)
        if keypoints is not None:
            self.fk.keypoints = keypoints

        self._handle = ct.c_void_p()
        if piano:
            # Piano URDF and annotations already share link names and local frames.
            self._calibration_document = RobotKeypointSet.to_dict
            joint_names = {name: name for name in self.fk.model.joint_names()}
            calibration = (nullcontext(os.fsencode(self.config.keypoints_path)) if keypoints is None
                           else _calibration_file(keypoints.to_dict()))
            with calibration as filename:
                _check(self._lib, self._lib.tsr_create_urdf(int(side == "right"), os.fsencode(self.config.urdf_path),
                                                           filename, ct.byref(self._handle)))
        else:
            mapping = CalibrationMapping(profile, side, SDK_ROOT / "models" / f"{side}.urdf")
            self._calibration_document = mapping.convert
            joint_names = mapping.joint_names
            with _calibration_file(mapping.convert(self.fk.keypoints)) as filename:
                _check(self._lib, self._lib.tsr_create(int(side == "right"), filename, ct.byref(self._handle)))
        self._destroy = finalize(self, self._lib.tsr_destroy, self._handle)
        try:
            _check(self._lib, self._lib.tsr_set_pinch_enabled(self._handle, int(pinch)))
            names = []
            for index in range(_JOINT_COUNT):
                name = self._lib.tsr_joint_name(self._handle, index)
                if not name or name.decode() not in joint_names:
                    raise ValueError(f"Unknown TsenseIRetarget joint at index {index}: {name!r}")
                names.append(joint_names[name.decode()])
            if set(names) != set(profile.joint_limits(side)):
                raise ValueError("TsenseIRetarget output does not cover the active URDF joints")
            self.joint_names = tuple(names)
            self.display_kinematics = self._display_kinematics(self.fk.keypoints)
        except BaseException:
            self._destroy()
            raise

    def _display_kinematics(self, keypoints):
        return NumpyKeypointKinematics(self.config.urdf_path, keypoints, self.joint_names, self.fk.model)

    def _require_open(self):
        if not self._destroy.alive:
            raise RuntimeError("TsenseIRetarget 会话已结束")

    def reload_keypoints(self, keypoints):
        with self._lock:
            self._require_open()
            display = self._display_kinematics(keypoints)
            with _calibration_file(self._calibration_document(keypoints)) as filename:
                _check(self._lib, self._lib.tsr_reload_calibration(self._handle, filename))
            self.fk.keypoints = keypoints
            self.display_kinematics = display

    def retarget(self, points, *, include_artifacts=False):
        if include_artifacts:
            raise ValueError("TsenseIRetarget returns joint angles only")
        xyz = np.ascontiguousarray(points, dtype=np.float64)
        if xyz.shape != (21, 3) or not np.isfinite(xyz).all():
            raise ValueError("TsenseIRetarget 输入必须为有限的 21×3 米制腕坐标")
        angles = np.empty(_JOINT_COUNT, dtype=np.float64)
        with self._lock:
            self._require_open()
            _check(self._lib, self._lib.tsr_solve(self._handle, _WRIST_FRAME, xyz, xyz.size, angles, angles.size))
        if not np.isfinite(angles).all():
            raise RuntimeError("TsenseIRetarget 返回了无效关节角")
        return JointSolution(dict(zip(self.joint_names, angles.tolist(), strict=True)))

    def reset(self):
        with self._lock:
            self._require_open()
            _check(self._lib, self._lib.tsr_reset(self._handle))

    def close(self):
        with self._lock:
            self._destroy()
