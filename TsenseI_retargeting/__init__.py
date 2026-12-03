"""Standalone MediaPipe-21 TopoRetarget package.

Cut this folder into another project; it does not import ArchEval.
"""

from .landmarks import (
    FINGER_CHAINS,
    LANDMARK_NAMES,
    NUM_LANDMARKS,
    PINCH_PAIRS,
    TIP_IDS,
    WRIST_ID,
    palm_width_m,
    points21,
)
# Web tracking reuses the URDF/FK types but solves IK in the native SDK.
# Load the optional Python reference solver only for callers that request it.
_REFERENCE_EXPORTS = {
    "TopoRetargetConfig", "TopoRetargeter", "TopoRetargetResult",
    "load_mediapipe_record_points", "resolve_robot_root", "retarget_mediapipe_landmarks",
}


def __getattr__(name):
    if name in _REFERENCE_EXPORTS:
        from . import toporetarget
        return getattr(toporetarget, name)
    raise AttributeError(name)


__all__ = [
    "FINGER_CHAINS",
    "LANDMARK_NAMES",
    "NUM_LANDMARKS",
    "PINCH_PAIRS",
    "TIP_IDS",
    "TopoRetargetConfig",
    "TopoRetargetResult",
    "TopoRetargeter",
    "WRIST_ID",
    "load_mediapipe_record_points",
    "palm_width_m",
    "points21",
    "resolve_robot_root",
    "retarget_mediapipe_landmarks",
]
