"""Display the native retarget solution using the active local calibration."""
import numpy as np


def optimized_skeleton(solver, joint_values):
    if joint_values is None:
        return None
    q = np.array([joint_values[name] for name in solver.joint_names])
    points = solver.display_kinematics.compute_points(q)
    return points - points[0]
