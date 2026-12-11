"""Headless in-memory solver shared by the desktop and browser editors."""
import copy
from time import perf_counter

import numpy as np
from TsenseI_retargeting.fk.types import RobotKeypointSet


def _signature(rows):
    return tuple((row['id'], row['link'], *row['local_xyz'], row.get('weight', 1.)) for row in rows)


class PreviewSolver:
    """Own all mutable solver state independently of the static editor."""

    def __init__(self, config=None, *, solver=None):
        if solver is None:
            from TsenseI_retargeting import TopoRetargeter
            solver = TopoRetargeter(copy.deepcopy(config))
        self.solver = solver
        self.signature = _signature(solver.fk.keypoints.to_dict()['keypoints'])
        self.previous = None

    @classmethod
    def for_profile(cls, profile, side):
        return cls(solver=profile.create_retargeter(side))

    def close(self):
        close = getattr(self.solver, "close", None)
        if close is not None:
            close()

    def solve(self, points, calibration):
        start = perf_counter()
        points = np.asarray(points, dtype=float)
        if points.shape != (21, 3) or not np.isfinite(points).all():
            raise ValueError("输入必须是 21 个有限的三维坐标")
        if np.linalg.norm(points[5] - points[17]) < 1e-6:
            raise ValueError("输入掌宽过小：请分开 5 和 17 号点")
        signature = _signature(calibration['keypoints'])
        solver = self.solver
        if signature != self.signature:
            keypoints = RobotKeypointSet.from_dict(calibration)
            native = hasattr(solver, 'reload_keypoints')
            initial = {} if native else solver._q_to_dict(solver.init_q)
            zero_poses = solver.fk.model.forward_kinematics(initial)
            neutral = np.empty((21, 3))
            for point in keypoints.keypoints:
                if point.link not in zero_poses or not np.isfinite(point.local_xyz).all():
                    raise ValueError(f"标定点 {point.id} 的连杆或坐标无效")
                neutral[point.id] = (zero_poses[point.link] @ np.r_[point.local_xyz, 1.])[:3]
            if np.linalg.norm(neutral[5] - neutral[17]) < 1e-6:
                raise ValueError("标定掌宽过小：请分开 5 和 17 号点")
            if native:
                solver.reload_keypoints(keypoints)
            else:
                self._reload_legacy_keypoints(keypoints)
            self.previous = None
            self.signature = signature
        result = solver.retarget(points, include_artifacts=False)
        q = np.asarray(list(result.joint_values.values()))
        if not result.success or not np.isfinite(q).all():
            raise ValueError("求解未成功；请检查输入姿态与标定位置")
        previous, self.previous = self.previous, q
        world = solver.fk.compute(result.joint_values)
        return {
            'joint_values': result.joint_values,
            'points': world,
            'poses': solver.fk.model.forward_kinematics(result.joint_values),
            'delta': float(np.max(np.abs(q - previous))) if previous is not None else float('inf'),
            'elapsed_ms': (perf_counter() - start) * 1000,
            'calibration_signature': self.signature,
        }

    def _reload_legacy_keypoints(self, keypoints):
        solver = self.solver
        solver.fk.keypoints = keypoints
        # Bind the edited points before deriving the palm and topology frames.
        solver._analytic_kinematics, solver._analytic_kinematics_error = solver._make_analytic_kinematics()
        solver.robot_palm_width_m = solver._robot_palm_width_m()
        solver.robot_topo_frame = solver._robot_topo_frame()
        solver.reset()

