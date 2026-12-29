"""A3.2 web adapter for the native Mink-equivalent solver, never a hardware owner."""
import ctypes as ct
from functools import lru_cache
import os
from pathlib import Path
import time
import weakref

import numpy as np

from .motion import CheckedPath, MotionMapping


def library_path():
    default = Path(__file__).resolve().parents[3] / "src/a32_driver/bin/liba32_mink.so"
    return Path(os.environ.get("A32_MINK_LIBRARY", default))


class _Stats(ct.Structure):
    _fields_ = [(key, ct.c_int) for key in (
        "iterations", "status", "queries", "skipped", "hits", "witnesses", "checks",
        "refinements", "exhausted", "closest", "trajectory", "count"
    )] + [("raw", ct.c_double), ("final", ct.c_double),
         ("prefix", ct.c_int), ("brake", ct.c_int), ("retries", ct.c_int),
         ("truncated", ct.c_int), ("correction", ct.c_double * 20)]


@lru_cache(maxsize=1)
def _load(path):
    # Loading the wheel first provides the matching versioned MuJoCo SONAME.
    import mujoco
    lib = ct.CDLL(str(path))
    ptr = ct.c_void_p
    vector = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
    lib.a32m_margin.argtypes = []
    lib.a32m_margin.restype = ct.c_double
    lib.a32m_create.argtypes = [ct.c_char_p, ct.c_int]
    lib.a32m_create.restype = ptr
    lib.a32m_destroy.argtypes = [ptr]
    lib.a32m_destroy.restype = None
    lib.a32m_error.argtypes = []
    lib.a32m_error.restype = ct.c_char_p
    lib.a32m_pairs.argtypes = [ptr, ptr]
    lib.a32m_distances.argtypes = [ptr, vector, vector]
    lib.a32m_run_horizon.argtypes = [ptr, vector, ct.c_int, ct.c_int64, vector, ct.POINTER(_Stats), ptr]
    return lib


class NativeMinkGuard:
    """One workspace per session, called serially by its solver process."""
    search_budget_ms = None

    def __init__(self, profile, side):
        import mujoco
        xml = profile.path("mjcf", side)
        self.lib = _load(library_path())
        self.handle = self.lib.a32m_create(os.fsencode(xml), mujoco.mj_version())
        if not self.handle:
            raise RuntimeError(self.lib.a32m_error().decode())
        self._close = weakref.finalize(self, self.lib.a32m_destroy, self.handle)
        self.model = mujoco.MjModel.from_xml_path(str(xml))
        self.names = [self.model.joint(i).name for i in range(self.model.njnt)]
        self.qadr = self.model.jnt_qposadr.copy()
        limits = profile.joint_limits(side)
        if len(self.names) != 20 or set(self.names) != set(limits):
            raise ValueError("A3.2 MJCF 关节与模型不一致")
        self.lower, self.upper = np.array([limits[n] for n in self.names]).T
        self.fingers = [n.split("_hand_")[-1].split("_")[0] for n in self.names]
        self.pair_ids = np.empty((self.lib.a32m_pairs(self.handle, None), 2), dtype=np.int32)
        self.lib.a32m_pairs(self.handle, self.pair_ids.ctypes.data)
        self.pairs = [tuple(row) for row in self.pair_ids.tolist()]
        self.labels = [[self.model.geom(i).name for i in pair] for pair in self.pairs]
        self.margins = np.full(len(self.pairs), self.lib.a32m_margin())
        self.q = self._vector(profile.init_pose(side))
        if not self._feasible(self.q):
            raise ValueError("Mink 初始姿态不满足最小间距")
        self.diagnostics = {"mode": "mink", "backend": "cpp", "margin_mm": float(self.margins[0]*1000), "pair_count": len(self.pairs)}

    def _vector(self, pose):
        q = np.array([pose[n] for n in self.names], dtype=float)
        if not np.isfinite(q).all():
            raise ValueError("Mink 目标角度必须有限")
        return np.clip(q, self.lower, self.upper)

    def _distances(self, q):
        if q.shape != (20,):
            raise ValueError("expected 20 joint angles")
        out = np.empty(len(self.pairs))
        if self.lib.a32m_distances(self.handle, np.ascontiguousarray(q), out):
            raise ValueError(self.lib.a32m_error().decode())
        return out

    def distances(self, pose):
        return self._distances(self._vector(pose))

    def _feasible(self, q):
        return bool(np.all(self._distances(q) >= self.margins))

    def project(self, pose, *, confirmed_pose=None):
        start = self.q if confirmed_pose is None else [confirmed_pose[n] for n in self.names]
        payload = np.array([start, self._vector(pose), self.lower, self.upper], dtype=float)
        self._run(payload, False, -1)
        return dict(zip(self.names, self.q.tolist()))

    def _run(self, payload, plan, deadline):
        if payload.shape != (7 if plan else 4, 20):
            raise ValueError("invalid native solver request")
        stats = _Stats()
        blocked = np.zeros(len(self.pairs), dtype=np.uint8)
        rows = np.empty((257 if plan else 1, 3, 20))
        began = time.perf_counter()
        if self.lib.a32m_run_horizon(self.handle, payload, int(plan), deadline, rows, ct.byref(stats), blocked.ctypes.data):
            raise ValueError(self.lib.a32m_error().decode())
        elapsed = (time.perf_counter()-began)*1000
        self.q = rows[stats.count, 0].copy()
        correction = np.abs(np.rad2deg(np.ctypeslib.as_array(stats.correction)))
        per_finger = {}
        for finger, change in zip(self.fingers, correction):
            per_finger[finger] = max(per_finger.get(finger, 0.), float(change))
        self.diagnostics = {
            "mode": "mink", "backend": "cpp", "margin_mm": float(self.margins[0]*1000), "pair_count": len(self.pairs),
            "status": ("clear", "limited", "held_solver_failure", "held_distance_check")[stats.status],
            "iterations": stats.iterations, "raw_min_distance_mm": stats.raw*1000,
            "min_distance_mm": stats.final*1000, "correction_deg": float(correction.max()),
            "closest_pair": self.labels[stats.closest], "correction_by_finger_deg": per_finger,
            "blocking_pairs": [self.labels[i] for i in np.flatnonzero(blocked)],
            "solve_ms": elapsed, "distance_kind": "conservative_clearance",
            "distance_queries": stats.queries, "bounds_skipped": stats.skipped, "cache_hits": stats.hits,
            "witness_certificates": stats.witnesses, "path_checks": stats.checks,
            "search_budget_ms": None, "search_budget_exhausted": False, "path_refinements": stats.refinements,
            "path_refinement_budget": 128, "path_budget_exhausted": bool(stats.exhausted),
        }
        if plan:
            if stats.trajectory in (2, 3):
                self.diagnostics["status"] = "retained_previous"
            self.diagnostics.update(trajectory_samples=stats.count, trajectory_plan_ms=elapsed,
                tracking_samples=stats.prefix, braking_samples=stats.brake,
                shortened_attempts=stats.retries, horizon_limited=bool(stats.truncated),
                retain_previous=stats.trajectory in (2, 3),
                trajectory_mode=("rest", "rolling", "fallback_path", "fallback_late")[stats.trajectory])
        return rows[:stats.count+1], stats.trajectory


class NativeMinkMotion(MotionMapping):
    """Reuse the calibrated SDK conversion. Both IK and OTG execute in C++."""
    def replan(self, forecast, pose, gains):
        guard = self.guard
        target = self.compensated(pose, gains)
        def read(key):
            return [forecast[key][n] for n in guard.names]
        payload = np.array([read("pose"), guard._vector(target), *self.bounds,
                            read("velocity"), read("acceleration"), read("goal")], dtype=float)
        moving = forecast["tick"] < forecast["finish"]
        deadline = max(0, min(2**63-1, forecast["deadline_ns"])) if moving else -1
        rows, mode = guard._run(payload, True, deadline)
        tick = forecast["tick"] if mode == 1 else forecast["finish"]
        end = dict(zip(guard.names, guard.q.tolist()))
        return end, CheckedPath(forecast["parent"], tick, np.ascontiguousarray(rows[:, :, self._order]),
                                retain_previous=mode in (2, 3))
