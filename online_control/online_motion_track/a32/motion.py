"""Shared actuator mapping and Python reference planner for parity tests."""
from dataclasses import dataclass
import time

import numpy as np
import ruckig

from utils.motion_limits import DEFAULT_MOTION_LIMITS

PERIOD = .002


@dataclass
class CheckedPath:
    parent: int
    tick: int
    rows: np.ndarray  # [start and subsequent samples, q/v/a, SDK joint order]
    retain_previous: bool = False  # no valid splice, the writer already owns a checked stop


def _trajectory(start, velocity, acceleration, end):
    n = len(start)
    params = ruckig.InputParameter(n)
    params.current_position = start
    params.current_velocity = velocity
    params.current_acceleration = acceleration
    params.target_position = end
    params.max_velocity, params.max_acceleration, params.max_jerk = (
        [value] * n for value in DEFAULT_MOTION_LIMITS)
    params.duration_discretization = ruckig.DurationDiscretization.Discrete
    trajectory = ruckig.Trajectory(n)
    status = ruckig.Ruckig(n, PERIOD).calculate(params, trajectory)
    if status not in (ruckig.Result.Working, ruckig.Result.Finished):
        raise RuntimeError(f"Ruckig trajectory failed: {status}")
    count = round(trajectory.duration / PERIOD)
    if not 1 <= count <= 256:
        raise RuntimeError("Ruckig trajectory duration out of range")
    return trajectory, count


def _consistent(rows):
    # Ruckig can end a multi-axis solve a few nanoradians away from the
    # requested stop. Do not snap it to the target if that last step would
    # exceed the writer's integrated jerk bounds.
    q, v, a = rows.transpose(1, 0, 2)
    velocity, acceleration, jerk = DEFAULT_MOTION_LIMITS
    dt = PERIOD
    return (np.max(np.abs(v)) <= velocity + 1e-8
            and np.max(np.abs(a)) <= acceleration + 1e-7
            and np.max(np.abs(np.diff(a, axis=0))) <= jerk*dt + 1e-6
            and np.max(np.abs(np.diff(v, axis=0)-a[:-1]*dt)) <= jerk*dt**2/2 + 1e-9
            and np.max(np.abs(np.diff(q, axis=0)-v[:-1]*dt-a[:-1]*dt**2/2)) <= jerk*dt**3/6 + 1e-11)


def _scalar(length):
    return _trajectory([0.], [0.], [0.], [length])


def progress_curve(delta):
    """From rest all axes can follow a single scalar profile exactly."""
    length = float(np.max(np.abs(delta)))
    if length <= 1e-10:
        return (1.,)
    trajectory, count = _scalar(length)
    return tuple(trajectory.at_time(i * PERIOD)[0][0] / length for i in range(1, count)) + (1.,)


def rest_states(start, end, fractions):
    delta = end - start
    rows = np.zeros((len(fractions)+1, 3, len(start)))
    rows[0, 0], rows[-1, 0] = start, end
    if len(fractions) > 1:
        length = np.max(np.abs(delta))
        profile, count = _scalar(length)
        if count != len(fractions):
            raise ValueError("inconsistent Ruckig sample count")
        rows[1:-1, 0] = start + np.asarray(fractions[:-1])[:, None]*delta
        for i in range(1, count):
            _, v, a = profile.at_time(i * PERIOD)
            rows[i, 1] = delta*(v[0]/length)
            rows[i, 2] = delta*(a[0]/length)
    return rows


class MotionMapping:
    def __init__(self, guard, device):
        self.guard = guard
        self.device = device
        limits = device.joint_limits()
        low, high = np.asarray([limits[n] for n in guard.names]).T
        self.bounds = np.maximum(low, guard.lower), np.minimum(high, guard.upper)
        self._order = [guard.names.index(n) for n in device.mapper.joint_names]

    def compensated(self, pose, gains):
        # Convert the requested SDK slot values back to joint angles before
        # projecting. No gains may be applied to the resulting path again.
        q = self.device.constrain_pose(pose)
        if not gains:
            return q
        slots = self.device.prepare_targets(q, clamp=False, control=True, motor_scales=gains)
        for channel in self.device.channels:
            name = channel['joint']
            if gains.get(name, 1.) == 1.:
                continue
            key = 'mit_pos' if channel['channel'] == 'mit' else 'self'
            q[name] = self.device._inverse(channel, slots[key][channel['index']])
        return self.device.constrain_pose(q)


class MinkMotion(MotionMapping):
    """Reference implementation for offline comparisons."""
    def __init__(self, guard, device):
        super().__init__(guard, device)
        self._curves = {}

    def curve(self, delta):
        length = float(np.max(np.abs(delta)))
        if length not in self._curves:
            self._curves[length] = progress_curve(delta)
        return self._curves[length]

    def plan(self, start, pose, gains):
        target = self.compensated(pose, gains)
        self._curves.clear()
        end = self.guard.project(target, confirmed_pose=start, motion=self)
        if end != self.device.constrain_pose(end):
            raise ValueError("Mink 输出超出执行器关节范围")
        progress = self.curve(self.guard._vector(end) - self.guard._vector(start))
        self.guard.diagnostics['trajectory_samples'] = len(progress)
        return end, progress

    def _moving_path(self, forecast, target):
        guard = self.guard
        start = forecast["pose"]
        q = guard._vector(start)
        v, a = (np.array([forecast[k][n] for n in guard.names])
                for k in ("velocity", "acceleration"))
        end = guard.project(target, confirmed_pose=start, motion=self, check_curve=False)
        goal = guard._vector(end)
        try:
            trajectory, count = _trajectory(q, v, a, goal)
        except (RuntimeError, ruckig.RuckigError):
            return None
        # Check extrema between ticks as well as the exact samples. A curved
        # trajectory can overshoot an otherwise valid projected target.
        low, high = self.bounds
        if any(e.min < l-1e-10 or e.max > h+1e-10
               for e, l, h in zip(trajectory.position_extrema, low, high)):
            return None
        rows = np.empty((count+1, 3, len(q)))
        rows[0] = q, v, a
        rows[-1] = goal, 0.*goal, 0.*goal
        for i in range(1, count):
            rows[i] = trajectory.at_time(i * PERIOD)
        if not _consistent(rows) or np.any(rows[:, 0] < low) or np.any(rows[:, 0] > high):
            return None
        # This exact sequence, including its first interval and final stop,
        # must pass Python's clearance and swept path checks before publication.
        for first, second in zip(rows[:-1, 0], rows[1:, 0]):
            if not guard._path_feasible(first, second):
                return None
        return end, rows

    def replan(self, forecast, pose, gains):
        began = time.monotonic()
        tick = forecast["tick"]
        mode = "rest"
        moving = tick < forecast["finish"]
        candidate = None
        if moving:
            candidate = self._moving_path(forecast, self.compensated(pose, gains))
            mode = "rolling"
            if candidate is None:
                mode = "fallback_path"
            elif time.monotonic_ns() >= forecast["deadline_ns"]:
                mode = "fallback_late"
                candidate = None
        if candidate is None:
            # Use the verified stop of the old path if its moving splice is
            # infeasible or expired. A later valid splice may supersede this.
            tick = forecast["finish"]
            start = forecast["goal"]
            end, curve = self.plan(start, pose, gains)
            rows = rest_states(self.guard._vector(start), self.guard._vector(end), curve)
        else:
            end, rows = candidate
        self.guard.diagnostics.update(trajectory_samples=len(rows)-1, trajectory_mode=mode,
                                      trajectory_plan_ms=(time.monotonic()-began)*1000)
        return end, CheckedPath(forecast["parent"], tick, np.ascontiguousarray(rows[:, :, self._order]))
