"""Simulation bridge guards for stale robot telemetry and task intake."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

NANOSECONDS_PER_SECOND = 1_000_000_000
DEFAULT_TRANSFORM_MAX_AGE_SECONDS = 1.0
# The clock was seen to stall for 4 s on a heavily loaded host.
DEFAULT_CLOCK_STALL_LIMIT_SECONDS = 10.0
# TF and /clock arrive on separate topics, so a new transform can be received
# just before the clock tick it belongs to and look slightly future-dated.
CLOCK_SKEW_ALLOWANCE_NS = 100_000_000


class TransformFreshnessMonitor:
    """Check a transform's age in ROS time, and that ROS time is advancing.

    ROS time catches delayed, frozen, or future-stamped transforms at any
    simulation speed. A stopped ROS clock would hide a frozen transform, so a
    steady local clock checks that ROS time still advances. That limit is
    longer because a slow simulation can stall for seconds; nothing in it moves
    while it does.
    """

    def __init__(
        self,
        max_age_seconds: float = DEFAULT_TRANSFORM_MAX_AGE_SECONDS,
        max_clock_stall_seconds: float = DEFAULT_CLOCK_STALL_LIMIT_SECONDS,
    ):
        if not math.isfinite(max_age_seconds) or max_age_seconds <= 0.0:
            raise ValueError("max_age_seconds must be finite and positive")
        self._max_age_ns = int(round(max_age_seconds * NANOSECONDS_PER_SECOND))
        if self._max_age_ns <= 0:
            raise ValueError("max_age_seconds must be at least one nanosecond")
        if not math.isfinite(max_clock_stall_seconds) or max_clock_stall_seconds <= 0.0:
            raise ValueError("max_clock_stall_seconds must be finite and positive")
        self._max_clock_stall_seconds = float(max_clock_stall_seconds)
        self._last_stamp_ns: int | None = None
        self._last_ros_now_ns: int | None = None
        self._last_clock_progress_monotonic: float | None = None
        self.problem: str | None = None

    def observe(
        self,
        transform_stamp_ns: int,
        ros_now_ns: int,
        *,
        monotonic_now: float | None = None,
    ) -> bool:
        """Return whether a transform is fresh and the ROS clock is running.

        A backwards transform timestamp is treated as a time reset and fails
        closed for that sample. A later advancing timestamp can recover.
        ``problem`` then describes the failed check, or is None when fresh.
        """
        if isinstance(transform_stamp_ns, bool) or not isinstance(transform_stamp_ns, int):
            raise ValueError("transform_stamp_ns must be an integer")
        if isinstance(ros_now_ns, bool) or not isinstance(ros_now_ns, int):
            raise ValueError("ros_now_ns must be an integer")
        wall_now = time.monotonic() if monotonic_now is None else monotonic_now
        if not math.isfinite(wall_now):
            raise ValueError("monotonic_now must be finite")

        if transform_stamp_ns <= 0 or ros_now_ns <= 0:
            self.problem = "transform or ROS clock has no time yet"
            return False

        if ros_now_ns != self._last_ros_now_ns:
            self._last_ros_now_ns = ros_now_ns
            self._last_clock_progress_monotonic = wall_now

        previous_stamp_ns = self._last_stamp_ns
        self._last_stamp_ns = transform_stamp_ns
        if previous_stamp_ns is not None and transform_stamp_ns < previous_stamp_ns:
            self.problem = "transform time went backwards"
            return False

        assert self._last_clock_progress_monotonic is not None
        ros_age_ns = ros_now_ns - transform_stamp_ns
        clock_stall = wall_now - self._last_clock_progress_monotonic
        if ros_age_ns < -CLOCK_SKEW_ALLOWANCE_NS:
            self.problem = f"transform is {-ros_age_ns / 1e9:.3f} s in the future"
        elif ros_age_ns > self._max_age_ns:
            self.problem = f"transform is {ros_age_ns / 1e9:.3f} s old"
        elif not 0.0 <= clock_stall <= self._max_clock_stall_seconds:
            self.problem = f"ROS clock has not advanced for {clock_stall:.1f} s"
        else:
            self.problem = None
        return self.problem is None


class RMFUpdateHandleNotReady(RuntimeError):
    """The EasyFullControl worker has not attached its RobotUpdateHandle yet."""


@dataclass(frozen=True)
class TaskAcceptancePolicy:
    """RMF's existing task-intake policy before a telemetry fault."""

    accept_dispatched_tasks: bool
    accept_direct_tasks: bool


class RMFRobotAvailabilityGate:
    """Temporarily block new RMF tasks while required robot health is missing.

    The gate preserves the robot's last observed intake policy, changes only the
    dispatched/direct task acceptance flags, and restores that policy after
    telemetry and action-server readiness recover. It does not cancel or stop an
    already-running robot action.
    """

    def __init__(self, easy_update_handle: object) -> None:
        self._robot_update_handle = easy_update_handle.more()
        if self._robot_update_handle is None:
            raise RMFUpdateHandleNotReady(
                "RMF has not initialized the underlying RobotUpdateHandle yet"
            )
        self._baseline = self._read_policy()
        self._available = True

    @property
    def available(self) -> bool:
        return self._available

    def refresh_baseline(self) -> None:
        """Track policy changes made while telemetry is healthy."""
        if self._available:
            self._baseline = self._read_policy()

    def mark_unavailable(self) -> bool:
        """Stop accepting new direct/dispatched tasks; return on transitions."""
        if not self._available:
            return False
        self._write_policy(TaskAcceptancePolicy(False, False))
        self._available = False
        return True

    def mark_available(self) -> bool:
        """Restore the last healthy task-intake policy; return on transitions."""
        if self._available:
            return False
        self._write_policy(self._baseline)
        self._available = True
        return True

    def _read_policy(self) -> TaskAcceptancePolicy:
        commission = self._robot_update_handle.commission()
        return TaskAcceptancePolicy(
            accept_dispatched_tasks=bool(commission.accept_dispatched_tasks),
            accept_direct_tasks=bool(commission.accept_direct_tasks),
        )

    def _write_policy(self, policy: TaskAcceptancePolicy) -> None:
        commission = self._robot_update_handle.commission()
        commission.accept_dispatched_tasks = policy.accept_dispatched_tasks
        commission.accept_direct_tasks = policy.accept_direct_tasks
        self._robot_update_handle.set_commission(commission)
