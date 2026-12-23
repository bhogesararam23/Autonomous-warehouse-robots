"""Pace the replans requested from RMF after failed Nav2 goals."""

from __future__ import annotations

INITIAL_RETRY_DELAY_SECONDS = 2.0
MAX_RETRY_DELAY_SECONDS = 30.0


class NavigationRetryBackoff:
    """Double the wait after each consecutive failure, up to a limit.

    Without a wait, a goal that Nav2 rejects at once would make RMF replan in
    a tight loop. Times are steady-clock seconds.
    """

    def __init__(self) -> None:
        self._next_delay = INITIAL_RETRY_DELAY_SECONDS
        self._delay = INITIAL_RETRY_DELAY_SECONDS
        self._retry_at: float | None = None

    def schedule(self, now: float) -> float:
        """Record a failure and return how long to wait before replanning."""
        self._delay = self._next_delay
        self._next_delay = min(2.0 * self._delay, MAX_RETRY_DELAY_SECONDS)
        self._retry_at = now + self._delay
        return self._delay

    def take_due(self, now: float) -> bool:
        """Return whether to replan now.

        RMF ignores a replan request that arrives while it is already planning,
        so keep asking until it stops or replaces the failed command.
        """
        if self._retry_at is None or now < self._retry_at:
            return False
        self._retry_at = now + self._delay
        return True

    def clear(self) -> None:
        """Drop the pending replan but remember the failures so far."""
        self._retry_at = None

    def reset(self) -> None:
        """Forget earlier failures after a goal succeeds."""
        self._retry_at = None
        self._next_delay = INITIAL_RETRY_DELAY_SECONDS
