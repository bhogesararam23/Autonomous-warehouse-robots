"""Wait until a SLAM node is active, activating it if its launch did not.

Clearpath's launch activates SLAM only after it receives the reply to its
"configure" request. On a loaded host that reply can be lost, which leaves SLAM
inactive and its map unpublished. This helper joins the ROS network once and
stays connected: on such a host, a new ros2 command for every check can keep
missing the node.

Usage: activate_slam.py <node name> <launch process ID> <limit in seconds>
"""

from __future__ import annotations

import os
import sys
import time
from collections.abc import Callable

# Give Clearpath's own launch this long to activate a configured SLAM node.
SETTLE_SECONDS = 10.0


def ensure_active(
    get_state: Callable[[], str | None],
    activate: Callable[[], None],
    launch_alive: Callable[[], bool],
    limit_seconds: float,
    *,
    clock: Callable[[], float] = time.monotonic,
) -> str:
    """Return "active", "stopped", or "timeout". A state of None is no answer."""
    deadline = clock() + limit_seconds
    inactive_since = None
    while clock() < deadline:
        state = get_state()
        if state == "active":
            return "active"
        if state == "inactive":
            if inactive_since is None:
                inactive_since = clock()
            elif clock() - inactive_since >= SETTLE_SECONDS:
                activate()
                inactive_since = None
        elif state is not None:
            inactive_since = None
        if not launch_alive():
            return "stopped"
    return "timeout"


def _process_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def main() -> int:
    import rclpy
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState, GetState

    target, launch_pid, limit = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
    rclpy.init()
    node = rclpy.create_node("activate_slam", start_parameter_services=False)
    state_client = node.create_client(GetState, f"{target}/get_state")
    change_client = node.create_client(ChangeState, f"{target}/change_state")
    last_state = "no answer"

    def call(client, request, timeout: float):
        if not client.wait_for_service(timeout_sec=1.0):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            client.remove_pending_request(future)
            return None
        return future.result()

    def get_state() -> str | None:
        nonlocal last_state
        response = call(state_client, GetState.Request(), 5.0)
        time.sleep(0.5)
        if response is None:
            return None
        last_state = response.current_state.label
        return last_state

    def activate() -> None:
        print(f"WARNING: {target} stayed inactive after startup; activating it", file=sys.stderr)
        request = ChangeState.Request()
        request.transition.id = Transition.TRANSITION_ACTIVATE
        call(change_client, request, 20.0)

    outcome = ensure_active(get_state, activate, lambda: _process_alive(launch_pid), limit)
    if outcome == "active":
        print(f"Ready: {target} is active", flush=True)
        return 0
    if outcome == "stopped":
        print(f"Launch stopped before {target} became active", file=sys.stderr)
    else:
        print(
            f"Timed out waiting for {target} to become active (last state: {last_state})",
            file=sys.stderr,
        )
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
