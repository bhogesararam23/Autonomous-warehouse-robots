"""Wait until a group of lifecycle nodes is active, finishing a stuck startup.

SLAM's launch and Nav2's lifecycle manager start each node with requests and
wait for every reply. On a loaded host a reply can be lost, and they then wait
forever, leaving the rest of the startup undone. This helper finishes it: it
configures the remaining nodes in order, then activates them in order.

It joins the ROS network once and stays connected: on such a host, a new ros2
command for every check can keep missing the nodes.

Usage:
  activate_nodes.py <launch process ID> <limit in seconds> node <node name>
  activate_nodes.py <launch process ID> <limit in seconds> manager <manager name>

"manager" covers every node that a Nav2 lifecycle manager is set to start.
"""

from __future__ import annotations

import os
import sys
import time
from collections.abc import Callable

# How long no node may change state before the startup counts as stuck.
SETTLE_SECONDS = 10.0
STABLE_STATES = {"unconfigured", "inactive", "active"}


def ensure_active(
    get_states: Callable[[], list[str] | None],
    change_state: Callable[[int, str], None],
    launch_alive: Callable[[], bool],
    limit_seconds: float,
    *,
    clock: Callable[[], float] = time.monotonic,
) -> str:
    """Return "active", "stopped", or "timeout".

    ``get_states`` returns None unless every node answered. A node that is busy
    changing state may not answer, so only full answers count as evidence.
    """
    deadline = clock() + limit_seconds
    last_states = None
    unchanged_since = 0.0
    recovering = False
    while clock() < deadline:
        states = get_states()
        if states is not None:
            if all(state == "active" for state in states):
                return "active"
            changed = states != last_states
            if changed or not STABLE_STATES.issuperset(states):
                last_states = states
                unchanged_since = clock()
            # A request that changed nothing was refused; wait before repeating it.
            due = (recovering and changed) or clock() - unchanged_since >= SETTLE_SECONDS
            if due and STABLE_STATES.issuperset(states):
                recovering = True
                if "unconfigured" in states:
                    change_state(states.index("unconfigured"), "configure")
                else:
                    change_state(states.index("inactive"), "activate")
                unchanged_since = clock()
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
    from rcl_interfaces.srv import GetParameters

    launch_pid, limit = int(sys.argv[1]), float(sys.argv[2])
    kind, target = sys.argv[3], sys.argv[4]
    transitions = {
        "configure": Transition.TRANSITION_CONFIGURE,
        "activate": Transition.TRANSITION_ACTIVATE,
    }
    rclpy.init()
    node = rclpy.create_node("activate_nodes", start_parameter_services=False)
    clients = {}
    names = [target] if kind == "node" else []
    last_seen: dict[str, str] = {}

    def call(service_type, service: str, request, timeout: float):
        if service not in clients:
            clients[service] = node.create_client(service_type, service)
        client = clients[service]
        if not client.wait_for_service(timeout_sec=1.0):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            client.remove_pending_request(future)
            return None
        return future.result()

    def get_states() -> list[str] | None:
        time.sleep(0.5)
        if not names:
            response = call(
                GetParameters, f"{target}/get_parameters",
                GetParameters.Request(names=["node_names"]), 5.0,
            )
            if response is None or not response.values:
                return None
            namespace = target.rsplit("/", 1)[0]
            names.extend(f"{namespace}/{name}" for name in response.values[0].string_array_value)
            if not names:
                return None
        states = []
        for name in names:
            response = call(GetState, f"{name}/get_state", GetState.Request(), 5.0)
            if response is None:
                last_seen[name] = "no answer"
                return None
            last_seen[name] = response.current_state.label
            states.append(last_seen[name])
        return states

    def change_state(index: int, transition: str) -> None:
        print(f"WARNING: {names[index]} startup is stuck; sending {transition}", file=sys.stderr)
        request = ChangeState.Request()
        request.transition.id = transitions[transition]
        call(ChangeState, f"{names[index]}/change_state", request, 30.0)

    outcome = ensure_active(get_states, change_state, lambda: _process_alive(launch_pid), limit)
    subject = target if kind == "node" else f"every node of {target}"
    if outcome == "active":
        print(f"Ready: {subject} is active", flush=True)
        return 0
    if outcome == "stopped":
        print(f"Launch stopped before {subject} became active", file=sys.stderr)
    else:
        print(
            f"Timed out waiting for {subject} to become active (last states: {last_seen})",
            file=sys.stderr,
        )
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
