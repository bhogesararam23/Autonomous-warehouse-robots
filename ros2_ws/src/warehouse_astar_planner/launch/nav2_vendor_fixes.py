"""ROS-independent corrections to Clearpath's A300 Nav2 parameters."""

from __future__ import annotations

from typing import Any


ACTION_ACKNOWLEDGE_TIMEOUT_MS = 1000


def connect_controller_odometry(params: dict[str, Any]) -> str:
    """Give controller_server the odometry topic that bt_navigator already uses.

    Clearpath's A300 file sets odom_topic for bt_navigator but not for
    controller_server, whose "odom" default has no publisher on this robot. The
    controller then reads zero speed forever, so MPPI plans every cycle from
    standstill and crawls at one acceleration step (about 0.15 m/s).
    """
    controller = params.get("controller_server", {}).get("ros__parameters")
    if not isinstance(controller, dict):
        raise ValueError("Nav2 controller_server parameters are missing")
    if controller.get("odom_topic"):
        return controller["odom_topic"]

    topic = params.get("bt_navigator", {}).get("ros__parameters", {}).get("odom_topic")
    if not isinstance(topic, str) or not topic:
        raise ValueError("Clearpath A300 Nav2 bt_navigator odom_topic is missing")
    controller["odom_topic"] = topic
    return topic


def extend_action_acknowledge_timeout(params: dict[str, Any]) -> None:
    """Give Nav2's servers time to acknowledge requests on a busy computer.

    Clearpath allows 20 ms of real time. One late reply from the planner aborts
    the whole navigation goal, although the planner itself is healthy.
    """
    navigator = params.get("bt_navigator", {}).get("ros__parameters", {})
    timeout = navigator.get("default_server_timeout")
    if not isinstance(timeout, int) or timeout <= 0:
        raise ValueError("Clearpath A300 Nav2 default_server_timeout is missing")
    navigator["default_server_timeout"] = max(timeout, ACTION_ACKNOWLEDGE_TIMEOUT_MS)
