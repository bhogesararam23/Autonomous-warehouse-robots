"""ROS-independent wiring of the Nav2 controller to the A300's odometry."""

from __future__ import annotations

from typing import Any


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
