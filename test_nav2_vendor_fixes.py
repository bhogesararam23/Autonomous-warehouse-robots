import sys
import unittest
from pathlib import Path


LAUNCH_DIR = (
    Path(__file__).resolve().parent
    / "ros2_ws"
    / "src"
    / "warehouse_astar_planner"
    / "launch"
)
sys.path.insert(0, str(LAUNCH_DIR))

from nav2_vendor_fixes import (
    ACTION_ACKNOWLEDGE_TIMEOUT_MS,
    connect_controller_odometry,
    extend_action_acknowledge_timeout,
)


class ControllerOdometryTest(unittest.TestCase):
    @staticmethod
    def vendor_parameters():
        return {
            "bt_navigator": {
                "ros__parameters": {"odom_topic": "platform/odom/filtered"}
            },
            "controller_server": {"ros__parameters": {"controller_frequency": 20.0}},
        }

    def test_controller_uses_the_navigators_odometry_topic(self):
        params = self.vendor_parameters()
        self.assertEqual(connect_controller_odometry(params), "platform/odom/filtered")
        self.assertEqual(
            params["controller_server"]["ros__parameters"],
            {"controller_frequency": 20.0, "odom_topic": "platform/odom/filtered"},
        )

    def test_explicit_controller_topic_is_kept(self):
        params = self.vendor_parameters()
        params["controller_server"]["ros__parameters"]["odom_topic"] = "vendor/odom"
        self.assertEqual(connect_controller_odometry(params), "vendor/odom")
        self.assertEqual(
            params["controller_server"]["ros__parameters"]["odom_topic"], "vendor/odom"
        )

    def test_missing_navigator_topic_is_rejected(self):
        for topic in (None, "", 3):
            with self.subTest(topic=topic):
                params = self.vendor_parameters()
                params["bt_navigator"]["ros__parameters"]["odom_topic"] = topic
                with self.assertRaisesRegex(ValueError, "bt_navigator odom_topic"):
                    connect_controller_odometry(params)

    def test_missing_controller_parameters_are_rejected(self):
        params = self.vendor_parameters()
        del params["controller_server"]
        with self.assertRaisesRegex(ValueError, "controller_server"):
            connect_controller_odometry(params)


class ActionAcknowledgeTimeoutTest(unittest.TestCase):
    @staticmethod
    def parameters(timeout):
        return {"bt_navigator": {"ros__parameters": {"default_server_timeout": timeout}}}

    def test_short_vendor_timeout_is_extended(self):
        params = self.parameters(20)
        extend_action_acknowledge_timeout(params)
        self.assertEqual(
            params["bt_navigator"]["ros__parameters"]["default_server_timeout"],
            ACTION_ACKNOWLEDGE_TIMEOUT_MS,
        )
        self.assertGreaterEqual(ACTION_ACKNOWLEDGE_TIMEOUT_MS, 1000)

    def test_longer_vendor_timeout_is_kept(self):
        params = self.parameters(5000)
        extend_action_acknowledge_timeout(params)
        self.assertEqual(
            params["bt_navigator"]["ros__parameters"]["default_server_timeout"], 5000
        )

    def test_missing_vendor_timeout_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "default_server_timeout"):
            extend_action_acknowledge_timeout({"bt_navigator": {"ros__parameters": {}}})


if __name__ == "__main__":
    unittest.main()
