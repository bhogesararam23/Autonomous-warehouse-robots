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

from nav2_odometry_profile import connect_controller_odometry


class Nav2OdometryProfileTest(unittest.TestCase):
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


if __name__ == "__main__":
    unittest.main()
