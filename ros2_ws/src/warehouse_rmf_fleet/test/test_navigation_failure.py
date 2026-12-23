"""Check how the RMF bridge reports Nav2 outcomes, without a running ROS graph."""

import math
import sys
import threading
import unittest
from types import SimpleNamespace
from unittest import mock

try:
    from warehouse_rmf_fleet import fleet_adapter
except ImportError:  # No ROS here: stub only the modules the adapter imports.
    _stubs = {
        name: mock.MagicMock()
        for name in (
            "numpy", "rclpy", "rclpy.action", "rclpy.clock", "rclpy.clock_type",
            "rclpy.executors", "rclpy.node", "rclpy.parameter", "rclpy.qos",
            "rclpy.time", "rmf_adapter", "rmf_adapter.easy_full_control", "yaml",
            "action_msgs", "action_msgs.msg", "nav2_msgs", "nav2_msgs.action",
            "std_msgs", "std_msgs.msg", "tf2_ros",
        )
    }
    _stubs["rclpy.node"].Node = type("Node", (), {})
    _stubs["action_msgs.msg"].GoalStatus = SimpleNamespace(STATUS_SUCCEEDED=4)
    _stubs["tf2_ros"].TransformException = type("TransformException", (Exception,), {})
    with mock.patch.dict(sys.modules, _stubs):
        from warehouse_rmf_fleet import fleet_adapter

try:
    from builtin_interfaces.msg import Time as TimeMessage
except ImportError:
    TimeMessage = mock.MagicMock

SUCCEEDED, CANCELED, ABORTED = 4, 5, 6


class Future:
    """An action future whose result the test supplies."""

    def __init__(self):
        self._callback = None
        self._value = None

    def add_done_callback(self, callback):
        self._callback = callback

    def result(self):
        if isinstance(self._value, Exception):
            raise self._value
        return self._value

    def complete(self, value):
        self._value = value
        self._callback(self)


class GoalHandle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.result_future = Future()
        self.cancel_calls = 0

    def get_result_async(self):
        return self.result_future

    def cancel_goal_async(self):
        self.cancel_calls += 1


class ActionServer:
    def __init__(self):
        self.ready = True
        self.submit_error = None
        self.requests = []

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        del goal
        if self.submit_error is not None:
            raise self.submit_error
        self.requests.append(Future())
        return self.requests[-1]


class Execution:
    def __init__(self):
        self.identifier = SimpleNamespace(is_same=lambda other: other is self.identifier)
        self.finished_calls = 0

    def finished(self):
        self.finished_calls += 1


class UpdateHandle:
    """Record the adapter's calls to RMF in order."""

    def __init__(self):
        self.calls = []

    def more(self):
        return self

    def update(self, state, activity):
        del state
        self.calls.append(("update", activity))

    def replan(self):
        self.calls.append(("replan",))

    def log_error(self, text):
        self.calls.append(("log_error", text))

    @property
    def replans(self):
        return self.calls.count(("replan",))


class NavigationFailureTest(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        clock = mock.patch.object(fleet_adapter.time, "monotonic", lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)

        bridge = object.__new__(fleet_adapter.RobotNav2Bridge)
        self.bridge = bridge
        self.server = ActionServer()
        self.rmf = UpdateHandle()
        self.pose = ((0.0, 0.0, 0.0), 1)
        bridge.robot_name = "a300_00000"
        bridge.namespace = "a300_00000"
        bridge.map_name = "L1"
        bridge.map_frame = "map"
        bridge.map_origin = (0.0, 0.0, 0.0)
        bridge._lock = threading.RLock()
        bridge._generation = 0
        bridge._execution = None
        bridge._goal_handle = None
        bridge._action_client = self.server
        bridge._update_handle = self.rmf
        bridge._availability_gate = mock.MagicMock(available=True)
        bridge._tf_freshness = SimpleNamespace(observe=lambda *a, **k: True)
        bridge._test_faults_enabled = False
        bridge._test_force_stale_tf = False
        bridge._test_force_nav2_unavailable = False
        bridge._last_pose_warning = 0.0
        bridge._last_action_warning = 0.0
        bridge._local_pose = lambda: self.pose
        bridge._rmf_state = lambda pose: pose
        bridge._publish_intake_availability = lambda available: None
        bridge.get_logger = lambda: mock.MagicMock()
        now = SimpleNamespace(nanoseconds=1, to_msg=TimeMessage)
        bridge.get_clock = lambda: SimpleNamespace(now=lambda: now)
        bridge._navigation_retry = fleet_adapter.NavigationRetryBackoff()

    def navigate(self, map_name="L1"):
        execution = Execution()
        destination = SimpleNamespace(
            map=map_name,
            position=(1.0, 0.0, math.pi / 2),
            name="goal_west",
            speed_limit=None,
        )
        self.bridge.navigate(destination, execution)
        return execution

    def accept_goal(self):
        handle = GoalHandle()
        self.server.requests[-1].complete(handle)
        return handle

    def end_goal(self, status):
        self.accept_goal().result_future.complete(SimpleNamespace(status=status))

    def tick_after(self, seconds):
        self.now += seconds
        self.bridge._tick()

    def assert_failure_reported(self, execution):
        self.assertEqual(execution.finished_calls, 0, "a failure was reported as finished")
        self.tick_after(60.0)
        self.assertEqual(execution.finished_calls, 0)
        self.assertEqual(self.rmf.replans, 1)

    def test_successful_goal_finishes_without_a_replan(self):
        execution = self.navigate()
        self.end_goal(SUCCEEDED)
        self.tick_after(60.0)
        self.assertEqual(execution.finished_calls, 1)
        self.assertEqual(self.rmf.replans, 0)

    def test_aborted_goal_replans(self):
        execution = self.navigate()
        self.end_goal(ABORTED)
        self.assert_failure_reported(execution)

    def test_goal_canceled_outside_rmf_replans(self):
        execution = self.navigate()
        self.end_goal(CANCELED)
        self.assert_failure_reported(execution)

    def test_rejected_goal_replans(self):
        execution = self.navigate()
        self.server.requests[-1].complete(GoalHandle(accepted=False))
        self.assert_failure_reported(execution)

    def test_failed_goal_request_replans(self):
        execution = self.navigate()
        self.server.requests[-1].complete(RuntimeError("request lost"))
        self.assert_failure_reported(execution)

    def test_failed_result_request_replans(self):
        execution = self.navigate()
        self.accept_goal().result_future.complete(RuntimeError("result lost"))
        self.assert_failure_reported(execution)

    def test_submission_error_replans(self):
        self.server.submit_error = RuntimeError("cannot send")
        self.assert_failure_reported(self.navigate())

    def test_unknown_map_replans(self):
        execution = self.navigate(map_name="L2")
        self.assertEqual(self.server.requests, [])
        self.assert_failure_reported(execution)

    def test_unavailable_nav2_replans_only_once_it_recovers(self):
        self.server.ready = False
        execution = self.navigate()
        self.tick_after(60.0)
        self.assertEqual(execution.finished_calls, 0)
        self.assertEqual(self.rmf.replans, 0)
        self.server.ready = True
        self.tick_after(0.2)
        self.assertEqual(self.rmf.replans, 1)

    def test_replan_waits_for_a_fresh_pose_and_follows_its_update(self):
        execution = self.navigate()
        self.end_goal(ABORTED)
        pose, self.pose = self.pose, None
        self.tick_after(60.0)
        self.assertEqual(self.rmf.replans, 0)
        self.pose = pose
        self.tick_after(0.2)
        self.assertEqual(
            self.rmf.calls[-2:], [("update", execution.identifier), ("replan",)]
        )

    def test_failure_is_logged_to_rmf(self):
        self.navigate()
        self.end_goal(ABORTED)
        errors = [call[1] for call in self.rmf.calls if call[0] == "log_error"]
        self.assertEqual(len(errors), 1)
        self.assertIn("status 6", errors[0])

    def test_stop_from_rmf_drops_the_pending_replan(self):
        execution = self.navigate()
        self.end_goal(ABORTED)
        self.bridge.stop(execution.identifier)
        self.tick_after(60.0)
        self.assertEqual(self.rmf.replans, 0)

    def test_new_command_drops_the_pending_replan(self):
        self.navigate()
        self.end_goal(ABORTED)
        self.navigate()
        self.tick_after(60.0)
        self.assertEqual(self.rmf.replans, 0)

    def test_late_result_of_a_replaced_goal_is_ignored(self):
        self.navigate()
        first_goal = self.accept_goal()
        second = self.navigate()
        self.assertEqual(first_goal.cancel_calls, 1)
        first_goal.result_future.complete(SimpleNamespace(status=CANCELED))
        self.tick_after(60.0)
        self.assertEqual(self.rmf.replans, 0)
        self.assertEqual(second.finished_calls, 0)

    def fail_and_measure_delay(self):
        execution = self.navigate()
        self.end_goal(ABORTED)
        before, waited = self.rmf.replans, 0
        while self.rmf.replans == before:
            self.assertLess(waited, 120, "no replan was requested")
            self.tick_after(1.0)
            waited += 1
        self.bridge.stop(execution.identifier)  # RMF stops the command to replan.
        return waited

    def test_repeated_failures_back_off_until_a_success(self):
        delays = [self.fail_and_measure_delay() for _ in range(6)]
        self.assertEqual(delays, [2, 4, 8, 16, 30, 30])
        self.navigate()
        self.end_goal(SUCCEEDED)
        self.assertEqual(self.fail_and_measure_delay(), 2)


if __name__ == "__main__":
    unittest.main()
