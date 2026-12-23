"""Check the A300 startup recovery with a stand-in ros2 command."""

import os
import re
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path


HELPER = Path(__file__).resolve().parent / "scripts" / "a300_startup.sh"
sys.path.insert(0, str(HELPER.parent))

from activate_slam import ensure_active  # noqa: E402

# States live in one file per controller. The spawner makes its controllers
# active unless SPAWNER_BROKEN is set, and records how it was called.
FAKE_ROS2 = r"""#!/usr/bin/env bash
if [[ "$1 $2" == "control list_controllers" ]]; then
  if [[ -e "$FAKE_DIR/states/hang_once" ]]; then
    rm "$FAKE_DIR/states/hang_once"
    trap '' TERM
    /bin/sleep 60 >/dev/null 2>&1 &
    while kill -0 $! 2>/dev/null; do wait; done
  fi
  for file in "$FAKE_DIR"/states/*; do
    [[ -e "$file" ]] && printf '\033[92m%s\033[0m some/Type  %s\n' "$(basename "$file")" "$(cat "$file")"
  done
elif [[ "$1 $2 $3" == "run controller_manager spawner" ]]; then
  echo "$*" >>"$FAKE_DIR/spawner_calls"
  [[ -n "${SPAWNER_BROKEN:-}" ]] && exit 1
  for argument in "$@"; do
    case "$argument" in
      joint_state_broadcaster|platform_velocity_controller)
        echo active >"$FAKE_DIR/states/$argument" ;;
    esac
  done
fi
"""


class StartupHelperCase(unittest.TestCase):
    def run_helper(self, states, broken=False, limit=30):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "states").mkdir()
            (root / "bin").mkdir()
            for name, state in states.items():
                (root / "states" / name).write_text(state)
            fake = root / "bin" / "ros2"
            fake.write_text(FAKE_ROS2)
            fake.chmod(0o755)
            sleep = root / "bin" / "sleep"
            sleep.write_text("#!/bin/sh\nexec /bin/sleep 0.01\n")
            sleep.chmod(0o755)
            environment = {
                **os.environ,
                "PATH": f"{root / 'bin'}:{os.environ['PATH']}",
                "FAKE_DIR": directory,
                "A300_STARTUP_LIMIT_S": str(limit),
            }
            if broken:
                environment["SPAWNER_BROKEN"] = "1"
            result = subprocess.run(
                ["bash", "-c", f"set -eo pipefail; source '{HELPER}'; "
                 "ensure_controllers_active a300_00000 $$"],
                env=environment, capture_output=True, text=True, timeout=60,
            )
            calls = root / "spawner_calls"
            return result, calls.read_text().splitlines() if calls.exists() else []


class ControllerStartupTest(StartupHelperCase):
    def test_active_controllers_are_left_alone(self):
        result, calls = self.run_helper(
            {"joint_state_broadcaster": "active", "platform_velocity_controller": "active"}
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls, [])

    def test_only_unfinished_controllers_are_started(self):
        result, calls = self.run_helper({"joint_state_broadcaster": "active"})
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(len(calls), 1)
        self.assertIn("platform_velocity_controller", calls[0])
        self.assertNotIn("joint_state_broadcaster", calls[0])
        self.assertIn("__ns:=/a300_00000", calls[0])

    def test_inactive_and_missing_controllers_are_both_started(self):
        result, calls = self.run_helper({"joint_state_broadcaster": "inactive"})
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("joint_state_broadcaster platform_velocity_controller", calls[0])

    def test_controllers_that_never_start_fail_the_run(self):
        result, _ = self.run_helper({}, broken=True, limit=2)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Timed out", result.stderr)


class FakeSlam:
    """Stand-in SLAM node on a clock that advances one second per check."""

    def __init__(self, replies, activates=True):
        self.replies = list(replies)
        self.activates = activates
        self.activations = 0
        self.now = 0.0

    def get_state(self):
        self.now += 1.0
        return self.replies.pop(0) if len(self.replies) > 1 else self.replies[0]

    def activate(self):
        self.activations += 1
        if self.activates:
            self.replies = ["active"]

    def run(self, limit=180.0, alive=lambda: True):
        return ensure_active(
            self.get_state, self.activate, alive, limit, clock=lambda: self.now
        )


class SlamStartupTest(unittest.TestCase):
    def test_active_slam_is_left_alone(self):
        slam = FakeSlam(["active"])
        self.assertEqual(slam.run(), "active")
        self.assertEqual(slam.activations, 0)

    def test_slam_gets_time_to_finish_its_own_startup(self):
        slam = FakeSlam([None, "unconfigured", "inactive", "inactive", "active"])
        self.assertEqual(slam.run(), "active")
        self.assertEqual(slam.activations, 0)

    def test_slam_stuck_inactive_is_activated(self):
        slam = FakeSlam(["inactive"])
        self.assertEqual(slam.run(), "active")
        self.assertEqual(slam.activations, 1)

    def test_lost_replies_do_not_hide_a_stuck_slam(self):
        slam = FakeSlam(["inactive"] + [None, None, None, "inactive"] * 10)
        self.assertEqual(slam.run(), "active")
        self.assertEqual(slam.activations, 1)

    def test_slam_that_never_activates_fails_the_run(self):
        slam = FakeSlam(["inactive"], activates=False)
        self.assertEqual(slam.run(limit=60.0), "timeout")
        self.assertGreater(slam.activations, 1)

    def test_stopped_launch_fails_at_once(self):
        slam = FakeSlam([None])
        self.assertEqual(slam.run(alive=lambda: False), "stopped")
        self.assertLess(slam.now, 3)

    def test_both_runners_recover_slam(self):
        for name in ("test_husky_nav2_e2e.sh", "test_husky_rmf_fleet.sh"):
            self.assertIn("ensure_slam_active a300_00000", (HELPER.parent / name).read_text())


class StuckCommandTest(StartupHelperCase):
    """A ros2 command waiting for a lost reply can ignore the stop signal."""

    def test_stuck_command_is_killed_and_retried(self):
        started = time.monotonic()
        result, _ = self.run_helper(
            {
                "joint_state_broadcaster": "active",
                "platform_velocity_controller": "active",
                "hang_once": "",
            }
        )
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertLess(time.monotonic() - started, 40)

    def test_every_time_limit_has_a_forced_stop(self):
        for name in ("a300_startup.sh", "test_husky_nav2_e2e.sh", "test_husky_rmf_fleet.sh"):
            text = (HELPER.parent / name).read_text()
            limits = re.findall(r"\btimeout (?:-\S+ \S+ )*\d+s? ros2.*", text)
            self.assertTrue(limits, name)
            for command in limits:
                self.assertRegex(command, r"^timeout -k \d+s ", name)


if __name__ == "__main__":
    unittest.main()
