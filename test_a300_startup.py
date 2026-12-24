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

from activate_nodes import ensure_active  # noqa: E402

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


class FakeNodes:
    """Stand-in lifecycle nodes on a clock that advances one second per check.

    Each reply lists the state of every node, or is None when one did not answer.
    """

    def __init__(self, replies, responds=True):
        self.replies = list(replies)
        self.responds = responds
        self.changes = []
        self.now = 0.0

    def get_states(self):
        self.now += 1.0
        return self.replies.pop(0) if len(self.replies) > 1 else self.replies[0]

    def change_state(self, index, transition):
        self.changes.append((index, transition))
        if self.responds:
            states = list(self.replies[-1])
            states[index] = {"configure": "inactive", "activate": "active"}[transition]
            self.replies = [states]

    def run(self, limit=180.0, alive=lambda: True):
        return ensure_active(
            self.get_states, self.change_state, alive, limit, clock=lambda: self.now
        )


class NodeStartupTest(unittest.TestCase):
    def test_active_node_is_left_alone(self):
        nodes = FakeNodes([["active"]])
        self.assertEqual(nodes.run(), "active")
        self.assertEqual(nodes.changes, [])

    def test_node_gets_time_to_finish_its_own_startup(self):
        nodes = FakeNodes([None, ["unconfigured"], ["inactive"], ["inactive"], ["active"]])
        self.assertEqual(nodes.run(), "active")
        self.assertEqual(nodes.changes, [])

    def test_node_stuck_inactive_is_activated(self):
        nodes = FakeNodes([["inactive"]])
        self.assertEqual(nodes.run(), "active")
        self.assertEqual(nodes.changes, [(0, "activate")])

    def test_lost_replies_do_not_hide_a_stuck_node(self):
        nodes = FakeNodes([["inactive"]] + [None, None, None, ["inactive"]] * 10)
        self.assertEqual(nodes.run(), "active")
        self.assertEqual(nodes.changes, [(0, "activate")])

    def test_node_that_never_activates_fails_the_run(self):
        nodes = FakeNodes([["inactive"]], responds=False)
        self.assertEqual(nodes.run(limit=60.0), "timeout")
        self.assertGreater(len(nodes.changes), 1)

    def test_stopped_launch_fails_at_once(self):
        nodes = FakeNodes([None])
        self.assertEqual(nodes.run(alive=lambda: False), "stopped")
        self.assertLess(nodes.now, 3)

    def test_lost_configure_reply_finishes_the_whole_group_in_order(self):
        # Seen live: Nav2 waited forever after its first node was configured.
        nodes = FakeNodes([["inactive", "unconfigured", "unconfigured"]])
        self.assertEqual(nodes.run(limit=30.0), "active")
        self.assertEqual(
            nodes.changes,
            [(1, "configure"), (2, "configure"), (0, "activate"), (1, "activate"), (2, "activate")],
        )

    def test_refused_request_is_not_repeated_on_every_check(self):
        nodes = FakeNodes([["inactive", "unconfigured"]], responds=False)
        self.assertEqual(nodes.run(limit=60.0), "timeout")
        self.assertGreater(len(nodes.changes), 1)
        self.assertLessEqual(len(nodes.changes), 6)

    def test_slow_group_that_keeps_progressing_is_left_alone(self):
        steps = [["unconfigured", "unconfigured"], ["inactive", "unconfigured"],
                 ["inactive", "inactive"], ["active", "inactive"]]
        nodes = FakeNodes([step for step in steps for _ in range(8)] + [["active", "active"]])
        self.assertEqual(nodes.run(), "active")
        self.assertEqual(nodes.changes, [])

    def test_long_transition_is_not_interrupted(self):
        # A busy node does not answer, or reports the transition it is in.
        nodes = FakeNodes(
            [["inactive"]] + [None] * 30 + [["activating"]] * 30 + [["active"]]
        )
        self.assertEqual(nodes.run(), "active")
        self.assertEqual(nodes.changes, [])

    def test_both_runners_recover_slam_and_nav2(self):
        for name in ("test_husky_nav2_e2e.sh", "test_husky_rmf_fleet.sh"):
            text = (HELPER.parent / name).read_text()
            self.assertIn("ensure_slam_active a300_00000", text)
            self.assertIn("ensure_nav2_active a300_00000", text)
        self.assertIn("ensure_nav2_active a300_00001", text)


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
