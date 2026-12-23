"""Check the wheel-controller startup recovery with a stand-in ros2 command."""

import os
import subprocess
import tempfile
import unittest
from pathlib import Path


HELPER = Path(__file__).resolve().parent / "scripts" / "a300_controller_startup.sh"

# States live in one file per controller. The spawner makes its controllers
# active unless SPAWNER_BROKEN is set, and records how it was called.
FAKE_ROS2 = r"""#!/usr/bin/env bash
if [[ "$1 $2" == "control list_controllers" ]]; then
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


class ControllerStartupTest(unittest.TestCase):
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
                "A300_CONTROLLER_LIMIT_S": str(limit),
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


if __name__ == "__main__":
    unittest.main()
