# Copyright (c) 2026, MoveIt Contributors
# SPDX-License-Identifier: BSD-3-Clause

import os
from pathlib import Path
import signal
import subprocess
import time
import sys
import tempfile
import unittest
from unittest.mock import patch

from run_move_action_test import isolated_environment, run


class TestLauncher(unittest.TestCase):
    def assertProcessTerminated(self, pid, timeout=5):
        self.assertGreater(pid, 1)
        status = Path(f"/proc/{pid}/stat")
        deadline = time.monotonic() + timeout
        while True:
            try:
                # comm is parenthesized and may itself contain spaces.
                state = status.read_text().rsplit(")", 1)[1].split()[0]
            except FileNotFoundError:
                return
            if state == "Z":
                # A killed orphan may await reaping by the container's init.
                return
            if time.monotonic() >= deadline:
                self.fail(f"Process {pid} did not terminate; last state: {state}")
            time.sleep(0.01)

    def test_termination_waits_for_zombie(self):
        with patch.object(
            Path, "read_text", side_effect=["123 (worker) R 1", "123 (worker) Z 1"]
        ) as read, patch("time.sleep"):
            self.assertProcessTerminated(123)
            self.assertEqual(read.call_count, 2)

    def test_termination_handles_disappearance_during_read(self):
        with patch.object(Path, "read_text", side_effect=FileNotFoundError):
            self.assertProcessTerminated(123)

    def test_termination_rejects_running_process(self):
        with patch.object(Path, "read_text", return_value="123 (worker) R 1"):
            with self.assertRaisesRegex(AssertionError, "did not terminate"):
                self.assertProcessTerminated(123, timeout=0)

    def test_success(self):
        self.assertEqual(run([sys.executable, "-c", "pass"], 5), 0)

    def test_nonzero_exit(self):
        self.assertEqual(run([sys.executable, "-c", "raise SystemExit(7)"], 5), 7)

    def test_signal(self):
        command = "import os, signal; os.kill(os.getpid(), signal.SIGTERM)"
        self.assertEqual(run([sys.executable, "-c", command], 5), 128 + signal.SIGTERM)

    def test_reserved_domains_exclude_inherited_and_each_other(self):
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "1"}):
            with isolated_environment() as first, isolated_environment() as second:
                self.assertNotEqual(first["ROS_DOMAIN_ID"], "1")
                self.assertNotEqual(second["ROS_DOMAIN_ID"], "1")
                self.assertNotEqual(first["ROS_DOMAIN_ID"], second["ROS_DOMAIN_ID"])

    @unittest.skipUnless(sys.platform.startswith("linux"), "Checks Linux process state")
    def test_interrupt_cleans_up_child(self):
        with tempfile.TemporaryDirectory() as directory:
            pid_file = Path(directory) / "worker.pid"
            command = (
                "import os, pathlib, sys, time; "
                "p = pathlib.Path(sys.argv[1]); tmp = p.with_suffix('.tmp'); "
                "tmp.write_text(str(os.getpid())); os.replace(tmp, p); time.sleep(30)"
            )
            runner = Path(__file__).with_name("run_move_action_test.py")
            process = subprocess.Popen(
                [
                    sys.executable,
                    str(runner),
                    "--timeout",
                    "10",
                    sys.executable,
                    "-c",
                    command,
                    str(pid_file),
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            try:
                deadline = time.monotonic() + 5
                while not pid_file.exists() and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertTrue(pid_file.exists())
                worker_pid = int(pid_file.read_text())
                self.assertGreater(worker_pid, 1)
                process.send_signal(signal.SIGTERM)
                output, error = process.communicate(timeout=5)
                self.assertNotEqual(process.returncode, 0, output)
                self.assertIn("SIGTERM", error)
                self.assertProcessTerminated(worker_pid)
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.communicate(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.communicate()

    @unittest.skipUnless(sys.platform.startswith("linux"), "Checks Linux process state")
    def test_timeout_kills_process_group(self):
        with tempfile.TemporaryDirectory() as directory:
            pid_file = Path(directory) / "descendant.pid"
            command = (
                "import os, pathlib, subprocess, sys; "
                "p = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)']); "
                "dest = pathlib.Path(sys.argv[1]); tmp = dest.with_suffix('.tmp'); "
                "tmp.write_text(str(p.pid)); os.replace(tmp, dest); p.wait()"
            )
            self.assertEqual(
                run([sys.executable, "-c", command, str(pid_file)], 1), 124
            )
            descendant = int(pid_file.read_text())
            self.assertProcessTerminated(descendant)


if __name__ == "__main__":
    unittest.main()
