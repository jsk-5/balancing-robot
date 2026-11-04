import importlib.util
import io
import os
from pathlib import Path
import select
import subprocess
import sys
import tempfile
import threading
import unittest

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "robot_monitor.py"
spec = importlib.util.spec_from_file_location("robot_monitor", SCRIPT)
robot_monitor = importlib.util.module_from_spec(spec)
spec.loader.exec_module(robot_monitor)


class RecorderTests(unittest.TestCase):
    def test_measurements_saved_without_display_and_partial_lines_preserved(self):
        log = io.StringIO()
        shown = []
        recorder = robot_monitor.Recorder(log, shown.append)
        recorder.receive(b"ms,state,tilt_deg\r\n10,armed,")
        recorder.receive(b"1.5\r\n# DISARMED: fallen\n")
        self.assertEqual(shown, ["# DISARMED: fallen"])
        self.assertIn("ms,state,tilt_deg\n10,armed,1.5\n", log.getvalue())
        self.assertEqual(recorder.measurements, 1)
        recorder.receive(b"# partial")
        recorder.finish()
        self.assertIn("# partial\n", log.getvalue())
        self.assertIn("Final serial line was incomplete", log.getvalue())

    def test_command_validation_and_recording(self):
        class Connection:
            def write(self, data):
                self.data = data
                return len(data)

        connection = Connection()
        log = io.StringIO()
        recorder = robot_monitor.Recorder(log)
        robot_monitor.send_command(connection, recorder, "kp 2500")
        self.assertEqual(connection.data, b"kp 2500\n")
        self.assertIn("> kp 2500", log.getvalue())
        for command in ("arm\nstop", "x" * 80, "", "é"):
            with self.assertRaises(ValueError):
                robot_monitor.send_command(connection, recorder, command)

    def test_existing_log_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "session.log"
            output.write_text("existing session\n")
            result = subprocess.run(
                [sys.executable, str(SCRIPT), "--port", "unused", "--output", str(output)],
                capture_output=True, text=True, timeout=5,
            )
            self.assertEqual(result.returncode, 1)
            self.assertEqual(output.read_text(), "existing session\n")

    @unittest.skipUnless(os.name == "posix", "Pseudo-terminal integration test needs POSIX")
    def test_serial_session_records_quietly_forwards_commands_and_stops(self):
        master, slave = os.openpty()
        finished = threading.Event()
        received_commands = []
        header = b"ms,state,tilt_deg\n"
        measurement = b"123,armed,1.250\n"

        def fake_robot():
            pending = b""
            greeted = False
            while not finished.is_set():
                readable, _, _ = select.select([master], [], [], 0.05)
                if not readable:
                    continue
                try:
                    pending += os.read(master, 4096)
                    while b"\n" in pending:
                        raw, pending = pending.split(b"\n", 1)
                        command = raw.decode().strip()
                        received_commands.append(command)
                        if command == "log 1":
                            if not greeted:
                                os.write(master, b"# Commands (newline): arm | stop\n")
                                greeted = True
                            os.write(master, header + measurement[:8])
                            os.write(master, measurement[8:])
                        elif command == "status":
                            os.write(master, b"# state=ready kp=2500\n")
                        elif command == "kp 123":
                            os.write(master, b"# kp=123\n")
                        elif command == "stop":
                            os.write(master, b"# DISARMED: user_stop\n")
                except OSError:
                    return

        thread = threading.Thread(target=fake_robot, daemon=True)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as directory:
                output = Path(directory) / "session.log"
                process = subprocess.Popen(
                    [sys.executable, str(SCRIPT), "--port", os.ttyname(slave),
                     "--output", str(output), "--duration", "0.5"],
                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                )
                try:
                    process.stdin.write("kp 123\n")
                    process.stdin.flush()
                    process.wait(timeout=5)
                    stdout, stderr = process.communicate()
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.communicate()
                self.assertEqual(process.returncode, 0, stderr)
                content = output.read_text()
                self.assertIn(header.decode(), content)
                self.assertIn(measurement.decode(), content)
                self.assertNotIn(measurement.decode().strip(), stdout)
                self.assertNotIn(header.decode().strip(), stdout)
                self.assertIn("# kp=123", stdout)
                self.assertIn("# DISARMED: user_stop", content)
                self.assertIn("> kp 123", content)
                self.assertGreaterEqual(received_commands.count("log 1"), 2)  # Re-subscribe after startup.
                self.assertIn("kp 123", received_commands)
                self.assertEqual(received_commands[-2:], ["stop", "log 0"])
                self.assertNotIn("arm", received_commands)
        finally:
            finished.set()
            thread.join(timeout=1)
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    unittest.main()
