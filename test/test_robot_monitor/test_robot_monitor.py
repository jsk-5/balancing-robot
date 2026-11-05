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
from unittest import mock
import zlib

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "robot_monitor.py"
spec = importlib.util.spec_from_file_location("robot_monitor", SCRIPT)
robot_monitor = importlib.util.module_from_spec(spec)
spec.loader.exec_module(robot_monitor)


CAPTURE_HEADER = b"capture_us,dt_us,tilt_deg,rate_dps,target_deg,P,I,D,raw_accel_steps_s2,applied_accel_steps_s2,cmd_steps_s,flags\n"
CAPTURE_ROW = b"123000,5000,1.25000,2.00000,0.00000,62.50000,0.00000,24.00000,86.50000,86.50000,20,1\n"


def capture_transfer(rows=CAPTURE_ROW, count=1, crc=None):
    checksum = zlib.crc32(rows) if crc is None else crc
    return (f"# CAPTURE_BEGIN version=1 count={count} overwritten=10 reason=fallen\n".encode()
            + CAPTURE_HEADER + rows
            + f"# CAPTURE_END count={count} crc32={checksum:08x}\n".encode())


def velocity_capture_transfer():
    header = CAPTURE_HEADER.rstrip(b"\n") + b",base_target_deg,velocity_est_m_s,velocity_target_m_s\n"
    row = CAPTURE_ROW.rstrip(b"\n") + b",0.00000,0.02500,0.00000\n"
    return (b"# CAPTURE_BEGIN version=2 count=1 overwritten=0 reason=user_stop\n" + header + row
            + f"# CAPTURE_END count=1 crc32={zlib.crc32(row):08x}\n".encode())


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

    def test_capture_download_handles_partial_lines_and_writes_verified_csv(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "session.capture.csv"
            log = io.StringIO()
            shown = []
            recorder = robot_monitor.Recorder(log, shown.append, path)
            data = capture_transfer()
            for index in range(0, len(data), 7):
                recorder.receive(data[index:index + 7])
            self.assertTrue(recorder.capture_complete)
            self.assertFalse(recorder.capture_active)
            self.assertEqual(recorder.capture_received, 1)
            self.assertEqual(path.read_bytes(), data)
            self.assertNotIn(CAPTURE_ROW.decode().strip(), shown)
            self.assertTrue(any("verified" in text for text in shown))

    def test_velocity_capture_v2_download_and_plot_compatibility(self):
        plot_spec = importlib.util.spec_from_file_location("plot_capture", ROOT / "scripts" / "plot_capture.py")
        plotter = importlib.util.module_from_spec(plot_spec)
        plot_spec.loader.exec_module(plotter)
        with tempfile.TemporaryDirectory() as directory:
            for version, data in [(1, capture_transfer()), (2, velocity_capture_transfer())]:
                path = Path(directory) / f"capture_v{version}.csv"
                recorder = robot_monitor.Recorder(io.StringIO(), lambda _: None, path)
                for offset in range(0, len(data), 11):
                    recorder.receive(data[offset:offset + 11])
                self.assertTrue(recorder.capture_complete)
                rows, metadata = plotter.read_capture(path)
                self.assertEqual(metadata["version"], str(version))
                if version == 2:
                    self.assertEqual(rows[0]["velocity_est_m_s"], 0.025)
                    self.assertEqual(rows[0]["velocity_target_m_s"], 0)
                else:
                    self.assertNotIn("velocity_est_m_s", rows[0])
            broken = velocity_capture_transfer().replace(
                CAPTURE_HEADER.rstrip(b"\n") + b",base_target_deg,velocity_est_m_s,velocity_target_m_s\n",
                CAPTURE_HEADER)
            with self.assertRaises(ValueError):
                robot_monitor.Recorder(io.StringIO(), lambda _: None).receive(broken)

    def test_capture_rejects_corruption_and_missing_rows(self):
        for data in [capture_transfer(crc=0), capture_transfer(count=2),
                     capture_transfer().replace(CAPTURE_HEADER, b"")]:
            recorder = robot_monitor.Recorder(io.StringIO(), lambda _: None)
            with self.assertRaises(ValueError):
                recorder.receive(data)
            self.assertFalse(recorder.capture_complete)
            recorder.finish()

    def test_empty_capture_and_repeated_download(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "session.capture.csv"
            recorder = robot_monitor.Recorder(io.StringIO(), lambda _: None, path)
            recorder.receive(capture_transfer(rows=b"", count=0))
            self.assertTrue(recorder.capture_complete)
            recorder.receive(capture_transfer())
            self.assertEqual(path.read_bytes(), capture_transfer(rows=b"", count=0))
            self.assertEqual(path.with_name("session.capture.002.csv").read_bytes(), capture_transfer())

    def test_full_capture_download_in_serial_sized_chunks(self):
        recorder = robot_monitor.Recorder(io.StringIO(), lambda _: None)
        data = capture_transfer(rows=CAPTURE_ROW * 2000, count=2000)
        for index in range(0, len(data), 4096):
            recorder.receive(data[index:index + 4096])
        self.assertTrue(recorder.capture_complete)
        self.assertEqual(recorder.capture_received, 2000)

    def test_malformed_markers_are_reported_as_protocol_errors(self):
        for marker in [b"# CAPTURE_BEGIN version=1\n", b"# CAPTURE_BEGIN version=99 count=1\n",
                       capture_transfer().replace(b"crc32=", b"missing=")]:
            recorder = robot_monitor.Recorder(io.StringIO(), lambda _: None)
            with self.assertRaises(ValueError):
                recorder.receive(marker)
            recorder.finish()

    def test_capture_never_overwrites_existing_csv(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "session.capture.csv"
            path.write_text("previous capture")
            recorder = robot_monitor.Recorder(io.StringIO(), lambda _: None, path)
            with self.assertRaises(FileExistsError):
                recorder.receive(capture_transfer())
            recorder.finish()
            self.assertEqual(path.read_text(), "previous capture")

    def test_download_timeout_marks_partial_capture_and_stops_first(self):
        class Connection:
            in_waiting = 0
            sent = []
            pending = capture_transfer().split(b"# CAPTURE_END")[0]

            def write(self, data):
                self.sent.append(data)
                return len(data)

            def read(self, count):
                data, self.pending = self.pending, b""
                return data

        connection = Connection()
        log = io.StringIO()
        recorder = robot_monitor.Recorder(log, lambda _: None)
        with self.assertRaisesRegex(ValueError, "timed out"):
            robot_monitor.download_capture(connection, recorder, timeout=0.05, idle_timeout=0.01)
        recorder.finish()
        self.assertEqual(connection.sent, [b"stop\n", b"log 0\n", b"dump\n"])
        self.assertIn("RAM capture INCOMPLETE", log.getvalue())
        self.assertFalse(recorder.capture_complete)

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

    def test_native_bluetooth_connection_address_channel_and_heartbeat(self):
        stream = mock.Mock()
        stream.sendall.return_value = None
        stream.recv.side_effect = [b"# ready\n", b""]
        with mock.patch.object(robot_monitor.socket, "socket", return_value=stream):
            with robot_monitor.BluetoothConnection("AA:BB:CC:DD:EE:FF", 2) as connection:
                stream.connect.assert_called_once_with(("AA:BB:CC:DD:EE:FF", 2))
                connection.heartbeat()
                connection.heartbeat()
                stream.sendall.assert_called_once_with(b"ping\n")
                self.assertEqual(connection.read(80), b"# ready\n")
                with self.assertRaisesRegex(ConnectionError, "stop cannot be confirmed"):
                    connection.read(80)
        stream.close.assert_called_once()
        for address, channel in [("invalid", 1), ("AA:BB:CC:DD:EE:FF", 0)]:
            with self.assertRaises(ValueError):
                robot_monitor.BluetoothConnection(address, channel)

    @unittest.skipUnless(os.name == "posix", "Pseudo-terminal integration test needs POSIX")
    def test_serial_session_records_quietly_forwards_commands_and_stops(self):
        self.run_serial_session(bluetooth=False)

    @unittest.skipUnless(os.name == "posix", "Pseudo-terminal integration test needs POSIX")
    def test_bluetooth_serial_session_keeps_lease_and_downloads_capture(self):
        self.run_serial_session(bluetooth=True)

    def run_serial_session(self, bluetooth):
        master, slave = os.openpty()
        finished = threading.Event()
        received_commands = []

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
                        if command == "capture 1":
                            if not greeted:
                                os.write(master, b"# BLUETOOTH_READY heartbeat_ms=400 timeout_ms=1500\n" if bluetooth
                                         else b"# Commands (newline): arm | stop\n")
                                greeted = True
                            os.write(master, b"# capture_enabled=1\n")
                        elif command == "status":
                            os.write(master, b"# state=ready kp=2500\n")
                        elif command == "kp 123":
                            os.write(master, b"# kp=123\n")
                        elif command == "stop":
                            os.write(master, b"# DISARMED: user_stop\n")
                        elif command == "dump":
                            data = capture_transfer()
                            os.write(master, data[:81])
                            os.write(master, data[81:])
                except OSError:
                    return

        thread = threading.Thread(target=fake_robot, daemon=True)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as directory:
                output = Path(directory) / "session.log"
                process = subprocess.Popen(
                    [sys.executable, str(SCRIPT), "--bluetooth-port" if bluetooth else "--port", os.ttyname(slave),
                     "--output", str(output), "--duration", "1.1" if bluetooth else "0.5"],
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
                self.assertIn(CAPTURE_HEADER.decode(), content)
                self.assertIn(CAPTURE_ROW.decode(), content)
                self.assertEqual(output.with_suffix(".capture.csv").read_bytes(), capture_transfer())
                self.assertIn("RAM capture verified: 1 samples.", stdout)
                self.assertNotIn(CAPTURE_ROW.decode().strip(), stdout)
                self.assertNotIn(CAPTURE_HEADER.decode().strip(), stdout)
                self.assertIn("# kp=123", stdout)
                self.assertIn("# DISARMED: user_stop", content)
                self.assertIn("> kp 123", content)
                self.assertGreaterEqual(received_commands.count("capture 1"), 2)  # Re-subscribe after startup.
                self.assertIn("kp 123", received_commands)
                if bluetooth:
                    self.assertGreaterEqual(received_commands.count("ping"), 3)
                else:
                    self.assertNotIn("ping", received_commands)
                self.assertEqual([c for c in received_commands if c != "ping"][-3:], ["stop", "log 0", "dump"])
                self.assertNotIn("arm", received_commands)
        finally:
            finished.set()
            thread.join(timeout=1)
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    unittest.main()
