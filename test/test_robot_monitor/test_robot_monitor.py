import importlib.util
import io
import os
import queue
from pathlib import Path
import select
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "robot_monitor.py"
spec = importlib.util.spec_from_file_location("robot_monitor", SCRIPT)
robot_monitor = importlib.util.module_from_spec(spec)
spec.loader.exec_module(robot_monitor)


TELEMETRY_HEADER = b"ms,state,tilt_deg,target_deg,rate_dps,P,I,D,cmd_m_s,velocity_est_m_s,velocity_target_m_s\n"
TELEMETRY_ROW = b"100,armed,1.25,0,2,62.5,0,24,0.025,0.02,0\n"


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

    def test_quit_eof_and_interrupt_stop_without_download(self):
        for ending in ("quit", None, KeyboardInterrupt):
            with self.subTest(ending=ending):
                connection = mock.Mock()
                connection.in_waiting = 0
                connection.write.side_effect = len
                connection.read.side_effect = [KeyboardInterrupt()] if ending is KeyboardInterrupt else None
                connection.read.return_value = b""
                # Mock has no real heartbeat; avoid inventing one for this test.
                connection.heartbeat = None
                commands = None
                if ending is not KeyboardInterrupt:
                    commands = queue.Queue()
                    commands.put(ending)
                recorder = robot_monitor.Recorder(io.StringIO(), lambda _: None)
                # Skip reply draining, which is exercised by the serial session tests.
                with mock.patch.object(robot_monitor.time, "monotonic", side_effect=[0, 0, 1]):
                    if ending is KeyboardInterrupt:
                        with self.assertRaises(KeyboardInterrupt):
                            robot_monitor.monitor(connection, recorder, commands=commands)
                    else:
                        robot_monitor.monitor(connection, recorder, commands=commands)
                writes = [call.args[0] for call in connection.write.call_args_list]
                self.assertEqual(writes, [b"log 1\n", b"status\n", b"stop\n", b"log 0\n"])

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
    def test_bluetooth_serial_session_keeps_lease_and_streams(self):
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
                        if command == "log 1":
                            if not greeted:
                                os.write(master, b"# BLUETOOTH_READY heartbeat_ms=400 timeout_ms=1500\n" if bluetooth
                                         else b"# Commands (newline): arm | stop\n")
                                greeted = True
                            os.write(master, TELEMETRY_HEADER + TELEMETRY_ROW)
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
                self.assertIn(TELEMETRY_HEADER.decode(), content)
                self.assertIn(TELEMETRY_ROW.decode(), content)
                self.assertFalse(output.with_suffix(".capture.csv").exists())
                self.assertNotIn(TELEMETRY_ROW.decode().strip(), stdout)
                self.assertNotIn(TELEMETRY_HEADER.decode().strip(), stdout)
                self.assertIn("# kp=123", stdout)
                self.assertIn("# DISARMED: user_stop", content)
                self.assertIn("> kp 123", content)
                self.assertGreaterEqual(received_commands.count("log 1"), 2)  # Re-subscribe after startup.
                self.assertIn("kp 123", received_commands)
                if bluetooth:
                    self.assertGreaterEqual(received_commands.count("ping"), 3)
                else:
                    self.assertNotIn("ping", received_commands)
                self.assertEqual([c for c in received_commands if c != "ping"][-2:], ["stop", "log 0"])
                self.assertNotIn("arm", received_commands)
                self.assertNotIn("dump", received_commands)
                self.assertNotIn("capture 1", received_commands)
        finally:
            finished.set()
            thread.join(timeout=1)
            os.close(master)
            os.close(slave)


class TelemetryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location("plot_telemetry", ROOT / "scripts" / "plot_telemetry.py")
        cls.plotter = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.plotter)

    def test_partial_lines_headers_bad_rows_and_reboot(self):
        telemetry = self.plotter.Telemetry(window=30)
        data = (b"# startup\n" + TELEMETRY_HEADER + TELEMETRY_ROW
                + b"200,armed,nan,0,2,1,0,1,0,0,0\n"
                + b"bad row\n" + TELEMETRY_HEADER
                + TELEMETRY_ROW.replace(b"100,", b"200,"))
        for index in range(0, len(data), 7):
            telemetry.receive(data[index:index + 7].decode())
        self.assertEqual(len(telemetry.rows), 2)
        self.assertAlmostEqual(telemetry.rows[-1]["time_s"], 0.1)
        telemetry.receive(TELEMETRY_ROW.replace(b"100,", b"10,").decode())
        self.assertEqual(len(telemetry.rows), 1)
        self.assertEqual(telemetry.rows[0]["time_s"], 0)

    def test_timestamp_wrap_and_scrolling_history(self):
        telemetry = self.plotter.Telemetry(window=30)
        telemetry.receive(TELEMETRY_HEADER.decode())
        for stamp in [2**32 - 100, 100, 30100, 30200]:
            telemetry.receive(TELEMETRY_ROW.replace(b"100,", f"{stamp},".encode(), 1).decode())
        self.assertEqual(len(telemetry.rows), 2)
        self.assertAlmostEqual(telemetry.rows[-1]["time_s"], 30.3)

    def test_target_components_reach_graph(self):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        telemetry = self.plotter.Telemetry()
        telemetry.receive(TELEMETRY_HEADER.decode().rstrip("\n")
                          + ",base_target_deg,velocity_offset_deg\n")
        telemetry.receive(TELEMETRY_ROW.decode().rstrip("\n") + ",0.4,-0.4\n")
        fig, axes, lines = self.plotter.make_plot()
        try:
            self.plotter.update_plot(telemetry, fig, axes, lines)
            self.assertEqual(list(lines["base_target_deg"].get_ydata()), [0.4])
            self.assertEqual(list(lines["velocity_offset_deg"].get_ydata()), [-0.4])
            self.assertEqual(list(lines["target_deg"].get_ydata()), [0])
        finally:
            plt.close(fig)

    def test_saved_log_renders(self):
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / "session.log"
            image = Path(directory) / "session.png"
            log.write_bytes(TELEMETRY_HEADER + TELEMETRY_ROW)
            result = subprocess.run([
                sys.executable, str(ROOT / "scripts" / "plot_telemetry.py"),
                str(log), "--output", str(image),
            ], capture_output=True, text=True, timeout=30)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertGreater(image.stat().st_size, 1000)


if __name__ == "__main__":
    unittest.main()
