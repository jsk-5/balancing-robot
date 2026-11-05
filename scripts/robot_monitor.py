#!/usr/bin/env python3
"""Capture PID samples in robot RAM and download them to the PC on exit."""

import argparse
from datetime import datetime, timezone
import math
import os
from pathlib import Path
import queue
import re
import select
import socket
import sys
import threading
import time
import zlib

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is required. Run 'make setup' or 'uv sync', then use .venv/bin/python.")


DEFAULT_LOG_DIRECTORY = Path(__file__).resolve().parents[1] / "outputs" / "logs"


class BluetoothConnection:
    """Serial-like byte stream with a lease heartbeat; never reconnects/rearms."""

    def __init__(self, address, channel=1):
        if not re.fullmatch(r"(?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}", address):
            raise ValueError("Bluetooth address must look like AA:BB:CC:DD:EE:FF.")
        if not 1 <= channel <= 30:
            raise ValueError("Bluetooth RFCOMM channel must be between 1 and 30.")
        if not hasattr(socket, "AF_BLUETOOTH") or not hasattr(socket, "BTPROTO_RFCOMM"):
            raise ValueError("This Python/OS has no native Bluetooth RFCOMM support. "
                             "Pair the robot and use --bluetooth-port with its serial port instead.")
        self.socket = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        try:
            self.socket.settimeout(5)
            self.socket.connect((address, channel))
            self.socket.settimeout(0.1)
        except BaseException:
            self.socket.close()
            raise
        self.last_heartbeat = 0

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.socket.close()

    @property
    def in_waiting(self):
        return 4096 if select.select([self.socket], [], [], 0)[0] else 0

    def read(self, count):
        try:
            data = self.socket.recv(count)
        except socket.timeout:
            return b""
        if not data:
            raise ConnectionError("Bluetooth connection closed; stop cannot be confirmed. "
                                  "The robot's wireless lease should disarm it; reconnect and check status.")
        return data

    def write(self, data):
        self.socket.settimeout(0.5)
        try:
            self.socket.sendall(data)
        finally:
            self.socket.settimeout(0.1)
        return len(data)

    def heartbeat(self):
        now = time.monotonic()
        if now - self.last_heartbeat >= 0.4:
            self.write(b"ping\n")
            self.last_heartbeat = now


class BluetoothSerialConnection(serial.Serial):
    """Heartbeat support for an OS-provided Bluetooth serial/COM port."""

    last_heartbeat = 0

    def heartbeat(self):
        now = time.monotonic()
        if now - self.last_heartbeat >= 0.4:
            if self.write(b"ping\n") != 5:
                raise serial.SerialTimeoutException("Incomplete Bluetooth heartbeat")
            self.last_heartbeat = now


def keep_alive(connection):
    heartbeat = getattr(connection, "heartbeat", None)
    if heartbeat is not None:
        heartbeat()


def is_measurement(line):
    return line.startswith(("ms,state,", "capture_us,dt_us,")) or (
        line.partition(",")[0].isdigit() and line.count(",") >= 2
    )


class Recorder:
    def __init__(self, log_file, display=print, capture_path=None):
        self.log_file = log_file
        self.display = display
        self.pending = b""
        self.measurements = 0
        self.capture_path = capture_path
        self.capture_file = None
        self.capture_active = False
        self.capture_complete = False
        self.capture_header_seen = False
        self.capture_columns = 12
        self.capture_expected = 0
        self.capture_received = 0
        self.capture_crc = 0
        self.capture_number = 0

    def note(self, text):
        timestamp = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        self.log_file.write(f"# PC {timestamp} {text}\n")
        self.log_file.flush()

    def receive_capture(self, line):
        if line.startswith("# CAPTURE_BEGIN "):
            if self.capture_active:
                raise ValueError("A new RAM capture began before the previous transfer completed.")
            fields = dict(field.split("=", 1) for field in line.split()[2:])
            if fields.get("version") not in ("1", "2"):
                raise ValueError("Unsupported RAM capture protocol version.")
            self.capture_columns = 15 if fields["version"] == "2" else 12
            self.capture_expected = int(fields.get("count", ""))
            if not 0 <= self.capture_expected <= 2000:
                raise ValueError("Invalid RAM capture sample count.")
            self.capture_active = True
            self.capture_complete = False
            self.capture_header_seen = False
            self.capture_received = 0
            self.capture_crc = 0
            self.capture_number += 1
            if self.capture_path is not None:
                path = self.capture_path
                if self.capture_number > 1:
                    path = path.with_name(f"{path.stem}.{self.capture_number:03d}{path.suffix}")
                self.capture_file = path.open("x", encoding="utf-8")
                self.capture_file.write(line + "\n")
                self.display(f"Downloading {self.capture_expected} RAM samples to {path}")
        elif line.startswith("# CAPTURE_END "):
            if not self.capture_active:
                raise ValueError("Unexpected RAM capture completion marker.")
            fields = dict(field.split("=", 1) for field in line.split()[2:])
            if (not self.capture_header_seen
                    or int(fields.get("count", "")) != self.capture_expected
                    or self.capture_received != self.capture_expected
                    or int(fields.get("crc32", ""), 16) != self.capture_crc):
                raise ValueError("RAM capture download failed sample-count or checksum verification.")
            if self.capture_file is not None:
                self.capture_file.write(line + "\n")
                self.capture_file.close()
                self.capture_file = None
            self.capture_active = False
            self.capture_complete = True
            self.display(f"RAM capture verified: {self.capture_received} samples.")
        elif self.capture_active:
            if line.startswith("capture_us,dt_us,"):
                if (self.capture_header_seen or self.capture_received
                        or len(line.split(",")) != self.capture_columns):
                    raise ValueError("Duplicate or misplaced RAM capture header.")
                self.capture_header_seen = True
            elif line and not line.startswith("#"):
                if not self.capture_header_seen or len(line.split(",")) != self.capture_columns:
                    raise ValueError("Malformed RAM capture sample.")
                self.capture_crc = zlib.crc32((line + "\n").encode("utf-8"), self.capture_crc)
                self.capture_received += 1
                if self.capture_received > self.capture_expected:
                    raise ValueError("RAM capture contains more samples than announced.")
            if self.capture_file is not None:
                self.capture_file.write(line + "\n")

    def receive(self, data):
        self.pending += data
        lines = []
        while b"\n" in self.pending:
            raw_line, self.pending = self.pending.split(b"\n", 1)
            line = raw_line.rstrip(b"\r").decode("utf-8", errors="replace")
            self.log_file.write(line + "\n")
            self.receive_capture(line)
            if is_measurement(line):
                if not line.startswith(("ms,state,", "capture_us,dt_us,")):
                    self.measurements += 1
            elif line:
                self.display(line)
            lines.append(line)
        self.log_file.flush()
        if len(self.pending) > 65536:
            raise ValueError("Robot data has no line breaks; check the connection.")
        return lines

    def finish(self):
        if self.capture_active:
            self.note(f"RAM capture INCOMPLETE: received {self.capture_received}/{self.capture_expected} samples; no verified completion.")
            if self.capture_file is not None:
                self.capture_file.close()
                self.capture_file = None
        if self.pending:
            self.log_file.write(self.pending.decode("utf-8", errors="replace") + "\n")
            self.pending = b""
            self.note("Final serial line was incomplete.")
        self.log_file.flush()


def input_commands(commands):
    for line in sys.stdin:
        commands.put(line.strip())
    commands.put(None)


def send_command(connection, recorder, command):
    if not command or len(command) > 79 or not command.isascii() or "\n" in command or "\r" in command:
        raise ValueError("Commands must be 1–79 ASCII characters on one line.")
    data = (command + "\n").encode("ascii")
    if connection.write(data) != len(data):
        raise serial.SerialTimeoutException("Incomplete command write")
    recorder.note(f"> {command}")


def download_capture(connection, recorder, timeout=180, idle_timeout=5):
    # The firmware also disarms on dump. Stop first so safety never depends on
    # receiving or finishing a potentially long download.
    send_command(connection, recorder, "stop")
    if not recorder.capture_active:
        send_command(connection, recorder, "log 0")
        recorder.capture_complete = False
        send_command(connection, recorder, "dump")
    started = last_data = time.monotonic()
    while not recorder.capture_complete:
        keep_alive(connection)
        now = time.monotonic()
        if now - started >= timeout or now - last_data >= idle_timeout:
            raise ValueError("RAM capture download timed out; the file is incomplete and motors were requested to stop.")
        data = connection.read(min(max(connection.in_waiting, 1), 4096))
        if data:
            last_data = time.monotonic()
            for line in recorder.receive(data):
                if line.startswith("# Commands (newline):"):
                    raise ValueError("Robot restarted during RAM capture download; the capture was lost.")
                if line.startswith("# ERROR:"):
                    raise ValueError(f"RAM capture download rejected: {line}")
    return recorder.capture_received


def monitor(connection, recorder, duration=None, commands=None):
    started = time.monotonic()
    try:
        keep_alive(connection)
        send_command(connection, recorder, "log 0")
        send_command(connection, recorder, "capture 1")
        send_command(connection, recorder, "status")
        while duration is None or time.monotonic() - started < duration:
            keep_alive(connection)
            if commands is not None:
                for _ in range(16):
                    try:
                        command = commands.get_nowait()
                    except queue.Empty:
                        break
                    if command is None or command.lower() in ("quit", "exit"):
                        return
                    if command:
                        try:
                            if command == "dump":
                                download_capture(connection, recorder)
                            else:
                                send_command(connection, recorder, command)
                        except ValueError as error:
                            print(f"Command rejected: {error}", file=sys.stderr)
            data = connection.read(min(max(connection.in_waiting, 1), 4096))
            for line in recorder.receive(data):
                # Opening a USB port can reboot the ESP32. Subscribe again once
                # startup completes, even if the first request arrived too early.
                if line.startswith(("# Commands (newline):", "# BLUETOOTH_READY")):
                    send_command(connection, recorder, "log 0")
                    send_command(connection, recorder, "capture 1")
                    send_command(connection, recorder, "status")
    finally:
        # Quit, duration expiry, EOF and Ctrl+C all stop and download before close.
        print("Stopping motors and downloading RAM capture; please wait...")
        download_capture(connection, recorder)


def choose_port(requested, ports):
    if requested:
        return requested
    usb_ports = [port for port in ports if port.vid is not None or "USB" in port.hwid.upper()]
    if len(usb_ports) == 1:
        return usb_ports[0].device
    available = ", ".join(f"{port.device} ({port.description})" for port in ports) or "none"
    raise ValueError(f"Specify --port; a single USB serial device was not found. Available: {available}")


def positive_duration(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("duration must be a finite positive number of seconds")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument("--port", help="USB serial port; auto-detected when exactly one is present")
    transport.add_argument("--bluetooth", metavar="ADDRESS", help="Paired robot's Bluetooth MAC address (native RFCOMM)")
    transport.add_argument("--bluetooth-port", metavar="PORT", help="Paired Bluetooth serial port, e.g. /dev/rfcomm0 or COM6")
    parser.add_argument("--channel", type=int, default=1, help="Bluetooth RFCOMM channel (default 1)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--output", type=Path, help="New log file path (existing files are never overwritten)")
    parser.add_argument("--list", action="store_true", help="List serial ports and exit")
    parser.add_argument("--duration", type=positive_duration, help="Record for this many seconds")
    parser.add_argument("--no-input", action="store_true", help="Record without accepting keyboard commands")
    args = parser.parse_args()
    ports = list(list_ports.comports())
    if args.list:
        for port in ports:
            print(f"{port.device}: {port.description}")
        if not ports:
            print("No serial ports found.")
        return 0
    try:
        port_name = None if args.bluetooth else choose_port(args.bluetooth_port or args.port, ports)
        filename = "balance_robot_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f") + ".log"
        output = (args.output or DEFAULT_LOG_DIRECTORY / filename).expanduser().resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open("x", encoding="utf-8", buffering=1) as log_file:
            recorder = Recorder(log_file, capture_path=output.with_suffix(".capture.csv"))
            if args.bluetooth:
                recorder.note(f"Bluetooth session: {args.bluetooth}, RFCOMM channel {args.channel}")
                connection = BluetoothConnection(args.bluetooth, args.channel)
            else:
                kind = "Bluetooth serial" if args.bluetooth_port else "USB serial"
                recorder.note(f"{kind} session: {port_name}, {args.baud} baud")
                connection_class = BluetoothSerialConnection if args.bluetooth_port else serial.Serial
                connection = connection_class(baudrate=args.baud, timeout=0.1, write_timeout=1)
                connection.port = port_name
                connection.dtr = False
                connection.rts = False
                if os.name == "posix":
                    connection.exclusive = True
            with connection:
                print(f"Recording measurements to {output}")
                print("Measurements stay in robot RAM. Type tuning commands + Enter; 'quit' or Ctrl+C stops and downloads.")
                commands = None
                if not args.no_input:
                    commands = queue.Queue(maxsize=32)
                    threading.Thread(target=input_commands, args=(commands,), daemon=True).start()
                try:
                    monitor(connection, recorder, args.duration, commands)
                except KeyboardInterrupt:
                    print("\nRecording stopped.")
                    if not recorder.capture_complete:
                        print("RAM capture was not fully downloaded or verified.", file=sys.stderr)
                finally:
                    recorder.finish()
                    recorder.note(f"Session ended; {recorder.measurements} measurement rows saved.")
            print(f"Saved {recorder.measurements} measurements to {output}")
        return 0
    except (serial.SerialException, OSError, ValueError) as error:
        print(f"Recorder error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
