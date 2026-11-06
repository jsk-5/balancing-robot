#!/usr/bin/env python3
"""Stream 10 Hz robot telemetry to a laptop log, with optional live graphs."""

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
import subprocess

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
    return line.startswith("ms,state,") or (
        line.partition(",")[0].isdigit() and line.count(",") >= 2
    )


class Recorder:
    def __init__(self, log_file, display=print):
        self.log_file = log_file
        self.display = display
        self.pending = b""
        self.measurements = 0

    def note(self, text):
        timestamp = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
        self.log_file.write(f"# PC {timestamp} {text}\n")
        self.log_file.flush()

    def receive(self, data):
        self.pending += data
        lines = []
        while b"\n" in self.pending:
            raw_line, self.pending = self.pending.split(b"\n", 1)
            line = raw_line.rstrip(b"\r").decode("utf-8", errors="replace")
            self.log_file.write(line + "\n")
            if is_measurement(line):
                if not line.startswith("ms,state,"):
                    self.measurements += 1
            elif line:
                self.display(line)
            lines.append(line)
        self.log_file.flush()
        if len(self.pending) > 65536:
            raise ValueError("Robot data has no line breaks; check the connection.")
        return lines

    def finish(self):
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


def monitor(connection, recorder, duration=None, commands=None):
    started = time.monotonic()
    try:
        keep_alive(connection)
        send_command(connection, recorder, "log 1")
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
                            send_command(connection, recorder, command)
                        except ValueError as error:
                            print(f"Command rejected: {error}", file=sys.stderr)
            data = connection.read(min(max(connection.in_waiting, 1), 4096))
            for line in recorder.receive(data):
                # Opening a USB port can reboot the ESP32. Subscribe again once
                # startup completes, even if the first request arrived too early.
                if line.startswith(("# Commands (newline):", "# BLUETOOTH_READY")):
                    send_command(connection, recorder, "log 1")
                    send_command(connection, recorder, "status")
    finally:
        # Stop on every exit, including input EOF and connection errors.
        print("Stopping motors...")
        send_command(connection, recorder, "stop")
        send_command(connection, recorder, "log 0")
        # Briefly drain replies so the log can include the stop acknowledgement.
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            keep_alive(connection)
            recorder.receive(connection.read(min(max(connection.in_waiting, 1), 4096)))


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
    parser.add_argument("--plot", action="store_true", help="Open scrolling live graphs alongside recording")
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
            recorder = Recorder(log_file)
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
                print("Streaming at 10 Hz. Type tuning commands + Enter; 'quit' or Ctrl+C stops and closes.")
                commands = None
                if not args.no_input:
                    commands = queue.Queue(maxsize=32)
                    threading.Thread(target=input_commands, args=(commands,), daemon=True).start()
                plot_process = None
                try:
                    if args.plot:
                        # Plotting has its own process so GUI work cannot delay heartbeats.
                        plot_process = subprocess.Popen([
                            sys.executable, str(Path(__file__).with_name("plot_telemetry.py")),
                            str(output), "--live",
                        ], stdin=subprocess.DEVNULL)
                    monitor(connection, recorder, args.duration, commands)
                except KeyboardInterrupt:
                    print("\nRecording stopped.")
                finally:
                    if plot_process is not None and plot_process.poll() is None:
                        plot_process.terminate()
                        plot_process.wait(timeout=5)
                    recorder.finish()
                    recorder.note(f"Session ended; {recorder.measurements} measurement rows saved.")
            print(f"Saved {recorder.measurements} measurements to {output}")
        return 0
    except (serial.SerialException, OSError, ValueError) as error:
        print(f"Recorder error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
