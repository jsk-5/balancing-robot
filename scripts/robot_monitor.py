#!/usr/bin/env python3
"""Record robot telemetry on the PC, displaying only events and command replies."""

import argparse
from datetime import datetime, timezone
import math
import os
from pathlib import Path
import queue
import sys
import threading
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is required. Use PlatformIO's Python or install scripts/requirements.txt.")


DEFAULT_LOG_DIRECTORY = Path(__file__).resolve().parents[1] / "outputs" / "logs"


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
            raise ValueError("Serial data has no line breaks; check the baud rate.")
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
        raise serial.SerialTimeoutException("Incomplete serial command write")
    recorder.note(f"> {command}")


def monitor(connection, recorder, duration=None, commands=None):
    started = time.monotonic()
    try:
        send_command(connection, recorder, "log 1")
        send_command(connection, recorder, "status")
        while duration is None or time.monotonic() - started < duration:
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
                if line.startswith("# Commands (newline):"):
                    send_command(connection, recorder, "log 1")
                    send_command(connection, recorder, "status")
    finally:
        # Best effort: stop motors before closing, then leave ordinary monitors quiet.
        try:
            connection.write(b"stop\nlog 0\n")
            recorder.note("> stop; log 0 (requested on recorder exit)")
            deadline = time.monotonic() + 0.5
            acknowledged = False
            while time.monotonic() < deadline:
                lines = recorder.receive(connection.read(min(max(connection.in_waiting, 1), 4096)))
                acknowledged |= any(
                    line.startswith("# DISARMED: user_stop") or line.startswith("# state=user_stop ")
                    for line in lines
                )
            if not acknowledged:
                print("Stop requested; no stop acknowledgement received before closing.", file=sys.stderr)
        except (serial.SerialException, OSError):
            print("Could not confirm motor stop after a connection or log-write error. Check the robot.", file=sys.stderr)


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
    parser.add_argument("--port", help="USB serial port; auto-detected when exactly one is present")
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
        port_name = choose_port(args.port, ports)
        filename = "balance_robot_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f") + ".log"
        output = (args.output or DEFAULT_LOG_DIRECTORY / filename).expanduser().resolve()
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open("x", encoding="utf-8", buffering=1) as log_file:
            recorder = Recorder(log_file)
            recorder.note(f"Serial session: {port_name}, {args.baud} baud")
            connection = serial.Serial(baudrate=args.baud, timeout=0.1, write_timeout=1)
            connection.port = port_name
            connection.dtr = False
            connection.rts = False
            if os.name == "posix":
                connection.exclusive = True
            with connection:
                print(f"Recording measurements to {output}")
                print("Only events/replies appear here. Type tuning commands + Enter; 'quit' or Ctrl+C exits.")
                commands = None
                if not args.no_input:
                    commands = queue.Queue(maxsize=32)
                    threading.Thread(target=input_commands, args=(commands,), daemon=True).start()
                try:
                    monitor(connection, recorder, args.duration, commands)
                except KeyboardInterrupt:
                    print("\nRecording stopped.")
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
