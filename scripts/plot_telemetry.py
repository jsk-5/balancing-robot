#!/usr/bin/env python3
"""Plot a laptop telemetry log, or follow it with --live."""

import argparse
from collections import deque
import math
import os
from pathlib import Path
import sys

LOG_DIRECTORY = Path(__file__).resolve().parents[1] / "outputs" / "logs"
PANELS = (
    ("Tilt / target (°)", ("tilt_deg", "target_deg", "base_target_deg", "velocity_offset_deg")),
    ("Rate (°/s)", ("rate_dps",)),
    ("PID (pulses/s²)", ("P", "I", "D")),
    ("Speed (m/s)", ("cmd_m_s", "velocity_est_m_s", "velocity_target_m_s")),
)
FIELDS = {field for _, fields in PANELS for field in fields}
OPTIONAL_FIELDS = {"base_target_deg", "velocity_offset_deg"}
ANGLE_STYLES = {
    "tilt_deg": {"label": "Measured tilt", "color": "#176b9c"},
    "target_deg": {"label": "Combined target", "color": "#e48a22", "linestyle": "--"},
    "base_target_deg": {"label": "Base target", "color": "#888888", "linestyle": ":"},
    "velocity_offset_deg": {"label": "Velocity correction", "color": "#298d61", "linestyle": "-."},
}


class Telemetry:
    """Incremental CSV reader with bounded history and ESP32 timestamp handling."""

    def __init__(self, window=None):
        self.window = window
        self.columns = None
        self.pending = ""
        self.rows = deque(maxlen=10000 if window is not None else None)
        self.previous_ms = None
        self.elapsed_s = 0

    def receive(self, data):
        self.pending += data
        while "\n" in self.pending:
            line, self.pending = self.pending.split("\n", 1)
            line = line.rstrip("\r")
            if line.startswith("ms,state,"):
                self.columns = line.split(",")
                continue
            if not self.columns or not line or line.startswith("#"):
                continue
            values = line.split(",")
            if len(values) != len(self.columns):
                continue
            row = dict(zip(self.columns, values))
            try:
                stamp = int(row["ms"])
                sample = {field: float(row[field]) for field in FIELDS
                          if field not in OPTIONAL_FIELDS or field in row}
            except (KeyError, ValueError):
                continue
            if not 0 <= stamp < 2**32 or not all(math.isfinite(v) for v in sample.values()):
                continue
            # Older logs lack target components; leave those curves empty.
            for field in OPTIONAL_FIELDS:
                sample.setdefault(field, math.nan)
            if self.previous_ms is not None:
                delta = (stamp - self.previous_ms) % 2**32
                if delta >= 2**31:  # Reboot: begin a new graph instead of joining sessions.
                    self.rows.clear()
                    self.elapsed_s = 0
                else:
                    self.elapsed_s += delta / 1000
            self.previous_ms = stamp
            sample["time_s"] = self.elapsed_s
            sample["state"] = row["state"]
            self.rows.append(sample)
            if self.window is not None:
                while self.rows and self.rows[0]["time_s"] < self.elapsed_s - self.window:
                    self.rows.popleft()
        if len(self.pending) > 65536:
            raise ValueError("Telemetry has no line breaks.")


def make_plot():
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(len(PANELS), 1, figsize=(12, 9), sharex=True, layout="constrained")
    lines = {}
    for axis, (label, fields) in zip(axes, PANELS):
        for field in fields:
            lines[field], = axis.plot([], [], **ANGLE_STYLES.get(field, {"label": field}))
        axis.set_ylabel(label)
        axis.grid(alpha=0.25)
        axis.legend(loc="upper left", ncol=len(fields), fontsize=8)
    axes[-1].set_xlabel("Seconds from first sample (resets on robot reboot)")
    fig.suptitle("Balancing robot — waiting for telemetry")
    return fig, axes, lines


def update_plot(telemetry, fig, axes, lines):
    rows = list(telemetry.rows)
    if not rows:
        return
    times = [row["time_s"] for row in rows]
    for field, line in lines.items():
        line.set_data(times, [row[field] for row in rows])
    for axis in axes:
        axis.relim()
        axis.autoscale_view()
    if telemetry.window is not None:
        axes[-1].set_xlim(max(0, times[-1] - telemetry.window), max(telemetry.window, times[-1]))
    fig.suptitle(f"Balancing robot — {rows[-1]['state']} — 10 Hz telemetry")
    fig.canvas.draw_idle()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", nargs="?", type=Path, help="Defaults to the newest outputs/logs/*.log")
    parser.add_argument("--live", action="store_true", help="Follow new telemetry with a 30-second scrolling window")
    parser.add_argument("--output", type=Path, help="Save a static plot without opening a window")
    args = parser.parse_args()
    if args.live and args.output:
        parser.error("--live and --output cannot be combined")
    try:
        path = args.log
        if path is None:
            paths = list(LOG_DIRECTORY.glob("*.log"))
            if not paths:
                raise ValueError("No telemetry logs found; run robot_monitor.py first.")
            path = max(paths, key=lambda item: item.stat().st_mtime)
        if sys.platform.startswith("linux"):
            os.environ.setdefault("QT_QPA_PLATFORMTHEME", "generic")
            os.environ.setdefault("QT_STYLE_OVERRIDE", "Fusion")
        import matplotlib
        if args.output:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        telemetry = Telemetry(window=30 if args.live else None)
        fig, axes, lines = make_plot()
        with path.open(encoding="utf-8", errors="replace") as source:
            if args.live:
                if fig.canvas.required_interactive_framework is None:
                    raise ValueError("Live graphs require a desktop GUI backend; run from your laptop desktop.")

                def refresh():
                    telemetry.receive(source.read(262144))
                    update_plot(telemetry, fig, axes, lines)

                timer = fig.canvas.new_timer(interval=100)
                timer.add_callback(refresh)
                timer.start()
                plt.show()
                timer.stop()
            else:
                while data := source.read(262144):
                    telemetry.receive(data)
                if not telemetry.rows:
                    raise ValueError("No valid telemetry samples found in this log.")
                update_plot(telemetry, fig, axes, lines)
                output = args.output
                if output is None and fig.canvas.required_interactive_framework is None:
                    output = path.with_suffix(".png")
                if output is not None:
                    output.parent.mkdir(parents=True, exist_ok=True)
                    fig.savefig(output, dpi=150)
                    print(f"Saved plot: {output}")
                else:
                    plt.show()
        plt.close(fig)
        return 0
    except (ImportError, OSError, ValueError) as error:
        print(f"Plot error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
