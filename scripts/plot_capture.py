#!/usr/bin/env python3
"""Plot a robot RAM capture CSV; default to the newest capture in outputs/logs."""

import argparse
import csv
import io
import math
import os
from pathlib import Path
import sys
import zlib


LOG_DIRECTORY = Path(__file__).resolve().parents[1] / "outputs" / "logs"
FIELDS = (
    "capture_us", "dt_us", "tilt_deg", "rate_dps", "target_deg", "P", "I", "D",
    "raw_accel_steps_s2", "applied_accel_steps_s2", "cmd_steps_s", "flags",
)
VELOCITY_FIELDS = ("base_target_deg", "velocity_est_m_s", "velocity_target_m_s")
INTEGER_FIELDS = {"capture_us", "dt_us", "cmd_steps_s", "flags"}


def read_capture(path):
    """Read comment-bearing CSV, verify transfer markers and unwrap micros()."""
    data_lines = []
    begin = end = None
    with path.open(encoding="utf-8") as source:
        for line in source:
            line = line.rstrip("\r\n")
            if line.startswith("# CAPTURE_BEGIN "):
                if begin is not None:
                    raise ValueError("Expected one capture; select the .capture.csv, not the session .log.")
                begin = dict(field.split("=", 1) for field in line.split()[2:])
            elif line.startswith("# CAPTURE_END "):
                if end is not None:
                    raise ValueError("Duplicate capture completion marker.")
                end = dict(field.split("=", 1) for field in line.split()[2:])
            elif line and not line.startswith("#"):
                data_lines.append(line)
    reader = csv.DictReader(io.StringIO("\n".join(data_lines)))
    missing = set(FIELDS) - set(reader.fieldnames or [])
    if missing:
        raise ValueError("Missing capture columns: " + ", ".join(sorted(missing)))
    extra = set(VELOCITY_FIELDS) & set(reader.fieldnames or [])
    if extra and extra != set(VELOCITY_FIELDS):
        raise ValueError("Incomplete velocity capture columns.")
    if begin and begin.get("version") == "2" and not extra:
        raise ValueError("Version 2 capture requires velocity columns.")
    fields = FIELDS + VELOCITY_FIELDS if extra else FIELDS
    rows = []
    for index, row in enumerate(reader, start=2):
        if None in row or any(row[field] is None for field in fields):
            raise ValueError(f"Malformed CSV row {index}.")
        try:
            rows.append({field: int(row[field]) if field in INTEGER_FIELDS else float(row[field])
                         for field in fields})
        except ValueError as error:
            raise ValueError(f"Invalid number in CSV row {index}.") from error
    if begin is not None or end is not None:
        if begin is None or end is None:
            raise ValueError("Incomplete download: missing a capture begin/end marker.")
        crc = zlib.crc32(("\n".join(data_lines[1:]) + ("\n" if len(data_lines) > 1 else "")).encode("utf-8"))
        if (begin.get("version") not in ("1", "2")
                or int(begin.get("count", "-1")) != len(rows)
                or int(end.get("count", "-1")) != len(rows)
                or int(end.get("crc32", "-1"), 16) != crc):
            raise ValueError("Capture sample count or CRC32 verification failed.")
    if not rows:
        raise ValueError("The capture has no samples to plot.")
    elapsed_us = 0
    previous = rows[0]["capture_us"]
    for row in rows:
        current = row["capture_us"]
        if not 0 <= current < 2**32:
            raise ValueError("capture_us must be an unsigned 32-bit timestamp.")
        delta = (current - previous) % 2**32
        if delta >= 2**31:
            raise ValueError("Capture timestamps are out of chronological order.")
        elapsed_us += delta
        row["time_s"] = elapsed_us / 1_000_000
        previous = current
    return rows, begin or {}


def plot_capture(rows, path, metadata, last=None):
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator

    total = len(rows)
    duration = rows[-1]["time_s"]
    if last is not None:
        rows = [row for row in rows if row["time_s"] >= duration - last]
    time_s = [row["time_s"] for row in rows]

    def values(field):
        return [row[field] for row in rows]

    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
    has_velocity = "velocity_est_m_s" in rows[0]
    fig, axes = plt.subplots(8 if has_velocity else 7, 1, figsize=(14, 18 if has_velocity else 16),
                             sharex=True, layout="constrained")
    flag_axis = axes[-1]
    verification = "CRC32 verified" if metadata else "no transfer metadata"
    reason = metadata.get("reason", "unspecified")
    fig.suptitle(f"Balancing robot PID capture — {path.name}\n"
                 f"{total:,} samples · {duration:.3f} s retained · stop: {reason} · {verification}",
                 fontsize=13)

    axes[0].plot(time_s, values("tilt_deg"), label="Measured tilt", color="#176b9c")
    axes[0].plot(time_s, values("target_deg"), label="Target", color="#e48a22", linestyle="--")
    if has_velocity:
        axes[0].plot(time_s, values("base_target_deg"), label="Neutral target", color="#888888", linestyle=":")
        axes[6].plot(time_s, values("velocity_est_m_s"), label="Pulse-based estimate", color="#176b9c")
        axes[6].plot(time_s, values("velocity_target_m_s"), label="Velocity target", color="#e48a22", linestyle="--")
        axes[6].set_ylabel("m/s")
        axes[6].set_title("Estimated wheel speed (no encoder feedback)", loc="left", fontsize=11)
    axes[0].set_ylabel("Angle (°)")
    axes[0].set_title("Tilt and target", loc="left", fontsize=11)
    axes[1].plot(time_s, values("rate_dps"), color="#176b9c")
    axes[1].set_ylabel("Rate (°/s)")
    axes[1].set_title("Filtered tilt rate", loc="left", fontsize=11)
    for field, color in [("P", "#176b9c"), ("I", "#298d61"), ("D", "#b34d81")]:
        axes[2].plot(time_s, values(field), label=field, color=color)
    axes[2].set_ylabel("Pulses/s²")
    axes[2].set_title("PID contributions", loc="left", fontsize=11)
    axes[3].plot(time_s, values("raw_accel_steps_s2"), label="Requested", color="#e48a22")
    axes[3].plot(time_s, values("applied_accel_steps_s2"), label="After limits", color="#176b9c", linestyle="--")
    axes[3].set_ylabel("Pulses/s²")
    axes[3].set_title("Wheel acceleration command", loc="left", fontsize=11)
    axes[4].step(time_s, values("cmd_steps_s"), where="post", color="#176b9c")
    axes[4].set_ylabel("Pulses/s")
    axes[4].set_title("Requested motor speed (terminal sample retains the pre-stop request)", loc="left", fontsize=11)
    axes[5].plot(time_s, [row["dt_us"] / 1000 for row in rows], color="#176b9c", linewidth=0.9)
    axes[5].axhline(5, color="#e48a22", linestyle="--", label="Nominal 5 ms / 200 Hz")
    axes[5].set_ylabel("Interval (ms)")
    axes[5].set_title("Sensor / control sample timing", loc="left", fontsize=11)

    flag_labels = ["Armed", "Speed limited", "Accel limited", "Fall latched"]
    for index, (bit, color) in enumerate([(1, "#176b9c"), (2, "#e48a22"), (4, "#b34d81"), (8, "#c44949")]):
        active = [bool(row["flags"] & bit) for row in rows]
        flag_axis.axhspan(index - 0.3, index + 0.3, color="#eef1f4")
        flag_axis.fill_between(time_s, index - 0.3, index + 0.3, where=active, step="post", color=color)
        # Mark isolated/final flag samples too; they have no following interval.
        flag_axis.scatter([t for t, state in zip(time_s, active) if state],
                        [index for state in active if state], s=3, color=color)
    flag_axis.set_yticks(range(4), flag_labels)
    flag_axis.set_ylim(-0.6, 3.6)
    flag_axis.set_title("Controller state (coloured = active)", loc="left", fontsize=11)
    flag_axis.set_xlabel("Seconds from first retained sample")

    terminal_times = [row["time_s"] for row in rows if row["flags"] & 16]
    for index, ax in enumerate(axes):
        ax.grid(axis="x" if ax is flag_axis else "both", alpha=0.2)
        if ax is not flag_axis:
            ax.yaxis.set_major_locator(MaxNLocator(nbins=5))
        for event_index, stamp in enumerate(terminal_times):
            ax.axvline(stamp, color="#c44949", linestyle=":", linewidth=1.3,
                       label="Stop / fault" if index == 0 and event_index == 0 else None)
        if ax.get_legend_handles_labels()[0]:
            ax.legend(loc="upper right", fontsize=9, ncol=3)
    return fig


def positive_seconds(text):
    value = float(text)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("Expected a positive number of seconds.")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", nargs="?", type=Path, help="Capture CSV; defaults to the newest in outputs/logs")
    parser.add_argument("--last", type=positive_seconds, metavar="SECONDS", help="Show only the final part of the capture")
    parser.add_argument("--output", type=Path, help="Save a figure, e.g. outputs/plots/pid.png or pid.pdf")
    parser.add_argument("--no-show", action="store_true", help="Save without opening a window (defaults to a PNG beside the CSV)")
    args = parser.parse_args()
    try:
        path = args.capture
        if path is None:
            files = list(LOG_DIRECTORY.glob("*.capture*.csv"))
            if not files:
                raise ValueError("No captures found; quit the recorder to download one first.")
            path = max(files, key=lambda item: item.stat().st_mtime)
        path = path.expanduser().resolve()
        rows, metadata = read_capture(path)
        if sys.platform.startswith("linux") and not args.no_show:
            # Qt's GTK theme plugin can abort the process on desktops with
            # incompatible GNOME settings schemas. Use Qt's own theme/style.
            os.environ.setdefault("QT_QPA_PLATFORMTHEME", "generic")
            os.environ.setdefault("QT_STYLE_OVERRIDE", "Fusion")
        import matplotlib
        if args.no_show:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig = plot_capture(rows, path, metadata, args.last)
        interactive = fig.canvas.required_interactive_framework is not None
        show_window = not args.no_show and interactive
        if not args.no_show and not interactive:
            print(f"No plot window is available with backend {matplotlib.get_backend()}; saving the figure instead.")
        output = args.output or (path.with_suffix(".png") if not show_window else None)
        if output is not None:
            output = output.expanduser().resolve()
            output.parent.mkdir(parents=True, exist_ok=True)
            fig.savefig(output, dpi=160)
            print(f"Saved plot: {output}")
        print(f"Capture: {path}\nSamples: {len(rows):,}; retained duration: {rows[-1]['time_s']:.3f} s")
        if show_window:
            plt.show()
        plt.close(fig)
        return 0
    except ImportError:
        print("Matplotlib is required. Run 'make setup' or 'uv sync', then use .venv/bin/python.", file=sys.stderr)
        return 1
    except (OSError, ValueError) as error:
        print(f"Plot error: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
