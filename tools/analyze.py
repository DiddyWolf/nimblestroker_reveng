#!/usr/bin/env python3
"""Analyze captured NimbleStroker pendant/actuator logs.

Usage:
  python tools/analyze.py captures/sweep_01
  python tools/analyze.py --csv path/to/packets.csv

Works with Python stdlib alone for timing, status-bit audit, and min/max stats.
When numpy/scipy/matplotlib are installed, adds FFT spectral decomposition,
actuator lag/correlation analysis, and PNG waveform/spectrum plots.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from pathlib import Path
from typing import Dict, List, Optional, Tuple

try:
    import numpy as np
    HAS_NUMPY = True
except ImportError:
    HAS_NUMPY = False

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False


def load_packets(csv_path: Path) -> List[Dict[str, object]]:
    rows: List[Dict[str, object]] = []
    with csv_path.open("r", encoding="utf-8", newline="") as f:
        for r in csv.DictReader(f):
            rows.append(
                {
                    "t_us": int(r["t_us"]),
                    "dir": r["dir"],
                    "status_hex": r["status_hex"],
                    "ack": int(r["ack"]),
                    "air_out": int(r["air_out"]),
                    "air_in": int(r["air_in"]),
                    "air_spring": int(r["air_spring"]),
                    "set_exten": int(r["set_exten"]),
                    "temp_limit": int(r["temp_limit"]),
                    "sensor_fault": int(r["sensor_fault"]),
                    "pos": int(r["pos"]),
                    "force": int(r["force"]),
                }
            )
    return rows


def load_markers(markers_path: Optional[Path]) -> List[Dict[str, object]]:
    if not markers_path or not markers_path.exists():
        return []
    return json.loads(markers_path.read_text(encoding="utf-8"))


def build_segments(rows: List[Dict[str, object]], markers: List[Dict[str, object]]) -> List[Tuple[str, int, int]]:
    if not rows:
        return []
    t_min = int(rows[0]["t_us"])
    t_max = int(rows[-1]["t_us"])
    if not markers:
        return [("full_capture", t_min, t_max)]

    sorted_m = sorted(markers, key=lambda m: int(m["t_us"]))
    segments: List[Tuple[str, int, int]] = []
    if int(sorted_m[0]["t_us"]) > t_min:
        segments.append(("pre_marker", t_min, int(sorted_m[0]["t_us"])))
    for i, m in enumerate(sorted_m):
        start = int(m["t_us"])
        end = int(sorted_m[i + 1]["t_us"]) if i + 1 < len(sorted_m) else t_max + 1
        label = str(m.get("label") or f"marker_{m.get('marker_id', i+1)}")
        segments.append((label, start, end))
    return segments


def top_fft_peaks(t_us: List[int], pos: List[int], top_n: int = 5) -> List[Tuple[float, float]]:
    """Return top (frequency_hz, amplitude) peaks using uniform-grid FFT."""
    if not HAS_NUMPY or len(t_us) < 64:
        return []
    t = (np.asarray(t_us, dtype=np.float64) - float(t_us[0])) * 1e-6
    y = np.asarray(pos, dtype=np.float64)
    duration = t[-1]
    if duration <= 0.1:
        return []

    dt = float(np.median(np.diff(t)))
    if dt <= 0:
        return []
    fs = 1.0 / dt
    n_grid = int(duration * fs)
    if n_grid < 64:
        return []

    t_grid = np.linspace(0.0, duration, n_grid, endpoint=False)
    y_grid = np.interp(t_grid, t, y)
    y_grid -= np.mean(y_grid)

    win = np.hanning(n_grid)
    spec = np.fft.rfft(y_grid * win)
    freqs = np.fft.rfftfreq(n_grid, d=1.0 / fs)
    # Amplitude correction for Hann window
    amps = (2.0 / np.sum(win)) * np.abs(spec)

    if len(amps) < 3:
        return []

    # Find local maxima above a small noise floor
    peaks: List[Tuple[float, float]] = []
    for i in range(1, len(amps) - 1):
        if freqs[i] < 0.05:
            continue
        if amps[i] >= amps[i - 1] and amps[i] >= amps[i + 1] and amps[i] > 1.0:
            peaks.append((float(freqs[i]), float(amps[i])))

    peaks.sort(key=lambda x: x[1], reverse=True)
    return peaks[:top_n]


def compute_lag_and_corr(p2a: List[Dict[str, object]], a2p: List[Dict[str, object]]) -> Optional[Tuple[float, float]]:
    if not HAS_NUMPY or len(p2a) < 50 or len(a2p) < 50:
        return None
    t0 = float(min(p2a[0]["t_us"], a2p[0]["t_us"]))
    t1 = float(max(p2a[-1]["t_us"], a2p[-1]["t_us"]))
    dur = (t1 - t0) * 1e-6
    if dur < 0.2:
        return None

    fs = 500.0
    t_grid = np.arange(0.0, dur, 1.0 / fs)
    if len(t_grid) < 64:
        return None

    tp = (np.asarray([r["t_us"] for r in p2a], dtype=np.float64) - t0) * 1e-6
    yp = np.interp(t_grid, tp, np.asarray([r["pos"] for r in p2a], dtype=np.float64))
    ta = (np.asarray([r["t_us"] for r in a2p], dtype=np.float64) - t0) * 1e-6
    ya = np.interp(t_grid, ta, np.asarray([r["pos"] for r in a2p], dtype=np.float64))

    yp_z = yp - np.mean(yp)
    ya_z = ya - np.mean(ya)
    if np.std(yp_z) < 1e-3 or np.std(ya_z) < 1e-3:
        return None

    max_lag_samples = min(50, len(t_grid) // 4)  # +/- 100 ms
    best_lag = 0
    best_corr = -1.0
    denom = float(np.linalg.norm(yp_z) * np.linalg.norm(ya_z))
    for lag in range(-max_lag_samples, max_lag_samples + 1):
        if lag >= 0:
            c = float(np.dot(yp_z[: len(yp_z) - lag], ya_z[lag:])) / denom
        else:
            c = float(np.dot(yp_z[-lag:], ya_z[: len(ya_z) + lag])) / denom
        if c > best_corr:
            best_corr = c
            best_lag = lag

    return (best_lag * (1000.0 / fs), best_corr)


def analyze_segment(
    label: str,
    p2a: List[Dict[str, object]],
    a2p: List[Dict[str, object]],
) -> Tuple[str, Dict[str, object]]:
    lines = [f"## Segment: `{label}`"]
    meta: Dict[str, object] = {"label": label, "p2a_count": len(p2a), "a2p_count": len(a2p)}

    if not p2a and not a2p:
        lines.append("- No packets in this segment.\n")
        return "\n".join(lines), meta

    if p2a:
        t_list = [int(r["t_us"]) for r in p2a]
        dts = [t_list[i] - t_list[i - 1] for i in range(1, len(t_list)) if t_list[i] > t_list[i - 1]]
        dt_mean = statistics.mean(dts) if dts else 0.0
        dt_std = statistics.pstdev(dts) if len(dts) > 1 else 0.0
        hz = (1e6 / dt_mean) if dt_mean > 0 else 0.0
        dur_s = (t_list[-1] - t_list[0]) * 1e-6

        pos_list = [int(r["pos"]) for r in p2a]
        frc_list = [int(r["force"]) for r in p2a]
        unique_status = sorted({str(r["status_hex"]) for r in p2a})
        unique_force = sorted(set(frc_list))

        p_min, p_max = min(pos_list), max(pos_list)
        p_center = 0.5 * (p_min + p_max)
        p_pp = p_max - p_min

        max_vel = 0.0
        for i in range(1, len(p2a)):
            dt_i = (int(p2a[i]["t_us"]) - int(p2a[i - 1]["t_us"])) * 1e-6
            if dt_i > 0:
                v = abs(int(p2a[i]["pos"]) - int(p2a[i - 1]["pos"])) / dt_i
                if v > max_vel:
                    max_vel = v

        lines.append(f"- **Duration**: {dur_s:.2f} s | **P→A packets**: {len(p2a)} ({hz:.1f} Hz, dt={dt_mean:.0f}±{dt_std:.0f} µs)")
        lines.append(f"- **Position (`pos`)**: min={p_min}, max={p_max}, center={p_center:.1f}, pk-pk={p_pp}, max|vel|={max_vel:.0f} units/s")
        if len(unique_force) <= 8:
            lines.append(f"- **Force (`force`)**: unique={unique_force}")
        else:
            lines.append(f"- **Force (`force`)**: min={min(frc_list)}, max={max(frc_list)} ({len(unique_force)} unique values)")
        lines.append(f"- **P→A status bytes**: `{', '.join(unique_status)}`")

        flag_counts = {
            k: sum(int(r[k]) for r in p2a)
            for k in ("ack", "air_out", "air_in", "air_spring", "set_exten")
        }
        lines.append(f"- **P→A flags (packet counts)**: {flag_counts}")

        peaks = top_fft_peaks(t_list, pos_list, top_n=5)
        if peaks:
            pk_str = ", ".join(f"{f:.2f} Hz (amp {a:.1f})" for f, a in peaks)
            lines.append(f"- **Top FFT peaks**: {pk_str}")
        elif not HAS_NUMPY:
            lines.append("- **Top FFT peaks**: *(install `numpy` for FFT analysis)*")

    if a2p:
        unique_a_status = sorted({str(r["status_hex"]) for r in a2p})
        a_pos = [int(r["pos"]) for r in a2p]
        a_frc = [int(r["force"]) for r in a2p]
        lines.append(f"- **A→P packets**: {len(a2p)} | status bytes: `{', '.join(unique_a_status)}`")
        lines.append(f"- **A→P feedback**: pos=[{min(a_pos)}, {max(a_pos)}], force=[{min(a_frc)}, {max(a_frc)}]")
        a_flags = {
            k: sum(int(r[k]) for r in a2p)
            for k in ("ack", "sensor_fault", "temp_limit", "air_spring")
        }
        lines.append(f"- **A→P flags (packet counts)**: {a_flags}")

    if p2a and a2p:
        lag_res = compute_lag_and_corr(p2a, a2p)
        if lag_res is not None:
            lag_ms, corr = lag_res
            lines.append(f"- **Actuator tracking lag**: {lag_ms:.1f} ms (max correlation={corr:.3f})")

    lines.append("")
    return "\n".join(lines), meta


def make_plots(out_dir: Path, label: str, p2a: List[Dict[str, object]], a2p: List[Dict[str, object]]) -> None:
    if not HAS_MATPLOTLIB or not HAS_NUMPY or len(p2a) < 16:
        return
    safe_label = "".join(c if c.isalnum() or c in "-_" else "_" for c in label)[:40]
    t0 = float(p2a[0]["t_us"])
    tp = (np.asarray([r["t_us"] for r in p2a], dtype=np.float64) - t0) * 1e-6
    yp = np.asarray([r["pos"] for r in p2a], dtype=np.float64)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6))
    ax1.plot(tp, yp, label="Pendant cmd", linewidth=1.0)
    if a2p:
        ta = (np.asarray([r["t_us"] for r in a2p], dtype=np.float64) - t0) * 1e-6
        ya = np.asarray([r["pos"] for r in a2p], dtype=np.float64)
        ax1.plot(ta, ya, label="Actuator fb", linewidth=0.9, alpha=0.8)
    ax1.set_title(f"Segment: {label} — Waveform")
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("Position")
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    peaks = top_fft_peaks([int(r["t_us"]) for r in p2a], [int(r["pos"]) for r in p2a], top_n=10)
    dt = float(np.median(np.diff(tp)))
    if dt > 0 and tp[-1] > 0.1:
        fs = 1.0 / dt
        n_grid = int(tp[-1] * fs)
        t_grid = np.linspace(0.0, tp[-1], n_grid, endpoint=False)
        y_grid = np.interp(t_grid, tp, yp)
        y_grid -= np.mean(y_grid)
        win = np.hanning(n_grid)
        freqs = np.fft.rfftfreq(n_grid, d=1.0 / fs)
        amps = (2.0 / np.sum(win)) * np.abs(np.fft.rfft(y_grid * win))
        mask = freqs <= 40.0
        ax2.plot(freqs[mask], amps[mask], linewidth=1.0)
        for f_pk, a_pk in peaks[:5]:
            if f_pk <= 40.0:
                ax2.plot(f_pk, a_pk, "ro", markersize=4)
                ax2.annotate(f"{f_pk:.2f} Hz", (f_pk, a_pk), fontsize=8)
    ax2.set_title("FFT Magnitude Spectrum (0–40 Hz)")
    ax2.set_xlabel("Frequency (Hz)")
    ax2.set_ylabel("Amplitude")
    ax2.grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_dir / f"plot_{safe_label}.png", dpi=120)
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description="Analyze a NimbleStroker capture directory or CSV.")
    parser.add_argument("capture_dir", nargs="?", help="Capture directory containing packets.csv and markers.json")
    parser.add_argument("--csv", default=None, help="Explicit path to packets.csv")
    parser.add_argument("--markers", default=None, help="Explicit path to markers.json")
    parser.add_argument("--no-plots", action="store_true", help="Skip generating PNG plots even if matplotlib is available.")
    parser.add_argument("--include-transitions", action="store_true", help="Include pre_marker and __transition__ segments in the report and plots.")
    args = parser.parse_args()

    if args.csv:
        csv_path = Path(args.csv)
        out_dir = csv_path.parent
        markers_path = Path(args.markers) if args.markers else (out_dir / "markers.json")
    elif args.capture_dir:
        out_dir = Path(args.capture_dir)
        csv_path = out_dir / "packets.csv"
        markers_path = Path(args.markers) if args.markers else (out_dir / "markers.json")
    else:
        parser.error("Provide a capture directory or --csv path.")

    rows = load_packets(csv_path)
    markers = load_markers(markers_path)
    segments = build_segments(rows, markers)

    skipped_transitions = 0
    segment_blocks: List[str] = []
    for label, t_start, t_end in segments:
        if not args.include_transitions and label in ("pre_marker", "__transition__"):
            skipped_transitions += 1
            continue
        seg_rows = [r for r in rows if t_start <= int(r["t_us"]) < t_end]
        p2a = [r for r in seg_rows if r["dir"] == "P2A"]
        a2p = [r for r in seg_rows if r["dir"] == "A2P"]
        md, _ = analyze_segment(label, p2a, a2p)
        segment_blocks.append(md)
        if not args.no_plots:
            make_plots(out_dir, label, p2a, a2p)

    report_lines = [
        "# NimbleStroker Capture Analysis Report",
        "",
        f"- Source: `{csv_path}`",
        f"- Total packets: {len(rows)}",
        f"- Markers: {len(markers)}",
        f"- Skipped transition segments (`pre_marker`/`__transition__`): {skipped_transitions}",
        f"- NumPy FFT available: {HAS_NUMPY}",
        f"- Matplotlib plots available: {HAS_MATPLOTLIB and not args.no_plots}",
        "",
    ] + segment_blocks

    report_path = out_dir / "analysis_report.md"
    report_path.write_text("\n".join(report_lines), encoding="utf-8")
    print(f"Wrote {report_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
