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
    from scipy.signal import hilbert as scipy_hilbert
    HAS_SCIPY = True
except ImportError:
    scipy_hilbert = None
    HAS_SCIPY = False

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False

MAX_OVERLAY_DURATION_S = 20.0
MAX_OVERLAY_SAMPLES = 10000
RAMP_LABEL_KEYWORDS = ("start", "stop", "pause", "air_in", "air_out", "cal")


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


def load_unparsed_summary(unparsed_path: Optional[Path]) -> Optional[Dict[str, int]]:
    if not unparsed_path or not unparsed_path.exists():
        return None
    p2a_bytes = 0
    a2p_bytes = 0
    chunks = 0
    with unparsed_path.open("r", encoding="utf-8", newline="") as f:
        for r in csv.DictReader(f):
            chunks += 1
            c = int(r.get("count", 0))
            if r.get("dir") == "P2A":
                p2a_bytes += c
            else:
                a2p_bytes += c
    return {"chunks": chunks, "p2a_bytes": p2a_bytes, "a2p_bytes": a2p_bytes}


def _resample_uniform(t_us: List[int], pos: List[int], fs: float = 500.0) -> Optional[Tuple["np.ndarray", "np.ndarray"]]:
    if not HAS_NUMPY or len(t_us) < 64:
        return None
    t = (np.asarray(t_us, dtype=np.float64) - float(t_us[0])) * 1e-6
    y = np.asarray(pos, dtype=np.float64)
    duration = float(t[-1])
    if duration <= 0.1:
        return None
    n_grid = int(duration * fs)
    if n_grid < 64:
        return None
    t_grid = np.linspace(0.0, duration, n_grid, endpoint=False)
    y_grid = np.interp(t_grid, t, y)
    return t_grid, y_grid


def compute_waveform_shape(t_us: List[int], pos: List[int]) -> Optional[Dict[str, object]]:
    """Compute harmonic distortion (THD), crest factor, velocity asymmetry, and shape hint."""
    if not HAS_NUMPY or len(t_us) < 64:
        return None
    p_pp = max(pos) - min(pos)
    if p_pp < 20:
        return None

    res = _resample_uniform(t_us, pos, fs=500.0)
    if res is None:
        return None
    t_grid, y_grid = res
    y0 = y_grid - np.mean(y_grid)
    n_grid = len(y0)
    fs = 500.0

    rms = float(np.sqrt(np.mean(y0 ** 2)))
    if rms < 1e-6:
        return None
    crest_factor = float(np.max(np.abs(y0)) / rms)

    win = np.hanning(n_grid)
    spec = np.fft.rfft(y0 * win)
    freqs = np.fft.rfftfreq(n_grid, d=1.0 / fs)
    amps = (2.0 / np.sum(win)) * np.abs(spec)

    f_mask = freqs >= 0.1
    if not np.any(f_mask):
        return None
    f_idx_offset = int(np.argmax(f_mask))
    fund_idx = f_idx_offset + int(np.argmax(amps[f_mask]))
    f1 = float(freqs[fund_idx])
    a1 = float(amps[fund_idx])
    if a1 < 1.0 or f1 <= 0.0:
        return None

    df = float(freqs[1] - freqs[0]) if len(freqs) > 1 else 1.0
    search_bw = max(0.15, 2.0 * df)
    nyquist = 0.5 * fs

    harmonics: Dict[int, float] = {}
    for h in (2, 3, 4, 5):
        hf = h * f1
        if hf >= nyquist:
            harmonics[h] = 0.0
            continue
        band = (freqs >= hf - search_bw) & (freqs <= hf + search_bw)
        harmonics[h] = float(np.max(amps[band])) if np.any(band) else 0.0

    a2, a3, a4, a5 = harmonics[2], harmonics[3], harmonics[4], harmonics[5]
    thd_pct = 100.0 * math.sqrt(a2 ** 2 + a3 ** 2 + a4 ** 2 + a5 ** 2) / a1
    odd_pct = 100.0 * math.sqrt(a3 ** 2 + a5 ** 2) / a1
    even_pct = 100.0 * math.sqrt(a2 ** 2 + a4 ** 2) / a1

    vel = np.diff(y0) / np.diff(t_grid)
    pos_vel = vel[vel > 1.0]
    neg_vel = -vel[vel < -1.0]
    if len(pos_vel) > 0 and len(neg_vel) > 0:
        vel_asym = float(np.median(pos_vel) / np.median(neg_vel))
    else:
        vel_asym = 1.0

    if thd_pct < 3.0:
        shape_hint = "sine-like"
    elif even_pct > 3.0:
        shape_hint = "asymmetric"
    elif odd_pct > 5.0:
        shape_hint = "triangle/trapezoid-like"
    else:
        shape_hint = "mildly harmonic"

    return {
        "f1_hz": f1,
        "a1": a1,
        "harmonics": harmonics,
        "thd_pct": thd_pct,
        "odd_pct": odd_pct,
        "even_pct": even_pct,
        "crest_factor": crest_factor,
        "vel_asymmetry_ratio": vel_asym,
        "shape_hint": shape_hint,
    }


def compute_envelope_and_clipping(t_us: List[int], pos: List[int]) -> Dict[str, object]:
    """Compute wire/flat-top clipping stats and (with scipy) Hilbert envelope depth & rate."""
    out: Dict[str, object] = {
        "wire_clip_pct": 0.0,
        "flat_top_pct": 0.0,
        "env_depth_pct": None,
        "env_hz": None,
    }
    if not pos:
        return out

    n = len(pos)
    wire_clipped = sum(1 for v in pos if abs(v) >= 995)
    out["wire_clip_pct"] = 100.0 * wire_clipped / n

    max_abs = max(abs(v) for v in pos)
    if max_abs >= 748:
        repeats = 0
        for i in range(1, n):
            if pos[i] == pos[i - 1] and abs(pos[i]) >= max_abs - 1:
                repeats += 1
        out["flat_top_pct"] = 100.0 * repeats / n

    if not HAS_SCIPY or not HAS_NUMPY or n < 256 or (max(pos) - min(pos)) < 20:
        return out

    res = _resample_uniform(t_us, pos, fs=500.0)
    if res is None:
        return out
    _, y_grid = res
    if len(y_grid) < 256:
        return out
    y0 = y_grid - np.mean(y_grid)
    env = np.abs(scipy_hilbert(y0))
    trim = max(1, int(0.05 * len(env)))
    env_trim = env[trim:-trim] if len(env) > 2 * trim + 16 else env
    p5 = float(np.percentile(env_trim, 5))
    p95 = float(np.percentile(env_trim, 95))
    if (p95 + p5) > 1e-6:
        depth_pct = 100.0 * (p95 - p5) / (p95 + p5)
    else:
        depth_pct = 0.0
    out["env_depth_pct"] = depth_pct

    if depth_pct >= 15.0 and len(env_trim) >= 64:
        e0 = env_trim - np.mean(env_trim)
        win = np.hanning(len(e0))
        spec = np.fft.rfft(e0 * win)
        freqs = np.fft.rfftfreq(len(e0), d=1.0 / 500.0)
        amps = (2.0 / np.sum(win)) * np.abs(spec)
        band = (freqs >= 0.05) & (freqs <= 5.0)
        if np.any(band):
            band_freqs = freqs[band]
            band_amps = amps[band]
            pk = int(np.argmax(band_amps))
            if float(band_amps[pk]) > 1.0:
                out["env_hz"] = float(band_freqs[pk])
    return out


def compute_ramp_metrics(p2a: List[Dict[str, object]]) -> Dict[str, object]:
    """Compute peak slew rate, status-bit transitions, and 10%-90% envelope rise/fall time."""
    if not p2a:
        return {"max_slew": 0.0, "flag_transitions": [], "rise_ms": None, "fall_ms": None}

    t0 = int(p2a[0]["t_us"])
    max_slew = 0.0
    for i in range(1, len(p2a)):
        dt_s = (int(p2a[i]["t_us"]) - int(p2a[i - 1]["t_us"])) * 1e-6
        if dt_s > 0:
            slew = abs(int(p2a[i]["pos"]) - int(p2a[i - 1]["pos"])) / dt_s
            if slew > max_slew:
                max_slew = slew

    flag_transitions: List[str] = []
    for flag in ("ack", "air_in", "air_out", "air_spring", "set_exten"):
        first_rise = None
        first_fall = None
        prev = int(p2a[0][flag])
        for r in p2a[1:]:
            cur = int(r[flag])
            if cur != prev:
                dt_ms = (int(r["t_us"]) - t0) * 1e-3
                if cur == 1 and first_rise is None:
                    first_rise = dt_ms
                elif cur == 0 and first_fall is None:
                    first_fall = dt_ms
                prev = cur
        if first_rise is not None or first_fall is not None:
            parts = []
            if first_rise is not None:
                parts.append(f"rise@{first_rise:.0f}ms")
            if first_fall is not None:
                parts.append(f"fall@{first_fall:.0f}ms")
            flag_transitions.append(f"{flag}:{'/'.join(parts)}")

    rise_ms: Optional[float] = None
    fall_ms: Optional[float] = None
    if HAS_SCIPY and HAS_NUMPY and len(p2a) >= 200:
        t_list = [int(r["t_us"]) for r in p2a]
        pos_list = [int(r["pos"]) for r in p2a]
        res = _resample_uniform(t_list, pos_list, fs=500.0)
        if res is not None:
            t_grid, y_grid = res
            if max(pos_list) - min(pos_list) >= 50:
                env = np.abs(scipy_hilbert(y_grid - np.mean(y_grid)))
                win_len = 25  # 50 ms moving average
                env_s = np.convolve(env, np.ones(win_len) / win_len, mode="same")
                hi = float(np.percentile(env_s, 95))
                lo = float(np.percentile(env_s, 5))
                if hi > 50.0 and lo < 0.25 * hi:
                    t10 = lo + 0.1 * (hi - lo)
                    t90 = lo + 0.9 * (hi - lo)
                    idx_peak = int(np.argmax(env_s >= t90))
                    if float(np.mean(env_s[: min(25, len(env_s))])) < t10:
                        pre = env_s[: idx_peak + 1]
                        low_idxs = np.where(pre <= t10)[0]
                        if len(low_idxs) > 0:
                            i10 = int(low_idxs[-1])
                            rise_ms = float((t_grid[idx_peak] - t_grid[i10]) * 1000.0)
                    if float(np.mean(env_s[-min(25, len(env_s)) :])) < t10:
                        high_idxs = np.where(env_s >= t90)[0]
                        if len(high_idxs) > 0:
                            i90 = int(high_idxs[-1])
                            post = env_s[i90:]
                            end_low = np.where(post <= t10)[0]
                            if len(end_low) > 0:
                                i10_end = i90 + int(end_low[0])
                                fall_ms = float((t_grid[i10_end] - t_grid[i90]) * 1000.0)

    return {
        "max_slew": max_slew,
        "flag_transitions": flag_transitions,
        "rise_ms": rise_ms,
        "fall_ms": fall_ms,
    }


def _build_overlay_segment(
    label: str,
    p2a: List[Dict[str, object]],
    a2p: List[Dict[str, object]],
    meta: Dict[str, object],
) -> Optional[Dict[str, object]]:
    if not p2a:
        return None
    t0 = int(p2a[0]["t_us"])
    t_end_limit = t0 + int(MAX_OVERLAY_DURATION_S * 1e6)
    p2a_slice = [r for r in p2a if int(r["t_us"]) <= t_end_limit]
    if not p2a_slice:
        return None

    step = max(1, math.ceil(len(p2a_slice) / MAX_OVERLAY_SAMPLES))
    p2a_ds = p2a_slice[::step]
    t_s = [round((int(r["t_us"]) - t0) * 1e-6, 4) for r in p2a_ds]
    p2a_pos = [int(r["pos"]) for r in p2a_ds]
    dur_s = round(t_s[-1], 4) if t_s else 0.0
    fs_hz = round((len(t_s) - 1) / dur_s, 1) if dur_s > 0 else 0.0

    a2p_pos: List[int] = []
    if a2p and HAS_NUMPY:
        ta = (np.asarray([int(r["t_us"]) for r in a2p], dtype=np.float64) - float(t0)) * 1e-6
        ya = np.asarray([int(r["pos"]) for r in a2p], dtype=np.float64)
        a2p_interp = np.interp(np.asarray(t_s, dtype=np.float64), ta, ya)
        a2p_pos = [int(round(v)) for v in a2p_interp]
    elif a2p:
        j = 0
        for ts_val in t_s:
            target_us = t0 + ts_val * 1e6
            while j + 1 < len(a2p) and abs(int(a2p[j + 1]["t_us"]) - target_us) <= abs(int(a2p[j]["t_us"]) - target_us):
                j += 1
            a2p_pos.append(int(a2p[j]["pos"]))

    return {
        "label": label,
        "duration_s": dur_s,
        "fs_hz": fs_hz,
        "stats": {
            "f1_hz": meta.get("f1_hz"),
            "a1": meta.get("a1"),
            "f2_hz": meta.get("f2_hz"),
            "a2": meta.get("a2"),
            "thd_pct": meta.get("thd_pct"),
            "env_depth_pct": meta.get("env_depth_pct"),
            "env_hz": meta.get("env_hz"),
            "pos_min": meta.get("pos_min"),
            "pos_max": meta.get("pos_max"),
            "lag_ms": meta.get("lag_ms"),
        },
        "t_s": t_s,
        "p2a_pos": p2a_pos,
        "a2p_pos": a2p_pos,
    }


def _fmt_opt(val: Optional[float], digits: int = 2) -> str:
    if val is None:
        return "—"
    return f"{val:.{digits}f}"


def build_summary_table(metas: List[Dict[str, object]]) -> List[str]:
    if not metas:
        return []
    lines = [
        "## Segment Summary",
        "",
        "| Segment | Dur (s) | P2A Hz | Pos [min, max] | f1 (Hz) | A1 | f2 (Hz) | A2 | THD % | Env Depth % | Lag (ms) | Force |",
        "|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for m in metas:
        pos_range = (
            f"[{m['pos_min']}, {m['pos_max']}]"
            if m.get("pos_min") is not None
            else "—"
        )
        lines.append(
            f"| `{m['label']}` "
            f"| {_fmt_opt(m.get('dur_s'), 2)} "
            f"| {_fmt_opt(m.get('p2a_hz'), 1)} "
            f"| {pos_range} "
            f"| {_fmt_opt(m.get('f1_hz'), 2)} "
            f"| {_fmt_opt(m.get('a1'), 1)} "
            f"| {_fmt_opt(m.get('f2_hz'), 2)} "
            f"| {_fmt_opt(m.get('a2'), 1)} "
            f"| {_fmt_opt(m.get('thd_pct'), 2)} "
            f"| {_fmt_opt(m.get('env_depth_pct'), 1)} "
            f"| {_fmt_opt(m.get('lag_ms'), 1)} "
            f"| {m.get('force_summary', '—')} |"
        )
    lines.append("")
    return lines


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
    include_ramps: bool = False,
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

        meta["dur_s"] = dur_s
        meta["p2a_hz"] = hz
        meta["pos_min"] = p_min
        meta["pos_max"] = p_max
        meta["force_summary"] = (
            f"{unique_force[0]}" if len(unique_force) == 1
            else f"{min(frc_list)}..{max(frc_list)}"
        )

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
            meta["f1_hz"] = round(peaks[0][0], 4)
            meta["a1"] = round(peaks[0][1], 2)
            if len(peaks) >= 2:
                meta["f2_hz"] = round(peaks[1][0], 4)
                meta["a2"] = round(peaks[1][1], 2)
        elif not HAS_NUMPY:
            lines.append("- **Top FFT peaks**: *(install `numpy` for FFT analysis)*")

        shape = compute_waveform_shape(t_list, pos_list)
        if shape is not None:
            meta["thd_pct"] = round(float(shape["thd_pct"]), 2)
            h = shape["harmonics"]
            lines.append(
                f"- **Waveform shape**: {shape['shape_hint']} | "
                f"THD={shape['thd_pct']:.2f}% (odd={shape['odd_pct']:.2f}%, even={shape['even_pct']:.2f}%) | "
                f"crest={shape['crest_factor']:.3f} | vel_asym={shape['vel_asymmetry_ratio']:.2f} | "
                f"H2–H5=[{h[2]:.1f}, {h[3]:.1f}, {h[4]:.1f}, {h[5]:.1f}]"
            )

        env = compute_envelope_and_clipping(t_list, pos_list)
        meta["env_depth_pct"] = round(float(env["env_depth_pct"]), 2) if env["env_depth_pct"] is not None else None
        meta["env_hz"] = round(float(env["env_hz"]), 4) if env["env_hz"] is not None else None
        clip_parts = [f"wire_clip={env['wire_clip_pct']:.2f}%", f"flat_top={env['flat_top_pct']:.2f}%"]
        if env["env_depth_pct"] is not None:
            env_str = f"env_depth={env['env_depth_pct']:.1f}%"
            if env["env_hz"] is not None:
                env_str += f" @ {env['env_hz']:.2f} Hz"
            clip_parts.append(env_str)
        elif not HAS_SCIPY:
            clip_parts.append("Hilbert envelope: install `scipy`")
        lines.append(f"- **Clipping & Envelope**: {' | '.join(clip_parts)}")

        label_l = label.lower()
        if include_ramps or any(k in label_l for k in RAMP_LABEL_KEYWORDS):
            ramp = compute_ramp_metrics(p2a)
            ramp_parts = [f"max_slew={ramp['max_slew']:.0f} units/s"]
            if ramp["rise_ms"] is not None:
                ramp_parts.append(f"rise_10_90={ramp['rise_ms']:.0f} ms")
            if ramp["fall_ms"] is not None:
                ramp_parts.append(f"fall_90_10={ramp['fall_ms']:.0f} ms")
            if ramp["flag_transitions"]:
                ramp_parts.append(f"flags=[{', '.join(ramp['flag_transitions'])}]")
            lines.append(f"- **Ramp / Transition**: {' | '.join(ramp_parts)}")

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
            meta["lag_ms"] = round(lag_ms, 2)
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
    parser.add_argument("--export-json", default=None, help="Explicit output path for waveform_lab_overlay.json.")
    parser.add_argument("--no-json", action="store_true", help="Skip exporting waveform_lab_overlay.json.")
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
    unparsed_summary = load_unparsed_summary(out_dir / "unparsed_bytes.csv")
    segments = build_segments(rows, markers)

    skipped_transitions = 0
    segment_blocks: List[str] = []
    segment_metas: List[Dict[str, object]] = []
    overlay_segments: List[Dict[str, object]] = []
    for label, t_start, t_end in segments:
        if not args.include_transitions and label in ("pre_marker", "__transition__"):
            skipped_transitions += 1
            continue
        seg_rows = [r for r in rows if t_start <= int(r["t_us"]) < t_end]
        p2a = [r for r in seg_rows if r["dir"] == "P2A"]
        a2p = [r for r in seg_rows if r["dir"] == "A2P"]
        md, meta = analyze_segment(label, p2a, a2p, include_ramps=args.include_transitions)
        segment_blocks.append(md)
        segment_metas.append(meta)
        overlay_seg = _build_overlay_segment(label, p2a, a2p, meta)
        if overlay_seg is not None:
            overlay_segments.append(overlay_seg)
        if not args.no_plots:
            make_plots(out_dir, label, p2a, a2p)

    header_lines = [
        "# NimbleStroker Capture Analysis Report",
        "",
        f"- Source: `{csv_path}`",
        f"- Total packets: {len(rows)}",
        f"- Markers: {len(markers)}",
        f"- Skipped transition segments (`pre_marker`/`__transition__`): {skipped_transitions}",
        f"- NumPy FFT available: {HAS_NUMPY}",
        f"- SciPy Hilbert available: {HAS_SCIPY}",
        f"- Matplotlib plots available: {HAS_MATPLOTLIB and not args.no_plots}",
    ]
    if unparsed_summary is not None:
        header_lines.append(
            f"- Unparsed UART bytes (`unparsed_bytes.csv`): "
            f"{unparsed_summary['p2a_bytes']} B P→A, {unparsed_summary['a2p_bytes']} B A→P "
            f"({unparsed_summary['chunks']} chunks)"
        )
    header_lines.append("")

    report_lines = header_lines + build_summary_table(segment_metas) + segment_blocks

    report_path = out_dir / "analysis_report.md"
    report_path.write_text("\n".join(report_lines), encoding="utf-8")
    print(f"Wrote {report_path}")

    if not args.no_json:
        json_path = Path(args.export_json) if args.export_json else (out_dir / "waveform_lab_overlay.json")
        overlay_doc = {
            "schema": "nimble_capture_overlay_v1",
            "source": csv_path.name,
            "segments": overlay_segments,
        }
        json_path.write_text(json.dumps(overlay_doc, separators=(",", ":")), encoding="utf-8")
        print(f"Wrote {json_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
