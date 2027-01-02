#!/usr/bin/env python3
"""Generate a realistic synthetic NimbleStroker capture (raw.bin + markers.json).

Used to verify the full ESP32 log-frame decoder, 32-bit micros() rollover unwrapper,
unparsed-byte capture, DSP analysis, and waveform-lab overlay export before real
hardware arrives.

Usage:
  python tools/generate_synthetic.py --out captures/synthetic_test
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
from pathlib import Path
from typing import Dict, List, Tuple

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.capture import (  # noqa: E402
    REC_ACT_TO_PEND,
    REC_MARKER,
    REC_PEND_TO_ACT,
    REC_RAW_ACT,
    REC_RAW_PEND,
    REC_STATS,
    encode_log_frame,
)

NIMBLE_SYSTEM_TYPE = 0x04
NODE_PENDANT = 0x00
NODE_ACTUATOR = 0x01
MARKER_SOURCE_BUTTON = 0x01


def encode_nimble_packet(
    direction: str,
    position: int,
    force: int,
    *,
    ack: bool = True,
    air_out: bool = False,
    air_in: bool = False,
    air_spring: bool = False,
    set_exten: bool = False,
    temp_limit: bool = False,
    sensor_fault: bool = False,
) -> bytes:
    """Build a valid 7-byte Nimble frame with sign-magnitude encoding and additive checksum."""
    is_p2a = direction == "P2A"
    status = (NIMBLE_SYSTEM_TYPE << 5)
    if ack:
        status |= 0x01
    if is_p2a:
        if air_out:
            status |= 0x02
        if air_in:
            status |= 0x04
        if air_spring:
            status |= 0x08
        if set_exten:
            status |= 0x10
    else:
        if sensor_fault:
            status |= 0x02
        if temp_limit:
            status |= 0x04
        if air_spring:
            status |= 0x08

    pos_clamped = max(-1000, min(1000, int(round(position))))
    pos_neg = pos_clamped < 0
    pos_mag = abs(pos_clamped)
    node_type = NODE_PENDANT if is_p2a else NODE_ACTUATOR
    pos_l = pos_mag & 0xFF
    pos_h = (node_type << 5) | (0x04 if pos_neg else 0x00) | ((pos_mag >> 8) & 0x03)

    if is_p2a:
        frc_clamped = max(0, min(1023, int(round(force))))
        frc_neg = False
    else:
        frc_clamped = max(-1023, min(1023, int(round(force))))
        frc_neg = frc_clamped < 0
    frc_mag = abs(frc_clamped)
    frc_l = frc_mag & 0xFF
    frc_h = (0x04 if frc_neg else 0x00) | ((frc_mag >> 8) & 0x03)

    body = bytes([status, pos_l, pos_h, frc_l, frc_h])
    chk = sum(body) & 0xFFFF
    return body + struct.pack("<H", chk)


def encode_marker_payload(marker_id: int, encoder_count: int = 0, source: int = MARKER_SOURCE_BUTTON) -> bytes:
    return struct.pack("<HiB", marker_id & 0xFFFF, int(encoder_count), source & 0xFF)


def encode_raw_chunk_payload(raw_bytes: bytes) -> bytes:
    chunk = raw_bytes[:6]
    return bytes([len(chunk)]) + chunk + bytes(6 - len(chunk))


def triangle_wave(phase_rad: float) -> float:
    u = (phase_rad / (2.0 * math.pi)) % 1.0
    if u < 0.25:
        return 4.0 * u
    if u < 0.75:
        return 2.0 - 4.0 * u
    return 4.0 * u - 4.0


def generate_synthetic_capture(out_dir: Path, *, fs_hz: int = 500) -> Dict[str, object]:
    """Write raw.bin, expected_markers.json, and ground_truth.json to out_dir."""
    out_dir.mkdir(parents=True, exist_ok=True)
    raw_path = out_dir / "raw.bin"
    expected_markers_path = out_dir / "expected_markers.json"
    truth_path = out_dir / "ground_truth.json"

    dt_us = int(round(1_000_000 / fs_hz))
    lag_us = 14_000  # 14 ms simulated actuator tracking lag

    # Start near the 32-bit micros() rollover (~10 s before 0x100000000) so the
    # rollover occurs cleanly mid-capture during active streaming.
    base_u32 = 0x100000000 - 10_000_000

    seq = 0
    marker_id = 1
    out_bytes = bytearray()
    expected_markers: List[Dict[str, object]] = []
    t_abs_us = 0

    def next_seq() -> int:
        nonlocal seq
        s = seq
        seq = (seq + 1) & 0xFF
        return s

    def emit_frame(rec_type: int, t_rel_us: int, payload: bytes) -> None:
        t_u32 = (base_u32 + t_rel_us) & 0xFFFFFFFF
        out_bytes.extend(encode_log_frame(rec_type, next_seq(), t_u32, payload))

    def emit_marker(label: str, t_rel_us: int) -> None:
        nonlocal marker_id
        mid = marker_id
        marker_id += 1
        emit_frame(REC_MARKER, t_rel_us, encode_marker_payload(mid, 0, MARKER_SOURCE_BUTTON))
        expected_markers.append({"marker_id": mid, "t_rel_us": t_rel_us, "label": label})

    segments: List[Tuple[str, float, object]] = [
        ("01_stopped_idle", 3.0, lambda t: (0.0, False, False)),
        (
            "02_start_and_baseline",
            4.0,
            lambda t: (
                min(1.0, t / 0.5) * 500.0 * math.sin(2.0 * math.pi * 2.0 * t),
                True,
                False,
            ),
        ),
        ("03_air_in", 2.0, lambda t: (0.0, True, True)),
        (
            "07_speed_50",
            6.0,
            lambda t: (500.0 * math.sin(2.0 * math.pi * 2.0 * t), True, False),
        ),
        (
            "07b_triangle_test",
            6.0,
            lambda t: (500.0 * triangle_wave(2.0 * math.pi * 2.0 * t), True, False),
        ),
        (
            "11_texture_50_nature_high",
            6.0,
            lambda t: (
                250.0 * math.sin(2.0 * math.pi * 2.0 * t)
                + 250.0 * math.sin(2.0 * math.pi * 14.0 * t),
                True,
                False,
            ),
        ),
        (
            "13_texture_50_nature_low_spd50",
            14.0,
            lambda t: (
                375.0 * math.sin(2.0 * math.pi * 2.0 * t)
                + 375.0 * math.sin(2.0 * math.pi * 2.15 * t),
                True,
                False,
            ),
        ),
    ]

    for seg_idx, (label, dur_s, fn) in enumerate(segments):
        emit_marker(label, t_abs_us)

        # Inject non-standard/unparsed calibration-like raw bytes in 03_air_in
        if label == "03_air_in":
            emit_frame(REC_RAW_PEND, t_abs_us + 500, encode_raw_chunk_payload(bytes.fromhex("DEADBEEF01")))
            emit_frame(REC_RAW_ACT, t_abs_us + 800, encode_raw_chunk_payload(bytes.fromhex("CAFEBABE")))

        n_samples = int(round(dur_s * fs_hz))
        for i in range(n_samples):
            t_local = i / fs_hz
            pos_val, ack_val, air_in_val = fn(t_local)
            t_lag = max(0.0, t_local - lag_us * 1e-6)
            act_pos_val, _, _ = fn(t_lag)

            p2a_pkt = encode_nimble_packet(
                "P2A",
                pos_val,
                1023,
                ack=ack_val,
                air_in=air_in_val,
            )
            a2p_pkt = encode_nimble_packet(
                "A2P",
                act_pos_val,
                int(round(-0.25 * act_pos_val)),  # bipolar force feedback
                ack=ack_val,
            )
            emit_frame(REC_PEND_TO_ACT, t_abs_us, p2a_pkt)
            emit_frame(REC_ACT_TO_PEND, t_abs_us + 200, a2p_pkt)

            if i % fs_hz == 0:
                stats_payload = struct.pack("<HHHB", fs_hz, fs_hz, 0, 0)
                emit_frame(REC_STATS, t_abs_us + 400, stats_payload)

            # Inject garbage bytes and a CRC-corrupted LogFrame mid-segment to test resync & CRC rejection.
            if seg_idx == 3 and i == 100:
                bad_frame = bytearray(encode_log_frame(REC_PEND_TO_ACT, next_seq(), (base_u32 + t_abs_us) & 0xFFFFFFFF, p2a_pkt))
                bad_frame[-1] ^= 0xFF
                out_bytes.extend(b"\xFF\xAA\x00\x12\x34")
                out_bytes.extend(bad_frame)

            t_abs_us += dt_us

    raw_path.write_bytes(bytes(out_bytes))
    expected_markers_path.write_text(json.dumps(expected_markers, indent=2), encoding="utf-8")
    truth = {
        "fs_hz": fs_hz,
        "base_u32": base_u32,
        "total_duration_s": round(t_abs_us * 1e-6, 3),
        "rollover_injected": True,
        "raw_pend_bytes": 5,
        "raw_act_bytes": 4,
        "expected": {
            "07_speed_50": {"f1_hz": 2.0, "a1": 500.0, "lag_ms": 14.0, "thd_max_pct": 2.0},
            "07b_triangle_test": {"f1_hz": 2.0, "thd_min_pct": 10.0},
            "11_texture_50_nature_high": {"f1_hz": 2.0, "f2_hz": 14.0},
            "13_texture_50_nature_low_spd50": {"env_depth_min_pct": 50.0, "env_hz": 0.15},
        },
    }
    truth_path.write_text(json.dumps(truth, indent=2), encoding="utf-8")
    return truth


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate synthetic NimbleStroker capture data.")
    parser.add_argument("--out", default="captures/synthetic_test", help="Output directory.")
    args = parser.parse_args()

    truth = generate_synthetic_capture(Path(args.out))
    print(f"Generated synthetic capture in {args.out}")
    print(json.dumps(truth, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
