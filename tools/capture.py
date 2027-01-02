#!/usr/bin/env python3
"""Capture binary frames from the NimbleStroker ESP32 MITM pendant logger.

Saves:
  - raw.bin       Exact binary stream captured from USB serial
  - packets.csv   All decoded Pendant->Actuator and Actuator->Pendant frames
  - markers.json  Hardware encoder-button markers and keyboard-entered labels
"""

from __future__ import annotations

import argparse
import csv
import json
import struct
import sys
import threading
import time
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional, Tuple

LOG_SYNC_0 = 0xAA
LOG_SYNC_1 = 0x55
LOG_FRAME_LEN = 16

REC_PEND_TO_ACT = 0x01
REC_ACT_TO_PEND = 0x02
REC_MARKER = 0x03
REC_STATS = 0x04
REC_RAW_PEND = 0x05
REC_RAW_ACT = 0x06

MARKER_SOURCE_NAMES = {
    0x01: "button",
    0x02: "usb",
}

CSV_COLUMNS = [
    "t_us",
    "dir",
    "seq",
    "raw_hex",
    "status_hex",
    "sys_type",
    "node_type",
    "ack",
    "air_out",
    "air_in",
    "air_spring",
    "set_exten",
    "temp_limit",
    "sensor_fault",
    "pos",
    "force",
]

UNPARSED_CSV_COLUMNS = [
    "t_us",
    "dir",
    "seq",
    "count",
    "hex",
]

GUIDED_SWEEP_STEPS = [
    ("01_stopped_idle", "Stopped (dim LEDs): hold all 3 buttons ~1 s if running; record idle for 5 s"),
    ("02_start_and_baseline", "Hold all 3 buttons ~1 s to START (bright LEDs); set Speed ~50%, Stroke ~50%, Texture 0%, hold 5 s"),
    ("03_air_in", "Hold Top button + Wheel button (Air In) for ~2 s, then release"),
    ("04_air_out", "Hold Bottom button + Wheel button (Air Out) for ~2 s, then release"),
    ("05_pause", "Press and hold Wheel button (Pause) for ~3 s, then release"),
    ("06_speed_min", "Speed (Wheel alone) = MIN, Stroke ~50%, Texture 0%; hold 10 s"),
    ("07_speed_25", "Speed (Wheel alone) = ~25%, Stroke ~50%, Texture 0%; hold 10 s"),
    ("08_speed_50", "Speed (Wheel alone) = ~50%, Stroke ~50%, Texture 0%; hold 10 s"),
    ("09_speed_75", "Speed (Wheel alone) = ~75%, Stroke ~50%, Texture 0%; hold 10 s"),
    ("10_speed_max", "Speed (Wheel alone) = MAX, Stroke ~50%, Texture 0%; hold 10 s"),
    ("11_wheel_detent_steps", "From Speed ~50%, turn Wheel slowly 1 detent at a time (5 ticks up, 2 s pause each, then 5 down)"),
    ("12_stroke_min", "Speed ~50%, Stroke (Top+Bottom+Wheel) = MIN, Texture 0%; hold 5 s"),
    ("13_stroke_max", "Speed ~50%, Stroke (Top+Bottom+Wheel) = MAX, Texture 0%; hold 10 s"),
    ("14_texture_50_nature_25", "Speed ~50%, Stroke ~50%, Texture (Top+Wheel) = ~50%, Nature (Bottom+Wheel) = ~25%; hold 10 s"),
    ("15_texture_50_nature_50", "Speed ~50%, Stroke ~50%, Texture ~50%, Nature = ~50%; hold 10 s"),
    ("16_texture_50_nature_75", "Speed ~50%, Stroke ~50%, Texture ~50%, Nature = ~75%; hold 10 s"),
    ("17_texture_50_nature_high", "Speed ~50%, Stroke ~50%, Texture ~50%, Nature = HIGH; hold 10 s"),
    ("18_texture_100_nature_high", "Speed ~50%, Stroke ~50%, Texture (Top+Wheel) = 100%, Nature = HIGH; hold 10 s"),
    ("19_texture_50_nature_low_spd50", "Speed ~50%, Stroke ~50%, Texture ~50%, Nature = VERY LOW (interference beat test #1); hold 15 s"),
    ("20_texture_50_nature_low_spd80", "Speed ~75-80%, Stroke ~50%, Texture ~50%, Nature = VERY LOW (beat test #2: absolute vs relative f); hold 15 s"),
    ("21_closed_loop_load_test", "Hold Speed ~50%, Stroke ~50%, Texture 0%; gently restrict/load airflow for ~5 s then release"),
    ("22_stop_shutdown", "Hold all 3 buttons ~1 s to STOP; capture shutdown ramp for 5 s"),
]

CALIBRATION_SWEEP_STEPS = [
    ("01_cal_power_on", "With unit unplugged from power and Connectivity Module on USB, hold all 3 pendant buttons, start recording, then plug unit into power (~15 s)"),
    ("02_cal_post_idle", "Release all 3 buttons and record post-calibration idle for 5 s"),
]


class TimestampUnwrapper:
    """Unwrap 32-bit ESP32 micros() timestamps into monotonic 64-bit microseconds."""

    _MOD = 0x100000000
    _HALF = 0x80000000

    def __init__(self) -> None:
        self.last_raw: Optional[int] = None
        self.wrap_offset: int = 0

    def unwrap(self, raw_u32: int) -> int:
        raw = int(raw_u32) & 0xFFFFFFFF
        if self.last_raw is not None:
            if raw < self.last_raw and (self.last_raw - raw) > self._HALF:
                self.wrap_offset += self._MOD
            elif raw > self.last_raw and (raw - self.last_raw) > self._HALF:
                # Out-of-order late frame from just before rollover; do not decrement wrap_offset.
                return (self.wrap_offset - self._MOD) + raw
        self.last_raw = raw
        return self.wrap_offset + raw


class GuidedSweepState:
    """State machine for guided capture steps (driven by Enter or encoder button)."""

    def __init__(self, steps: List[Tuple[str, str]]) -> None:
        self.steps = steps
        self.idx = 0
        self.state = "WAIT_START" if steps else "DONE"  # WAIT_START | RECORDING | DONE

    def current_prompt(self) -> str:
        if not self.steps or self.idx >= len(self.steps):
            return "Sweep complete! Press Ctrl+C to save."
        name, desc = self.steps[self.idx]
        return (
            f"[Step {self.idx + 1}/{len(self.steps)}] {name}: {desc}\n"
            "Adjust pendant now, then press Enter or Module Button to START recording..."
        )

    def advance(self) -> Tuple[Optional[str], str]:
        if self.state == "WAIT_START" and self.idx < len(self.steps):
            step_name, _ = self.steps[self.idx]
            self.state = "RECORDING"
            return step_name, f">>> RECORDING '{step_name}' — hold steady, then press Enter or Module Button to STOP..."
        if self.state == "RECORDING":
            self.idx += 1
            if self.idx < len(self.steps):
                self.state = "WAIT_START"
                return "__transition__", self.current_prompt()
            self.state = "DONE"
            return "__transition__", "Sweep complete! Press Ctrl+C to save."
        return None, ""


@dataclass
class LogFrame:
    rec_type: int
    seq: int
    t_us: int
    payload: bytes


def decode_nimble_payload(payload: bytes, direction: str) -> Dict[str, object]:
    """Decode a 7-byte Nimble packet payload into CSV row fields."""
    status = payload[0]
    sys_type = (status >> 5) & 0x07
    node_type = (payload[2] >> 5) & 0x07

    pos_mag = ((payload[2] & 0x03) << 8) | payload[1]
    pos = -pos_mag if (payload[2] & 0x04) else pos_mag

    frc_mag = ((payload[4] & 0x03) << 8) | payload[3]
    if direction == "A2P" and (payload[4] & 0x04):
        force = -frc_mag
    else:
        force = frc_mag

    is_p2a = direction == "P2A"
    return {
        "raw_hex": payload.hex().upper(),
        "status_hex": f"0x{status:02X}",
        "sys_type": sys_type,
        "node_type": node_type,
        "ack": int(bool(status & 0x01)),
        "air_out": int(bool(status & 0x02)) if is_p2a else 0,
        "air_in": int(bool(status & 0x04)) if is_p2a else 0,
        "air_spring": int(bool(status & 0x08)),
        "set_exten": int(bool(status & 0x10)) if is_p2a else 0,
        "temp_limit": int(bool(status & 0x04)) if not is_p2a else 0,
        "sensor_fault": int(bool(status & 0x02)) if not is_p2a else 0,
        "pos": pos,
        "force": force,
    }


def decode_marker_payload(payload: bytes) -> Tuple[int, int, str]:
    marker_id, enc_count, src = struct.unpack("<HiB", payload)
    return marker_id, enc_count, MARKER_SOURCE_NAMES.get(src, f"0x{src:02X}")


def decode_stats_payload(payload: bytes) -> Dict[str, int]:
    pend_hz, act_hz, queue_drops, pend_crc_err = struct.unpack("<HHHB", payload)
    return {
        "pend_hz": pend_hz,
        "act_hz": act_hz,
        "queue_drops": queue_drops,
        "pend_crc_err": pend_crc_err,
    }


def decode_raw_chunk_payload(payload: bytes) -> bytes:
    length = min(int(payload[0]), 6)
    return bytes(payload[1 : 1 + length])


def encode_log_frame(rec_type: int, seq: int, t_us: int, payload: bytes) -> bytes:
    """Encode a 16-byte binary LogFrame (used by tests and offline generators)."""
    if len(payload) != 7:
        raise ValueError(f"payload must be 7 bytes, got {len(payload)}")
    body = struct.pack("<BBI", rec_type & 0xFF, seq & 0xFF, t_us & 0xFFFFFFFF) + payload
    crc = 0
    for b in body:
        crc ^= b
    return bytes([LOG_SYNC_0, LOG_SYNC_1]) + body + bytes([crc])


class LogFrameDecoder:
    """Streaming decoder for 16-byte binary LogFrames."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes) -> List[LogFrame]:
        self._buf.extend(data)
        frames: List[LogFrame] = []
        idx = 0
        buf = self._buf
        n = len(buf)

        while n - idx >= LOG_FRAME_LEN:
            if buf[idx] != LOG_SYNC_0 or buf[idx + 1] != LOG_SYNC_1:
                idx += 1
                continue

            crc = 0
            for j in range(idx + 2, idx + 15):
                crc ^= buf[j]

            if crc != buf[idx + 15]:
                self.crc_errors += 1
                idx += 1
                continue

            rec_type, seq, t_us = struct.unpack_from("<BBI", buf, idx + 2)
            payload = bytes(buf[idx + 8 : idx + 15])
            frames.append(LogFrame(rec_type=rec_type, seq=seq, t_us=t_us, payload=payload))
            idx += LOG_FRAME_LEN

        if idx > 0:
            del buf[:idx]
        return frames


def decode_bin_to_dir(bin_path: Path, out_dir: Path) -> Dict[str, int]:
    """Decode an existing raw.bin file into packets.csv, markers.json, and optional unparsed_bytes.csv."""
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / "packets.csv"
    markers_path = out_dir / "markers.json"
    unparsed_path = out_dir / "unparsed_bytes.csv"

    decoder = LogFrameDecoder()
    unwrapper = TimestampUnwrapper()
    markers: List[Dict[str, object]] = []
    unparsed_rows: List[Dict[str, object]] = []
    counts = {
        "p2a": 0,
        "a2p": 0,
        "markers": 0,
        "stats": 0,
        "raw_pend_bytes": 0,
        "raw_act_bytes": 0,
        "crc_errors": 0,
    }

    with bin_path.open("rb") as f_in, csv_path.open("w", newline="", encoding="utf-8") as f_csv:
        writer = csv.DictWriter(f_csv, fieldnames=CSV_COLUMNS)
        writer.writeheader()
        while True:
            chunk = f_in.read(65536)
            if not chunk:
                break
            for frame in decoder.feed(chunk):
                t_us = unwrapper.unwrap(frame.t_us)
                if frame.rec_type in (REC_PEND_TO_ACT, REC_ACT_TO_PEND):
                    direction = "P2A" if frame.rec_type == REC_PEND_TO_ACT else "A2P"
                    row = {
                        "t_us": t_us,
                        "dir": direction,
                        "seq": frame.seq,
                    }
                    row.update(decode_nimble_payload(frame.payload, direction))
                    writer.writerow(row)
                    counts["p2a" if direction == "P2A" else "a2p"] += 1
                elif frame.rec_type == REC_MARKER:
                    marker_id, enc_count, source = decode_marker_payload(frame.payload)
                    markers.append(
                        {
                            "t_us": t_us,
                            "marker_id": marker_id,
                            "encoder_count": enc_count,
                            "source": source,
                            "label": f"hw_marker_{marker_id}",
                        }
                    )
                    counts["markers"] += 1
                elif frame.rec_type == REC_STATS:
                    counts["stats"] += 1
                elif frame.rec_type in (REC_RAW_PEND, REC_RAW_ACT):
                    direction = "P2A" if frame.rec_type == REC_RAW_PEND else "A2P"
                    raw_bytes = decode_raw_chunk_payload(frame.payload)
                    if raw_bytes:
                        unparsed_rows.append(
                            {
                                "t_us": t_us,
                                "dir": direction,
                                "seq": frame.seq,
                                "count": len(raw_bytes),
                                "hex": raw_bytes.hex().upper(),
                            }
                        )
                        if direction == "P2A":
                            counts["raw_pend_bytes"] += len(raw_bytes)
                        else:
                            counts["raw_act_bytes"] += len(raw_bytes)

    counts["crc_errors"] = decoder.crc_errors
    markers_path.write_text(json.dumps(markers, indent=2), encoding="utf-8")
    if unparsed_rows:
        with unparsed_path.open("w", newline="", encoding="utf-8") as f_raw_csv:
            u_writer = csv.DictWriter(f_raw_csv, fieldnames=UNPARSED_CSV_COLUMNS)
            u_writer.writeheader()
            u_writer.writerows(unparsed_rows)
    return counts


def auto_detect_port() -> Optional[str]:
    import serial.tools.list_ports

    candidates = []
    for p in serial.tools.list_ports.comports():
        desc = (p.description or "").lower()
        hwid = (p.hwid or "").lower()
        if any(k in desc or k in hwid for k in ("cp210", "ch340", "10c4:ea60", "1a86:7523", "uart")):
            candidates.append(p.device)
    if candidates:
        return candidates[0]
    ports = list(serial.tools.list_ports.comports())
    return ports[0].device if ports else None


def main() -> int:
    parser = argparse.ArgumentParser(description="Capture binary frames from the NimbleStroker MITM logger.")
    parser.add_argument("--port", default=None, help="Serial port (e.g. COM5). Auto-detects CP2102/CH340 if omitted.")
    parser.add_argument("--baud", type=int, default=921600, help="USB serial baud rate (default: 921600).")
    parser.add_argument("--out", default=None, help="Output directory (default: captures/<timestamp>).")
    parser.add_argument("--guided", action="store_true", help="Show a step-by-step pendant sweep checklist.")
    parser.add_argument("--calibration", action="store_true", help="Guided preset for the 3-button power-on calibration/self-test.")
    parser.add_argument("--decode", default=None, help="Decode an existing raw.bin file instead of capturing live.")
    args = parser.parse_args()

    out_dir = Path(args.out) if args.out else Path("captures") / datetime.now().strftime("%Y%m%d_%H%M%S")

    if args.decode:
        counts = decode_bin_to_dir(Path(args.decode), out_dir)
        print(f"Decoded {args.decode} -> {out_dir}")
        print(json.dumps(counts, indent=2))
        return 0

    try:
        import serial
    except ImportError:
        print("Error: pyserial is required. Install with: python -m pip install -r tools/requirements.txt", file=sys.stderr)
        return 1

    port = args.port or auto_detect_port()
    if not port:
        print("Error: No serial port found. Plug in the Connectivity Module or pass --port COMx.", file=sys.stderr)
        return 1

    out_dir.mkdir(parents=True, exist_ok=True)
    raw_path = out_dir / "raw.bin"
    csv_path = out_dir / "packets.csv"
    markers_path = out_dir / "markers.json"
    unparsed_path = out_dir / "unparsed_bytes.csv"

    print(f"Opening {port} @ {args.baud} baud -> {out_dir}")
    print("Controls: type a label + Enter to drop a named marker | press the module encoder button for a hardware marker | Ctrl+C to stop.")

    active_steps: Optional[List[Tuple[str, str]]] = None
    if args.calibration:
        active_steps = CALIBRATION_SWEEP_STEPS
        mode_title = "CALIBRATION / SELF-TEST CAPTURE"
    elif args.guided:
        active_steps = GUIDED_SWEEP_STEPS
        mode_title = "GUIDED SWEEP"
    else:
        mode_title = ""

    sweep: Optional[GuidedSweepState] = GuidedSweepState(active_steps) if active_steps else None
    if sweep is not None:
        print(f"\n--- {mode_title} (Start/Stop per step; Enter or Module Button advances) ---")
        print(sweep.current_prompt() + "\n")

    # Explicitly disable DTR/RTS before open() to avoid resetting the ESP32 mid-session.
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = args.baud
    ser.timeout = 0.05
    ser.dtr = False
    ser.rts = False
    ser.open()
    # Ensure binary streaming mode is active on the ESP32.
    ser.write(b"B")

    markers: List[Dict[str, object]] = []
    markers_lock = threading.Lock()
    pending_labels: List[str] = []
    stop_event = threading.Event()
    unparsed_rows: List[Dict[str, object]] = []

    def stdin_worker() -> None:
        while not stop_event.is_set():
            try:
                line = sys.stdin.readline()
            except Exception:
                break
            if not line:
                break
            label = line.strip()
            if sweep is not None and not label:
                with markers_lock:
                    step_label, msg = sweep.advance()
                    if step_label:
                        pending_labels.append(step_label)
                if msg:
                    print(f"\n{msg}")
                if not step_label:
                    continue
                try:
                    ser.write(b"M")
                except Exception:
                    pass
                continue
            if label:
                with markers_lock:
                    pending_labels.append(label)
                try:
                    ser.write(b"M")
                except Exception:
                    pass

    t_in = threading.Thread(target=stdin_worker, daemon=True)
    t_in.start()

    decoder = LogFrameDecoder()
    unwrapper = TimestampUnwrapper()
    p2a_count = 0
    a2p_count = 0
    raw_pend_bytes = 0
    raw_act_bytes = 0
    last_p2a: Dict[str, object] = {}
    last_stats: Dict[str, int] = {}
    last_print = time.monotonic()

    try:
        with raw_path.open("wb") as f_raw, csv_path.open("w", newline="", encoding="utf-8") as f_csv:
            writer = csv.DictWriter(f_csv, fieldnames=CSV_COLUMNS)
            writer.writeheader()

            while True:
                data = ser.read(4096)
                if data:
                    f_raw.write(data)
                    for frame in decoder.feed(data):
                        t_us = unwrapper.unwrap(frame.t_us)
                        if frame.rec_type in (REC_PEND_TO_ACT, REC_ACT_TO_PEND):
                            direction = "P2A" if frame.rec_type == REC_PEND_TO_ACT else "A2P"
                            row = {"t_us": t_us, "dir": direction, "seq": frame.seq}
                            decoded = decode_nimble_payload(frame.payload, direction)
                            row.update(decoded)
                            writer.writerow(row)
                            if direction == "P2A":
                                p2a_count += 1
                                last_p2a = decoded
                            else:
                                a2p_count += 1
                        elif frame.rec_type == REC_MARKER:
                            marker_id, enc_count, source = decode_marker_payload(frame.payload)
                            msg = ""
                            with markers_lock:
                                if source == "usb" and pending_labels:
                                    label = pending_labels.pop(0)
                                elif source == "button" and sweep is not None:
                                    step_label, msg = sweep.advance()
                                    label = step_label or f"hw_marker_{marker_id}"
                                else:
                                    label = f"hw_marker_{marker_id}"
                                entry = {
                                    "t_us": t_us,
                                    "marker_id": marker_id,
                                    "encoder_count": enc_count,
                                    "source": source,
                                    "label": label,
                                }
                                markers.append(entry)
                            print(f"\n[MARKER #{marker_id} ({source}) @ {t_us/1e6:.3f}s] {label}")
                            if msg:
                                print(msg)
                        elif frame.rec_type == REC_STATS:
                            last_stats = decode_stats_payload(frame.payload)
                        elif frame.rec_type in (REC_RAW_PEND, REC_RAW_ACT):
                            direction = "P2A" if frame.rec_type == REC_RAW_PEND else "A2P"
                            raw_bytes = decode_raw_chunk_payload(frame.payload)
                            if raw_bytes:
                                unparsed_rows.append(
                                    {
                                        "t_us": t_us,
                                        "dir": direction,
                                        "seq": frame.seq,
                                        "count": len(raw_bytes),
                                        "hex": raw_bytes.hex().upper(),
                                    }
                                )
                                if direction == "P2A":
                                    raw_pend_bytes += len(raw_bytes)
                                else:
                                    raw_act_bytes += len(raw_bytes)

                now = time.monotonic()
                if now - last_print >= 1.0:
                    last_print = now
                    pos = last_p2a.get("pos", "?")
                    frc = last_p2a.get("force", "?")
                    st = last_p2a.get("status_hex", "?")
                    phz = last_stats.get("pend_hz", "?")
                    ahz = last_stats.get("act_hz", "?")
                    drp = last_stats.get("queue_drops", 0)
                    print(
                        f"\rP2A:{p2a_count} ({phz} Hz)  A2P:{a2p_count} ({ahz} Hz)  "
                        f"pos:{pos}  frc:{frc}  st:{st}  drops:{drp}  crc_err:{decoder.crc_errors}  "
                        f"raw:{raw_pend_bytes + raw_act_bytes}B   ",
                        end="",
                        flush=True,
                    )
    except KeyboardInterrupt:
        print("\nStopping capture...")
    finally:
        stop_event.set()
        ser.close()
        markers_path.write_text(json.dumps(markers, indent=2), encoding="utf-8")
        if unparsed_rows:
            with unparsed_path.open("w", newline="", encoding="utf-8") as f_raw_csv:
                u_writer = csv.DictWriter(f_raw_csv, fieldnames=UNPARSED_CSV_COLUMNS)
                u_writer.writeheader()
                u_writer.writerows(unparsed_rows)
        saved_msg = f"Saved:\n  {raw_path}\n  {csv_path}\n  {markers_path}"
        if unparsed_rows:
            saved_msg += f"\n  {unparsed_path}"
        print(saved_msg)
        print(
            f"Totals: P2A={p2a_count}, A2P={a2p_count}, markers={len(markers)}, "
            f"raw_bytes={raw_pend_bytes + raw_act_bytes}, usb_crc_errors={decoder.crc_errors}"
        )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
