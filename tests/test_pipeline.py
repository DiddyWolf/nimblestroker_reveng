#!/usr/bin/env python3
"""Unit and end-to-end pipeline tests for NimbleStroker capture & analysis tools."""

from __future__ import annotations

import csv
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools.capture import (  # noqa: E402
    CALIBRATION_SWEEP_STEPS,
    GUIDED_SWEEP_STEPS,
    REC_PEND_TO_ACT,
    GuidedSweepState,
    LogFrameDecoder,
    TimestampUnwrapper,
    decode_bin_to_dir,
    decode_nimble_payload,
    encode_log_frame,
)
from tools.generate_synthetic import (  # noqa: E402
    encode_nimble_packet,
    generate_synthetic_capture,
)


class TestProtocolAndHelpers(unittest.TestCase):
    def test_log_frame_round_trip_crc_and_resync(self) -> None:
        pkt = encode_nimble_packet("P2A", -420, 1023, ack=True)
        good1 = encode_log_frame(REC_PEND_TO_ACT, 1, 1000, pkt)
        good2 = encode_log_frame(REC_PEND_TO_ACT, 2, 3000, pkt)

        # Corrupt one frame's CRC byte and insert garbage before good2
        bad = bytearray(good1)
        bad[-1] ^= 0xFF
        stream = b"\x00\xAA\x55\x99" + bytes(bad) + b"\x12\x34\x56" + good1 + good2

        dec = LogFrameDecoder()
        frames = dec.feed(stream)
        self.assertGreaterEqual(dec.crc_errors, 1)
        self.assertEqual(len(frames), 2)
        self.assertEqual(frames[0].seq, 1)
        self.assertEqual(frames[0].t_us, 1000)
        self.assertEqual(frames[1].seq, 2)
        self.assertEqual(frames[1].t_us, 3000)

    def test_nimble_payload_sign_magnitude_and_flags(self) -> None:
        p2a_pkt = encode_nimble_packet(
            "P2A",
            -750,
            1023,
            ack=True,
            air_out=True,
            air_in=False,
            air_spring=True,
            set_exten=True,
        )
        p2a = decode_nimble_payload(p2a_pkt, "P2A")
        self.assertEqual(p2a["pos"], -750)
        self.assertEqual(p2a["force"], 1023)
        self.assertEqual(p2a["sys_type"], 4)
        self.assertEqual(p2a["node_type"], 0)
        self.assertEqual(p2a["ack"], 1)
        self.assertEqual(p2a["air_out"], 1)
        self.assertEqual(p2a["air_in"], 0)
        self.assertEqual(p2a["air_spring"], 1)
        self.assertEqual(p2a["set_exten"], 1)

        a2p_pkt = encode_nimble_packet(
            "A2P",
            612,
            -345,
            ack=True,
            sensor_fault=True,
            temp_limit=True,
            air_spring=False,
        )
        a2p = decode_nimble_payload(a2p_pkt, "A2P")
        self.assertEqual(a2p["pos"], 612)
        self.assertEqual(a2p["force"], -345)
        self.assertEqual(a2p["node_type"], 1)
        self.assertEqual(a2p["sensor_fault"], 1)
        self.assertEqual(a2p["temp_limit"], 1)
        self.assertEqual(a2p["air_spring"], 0)

    def test_timestamp_unwrapper_rollover_and_jitter(self) -> None:
        uw = TimestampUnwrapper()
        t0 = uw.unwrap(0xFFFFF000)
        t1 = uw.unwrap(0xFFFFFFF0)
        self.assertGreater(t1, t0)

        # Genuine 32-bit wrap
        t2 = uw.unwrap(0x00000100)
        self.assertEqual(t2 - t1, 0x110)

        # Late out-of-order frame from just before rollover must NOT decrement wrap_offset
        t_late = uw.unwrap(0xFFFFFFFC)
        self.assertLess(t_late, t2)
        self.assertEqual(uw.wrap_offset, 0x100000000)

        # Next normal frame continues smoothly after t2
        t3 = uw.unwrap(0x00000900)
        self.assertEqual(t3 - t2, 0x800)

    def test_guided_sweep_state_and_calibration(self) -> None:
        sweep = GuidedSweepState(GUIDED_SWEEP_STEPS[:2])
        self.assertIn("01_stopped_idle", sweep.current_prompt())

        lbl1, _ = sweep.advance()
        self.assertEqual(lbl1, "01_stopped_idle")
        self.assertEqual(sweep.state, "RECORDING")

        lbl_tr, _ = sweep.advance()
        self.assertEqual(lbl_tr, "__transition__")
        self.assertEqual(sweep.state, "WAIT_START")

        lbl2, _ = sweep.advance()
        self.assertEqual(lbl2, "02_start_and_baseline")
        lbl_end, _ = sweep.advance()
        self.assertEqual(lbl_end, "__transition__")
        self.assertEqual(sweep.state, "DONE")

        lbl_none, _ = sweep.advance()
        self.assertIsNone(lbl_none)

        cal = GuidedSweepState(CALIBRATION_SWEEP_STEPS)
        self.assertIn("01_cal_power_on", cal.current_prompt())
        self.assertGreaterEqual(len(CALIBRATION_SWEEP_STEPS), 2)


class TestEndToEndPipeline(unittest.TestCase):
    def test_synthetic_decode_and_analyze(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_dir = Path(tmp) / "syn_cap"
            generate_synthetic_capture(out_dir)
            raw_bin = out_dir / "raw.bin"
            self.assertTrue(raw_bin.exists())

            counts = decode_bin_to_dir(raw_bin, out_dir)
            self.assertGreater(counts["p2a"], 10000)
            self.assertGreater(counts["a2p"], 10000)
            self.assertEqual(counts["raw_pend_bytes"], 5)
            self.assertEqual(counts["raw_act_bytes"], 4)
            self.assertGreaterEqual(counts["crc_errors"], 1)

            csv_path = out_dir / "packets.csv"
            unparsed_path = out_dir / "unparsed_bytes.csv"
            markers_path = out_dir / "markers.json"
            self.assertTrue(csv_path.exists())
            self.assertTrue(unparsed_path.exists())
            self.assertTrue(markers_path.exists())

            # Attach synthetic segment labels to decoded markers (just as capture.py live mode does)
            expected = json.loads((out_dir / "expected_markers.json").read_text(encoding="utf-8"))
            label_by_id = {m["marker_id"]: m["label"] for m in expected}
            decoded_markers = json.loads(markers_path.read_text(encoding="utf-8"))
            for m in decoded_markers:
                if m["marker_id"] in label_by_id:
                    m["label"] = label_by_id[m["marker_id"]]
            markers_path.write_text(json.dumps(decoded_markers, indent=2), encoding="utf-8")

            # Verify timestamps unwrapped monotonically across the 32-bit rollover
            prev_p2a_t = -1
            with csv_path.open("r", encoding="utf-8", newline="") as f:
                for row in csv.DictReader(f):
                    if row["dir"] == "P2A":
                        t = int(row["t_us"])
                        self.assertGreater(t, prev_p2a_t)
                        prev_p2a_t = t

            # Run analyze.py end-to-end
            res = subprocess.run(
                [sys.executable, str(ROOT / "tools" / "analyze.py"), str(out_dir), "--no-plots"],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res.returncode, 0, msg=res.stderr + res.stdout)

            report_path = out_dir / "analysis_report.md"
            overlay_path = out_dir / "waveform_lab_overlay.json"
            self.assertTrue(report_path.exists())
            self.assertTrue(overlay_path.exists())

            report = report_path.read_text(encoding="utf-8")
            self.assertIn("Unparsed UART bytes", report)
            self.assertIn("## Segment Summary", report)

            overlay = json.loads(overlay_path.read_text(encoding="utf-8"))
            self.assertEqual(overlay["schema"], "nimble_capture_overlay_v1")
            by_label = {s["label"]: s for s in overlay["segments"]}

            # 07_speed_50: pure 2.0 Hz sine, amp 500, 14 ms lag
            s07 = by_label["07_speed_50"]
            self.assertGreater(len(s07["t_s"]), 100)
            self.assertEqual(len(s07["t_s"]), len(s07["p2a_pos"]))
            self.assertAlmostEqual(s07["stats"]["f1_hz"], 2.0, delta=0.15)
            self.assertAlmostEqual(s07["stats"]["a1"], 500.0, delta=30.0)
            self.assertLess(s07["stats"]["thd_pct"], 2.0)
            self.assertAlmostEqual(s07["stats"]["lag_ms"], 14.0, delta=4.0)

            # 07b_triangle_test: odd harmonics clearly detected
            s_tri = by_label["07b_triangle_test"]
            self.assertAlmostEqual(s_tri["stats"]["f1_hz"], 2.0, delta=0.15)
            self.assertGreater(s_tri["stats"]["thd_pct"], 10.0)

            # 11_texture_50_nature_high: dual peaks at 2.0 Hz and 14.0 Hz
            s11 = by_label["11_texture_50_nature_high"]
            freqs = sorted([s11["stats"]["f1_hz"], s11["stats"]["f2_hz"]])
            self.assertAlmostEqual(freqs[0], 2.0, delta=0.2)
            self.assertAlmostEqual(freqs[1], 14.0, delta=0.2)

            # 13_texture_50_nature_low_spd50: beating 2.0 Hz + 2.15 Hz -> deep Hilbert envelope
            s13 = by_label["13_texture_50_nature_low_spd50"]
            self.assertIsNotNone(s13["stats"]["env_depth_pct"])
            self.assertGreater(s13["stats"]["env_depth_pct"], 50.0)
            self.assertIsNotNone(s13["stats"]["env_hz"])
            self.assertAlmostEqual(s13["stats"]["env_hz"], 0.15, delta=0.08)


if __name__ == "__main__":
    unittest.main()
