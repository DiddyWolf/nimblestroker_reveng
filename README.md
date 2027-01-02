# NimbleStroker Reverse Engineering

Transparent bidirectional MITM logger firmware for the **Exploratory Devices Nimble Connectivity Module (ESP32)** plus companion Python capture and DSP analysis tools, built to systematically record and reverse-engineer the stock NimbleStroker control pendant's protocol and pattern generation.

See [`docs/background-research.md`](docs/background-research.md) for the compiled SDK audit, wire protocol tables, known bugs in `NimbleConSDK`, and community project survey.

## Repository Layout

- `docs/background-research.md` — Full protocol specs, SDK bug audit, community repos, and open RE questions.
- `docs/patent-us11504298.md` — Summary of Exploratory Devices patent **US 11,504,298 B1** (hardware, independent claims, and disclosed control algorithms).
- `docs/waveform-lab.html` ([Live Page](https://diddywolf.github.io/nimblestroker_reveng/waveform-lab.html)) — Standalone, mobile-friendly pre-capture waveform & assumptions lab (6-step guided walkthrough, Pure Stroke default, presets, mixing/shape/coupling hypotheses, FFT spectrum view, and open data-collection questions).
- `firmware/pendant-logger/` — PlatformIO ESP32 firmware:
  - **Core 0**: Immediate byte-by-byte transparent passthrough (`Pendant ↔ Actuator`) at 115200 baud with `<100 µs` latency and zero packet mutation; also forwards evicted unparsed/non-standard bytes so diagnostic or calibration frames are never lost.
  - **Core 1**: Non-blocking binary USB logger (921600 baud), encoder button marker trigger, and ring/status LED feedback.
- `tools/capture.py` — Records raw binary stream, decoded `packets.csv`, `markers.json`, and `unparsed_bytes.csv` (when non-standard bytes occur). Supports keyboard labels, hands-free encoder button stepping, `--guided`, and `--calibration` sweep prompts.
- `tools/analyze.py` — Per-segment timing, status-bit audit, force/position stats, FFT spectral decomposition, and actuator lag/correlation report (`analysis_report.md` + optional PNG plots).

## Hardware Setup

1. Connect the **Actuator** RJ11 cable to Connectivity Module port **`A`**.
2. Connect the **Control Pendant** RJ11 cable to Connectivity Module port **`P`**.
3. Connect the **Micro-USB** port to your PC.

The logger forwards bytes unmodified in both directions so the pendant and actuator behave identically to a direct connection.

## Flashing the Firmware

This project uses **PlatformIO** (`firmware/pendant-logger/platformio.ini`, targeting `esp32dev`).

1. Open `firmware/pendant-logger` in VS Code with the **PlatformIO IDE** extension (or install `platformio` CLI).
2. Connect the Connectivity Module via USB. If prompted on upload, hold the board's `BOOT` button (inside the enclosure, near the USB connector) while pressing `EN` to enter download mode.
3. Build & upload:
   ```bash
   pio run -d firmware/pendant-logger -t upload
   ```

## Capturing & Analyzing Pendant Signals

Install Python dependencies (`pyserial` required; `numpy`/`scipy`/`matplotlib` optional for FFT & plots):

```bash
python -m pip install -r tools/requirements.txt
```

Start a guided capture session (auto-detects CP2102/CH340 COM port, or pass `--port COMx`):

```bash
python tools/capture.py --out captures/sweep_01 --guided
```

While recording:
- Press the **Connectivity Module encoder button** to drop a hardware timestamped marker hands-free (`BT_LED` flashes blue).
- Or type a label in the terminal and press **Enter** (e.g., `speed_50pct`) to drop a named marker.
- Press `Ctrl+C` to stop and finalize `raw.bin`, `packets.csv`, and `markers.json`.

Run analysis on the capture directory:

```bash
python tools/analyze.py captures/sweep_01
```

Outputs `captures/sweep_01/analysis_report.md` (and `*.png` plots if `matplotlib` is installed).

## USB Host Commands (921600 baud)

| Byte | Action |
|---|---|
| `B` | Binary streaming mode (default at boot) |
| `T` | Human-readable 10 Hz text summary mode (for quick Serial Monitor checks) |
| `M` | Insert a timestamped `REC_MARKER` frame |
| `S` | Emit an immediate `REC_STATS` frame |

## LED Indicators

- **`ACT_LED` (green)**: Solid when valid Actuator → Pendant packets are arriving.
- **`PEND_LED` (green)**: Solid when valid Pendant → Actuator packets are arriving.
- **`WIFI_LED` (white)**: Solid when USB binary logging is active; blinks slowly in text mode.
- **`BT_LED` (blue)**: Brief flash whenever a marker is dropped (encoder button or `M` command).
- **Encoder Ring (8 green LEDs)**: Mirrors live `positionCommand` deflection.
