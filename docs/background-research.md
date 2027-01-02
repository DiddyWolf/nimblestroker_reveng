# nimblestroker_reveng — Background Research

Compiled from the official Exploratory Devices SDK, community GitHub repositories, GitHub issues, and public community discussions.

---

## 1. Repository Landscape

| Repository | Author | Notes |
|---|---|---|
| [`ExploratoryDevices/NimbleConModule`](https://github.com/ExploratoryDevices/NimbleConModule) | Exploratory Devices | Official Connectivity Module Dev Kit SDK, `docs/hardware-specs.md`, and `NimbleConSDK.ino` / `nimbleCon.h`. Ships as a bare dev kit; no pendant pattern code is published. |
| [`mnh86/NimbleAutoRoutines`](https://github.com/mnh86/NimbleAutoRoutines) | mnh86 | Standalone ESP32 firmware with Constant, Edging (FM-modulated stroke + depth ramp + vibration ramp), and Random routines, auto air release, and encoder UI. |
| [`mnh86/NimbleTCodeSerial`](https://github.com/mnh86/NimbleTCodeSerial) | mnh86 | T-Code v0.3 over USB/Serial for MultiFunPlayer / Intiface Central (Buttplug.io). Uses `MAX_POSITION_DELTA = 50`, `ACTUATOR_MAX_POS = 750`, `VIBRATION_MAX_AMP = 25`, `VIBRATION_MAX_SPEED = 20 Hz`. |
| [`mnh86/NimbleTCodeWifi`](https://github.com/mnh86/NimbleTCodeWifi) | mnh86 | T-Code v0.3/v0.4 over Wi-Fi WebSockets with captive portal AP setup. |
| [`mnh86/NimbleFunscriptPlayer`](https://github.com/mnh86/NimbleFunscriptPlayer) | mnh86 | Standalone funscript player firmware for the Connectivity Module. |
| [`Tuna-Toys/nimble_xtoys`](https://github.com/Tuna-Toys/nimble_xtoys) | Tuna-Toys | XToys WebSocket/T-Code bridge for browser-based remote control and scripting. |
| [`OlekTk/NimbleStroker`](https://github.com/OlekTk/NimbleStroker) | OlekTk | Python direct-serial interface (using a 5 V USB-to-UART adapter on the RJ11 port, bypassing the Connectivity Module). Includes `nimble.py`, `sequencer.py` (dual-harmonic sine synthesizer), and `panel.py` (Tkinter GUI). |
| Forks of `NimbleConModule` | `qdot`, `mnh86`, `valveq0` | `qdot` added setup docs/layout; `mnh86` contributed `docs/hardware-specs.md` and Windows Arduino IDE setup docs; `valveq0` has WIP websocket experiments. |
| `tyrm/nimblestroker` (historical) | tyrm | Referenced by Exploratory Devices (Issue #2) and `mnh86/NimbleAutoRoutines` as the original community source for packet layout and early example code. |

---

## 2. Connectivity Module Hardware Specifications

From `ExploratoryDevices/NimbleConModule/docs/hardware-specs.md` and `nimbleCon.h`:

- **MCU**: ESP32 (dual-core Xtensa 32-bit LX6), onboard Wi-Fi, Bluetooth, CP2102 (or CH340 on later units) USB-to-UART bridge.
- **Actuator Port (Label `"A"`)**: 6P2C RJ11, 115200 baud 8N1
  - Pin 1: Unused
  - Pin 2: +8 V (early docs said +12 V; later commit corrected to +8 V)
  - Pin 3: TX (5 V logic, actuator → module)
  - Pin 4: RX (5 V logic, module → actuator)
  - Pin 5: GND
  - Pin 6: Unused (OlekTk notes Pin 6 controls reset of the pendant)
- **Pendant Port (Label `"P"`)**: 6P2C RJ11, same pinout as `"A"`.
- **Analog Sensor Input (Label `"S"`)**: 1/8" TRS, 0–5 V (Tip = 5 V, Ring = signal, Shaft = GND).
- **ESP32 Pin Map**:
  - `PEND_RX = 14`, `PEND_TX = 15` (`HardwareSerial(1)`, 115200 8N1)
  - `ACT_RX = 16`, `ACT_TX = 17` (`HardwareSerial(2)`, 115200 8N1)
  - `ENC_BUTT = 2` (active LOW, `INPUT_PULLUP`), `ENC_A = 35`, `ENC_B = 34` (24 PPR clickable encoder)
  - `ADC_REF = 32`, `SENSOR_ADC = 33`
  - Encoder ring LEDs (8 green): GPIO `4` (E), `5` (SE), `12` (S), `13` (SW), `21` (W), `22` (NW), `23` (N), `25` (NE)
  - Status LEDs: `18` (`ACT_LED`, green), `19` (`PEND_LED`, green), `26` (`BT_LED`, blue), `27` (`WIFI_LED`, white)

---

## 3. Wire Protocol (7-Byte Frames @ 115200 baud, 8N1, ~500 Hz / 2 ms)

Both directions use a fixed 7-byte packet with a 16-bit little-endian additive checksum of bytes `0..4`.

- `SYSTEM_TYPE` = `0b100` (bits 7:5 of byte 0; all other values reserved).
- `NODE_TYPE` = `0b000` for Control Pendant, `0b001` for Actuator (bits 7:5 of byte 2).
- Magnitude + sign encoding (NOT two's complement):
  - 10-bit magnitude in bits `[9:0]`, sign bit at bit 10 (`byte & 0x04`).

### Pendant → Actuator (`NODE_TYPE = 0b000`)

<table>
  <thead>
    <tr>
      <th>Byte</th>
      <th>Name</th>
      <th>Bit 7</th>
      <th>Bit 6</th>
      <th>Bit 5</th>
      <th>Bit 4</th>
      <th>Bit 3</th>
      <th>Bit 2</th>
      <th>Bit 1</th>
      <th>Bit 0</th>
      <th>Description</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>0</td>
      <td>Status</td>
      <td><code>1</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>SET_EXTEN</code></td>
      <td><code>AIR_SPRING</code></td>
      <td><code>AIR_IN</code></td>
      <td><code>AIR_OUT</code></td>
      <td><code>ACK</code></td>
      <td>Control flags &amp; system type</td>
    </tr>
    <tr>
      <td>1</td>
      <td>PositionL</td>
      <td colspan="8" align="center"><code>POSITION_COMMAND_L</code></td>
      <td>Low 8 bits of magnitude</td>
    </tr>
    <tr>
      <td>2</td>
      <td>PositionH</td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>sign</code></td>
      <td><code>POS_H[1]</code></td>
      <td><code>POS_H[0]</code></td>
      <td>Range <code>-1000..1000</code> (sign-magnitude)</td>
    </tr>
    <tr>
      <td>3</td>
      <td>ForceL</td>
      <td colspan="8" align="center"><code>FORCE_COMMAND_L</code></td>
      <td>Low 8 bits of force</td>
    </tr>
    <tr>
      <td>4</td>
      <td>ForceH</td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>FRC_H[1]</code></td>
      <td><code>FRC_H[0]</code></td>
      <td>Range <code>0..1023</code></td>
    </tr>
    <tr>
      <td>5</td>
      <td>ChecksumL</td>
      <td colspan="8" align="center"><code>CHECKSUM_L</code></td>
      <td><code>(sum bytes 0..4) &amp; 0xFF</code></td>
    </tr>
    <tr>
      <td>6</td>
      <td>ChecksumH</td>
      <td colspan="8" align="center"><code>CHECKSUM_H</code></td>
      <td><code>(sum bytes 0..4) &gt;&gt; 8</code></td>
    </tr>
  </tbody>
</table>

### Actuator → Pendant (`NODE_TYPE = 0b001`)

<table>
  <thead>
    <tr>
      <th>Byte</th>
      <th>Name</th>
      <th>Bit 7</th>
      <th>Bit 6</th>
      <th>Bit 5</th>
      <th>Bit 4</th>
      <th>Bit 3</th>
      <th>Bit 2</th>
      <th>Bit 1</th>
      <th>Bit 0</th>
      <th>Description</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td>0</td>
      <td>Status</td>
      <td><code>1</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>AIR_SPRING</code></td>
      <td><code>TEMP_LIMIT</code></td>
      <td><code>SENSOR_FAULT</code></td>
      <td><code>ACK</code></td>
      <td>Feedback flags &amp; system type</td>
    </tr>
    <tr>
      <td>1</td>
      <td>PositionL</td>
      <td colspan="8" align="center"><code>POSITION_FEEDBACK_L</code></td>
      <td>Low 8 bits of magnitude</td>
    </tr>
    <tr>
      <td>2</td>
      <td>PositionH</td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>1</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>sign</code></td>
      <td><code>POS_H[1]</code></td>
      <td><code>POS_H[0]</code></td>
      <td>Range <code>-1000..1000</code> (pre-Jan 2023 units always report positive)</td>
    </tr>
    <tr>
      <td>3</td>
      <td>ForceL</td>
      <td colspan="8" align="center"><code>FORCE_FEEDBACK_L</code></td>
      <td>Low 8 bits of magnitude</td>
    </tr>
    <tr>
      <td>4</td>
      <td>ForceH</td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>0</code></td>
      <td><code>sign</code></td>
      <td><code>FRC_H[1]</code></td>
      <td><code>FRC_H[0]</code></td>
      <td>Range <code>-1023..1023</code> (sign-magnitude)</td>
    </tr>
    <tr>
      <td>5</td>
      <td>ChecksumL</td>
      <td colspan="8" align="center"><code>CHECKSUM_L</code></td>
      <td><code>(sum bytes 0..4) &amp; 0xFF</code></td>
    </tr>
    <tr>
      <td>6</td>
      <td>ChecksumH</td>
      <td colspan="8" align="center"><code>CHECKSUM_H</code></td>
      <td><code>(sum bytes 0..4) &gt;&gt; 8</code></td>
    </tr>
  </tbody>
</table>

---

## 4. Known Bugs & Omissions in the Official `NimbleConSDK`

1. **In-place mutation bug in `sendToAct()`**: When `actuator.positionCommand < 0`, the SDK executes `actuator.positionCommand *= -1;` directly on the global struct. On the next timer tick (if no new pendant packet overwrote it), the sign flips positive, causing severe shuddering whenever position goes negative (directly explaining [Issue #2](https://github.com/ExploratoryDevices/NimbleConModule/issues/2)).
2. **Single-byte read bug in `readFromPend()` / `readFromAct()`**: Both functions contain `return(0);` *inside* the `while (available())` loop, so only 1 byte is consumed per call. Under any loop delay, serial buffers back up and drop packets.
3. **No `sendToPend()`**: The official SDK never forwards actuator packets back to the pendant.
4. **Dropped status and node bits**: `SET_EXTEN` (bit 4) and `AIR_SPRING` (bit 3) are ignored by `NimbleConSDK`, and `NODE_TYPE` is masked off without validation.
5. **Broken `ESP32Encoder` enum**: `ESP32Encoder::useInternalWeakPullResistors = UP;` fails to compile on newer `ESP32Encoder` versions; must be `puType::up` ([Issue #4](https://github.com/ExploratoryDevices/NimbleConModule/issues/4)).

Our logger firmware avoids all five bugs by doing **immediate raw byte-by-byte transparent forwarding** on Core 1 (never reconstructing or mutating packets in transit) while running a pure, non-mutating parser strictly for logging.

---

## 5. Community Findings About the Pendant & Actuator

- Exploratory Devices confirmed in Issue #2 that the stock pendant rails `forceCommand` at `1023` continuously and does not modulate it for normal patterns.
- `OlekTk/NimbleStroker` independently observed the same: `FORCE_COMMAND = 1023`, `ACK = 1` when active, and a `2 ms` (500 Hz) frame cadence.
- Community firmwares (`NimbleAutoRoutines`, `NimbleTCodeSerial`, `OlekTk/sequencer.py`) synthesize motion by summing a low-frequency primary stroke sine wave with a higher-frequency secondary "texture" sine wave (typically ~9–20 Hz, small amplitude like 0–25 in `mnh86` or up to 200–350 in `OlekTk`).
- Note that these are **community approximations**, not verified recordings of the stock pendant's actual firmware.

---

## 6. Stock Pendant Controls (from Quick Start Guide)

The handheld pendant has **3 inputs** (Thumb Wheel/Button, Top button, Bottom button) mapping to **4 continuous axes** and **3 discrete actions**:

| Control | Input Chord | Notes |
|---|---|---|
| **Speed** | Turn Wheel (no buttons) | Primary stroke frequency; wheel speed accelerates step size (1 tick = fine step) |
| **Texture** | Hold Top button + turn Wheel | Amplitude/mix of secondary stimulation combined with stroking |
| **Nature** | Hold Bottom button + turn Wheel | Frequency of the secondary Texture signal |
| **Stroke Length** | Hold Top + Bottom buttons + turn Wheel | Primary stroke amplitude |
| **Start / Stop** | Hold all 3 buttons (~1 s) | LEDs brighten when running, dim when stopped |
| **Air In** | Hold Top button + Wheel button | Opens air-in valve (more travel, looser seal) |
| **Air Out** | Hold Bottom button + Wheel button | Opens air-out valve (stronger suction, less travel) |
| **Pause** | Hold Wheel button | Pauses stimulation until released |
| **Calibration / Self-Test** | Hold all 3 buttons while plugging unit into power | Undocumented (not on Quick Start Guide); runs up/down/puff self-test & calibration |

Parameters can also be adjusted while stopped.

### Calibration / Self-Test Procedure (Undocumented)

Reported by Exploratory Devices support (omitted from the printed Quick Start Guide). Recommended as the first troubleshooting step if the unit acts abnormally on startup—for example, if the actuator fails to move (as if seized or bottomed out) after power-on, even if manually plugging the hose port and triggering Air In temporarily frees it until the next power cycle.

**Steps:**
1. Leave the **pendant plugged into the unit**, with the **unit unplugged from power**.
2. Press and **hold all three buttons** on the pendant (Top button, Bottom button, and Thumb Wheel button).
3. While continuing to hold all three buttons, **plug the unit into power**.

**Expected behavior:**
- The unit performs a brief test/calibration cycle where the actuator **moves up, moves down, and puffs air**.
- If the unit does not perform this sequence, or still behaves abnormally afterward, there may be an underlying hardware/unit issue.

### Interference / Acoustic Beating Hypothesis

The Quick Start Guide notes: *"Turning nature almost all the way down with the texture set to about half will cause an interference pattern. The stroking motion will fade in and out."*

If the pendant sums a primary stroke oscillator and a secondary texture oscillator:

$$y(t) = A_1 \sin(2\pi f_{\text{speed}} t) + A_2 \sin(2\pi f_{\text{nature}} t)$$

then when `Texture ≈ 50%` ($A_1 \approx A_2$) and $f_{\text{nature}}$ is tuned close to $f_{\text{speed}}$ (low end of Nature), trigonometric beating occurs:

$$y(t) = 2A \cos\!\left(\pi (f_{\text{nature}} - f_{\text{speed}}) t\right) \sin\!\left(\pi (f_{\text{nature}} + f_{\text{speed}}) t\right)$$

The envelope fades in and out at the beat frequency $|f_{\text{nature}} - f_{\text{speed}}|$ — no separate envelope generator is needed!

Two targeted sweep steps in `tools/capture.py --guided` isolate the exact formula:
1. **Crossfade vs additive mixing**: Comparing `Texture = 50%` vs `100%` (at high Nature) reveals whether primary stroke amplitude scales as $A_1 \propto (1 - \text{tex})$ (crossfade) or stays independent (additive with clipping).
2. **Absolute vs speed-relative Nature**: Comparing low Nature at `Speed = 50%` vs `Speed = 75–80%` reveals whether $f_{\text{nature}}$ is an independent Hz value or tracks a ratio/offset of $f_{\text{speed}}$.

---

## 7. Open Reverse-Engineering Questions for the Logger

Once we capture systematic sweeps from the real pendant, `tools/analyze.py` is built to answer:

1. **Base waveform shape**: Is the pendant's primary stroke a pure sine, triangle, rounded trapezoid, or asymmetric in/out profile?
2. **Speed & Stroke mapping**: What are the exact min/max frequencies (Hz), stroke amplitudes (`-1000..1000` or clamped?), and step sizes per wheel detent?
3. **Active Texture / Nature**: What frequencies, amplitudes, envelopes, or modulation modes (AM/FM/bursts) does the pendant generate across its texture settings?
4. **Force command**: Is `forceCommand` truly pegged at `1023` in every mode, including idle, stop, air valves, and thermal limiting?
5. **Undocumented status bits**: When do `SET_EXTEN` (bit 4) and `AIR_SPRING` (bit 3) assert on both Pendant→Actuator and Actuator→Pendant?
6. **Closed-loop vs open-loop**: Does the pendant ever alter its commanded waveform in response to actuator `positionFeedback`, `forceFeedback`, `tempLimiting`, or `sensorFault`?
7. **Startup / Stop / Transition ramps**: How does the pendant ramp in/out when starting, pausing, or changing speed/stroke/texture so there is no jolt?
8. **Calibration / self-test sequence**: What packets and status bits (e.g., `SET_EXTEN`, `AIR_SPRING`, `AIR_IN`/`AIR_OUT`, or specific position/force sweeps) are exchanged during the power-on 3-button calibration routine?

---

## 8. Planned Tooling

- **Interactive Pattern Visualizer**: A mobile-friendly pre-capture hypothesis and assumptions lab is available at [`docs/waveform-lab.html`](waveform-lab.html) (standalone offline HTML) featuring a 6-step guided walkthrough starting from a Pure Stroke baseline (Speed 50%, Texture 0%), presets, mixing/shape/coupling variations, a 500 Hz FFT spectrum view, and the open data-collection questions. Once the exact equations and mixing behavior for all 4 pendant control axes (**Speed**, **Stroke Length**, **Texture**, **Nature**) are pinned down from real captures, calibrate that page to match the verified firmware equations and add:
  - Sliders matching the true ranges/curves of all 4 axes
  - Combined actuator position waveform alongside individual stroke and texture components
  - Analytic beat/interference envelope overlay (when `f_nature` is near `f_speed`)
  - Preset modes (e.g., low-Nature beating, high-Nature vibration) and optional comparison against recorded capture segments
