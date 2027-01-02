#include <Arduino.h>
#include <ESP32Encoder.h>
#include <HardwareSerial.h>
#include "nimble_protocol.h"
#include "log_protocol.h"

// Hardware pinout from ExploratoryDevices/NimbleConModule (docs/hardware-specs.md)
static constexpr int ENC_BUTT = 2;
static constexpr int ENC_A    = 35;
static constexpr int ENC_B    = 34;

static constexpr int PEND_RX  = 14;
static constexpr int PEND_TX  = 15;
static constexpr int ACT_RX   = 16;
static constexpr int ACT_TX   = 17;

static constexpr uint32_t NIMBLE_BAUD = 115200;
static constexpr uint32_t USB_BAUD    = 921600;

// PWM channels for encoder ring LEDs (clockwise starting East)
static constexpr uint8_t ENC_LED_PINS[8] = {4, 5, 12, 13, 21, 22, 23, 25};
static constexpr uint8_t ACT_LED_PIN     = 18;
static constexpr uint8_t PEND_LED_PIN    = 19;
static constexpr uint8_t BT_LED_PIN      = 26;
static constexpr uint8_t WIFI_LED_PIN    = 27;

static constexpr uint8_t ACT_LED_CH      = 8;
static constexpr uint8_t PEND_LED_CH     = 9;
static constexpr uint8_t BT_LED_CH       = 10;
static constexpr uint8_t WIFI_LED_CH     = 11;
static constexpr uint8_t LED_MAX_DUTY    = 75;

static constexpr size_t LOG_QUEUE_LEN    = 512;

HardwareSerial pendSerial(1);
HardwareSerial actSerial(2);
ESP32Encoder encoder;

static QueueHandle_t logQueue = nullptr;
static NimbleStreamParser pendParser(NIMBLE_NODE_PENDANT);
static NimbleStreamParser actParser(NIMBLE_NODE_ACTUATOR);

// Shared telemetry snapshot updated by passthroughTask (Core 0), read by loop() (Core 1)
static volatile int16_t  latestPendPos      = 0;
static volatile int16_t  latestPendForce    = 0;
static volatile uint8_t  latestPendStatus   = 0;
static volatile int16_t  latestActPos       = 0;
static volatile int16_t  latestActForce     = 0;
static volatile uint8_t  latestActStatus    = 0;
static volatile uint32_t pendLastSeenMs     = 0;
static volatile uint32_t actLastSeenMs      = 0;
static volatile uint32_t queueDrops         = 0;
static volatile uint8_t  txSeq              = 0;

// UI / streaming state (Core 1)
static bool     binaryMode       = true;
static uint16_t nextMarkerId     = 1;
static uint32_t markerFlashUntil = 0;
static uint32_t lastLedMs        = 0;
static uint32_t lastStatsMs      = 0;
static uint32_t lastTextMs       = 0;
static uint32_t prevPendValid    = 0;
static uint32_t prevActValid     = 0;
static uint32_t prevQueueDrops   = 0;
static uint32_t prevPendCrcErr   = 0;

// Debounce state for encoder button
static bool     lastBtnRaw       = HIGH;
static bool     btnStable        = HIGH;
static uint32_t lastBtnChangeMs  = 0;
static constexpr uint32_t DEBOUNCE_MS = 35;

static inline uint8_t allocSeq() {
    uint8_t s = __atomic_fetch_add(&txSeq, 1, __ATOMIC_RELAXED);
    return s;
}

static inline void enqueueLogFrame(LogRecordType type, const uint8_t payload[7], uint32_t t_us) {
    LogFrame frame;
    memcpy(frame.payload, payload, 7);
    finalizeFrame(frame, type, allocSeq(), t_us);
    if (xQueueSend(logQueue, &frame, 0) != pdTRUE) {
        __atomic_fetch_add(&queueDrops, 1, __ATOMIC_RELAXED);
    }
}

static void emitMarker(MarkerSource src) {
    uint8_t payload[7];
    int32_t encCount = static_cast<int32_t>(encoder.getCount());
    uint16_t id = nextMarkerId++;
    packMarkerPayload(payload, id, encCount, static_cast<uint8_t>(src));
    enqueueLogFrame(REC_MARKER, payload, micros());
    markerFlashUntil = millis() + 250;

    if (!binaryMode) {
        Serial.printf("# MARKER id=%u src=%s enc=%ld\r\n",
                      id, (src == MARKER_BUTTON) ? "BTN" : "USB",
                      static_cast<long>(encCount));
    }
}

static void emitStats(uint32_t nowMs) {
    uint32_t dt = nowMs - lastStatsMs;
    if (dt == 0) dt = 1;

    uint32_t curPend = pendParser.validCount();
    uint32_t curAct  = actParser.validCount();
    uint32_t curDrop = queueDrops;
    uint32_t curErr  = pendParser.errorFrames();

    uint16_t pendHz = static_cast<uint16_t>(((curPend - prevPendValid) * 1000UL) / dt);
    uint16_t actHz  = static_cast<uint16_t>(((curAct - prevActValid) * 1000UL) / dt);
    uint16_t dDrop  = static_cast<uint16_t>(min<uint32_t>(curDrop - prevQueueDrops, 0xFFFF));
    uint8_t  dErr   = static_cast<uint8_t>(min<uint32_t>(curErr - prevPendCrcErr, 0xFF));

    prevPendValid  = curPend;
    prevActValid   = curAct;
    prevQueueDrops = curDrop;
    prevPendCrcErr = curErr;
    lastStatsMs    = nowMs;

    uint8_t payload[7];
    packStatsPayload(payload, pendHz, actHz, dDrop, dErr);
    enqueueLogFrame(REC_STATS, payload, micros());

    if (!binaryMode) {
        Serial.printf("# STATS p_hz=%u a_hz=%u drops=%u p_crc_err=%u\r\n",
                      pendHz, actHz, dDrop, dErr);
    }
}

static inline void flushRawBuffer(LogRecordType type, uint8_t buf[6], uint8_t &len, uint32_t t_us) {
    if (len == 0) return;
    uint8_t payload[7];
    packRawChunkPayload(payload, buf, len);
    enqueueLogFrame(type, payload, t_us);
    len = 0;
}

// Dedicated transparent bidirectional passthrough on Core 0.
// Never reconstructs or modifies bytes in transit (<100 us forwarding latency).
static void passthroughTask(void * /*param*/) {
    NimblePacket pkt;
    uint8_t  pendRawBuf[6]  = {0};
    uint8_t  pendRawLen     = 0;
    uint32_t pendRawLastUs  = 0;
    uint8_t  actRawBuf[6]   = {0};
    uint8_t  actRawLen      = 0;
    uint32_t actRawLastUs   = 0;
    static constexpr uint32_t RAW_FLUSH_TIMEOUT_US = 5000;

    for (;;) {
        bool didWork = false;

        while (pendSerial.available() > 0) {
            uint8_t b = static_cast<uint8_t>(pendSerial.read());
            actSerial.write(b);
            didWork = true;

            uint8_t evicted = 0;
            bool hadEvicted = false;
            bool matched = pendParser.feed(b, pkt, &evicted, &hadEvicted);
            if (hadEvicted) {
                uint32_t tRaw = micros();
                pendRawBuf[pendRawLen++] = evicted;
                pendRawLastUs = tRaw;
                if (pendRawLen == 6) {
                    flushRawBuffer(REC_RAW_PEND, pendRawBuf, pendRawLen, tRaw);
                }
            }
            if (matched) {
                uint32_t t = micros();
                latestPendPos    = pkt.position;
                latestPendForce  = pkt.force;
                latestPendStatus = pkt.raw[0];
                pendLastSeenMs   = millis();
                enqueueLogFrame(REC_PEND_TO_ACT, pkt.raw, t);
            }
        }

        while (actSerial.available() > 0) {
            uint8_t b = static_cast<uint8_t>(actSerial.read());
            pendSerial.write(b);
            didWork = true;

            uint8_t evicted = 0;
            bool hadEvicted = false;
            bool matched = actParser.feed(b, pkt, &evicted, &hadEvicted);
            if (hadEvicted) {
                uint32_t tRaw = micros();
                actRawBuf[actRawLen++] = evicted;
                actRawLastUs = tRaw;
                if (actRawLen == 6) {
                    flushRawBuffer(REC_RAW_ACT, actRawBuf, actRawLen, tRaw);
                }
            }
            if (matched) {
                uint32_t t = micros();
                latestActPos    = pkt.position;
                latestActForce  = pkt.force;
                latestActStatus = pkt.raw[0];
                actLastSeenMs   = millis();
                enqueueLogFrame(REC_ACT_TO_PEND, pkt.raw, t);
            }
        }

        uint32_t nowUs = micros();
        if (pendRawLen > 0 && (nowUs - pendRawLastUs) >= RAW_FLUSH_TIMEOUT_US) {
            flushRawBuffer(REC_RAW_PEND, pendRawBuf, pendRawLen, nowUs);
        }
        if (actRawLen > 0 && (nowUs - actRawLastUs) >= RAW_FLUSH_TIMEOUT_US) {
            flushRawBuffer(REC_RAW_ACT, actRawBuf, actRawLen, nowUs);
        }

        if (!didWork) {
            delayMicroseconds(20);
        }
    }
}

static void updateRingLeds(int16_t pos) {
    // Light up the ring symmetrically around center, or show magnitude across 8 LEDs.
    uint8_t mag = static_cast<uint8_t>(map(constrain(abs(pos), 0, 1000), 0, 1000, 0, 255));
    for (uint8_t i = 0; i < 8; ++i) {
        uint8_t low  = i * 32;
        uint8_t high = low + 32;
        uint8_t duty = 0;
        if (mag > low) {
            duty = static_cast<uint8_t>(map(min<uint8_t>(mag, high), low, high, 0, LED_MAX_DUTY));
        }
        ledcWrite(i, duty);
    }
}

static void handleUsbCommands(uint32_t nowMs) {
    while (Serial.available() > 0) {
        int c = Serial.read();
        switch (c) {
            case 'B':
            case 'b':
                binaryMode = true;
                break;
            case 'T':
            case 't':
                binaryMode = false;
                Serial.println("# Switched to TEXT summary mode (send 'B' for binary logging)");
                break;
            case 'M':
            case 'm':
                emitMarker(MARKER_USB);
                break;
            case 'S':
            case 's':
                emitStats(nowMs);
                break;
            default:
                break;
        }
    }
}

static void handleButton(uint32_t nowMs) {
    bool raw = digitalRead(ENC_BUTT);
    if (raw != lastBtnRaw) {
        lastBtnRaw = raw;
        lastBtnChangeMs = nowMs;
    }
    if ((nowMs - lastBtnChangeMs) >= DEBOUNCE_MS && raw != btnStable) {
        btnStable = raw;
        if (btnStable == LOW) {
            emitMarker(MARKER_BUTTON);
        }
    }
}

void setup() {
    Serial.setTxBufferSize(2048);
    Serial.begin(USB_BAUD);

    // Increase UART RX buffers before begin() so bursts never overflow.
    pendSerial.setRxBufferSize(512);
    actSerial.setRxBufferSize(512);
    pendSerial.begin(NIMBLE_BAUD, SERIAL_8N1, PEND_RX, PEND_TX);
    actSerial.begin(NIMBLE_BAUD, SERIAL_8N1, ACT_RX, ACT_TX);

    pinMode(ENC_BUTT, INPUT_PULLUP);
    pinMode(ENC_A, INPUT_PULLUP);
    pinMode(ENC_B, INPUT_PULLUP);

    ESP32Encoder::useInternalWeakPullResistors = puType::up;
    encoder.attachHalfQuad(ENC_A, ENC_B);
    encoder.setCount(0);

    // Configure LED PWM channels.
    for (uint8_t i = 0; i < 8; ++i) {
        ledcSetup(i, 1000, 8);
        ledcAttachPin(ENC_LED_PINS[i], i);
        ledcWrite(i, 0);
    }
    ledcSetup(ACT_LED_CH,  1000, 8); ledcAttachPin(ACT_LED_PIN,  ACT_LED_CH);
    ledcSetup(PEND_LED_CH, 1000, 8); ledcAttachPin(PEND_LED_PIN, PEND_LED_CH);
    ledcSetup(BT_LED_CH,   1000, 8); ledcAttachPin(BT_LED_PIN,   BT_LED_CH);
    ledcSetup(WIFI_LED_CH, 1000, 8); ledcAttachPin(WIFI_LED_PIN, WIFI_LED_CH);

    logQueue = xQueueCreate(LOG_QUEUE_LEN, sizeof(LogFrame));

    // Wi-Fi and BT are unused, so Core 0 is free for dedicated low-latency passthrough.
    disableCore0WDT();
    xTaskCreatePinnedToCore(
        passthroughTask,
        "nimble_pt",
        4096,
        nullptr,
        configMAX_PRIORITIES - 2,
        nullptr,
        0 // Core 0
    );

    lastStatsMs = millis();
}

void loop() {
    uint32_t nowMs = millis();

    handleUsbCommands(nowMs);
    handleButton(nowMs);

    // Drain log queue to USB Serial in batches (binary mode) or discard cleanly (text mode).
    LogFrame frame;
    uint8_t txBatch[LOG_FRAME_LEN * 16];
    size_t batchBytes = 0;

    while (xQueueReceive(logQueue, &frame, 0) == pdTRUE) {
        if (binaryMode) {
            memcpy(txBatch + batchBytes, &frame, LOG_FRAME_LEN);
            batchBytes += LOG_FRAME_LEN;
            if (batchBytes >= sizeof(txBatch)) {
                Serial.write(txBatch, batchBytes);
                batchBytes = 0;
            }
        }
    }
    if (batchBytes > 0) {
        Serial.write(txBatch, batchBytes);
    }

    // Periodic 1 Hz stats frame.
    if ((nowMs - lastStatsMs) >= 1000) {
        emitStats(nowMs);
    }

    // Optional human-readable 10 Hz text mode for quick Serial Monitor inspection.
    if (!binaryMode && (nowMs - lastTextMs) >= 100) {
        lastTextMs = nowMs;
        Serial.printf("P[st=0x%02X pos=%5d frc=%4d]  A[st=0x%02X pos=%5d frc=%5d]  enc=%ld\r\n",
                      latestPendStatus, latestPendPos, latestPendForce,
                      latestActStatus, latestActPos, latestActForce,
                      static_cast<long>(encoder.getCount()));
    }

    // Update LEDs at ~30 Hz.
    if ((nowMs - lastLedMs) >= 33) {
        lastLedMs = nowMs;
        bool pendOk = (pendParser.validCount() > 0) && ((nowMs - pendLastSeenMs) <= 100);
        bool actOk  = (actParser.validCount() > 0)  && ((nowMs - actLastSeenMs) <= 100);

        ledcWrite(PEND_LED_CH, pendOk ? 50 : 0);
        ledcWrite(ACT_LED_CH,  actOk  ? 50 : 0);
        ledcWrite(BT_LED_CH,   (nowMs < markerFlashUntil) ? 75 : 0);

        if (binaryMode) {
            ledcWrite(WIFI_LED_CH, 40);
        } else {
            ledcWrite(WIFI_LED_CH, ((nowMs / 400) & 1) ? 40 : 0);
        }

        updateRingLeds(pendOk ? latestPendPos : 0);
    }
}
