#pragma once

#include <Arduino.h>

// Fixed 16-byte binary USB log frame (921600 baud):
// [0]     0xAA sync byte 0
// [1]     0x55 sync byte 1
// [2]     type (LogRecordType)
// [3]     seq (rolling 0..255 counter)
// [4..7]  t_us (uint32_t little-endian micros())
// [8..14] payload (7 bytes)
// [15]    xor_crc (XOR of bytes [2..14])

static constexpr size_t LOG_FRAME_LEN = 16;
static constexpr uint8_t LOG_SYNC_0 = 0xAA;
static constexpr uint8_t LOG_SYNC_1 = 0x55;

enum LogRecordType : uint8_t {
    REC_PEND_TO_ACT = 0x01, // payload: raw 7-byte Nimble Pendant->Actuator packet
    REC_ACT_TO_PEND = 0x02, // payload: raw 7-byte Nimble Actuator->Pendant packet
    REC_MARKER      = 0x03, // payload: marker_id(u16 LE), encoder_count(i32 LE), source(u8)
    REC_STATS       = 0x04, // payload: pend_hz(u16 LE), act_hz(u16 LE), queue_drops(u16 LE), pend_crc_err(u8)
    REC_RAW_PEND    = 0x05, // payload: count(u8, 1..6), raw_bytes[0..5] evicted from Pendant->Actuator parser
    REC_RAW_ACT     = 0x06, // payload: count(u8, 1..6), raw_bytes[0..5] evicted from Actuator->Pendant parser
};

enum MarkerSource : uint8_t {
    MARKER_BUTTON = 0x01,
    MARKER_USB    = 0x02,
};

struct __attribute__((packed)) LogFrame {
    uint8_t sync0;
    uint8_t sync1;
    uint8_t type;
    uint8_t seq;
    uint32_t t_us;
    uint8_t payload[7];
    uint8_t crc;
};

static_assert(sizeof(LogFrame) == LOG_FRAME_LEN, "LogFrame must be exactly 16 bytes");

inline uint8_t computeFrameCrc(const LogFrame &frame) {
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&frame);
    uint8_t x = 0;
    for (size_t i = 2; i <= 14; ++i) {
        x ^= bytes[i];
    }
    return x;
}

inline void finalizeFrame(LogFrame &frame, LogRecordType type, uint8_t seq, uint32_t t_us) {
    frame.sync0 = LOG_SYNC_0;
    frame.sync1 = LOG_SYNC_1;
    frame.type = static_cast<uint8_t>(type);
    frame.seq = seq;
    frame.t_us = t_us;
    frame.crc = computeFrameCrc(frame);
}

inline void packMarkerPayload(uint8_t out[7], uint16_t markerId, int32_t encoderCount, uint8_t source) {
    out[0] = static_cast<uint8_t>(markerId & 0xFF);
    out[1] = static_cast<uint8_t>((markerId >> 8) & 0xFF);
    uint32_t enc = static_cast<uint32_t>(encoderCount);
    out[2] = static_cast<uint8_t>(enc & 0xFF);
    out[3] = static_cast<uint8_t>((enc >> 8) & 0xFF);
    out[4] = static_cast<uint8_t>((enc >> 16) & 0xFF);
    out[5] = static_cast<uint8_t>((enc >> 24) & 0xFF);
    out[6] = source;
}

inline void packStatsPayload(uint8_t out[7], uint16_t pendHz, uint16_t actHz, uint16_t queueDrops, uint8_t pendCrcErr) {
    out[0] = static_cast<uint8_t>(pendHz & 0xFF);
    out[1] = static_cast<uint8_t>((pendHz >> 8) & 0xFF);
    out[2] = static_cast<uint8_t>(actHz & 0xFF);
    out[3] = static_cast<uint8_t>((actHz >> 8) & 0xFF);
    out[4] = static_cast<uint8_t>(queueDrops & 0xFF);
    out[5] = static_cast<uint8_t>((queueDrops >> 8) & 0xFF);
    out[6] = pendCrcErr;
}

inline void packRawChunkPayload(uint8_t out[7], const uint8_t *bytes, uint8_t len) {
    if (len > 6) len = 6;
    out[0] = len;
    for (uint8_t i = 0; i < 6; ++i) {
        out[1 + i] = (i < len) ? bytes[i] : 0;
    }
}
