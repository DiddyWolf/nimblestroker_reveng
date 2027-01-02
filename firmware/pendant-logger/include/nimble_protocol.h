#pragma once

#include <Arduino.h>

// NimbleStroker wire protocol: 7 bytes @ 115200 baud, 8N1 (~500 Hz / 2 ms cadence).
static constexpr size_t NIMBLE_PACKET_LEN = 7;
static constexpr uint8_t NIMBLE_SYSTEM_TYPE = 0x04;   // 0b100 in status[7:5]
static constexpr uint8_t NIMBLE_NODE_PENDANT = 0x00;  // 0b000 in posH[7:5]
static constexpr uint8_t NIMBLE_NODE_ACTUATOR = 0x01; // 0b001 in posH[7:5]

struct NimblePacket {
    uint8_t raw[NIMBLE_PACKET_LEN];
    uint8_t sysType;
    uint8_t nodeType;

    // Raw status bits (valid bits depend on direction)
    bool ack;          // bit 0 (activated / ack)
    bool airOut;       // bit 1 (pendant)
    bool sensorFault;  // bit 1 (actuator)
    bool airIn;        // bit 2 (pendant)
    bool tempLimit;    // bit 2 (actuator)
    bool airSpring;    // bit 3 (both)
    bool setExten;     // bit 4 (pendant)

    int16_t position;  // -1000..1000 (sign-magnitude, bit 10 = negative)
    int16_t force;     // 0..1023 (pendant) or -1023..1023 (actuator)
};

// Pure, non-mutating parser & validator for a 7-byte Nimble frame.
inline bool parseNimblePacket(const uint8_t buf[NIMBLE_PACKET_LEN],
                              uint8_t expectedNodeType,
                              NimblePacket &out) {
    uint16_t sum = 0;
    for (size_t i = 0; i < 5; ++i) {
        sum += buf[i];
    }
    uint16_t sentSum = static_cast<uint16_t>(buf[5]) | (static_cast<uint16_t>(buf[6]) << 8);
    if (sentSum == 0 || sentSum != sum) {
        return false;
    }

    uint8_t status = buf[0];
    uint8_t sysType = (status >> 5) & 0x07;
    if (sysType != NIMBLE_SYSTEM_TYPE) {
        return false;
    }

    uint8_t nodeType = (buf[2] >> 5) & 0x07;
    if (nodeType != expectedNodeType) {
        return false;
    }

    // Upper reserved bits of force high byte must be zero.
    if ((buf[4] & 0xF8) != 0) {
        return false;
    }

    memcpy(out.raw, buf, NIMBLE_PACKET_LEN);
    out.sysType = sysType;
    out.nodeType = nodeType;

    out.ack = (status & 0x01) != 0;
    out.airOut = (status & 0x02) != 0;
    out.sensorFault = (status & 0x02) != 0;
    out.airIn = (status & 0x04) != 0;
    out.tempLimit = (status & 0x04) != 0;
    out.airSpring = (status & 0x08) != 0;
    out.setExten = (status & 0x10) != 0;

    int16_t posMag = static_cast<int16_t>(((buf[2] & 0x03) << 8) | buf[1]);
    out.position = (buf[2] & 0x04) ? -posMag : posMag;

    int16_t frcMag = static_cast<int16_t>(((buf[4] & 0x03) << 8) | buf[3]);
    if (expectedNodeType == NIMBLE_NODE_ACTUATOR && (buf[4] & 0x04)) {
        out.force = -frcMag;
    } else {
        out.force = frcMag;
    }

    return true;
}

// Sliding-window byte-by-byte stream parser that never stalls or mutates transit bytes.
class NimbleStreamParser {
public:
    explicit NimbleStreamParser(uint8_t expectedNodeType)
        : expectedNode_(expectedNodeType) {}

    bool feed(uint8_t byte, NimblePacket &out,
              uint8_t *evictedByte = nullptr, bool *hadEvicted = nullptr) {
        if (hadEvicted) {
            *hadEvicted = false;
        }
        if (filled_ < NIMBLE_PACKET_LEN) {
            window_[filled_++] = byte;
        } else {
            if (evictedByte && hadEvicted) {
                *evictedByte = window_[0];
                *hadEvicted = true;
            }
            memmove(window_, window_ + 1, NIMBLE_PACKET_LEN - 1);
            window_[NIMBLE_PACKET_LEN - 1] = byte;
        }

        if (filled_ < NIMBLE_PACKET_LEN) {
            return false;
        }

        if (parseNimblePacket(window_, expectedNode_, out)) {
            filled_ = 0; // Reset window cleanly on valid packet boundary.
            synced_ = true;
            validCount_++;
            lastPacketMs_ = millis();
            return true;
        }

        if (synced_) {
            // Only count framing/CRC errors once we have locked onto the stream,
            // and wait until we have slid past a full frame width.
            badBytes_++;
            if (badBytes_ >= NIMBLE_PACKET_LEN) {
                errorFrames_++;
                badBytes_ = 0;
            }
        }
        return false;
    }

    uint32_t validCount() const { return validCount_; }
    uint32_t errorFrames() const { return errorFrames_; }
    uint32_t lastPacketMs() const { return lastPacketMs_; }
    bool isPresent(uint32_t timeoutMs = 50) const {
        return validCount_ > 0 && (millis() - lastPacketMs_) <= timeoutMs;
    }

private:
    uint8_t expectedNode_;
    uint8_t window_[NIMBLE_PACKET_LEN] = {0};
    size_t filled_ = 0;
    bool synced_ = false;
    uint32_t badBytes_ = 0;
    uint32_t validCount_ = 0;
    uint32_t errorFrames_ = 0;
    uint32_t lastPacketMs_ = 0;
};
