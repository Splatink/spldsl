#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/config.hpp"
#include "spldsl/hal.hpp"
#include "spldsl/phy_dmt.hpp"

namespace spldsl {

// Zero-allocation RX result view whose `payload` points into caller-owned buffer.
struct DigitalRxView {
    bool valid = false;
    uint8_t fail_stage = 0; // 0=ok, 1=short, 2=no_sync, 4=hdr_len, 5=trunc, 6=payload_crc
    const uint8_t* payload = nullptr;
    size_t payload_len = 0;
};

// Direct PIO differential digital PHY (8N1 UART-framed bytes @ 3.125 Mbps).
// Drives GPIO26/GPIO27 directly on the line side of the 10 kOhm DAC resistors (bypassing the RC & RP2350-E9).
// Exact integer 8x PIO divider on both RP2040 (125 MHz / 5 = 25 MHz) and RP2350 (150 MHz / 6 = 25 MHz).
class PhyDigital {
public:
    static constexpr uint32_t kBaudRate = 3125000;
    static constexpr uint32_t kRawBitrateBps = kBaudRate;
    static constexpr uint8_t kSync0 = 0xA5;
    static constexpr uint8_t kSync1 = 0x5A;
    static constexpr size_t kHeaderBytes = 4; // [0xA5][0x5A][len_lo][len_hi]
    static constexpr size_t kCrcBytes = 2;    // CRC-16-CCITT over [len_lo][len_hi][payload...]
    static constexpr size_t kMaxPayloadBytes = kMaxFrameBytes; // 1024
    static constexpr size_t kMaxWireBytes = kHeaderBytes + kMaxPayloadBytes + kCrcBytes; // 1030

    // Only the first plausible header determines the DMA boundary. A payload
    // may contain arbitrary sync bytes or even another complete wire frame.
    static bool capture_complete(const uint8_t* wire, size_t count) {
        for (size_t pos = 0; pos + kHeaderBytes <= count; ++pos) {
            if (wire[pos] != kSync0 || wire[pos + 1] != kSync1) continue;
            const size_t len = wire[pos + 2] | (size_t(wire[pos + 3]) << 8);
            if (len && len <= kMaxPayloadBytes)
                return pos + kHeaderBytes + len + kCrcBytes <= count;
        }
        return false;
    }

    static size_t encode_frame(const uint8_t* payload, size_t len,
                               uint8_t* out_wire, size_t max_wire);

    static DigitalRxView decode_frame(const uint8_t* wire, size_t wire_len,
                                      uint8_t* out_payload, size_t max_payload);

    static size_t transmit(const uint8_t* payload, size_t len,
                           ILineHal& hal, PhyWorkspace& ws);
};

} // namespace spldsl
