#include "spldsl/phy_digital.hpp"
#include "spldsl/fec.hpp"

#include <cstring>

namespace spldsl {

size_t PhyDigital::encode_frame(const uint8_t* payload, size_t len,
                                uint8_t* out_wire, size_t max_wire) {
    if (!payload || !out_wire || len == 0 || len > kMaxPayloadBytes) return 0;
    const size_t total = kHeaderBytes + len + kCrcBytes;
    if (max_wire < total) return 0;

    out_wire[0] = kSync0;
    out_wire[1] = kSync1;
    out_wire[2] = static_cast<uint8_t>(len & 0xFFu);
    out_wire[3] = static_cast<uint8_t>((len >> 8) & 0xFFu);
    std::memcpy(out_wire + kHeaderBytes, payload, len);

    const uint16_t crc = crc16_ccitt(out_wire + 2, 2 + len);
    out_wire[kHeaderBytes + len] = static_cast<uint8_t>(crc & 0xFFu);
    out_wire[kHeaderBytes + len + 1] = static_cast<uint8_t>((crc >> 8) & 0xFFu);
    return total;
}

DigitalRxView PhyDigital::decode_frame(const uint8_t* wire, size_t wire_len,
                                       uint8_t* out_payload, size_t max_payload) {
    DigitalRxView res{};
    if (!wire || !out_payload || wire_len < kHeaderBytes + kCrcBytes) {
        res.fail_stage = 1; // short
        return res;
    }

    uint8_t last_err = 2; // no_sync
    for (size_t pos = 0; pos + 1 < wire_len; ++pos) {
        if (wire[pos] != kSync0 || wire[pos + 1] != kSync1) continue;
        if (pos + kHeaderBytes > wire_len) {
            last_err = 5; // trunc
            break;
        }
        const size_t plen = static_cast<size_t>(wire[pos + 2]) |
                            (static_cast<size_t>(wire[pos + 3]) << 8);
        if (plen == 0 || plen > kMaxPayloadBytes || plen > max_payload) {
            last_err = 4; // hdr_len
            continue;
        }
        if (pos + kHeaderBytes + plen + kCrcBytes > wire_len) {
            last_err = 5; // trunc
            continue;
        }
        const uint16_t expected_crc = crc16_ccitt(wire + pos + 2, 2 + plen);
        const uint16_t wire_crc = static_cast<uint16_t>(wire[pos + kHeaderBytes + plen]) |
                                  (static_cast<uint16_t>(wire[pos + kHeaderBytes + plen + 1]) << 8);
        if (expected_crc != wire_crc) {
            last_err = 6; // payload_crc
            continue;
        }
        std::memcpy(out_payload, wire + pos + kHeaderBytes, plen);
        res.valid = true;
        res.fail_stage = 0;
        res.payload = out_payload;
        res.payload_len = plen;
        return res;
    }

    res.fail_stage = last_err;
    return res;
}

size_t PhyDigital::transmit(const uint8_t* payload, size_t len,
                            ILineHal& hal, PhyWorkspace& ws) {
    static_assert(sizeof(ws.tx.coded_bits) >= kMaxWireBytes,
                  "PhyWorkspace::tx.coded_bits must fit kMaxWireBytes");
    const size_t wire_len = encode_frame(payload, len, ws.tx.coded_bits, sizeof(ws.tx.coded_bits));
    if (wire_len == 0) return 0;
    return hal.transmit_digital(ws.tx.coded_bits, wire_len) ? wire_len : 0;
}

} // namespace spldsl
