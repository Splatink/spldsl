#pragma once

#include <cstddef>
#include <cstdint>

namespace spldsl {

// Consistent Overhead Byte Stuffing (COBS) without trailing 0x00 delimiter.
// Returns encoded byte count, or 0 if output buffer is too small / invalid.
inline size_t cobs_encode(const uint8_t* in, size_t len, uint8_t* out, size_t max_out) {
    if (!out || max_out == 0 || (len > 0 && !in)) return 0;

    size_t read_idx = 0;
    size_t write_idx = 1;
    size_t code_idx = 0;
    uint8_t code = 1;

    while (read_idx < len) {
        if (in[read_idx] == 0) {
            out[code_idx] = code;
            code = 1;
            code_idx = write_idx++;
            if (write_idx > max_out) return 0;
        } else {
            if (write_idx >= max_out) return 0;
            out[write_idx++] = in[read_idx];
            ++code;
            if (code == 0xFF) {
                out[code_idx] = code;
                code = 1;
                code_idx = write_idx++;
                if (write_idx > max_out && read_idx + 1 < len) return 0;
            }
        }
        ++read_idx;
    }

    if (code_idx >= max_out) return 0;
    out[code_idx] = code;
    return write_idx;
}

// Decode a COBS-encoded frame (without trailing 0x00 delimiter).
// Returns decoded byte count, or 0 on framing error or insufficient max_out.
// Note: an empty payload encodes as a single byte {0x01}, which decodes to 0 bytes;
// callers should distinguish empty/error via checking len == 1 && in[0] == 1 if needed.
inline size_t cobs_decode(const uint8_t* in, size_t len, uint8_t* out, size_t max_out) {
    if (!in || len == 0 || !out) return 0;

    size_t read_idx = 0;
    size_t write_idx = 0;

    while (read_idx < len) {
        uint8_t code = in[read_idx];
        if (code == 0) return 0;
        if (read_idx + code > len && code != 1) return 0;
        ++read_idx;

        for (uint8_t i = 1; i < code; ++i) {
            if (read_idx >= len || write_idx >= max_out) return 0;
            uint8_t b = in[read_idx++];
            if (b == 0) return 0;
            out[write_idx++] = b;
        }

        if (code < 0xFF && read_idx < len) {
            if (write_idx >= max_out) return 0;
            out[write_idx++] = 0;
        }
    }

    return write_idx;
}

inline size_t cobs_max_encoded_size(size_t raw_len) {
    return raw_len + (raw_len / 254u) + 1u;
}

} // namespace spldsl
