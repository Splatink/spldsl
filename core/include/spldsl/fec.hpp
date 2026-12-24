#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace spldsl {

// Standard CRC-16-CCITT (poly 0x1021, init 0xFFFF).
uint16_t crc16_ccitt(const uint8_t* data, size_t len);

// Rate-1/2, K=7 Convolutional Encoder (G0=0171, G1=0133) + block interleaver.
// Appends 6 tail bits (zero-flush) to terminate the trellis cleanly.
std::vector<uint8_t> fec_encode_bits(const uint8_t* bytes, size_t len);

// Viterbi hard-decision decoder + de-interleaver.
// `coded_bits` contains 0/1 values (2 * (len*8 + 6) bits).
// Returns decoded bytes and outputs estimated corrected bit errors in `out_corrected_bits`.
std::vector<uint8_t> fec_decode_bits(const uint8_t* coded_bits, size_t num_coded_bits,
                                     size_t expected_bytes, uint32_t* out_corrected_bits = nullptr);

// Viterbi soft-decision decoder + de-interleaver (+2.5 dB coding gain for DSSS survival).
// `soft_bits` contains signed LLRs in [-127 .. +127] (positive = bit 1, negative = bit 0).
std::vector<uint8_t> fec_decode_soft(const int8_t* soft_bits, size_t num_coded_bits,
                                     size_t expected_bytes, uint32_t* out_corrected_bits = nullptr);

} // namespace spldsl
