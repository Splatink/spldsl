#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace spldsl {

// Adaptive K=5 convolutional code rates (mother code Rate-1/2 + standard puncturing).
enum class FecRate : uint8_t {
    R1_2 = 0, // Unpunctured Rate-1/2 (Dialing, Training, low-SNR Showtime)
    R2_3 = 1, // Punctured Rate-2/3 (mid-SNR Showtime)
    R3_4 = 2, // Punctured Rate-3/4 (high-SNR 16-QAM Showtime)
    R5_6 = 3, // Punctured Rate-5/6 (clean-copper 64-QAM Showtime)
};

// Standard CRC-16-CCITT (poly 0x1021, init 0xFFFF).
uint16_t crc16_ccitt(const uint8_t* data, size_t len);

// K=5 Convolutional Encoder + 16-col interleaver supporting Rate-1/2, 2/3, 3/4, 5/6.
size_t fec_encode_bits_into(const uint8_t* bytes, size_t len, uint8_t* out, size_t max_out,
                            FecRate rate = FecRate::R1_2);
std::vector<uint8_t> fec_encode_bits(const uint8_t* bytes, size_t len, FecRate rate = FecRate::R1_2);

// Exact number of coded bits produced by fec_encode_bits(bytes, len, rate).
size_t fec_coded_bit_count(size_t num_bytes, FecRate rate = FecRate::R1_2);

// Exact number of trellis steps (including tail bits) for `num_bytes` payload bytes.
constexpr size_t fec_trellis_steps(size_t num_bytes) {
    return num_bytes * 8 + 4;
}

// Viterbi hard-decision decoder + de-interleaver (Rate-1/2).
std::vector<uint8_t> fec_decode_bits(const uint8_t* coded_bits, size_t num_coded_bits,
                                     size_t expected_bytes, uint32_t* out_corrected_bits = nullptr);

// Zero-allocation Viterbi soft-decision decoder + de-interleaver (Rate-1/2, 2/3, 3/4, 5/6).
// `soft_bits` contains signed LLRs in [-127 .. +127] (positive = bit 1, negative = bit 0).
// `scratch_deint` must hold at least 2 * fec_trellis_steps(expected_bytes) bytes;
// `scratch_traceback` must hold at least fec_trellis_steps(expected_bytes) uint16_t entries.
size_t fec_decode_soft_into(const int8_t* soft_bits, size_t num_coded_bits,
                            size_t expected_bytes, uint8_t* out, size_t max_out,
                            int8_t* scratch_deint, size_t scratch_deint_cap,
                            uint16_t* scratch_traceback, size_t scratch_traceback_cap,
                            uint32_t* out_corrected_bits = nullptr,
                            FecRate rate = FecRate::R1_2);

// Convenience std::vector wrapper around fec_decode_soft_into.
std::vector<uint8_t> fec_decode_soft(const int8_t* soft_bits, size_t num_coded_bits,
                                     size_t expected_bytes, uint32_t* out_corrected_bits = nullptr,
                                     FecRate rate = FecRate::R1_2);

} // namespace spldsl
