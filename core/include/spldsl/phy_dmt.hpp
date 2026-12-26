#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>
#include "spldsl/config.hpp"
#include "spldsl/fec.hpp"
#include "spldsl/hal.hpp"

namespace spldsl {

struct ComplexQ15 {
    int16_t re = 0;
    int16_t im = 0;
};

struct DmtRxResult {
    bool valid = false;
    bool used_bitload = false;
    uint8_t fail_stage = 0; // 0=ok, 1=short, 2=no_sync, 3=hdr_crc, 4=hdr_len, 5=trunc, 6=payload_crc
    std::vector<uint8_t> payload;
    float snr_db = 0.0f;
    float attenuation_db = 0.0f; // Estimated DMT path loss, including DAC and receiver
    float preamble_noise_mv = 0.0f; // In-band RMS from repeated preamble differences
    float clock_drift_ppm = 0.0f;
    uint32_t fec_corrected = 0;
    float snr_per_tone_db[kDmtNumTones] = {};
    uint8_t snr_per_tone_q2[kDmtNumTones] = {}; // 0.25 dB steps [0..255]
};

// Zero-allocation RX result view whose `payload` points into PhyWorkspace::rx.decoded.
struct DmtRxView {
    bool valid = false;
    bool used_bitload = false;
    uint8_t fail_stage = 0; // 0=ok, 1=short, 2=no_sync, 3=hdr_crc, 4=hdr_len, 5=trunc, 6=payload_crc
    const uint8_t* payload = nullptr;
    size_t payload_len = 0;
    float snr_db = 0.0f;
    float attenuation_db = 0.0f;
    float preamble_noise_mv = 0.0f;
    float clock_drift_ppm = 0.0f;
    uint32_t fec_corrected = 0;
    float snr_per_tone_db[kDmtNumTones] = {};
    uint8_t snr_per_tone_q2[kDmtNumTones] = {};
    uint8_t spectrum[kSpectrumBins] = {};
};

// Pre-allocated scratch workspace for zero-allocation TDD TX/RX on Core 1.
// TX and RX are half-duplex so their scratch buffers overlap safely in a union.
struct PhyWorkspace {
    static constexpr size_t kMaxFrameWithCrc = kMaxFrameBytes + 2;
    static constexpr size_t kMaxFecSteps = fec_trellis_steps(kMaxFrameWithCrc);
    static constexpr size_t kMaxCodedBits = kMaxFecSteps * 2;
    static constexpr size_t kMaxSoftLlrs = kMaxCodedBits + kDmtDataTones * 6;

    union {
        struct {
            uint8_t mac_frame[kMaxFrameBytes];
            uint8_t frame_with_crc[kMaxFrameWithCrc];
            uint8_t coded_bits[kMaxCodedBits];
        } tx;
        struct {
            int8_t soft_llrs[kMaxSoftLlrs];
            uint16_t fec_traceback[kMaxFecSteps];
            uint8_t decoded[kMaxFrameWithCrc];
        } rx;
    };
};

// Q15 Fixed-Point TDD-DMT / OFDM PHY tuned for the 10 kOhm + 22 pF RC filter.
// Features:
// - 64-point Q15 radix-2 FFT/IFFT with 12-sample cyclic prefix (76 samples/sym @ 250 kHz)
// - 26 data subcarriers (tones 2..29 excluding pilots 8 & 24)
// - Per-tone bit-loading: 0 (off), 1 (BPSK), 2 (QPSK), 4 (16-QAM), 6 (64-QAM)
// - Schmidl-Cox + matched-filter sync preamble with 1-tap per-subcarrier ZF equalizer
// - Pilot-assisted residual common phase error (CPE) tracking
// - Adaptive K=5 soft-decision Viterbi FEC (Rate-1/2, 2/3, 3/4, 5/6) + CRC-16-CCITT
class PhyDmt {
public:
    static constexpr size_t kPreambleSamples = kDmtCp + 2 * kDmtN; // 140 samples (CP + S_sync + S_sync)

    // In-place 64-point Q15 radix-2 FFT / IFFT.
    static void fft64_q15(ComplexQ15 buf[kDmtN], bool inverse);

    // Fill `out_bits` with the fixed robust BPSK profile (1 bit/tone on all 26 data tones).
    static void make_robust_profile(uint8_t out_bits[kDmtNumTones]);

    // Minimum per-tone SNR before training margin and Showtime hysteresis.
    // Index by constellation bits (0, 1, 2, 4, 6).
    static constexpr float kSnrThresholdDb[7] = {0, 4, 10, 0, 17, 0, 24};

    // Compute adaptive per-tone bit-loading (0, 1, 2, 4, 6) from per-tone SNR (dB).
    static void compute_bit_loading(const float snr_per_tone_db[kDmtNumTones],
                                    uint8_t out_bits[kDmtNumTones]);

    // Deterministic adaptive FEC rate selection from active bit-loading profile.
    static FecRate select_fec_rate(bool use_bitload, size_t bits_per_sym, size_t payload_bytes);

    // Pack/unpack the 26 data tones' bit-loading (3 bits per tone -> 10 bytes) for MAC negotiation.
    // Encoding per tone: 0->0, 1->1, 2->2, 4->3, 6->4.
    static constexpr size_t kPackedBitloadBytes = 10;
    static void pack_bit_loading(const uint8_t bits[kDmtNumTones], uint8_t out[kPackedBitloadBytes]);
    static void unpack_bit_loading(const uint8_t in[kPackedBitloadBytes], uint8_t out_bits[kDmtNumTones]);

    // Modulate payload bytes into Q15 baseband samples [-32768..+32767] at 250 kHz.
    // If `use_bitload` is true, uses `bits_per_tone`; otherwise uses the fixed robust BPSK profile.
    static std::vector<int16_t> modulate(const uint8_t* payload, size_t len,
                                         const uint8_t bits_per_tone[kDmtNumTones],
                                         bool use_bitload);

    // Stream-modulate payload bytes directly through `hal.transmit_analog_stream()`, overlapping
    // OFDM IFFT synthesis with PIO DMA transmission. Returns number of baseband samples sent (0 on error).
    static size_t modulate_and_transmit(const uint8_t* payload, size_t len,
                                        const uint8_t bits_per_tone[kDmtNumTones],
                                        bool use_bitload, ILineHal& hal,
                                        PhyWorkspace& ws);
    static size_t modulate_and_transmit(const uint8_t* payload, size_t len,
                                        const uint8_t bits_per_tone[kDmtNumTones],
                                        bool use_bitload, ILineHal& hal);

    // Demodulate DC-blocked float samples (normalized ~[-1..+1]) captured at 250 kHz.
    // `rx_bits_per_tone` is the negotiated RX bit-loading table used when header has `use_bitload=1`.
    static DmtRxResult demodulate(const float* samples, size_t count,
                                  const uint8_t rx_bits_per_tone[kDmtNumTones],
                                  size_t max_sync_offset = SIZE_MAX);

    // Fixed-point Q12 entry point (2048 = 1.0 full-scale, [-4095..+4095]) — zero float per sample/symbol.
    // Zero-allocation overload using caller-owned PhyWorkspace (payload points into ws.rx.decoded).
    static DmtRxView demodulate_q12(const int16_t* samples_q12, size_t count,
                                    const uint8_t rx_bits_per_tone[kDmtNumTones],
                                    PhyWorkspace& ws,
                                    size_t max_sync_offset = SIZE_MAX);
    static DmtRxResult demodulate_q12(const int16_t* samples_q12, size_t count,
                                      const uint8_t rx_bits_per_tone[kDmtNumTones],
                                      size_t max_sync_offset = SIZE_MAX);

    // Estimate burst length in samples for a given payload length and bit-loading table.
    static size_t estimate_burst_samples(size_t payload_bytes,
                                         const uint8_t bits_per_tone[kDmtNumTones],
                                         bool use_bitload);

    static bool is_data_tone(size_t k) {
        return k >= kDmtFirstTone && k <= kDmtLastTone &&
               k != kDmtPilotToneA && k != kDmtPilotToneB;
    }
};

// Incremental / streaming DMT receiver state so Core 1 can overlap symbol FFT,
// equalization, pilot tracking, and soft demapping with ongoing ADC DMA capture.
class DmtStreamRx {
public:
    enum class State : uint8_t { Idle, Data, Ready, Failed };

    void reset() { state_ = State::Idle; }
    State state() const { return state_; }
    bool active() const { return state_ == State::Data || state_ == State::Ready; }
    bool ready() const { return state_ == State::Ready; }
    bool failed() const { return state_ == State::Failed; }
    size_t expected_end_sample() const { return expected_end_; }
    size_t symbols_done() const { return sym_idx_; }
    size_t data_syms() const { return data_syms_; }

    // Try to lock sync, estimate channel, and decode the 2-symbol BPSK PHY header.
    // Returns true once transitioned to Data (or Failed if header/sync definitively failed).
    // Returns false if more samples are needed before deciding.
    bool begin(const int16_t* q12, size_t avail,
               const uint8_t rx_bits_per_tone[kDmtNumTones],
               size_t max_sync_offset);

    // Demodulate any newly arrived complete data symbols into ws.rx.soft_llrs.
    // Returns number of symbols processed this call.
    size_t step_symbols(const int16_t* q12, size_t avail, PhyWorkspace& ws, size_t max_syms = 4);

    // Descrambles LLRs, runs soft Viterbi FEC + CRC-16, and returns the decoded view.
    DmtRxView finalize(PhyWorkspace& ws);

private:
    State state_ = State::Idle;
    uint8_t fail_stage_ = 0;
    size_t d_sync_ = 0;
    size_t payload_len_ = 0;
    bool use_bitload_ = false;
    FecRate fec_rate_ = FecRate::R1_2;
    size_t total_frame_bytes_ = 0;
    size_t total_coded_bits_ = 0;
    size_t data_syms_ = 0;
    size_t sym_idx_ = 0;
    size_t llr_pos_ = 0;
    size_t expected_end_ = 0;
    bool use_pilot_b_ = false;
    uint8_t active_bits_[kDmtNumTones] = {};
    float snr_db_ = 0.0f;
    float attenuation_db_ = 0.0f;
    float preamble_noise_mv_ = 0.0f;
    float snr_per_tone_db_[kDmtNumTones] = {};
    uint8_t snr_per_tone_q2_[kDmtNumTones] = {};
    uint8_t spectrum_[kSpectrumBins] = {};
#if SPLDSL_USE_FPU_DSP
    float eq_re_[kDmtNumTones] = {};
    float eq_im_[kDmtNumTones] = {};
    float tone_llr_scale_[kDmtNumTones] = {};
    float filt_slope_rad_ = 0.0f;
    float slope0_ = 0.0f;
    float last_slope_ = 0.0f;
#else
    int32_t rx_gain_q8_ = 256;
    int32_t eq_re_q22_[kDmtNumTones] = {};
    int32_t eq_im_q22_[kDmtNumTones] = {};
    int32_t tone_llr_scale_[kDmtNumTones] = {};
    int32_t filt_slope_q19_ = 0;
    int32_t slope0_ = 0;
    int32_t last_slope_ = 0;
#endif
};

} // namespace spldsl
