#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/config.hpp"

namespace spldsl::g992 {

// ======================== ITU-T G.992.2 (G.lite Annex A) Constants ========================
constexpr uint32_t kDsSampleRateHz     = 1104000; // 256 * 4312.5 Hz exact
constexpr uint32_t kUsSampleRateHz     = 276000;  // 64  * 4312.5 Hz exact
constexpr float    kToneSpacingHz      = 4312.5f;
constexpr float    kSymbolRateHz       = 1104000.0f / 272.0f; // 4058.823529 sym/s

// Downstream DMT (ATU-C -> ATU-R)
constexpr size_t kDsFftN       = 256;
constexpr size_t kDsCp         = 16;   // 14.49275 us
constexpr size_t kDsSymLen     = kDsFftN + kDsCp; // 272 samples
constexpr size_t kDsNumTones   = 128;  // Bins 0..127 (0 .. 547.6875 kHz)
constexpr size_t kDsFirstTone  = 32;   // 138.0000 kHz
constexpr size_t kDsLastTone   = 127;  // 547.6875 kHz
constexpr size_t kDsPilotTone  = 64;   // 276.0000 kHz (mandatory G.992.2 DS pilot)

// Upstream DMT (ATU-R -> ATU-C)
constexpr size_t kUsFftN       = 64;
constexpr size_t kUsCp         = 4;    // 14.49275 us
constexpr size_t kUsSymLen     = kUsFftN + kUsCp; // 68 samples
constexpr size_t kUsNumTones   = 32;   // Bins 0..31 (0 .. 133.6875 kHz)
constexpr size_t kUsFirstTone  = 7;    // 30.1875 kHz (above POTS voice band)
constexpr size_t kUsLastTone   = 31;   // 133.6875 kHz
constexpr size_t kUsPilotTone  = 16;   // 69.0000 kHz (upstream pilot/reference)

// The Pico pair uses a guard band to reduce local leakage and interpolation images.
constexpr size_t kRx414UsLastTone = 17;
constexpr size_t kRx414DsFirstTone = 37;
constexpr uint32_t kRx414SampleRateHz = 414000;
constexpr size_t   kRx414FftN         = 96;
constexpr size_t   kRx414Cp           = 6;
constexpr size_t   kRx414SymLen       = kRx414FftN + kRx414Cp; // 102 samples = 246.3768 us exact!
constexpr size_t   kRx414NumTones     = kRx414FftN / 2;        // 48 bins (0..47)
constexpr size_t   kRx414DsLastTone   = 47;                    // 202.6875 kHz

// Superframe structure (17.000 ms exact)
constexpr size_t kSuperframeDataSyms  = 68;
constexpr size_t kSuperframeTotalSyms = 69; // 68 data + 1 sync symbol

// Maximum QAM bits per tone supported (ITU-T G.992.2 allows 2..8 bits/tone).
constexpr uint8_t kMinToneBits = 2;
constexpr uint8_t kMaxToneBits = 8;

// Fine gain nominal value (Q1.11 unsigned 12-bit: 0x0800 = 1.0).
constexpr uint16_t kNominalGainQ11 = 2048;

struct ComplexF {
    float re;
    float im;
};

// ======================== Real-Valued FFT / IFFT (64-pt & 256-pt) ========================
// Real IFFT: takes Hermitian-symmetric half-spectrum `tones[0..N/2-1]` (tones[0].re = DC,
// tones[0].im = Nyquist) and produces `N` real time-domain samples in `out_q15` (with optional CP).
void real_ifft_256(const ComplexF tones[kDsNumTones], int16_t out_time[kDsFftN], float scale = 1.0f);
void real_fft_256(const int16_t in_time[kDsFftN], ComplexF tones[kDsNumTones]);

void real_ifft_64(const ComplexF tones[kUsNumTones], int16_t out_time[kUsFftN], float scale = 1.0f);
void real_fft_64(const int16_t in_time[kUsFftN], ComplexF tones[kUsNumTones]);
void real_fft_96(const int16_t in_time[kRx414FftN], ComplexF tones[kRx414NumTones],
                 size_t first = 0, size_t last = kRx414NumTones - 1);

// ======================== ITU-T G.992.2 PRBS & Scramblers ========================
// 9-bit initialization PRBS: d_n = d_{n-4} XOR d_{n-9}, initialized to all 1s (period 511).
class InitPrbs9 {
public:
    void reset() { reg_ = 0x1FFu; }
    uint8_t next_bit();
    // Returns 4-QAM constellation point (+/-1, +/-1) from two consecutive PRBS bits.
    ComplexF next_4qam();

private:
    uint16_t reg_ = 0x1FFu;
};

// 23-bit Showtime frame scrambler / descrambler: y_n = x_n XOR y_{n-18} XOR y_{n-23}.
class ShowtimeScrambler23 {
public:
    void reset() { reg_ = 0x7FFFFFu; }
    uint8_t scramble_bit(uint8_t in_bit);
    uint8_t descramble_bit(uint8_t in_bit);
    void scramble_bytes(uint8_t* data, size_t len);
    void descramble_bytes(uint8_t* data, size_t len);

private:
    uint32_t reg_ = 0x7FFFFFu;
};

// ======================== ITU-T G.992.2 QAM Constellation (2..8 bits) ========================
// Maps `bits` (2..8 bits, LSB first) to a normalized QAM constellation point (unit average energy = 1.0).
ComplexF qam_encode(uint8_t num_bits, uint16_t bits);
// Hard-decision QAM demapper (input is FEQ-equalized point at unit average energy = 1.0).
uint16_t qam_decode(uint8_t num_bits, ComplexF pt, float* out_err_sq = nullptr);

// ======================== ITU-T G.992.2 Reed-Solomon FEC (GF(2^8), 0x11D) ========================
class ReedSolomon {
public:
    static constexpr size_t kMaxParity = 16;
    static constexpr size_t kMaxCodeword = 255;

    // Encode `k` data bytes into `k + r` codeword bytes (`r` in {0, 2, 4, 8, 16}).
    static bool encode(const uint8_t* data, size_t k, size_t r, uint8_t* out_codeword);

    // Decode `n = k + r` codeword bytes in-place. Returns number of corrected byte errors,
    // or -1 if uncorrectable.
    static int decode(uint8_t* codeword, size_t n, size_t r);
};

// ======================== Superframe CRC-8 (x^8 + x^2 + x + 1) ========================
uint8_t crc8_g992(const uint8_t* data, size_t len, uint8_t init = 0x00);

// ======================== ATM Transmission Convergence (TC) Sublayer ========================
constexpr size_t kAtmCellBytes    = 53;
constexpr size_t kAtmHeaderBytes  = 5;
constexpr size_t kAtmPayloadBytes = 48;

// Standard Pico-to-Pico management/user PVC over G.992.2 ATM TC (VPI=0, VCI=35).
constexpr uint8_t  kUserVpi = 0;
constexpr uint16_t kUserVci = 35;

// Compute ATM HEC byte (CRC-8 x^8 + x^2 + x + 1 over 4 header bytes XOR 0x55 coset).
uint8_t atm_hec(const uint8_t hdr4[4]);

// Build a 53-byte ATM idle cell (header 00 00 00 01 52, payload 0x6A).
void atm_make_idle_cell(uint8_t out_cell[kAtmCellBytes]);

// Build a 53-byte ATM user cell for (vpi, vci, pti, clp) with 48-byte payload.
void atm_make_cell(uint8_t vpi, uint16_t vci, uint8_t pti, bool clp,
                   const uint8_t payload[kAtmPayloadBytes], uint8_t out_cell[kAtmCellBytes]);

// Check whether a 53-byte cell is an ATM idle/unassigned cell.
bool atm_is_idle_cell(const uint8_t cell[kAtmCellBytes]);

// Extract VPI and VCI from a 5-byte ATM header.
void atm_parse_header(const uint8_t hdr[kAtmHeaderBytes], uint8_t& out_vpi, uint16_t& out_vci, uint8_t& out_pti);

// Self-synchronizing ATM payload scrambler/descrambler (x^43 + 1).
class AtmScrambler43 {
public:
    void reset() { reg_ = 0; }
    void scramble(uint8_t* payload, size_t len);
    void descramble(uint8_t* payload, size_t len);

private:
    uint64_t reg_ = 0;
};

// ITU-T I.432.1 ATM Cell Delineation (HUNT -> PRESYNC -> SYNC).
class AtmCellDelineator {
public:
    enum class State : uint8_t { Hunt = 0, PreSync = 1, Sync = 2 };

    void reset();
    // Feed one byte from the G.992.2 bearer stream. Returns true when a valid 53-byte cell is output
    // (payload already descrambled).
    bool push_byte(uint8_t byte, uint8_t out_cell[kAtmCellBytes]);

    State state() const { return state_; }
    uint32_t valid_cells() const { return valid_cells_; }
    uint32_t idle_cells() const { return idle_cells_; }
    uint32_t hec_errors() const { return hec_errors_; }

private:
    State state_ = State::Hunt;
    uint8_t win_[kAtmCellBytes] = {};
    size_t pos_ = 0;
    uint8_t consec_good_ = 0;
    uint8_t consec_bad_ = 0;
    AtmScrambler43 descrambler_;
    uint32_t valid_cells_ = 0;
    uint32_t idle_cells_ = 0;
    uint32_t hec_errors_ = 0;
};

// ======================== Time-Domain Echo Canceller (TDEC) ========================
// Eight-tap NLMS echo canceller for the legacy receiver simulations.
class TimeEchoCanceller {
public:
    static constexpr size_t kTaps = 8;

    void reset();
    // Process a block of `count` RX samples at 276 kHz given the aligned local TX samples
    // `local_tx_276k[0..count-1]` (decimated by 4 for ATU-C 1.104 MHz TX, 1:1 for ATU-R 276 kHz TX).
    void process(const int16_t* local_tx_276k, int16_t* rx_inout, size_t count,
                 bool adapt, float mu = 0.25f);

    bool is_trained() const { return updates_ >= 64; }

private:
    int32_t w_q15_[kTaps] = {};
    int32_t hist_[kTaps] = {};
    uint32_t updates_ = 0;
};

} // namespace spldsl::g992
