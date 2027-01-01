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
constexpr size_t kNoPilotTone  = 0xFF; // G.992.2 has no upstream pilot tone

// 2x oversampled ATU-R upstream TX (552 kHz, 128-pt IFFT + 8-sample CP = 136 samples).
// Synthesizes the exact ITU-T G.992.2 Annex A upstream tones without the 276 kHz
// sampling image at 203..246 kHz that otherwise aliases into the 414 kHz DS RX band.
constexpr uint32_t kUs552SampleRateHz = 552000;
constexpr size_t   kUs552FftN         = 128;
constexpr size_t   kUs552Cp           = 8;
constexpr size_t   kUs552SymLen       = kUs552FftN + kUs552Cp; // 136 samples = 246.3768 us exact

// SPLDSL-peer-gated 414 kHz narrow-band tone plan (strictly gated on G.994.1 SPLDSL peer):
// - Upstream:   T7..T25  (19 tones, 30.19 .. 107.81 kHz)
// - Guard band: T26..T32 (includes bin 32 where DS pilot tone 64 aliases at 414 kHz)
// - Downstream: T33..T47 (15 tones, 142.31 .. 202.69 kHz)
constexpr size_t kRx414UsLastTone  = 25;
constexpr size_t kRx414DsFirstTone = 33;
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

// Fine gain nominal value (unsigned 12-bit Q3.9: binary point right of
// the third MSB, so 1.0 = 512 = 0x200).
constexpr uint16_t kNominalGainQ11 = 512;

struct ComplexF {
    float re;
    float im;
};

// Pre-initializes all SRAM twiddle, narrowband FFT/IFFT, GF(256), and odd-QAM tables at boot.
void init_phy_tables();

// ======================== Real-Valued FFT / IFFT (64-pt & 256-pt) ========================
// Real IFFT: takes Hermitian-symmetric half-spectrum `tones[0..N/2-1]` (tones[0].re = DC,
// tones[0].im = Nyquist) and produces `N` real time-domain samples in `out_q15` (with optional CP).
void real_ifft_256(const ComplexF tones[kDsNumTones], int16_t out_time[kDsFftN], float scale = 1.0f);
void real_ifft_256_narrow_ds(const ComplexF tones[kDsNumTones], int16_t out_time[kDsFftN], float scale = 1.0f);
void real_ifft_256_narrow_ds_q4(const int32_t tones_q4[kDsNumTones * 2], int16_t out_time[kDsFftN]);
void real_ifft_128(const ComplexF tones[64], int16_t out_time[128], float scale = 1.0f);
void real_ifft_128_narrow_us(const ComplexF tones[kUsNumTones], int16_t out_time[kUs552FftN], float scale = 1.0f);
// Fast integer-Q4 256-pt real IFFT for Annex A downstream Showtime (tones 0..31 silent).
// tones_q4[2*k], tones_q4[2*k+1] hold re, im pre-scaled by (scale / 256.0f) * 16.0f.
void real_ifft_256_q4_ds(const int32_t tones_q4[kDsNumTones * 2], int16_t out_time[kDsFftN]);
void real_fft_256(const int16_t in_time[kDsFftN], ComplexF tones[kDsNumTones]);

void real_ifft_64(const ComplexF tones[kUsNumTones], int16_t out_time[kUsFftN], float scale = 1.0f);
void real_ifft_64_narrow_us(const ComplexF tones[kUsNumTones], int16_t out_time[kUsFftN], float scale = 1.0f);
void real_fft_64(const int16_t in_time[kUsFftN], ComplexF tones[kUsNumTones]);
void real_fft_96(const int16_t in_time[kRx414FftN], ComplexF tones[kRx414NumTones],
                 size_t first = 0, size_t last = kRx414NumTones - 1,
                 size_t extra_tone = 0);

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

// ITU-T G.992.2 synchronization / training sequences.
// d1..d9/d1..d6 are ones; DS uses d_n=d_(n-4)^d_(n-9), US uses d_n=d_(n-5)^d_(n-6).
// The bit index is zero-based (index 0 is d1).
uint8_t g992_ds_prbs_bit(uint32_t index);
uint8_t g992_us_prbs_bit(uint32_t index);
// Tone pair maps (d_(2k+1), d_(2k+2)) to the Table 9 4-QAM point (+/-1, +/-1).
void g992_ds_sync_symbol(ComplexF out[kDsNumTones], bool invert, bool mask_inactive = false,
                         size_t first_tone = kDsFirstTone, size_t last_tone = kDsLastTone);
void g992_us_sync_symbol(ComplexF out[kUsNumTones], bool invert, bool mask_inactive = false,
                         size_t first_tone = kUsFirstTone, size_t last_tone = kUsLastTone);
void g992_ds_medley_symbol(ComplexF out[kDsNumTones], uint32_t symbol_index, bool mask_inactive = false,
                           size_t first_tone = kDsFirstTone, size_t last_tone = kDsLastTone);
void g992_us_medley_symbol(ComplexF out[kUsNumTones], uint32_t symbol_index, bool mask_inactive = false,
                           size_t first_tone = kUsFirstTone, size_t last_tone = kUsLastTone);
// Table 9 / Table 7 initialization 4-QAM mapping from two bits (b0 is first/LSB).
ComplexF g992_4qam_from_bits(uint8_t b0, uint8_t b1, bool invert = false);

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
uint16_t qam_decode(uint8_t num_bits, ComplexF pt, float* out_err_sq = nullptr, ComplexF* out_ref = nullptr);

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

// ======================== Superframe CRC-8 (x^8 + x^4 + x^3 + x^2 + 1) ========================
uint8_t crc8_g992(const uint8_t* data, size_t len, uint8_t init = 0x00);
// I.432 ATM HEC CRC-8 (x^8 + x^2 + x + 1), MSB-first over the 4 header octets.
uint8_t crc8_hec(const uint8_t* data, size_t len);
// G.992.2 initialization CRC-16 (D^16 + D^12 + D^5 + 1), no complement.
uint16_t crc16_g992_init(const uint8_t* data, size_t len);
uint16_t crc16_g992_init_bits(const uint8_t* bits, size_t num_bits);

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
    void reset() { hi_ = 0; lo_ = 0; }
    void scramble(uint8_t* payload, size_t len);
    void descramble(uint8_t* payload, size_t len);

private:
    uint32_t hi_ = 0; // bits 42..32 (11 bits)
    uint32_t lo_ = 0; // bits 31..0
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

// ======================== G.992.2 Convolutional Interleaver ========================
// Section 7.6 convolutional byte interleaver with optional dummy byte for even NFEC.
// A depth of 1 is a zero-delay pass-through. Supports arbitrary power-of-two depth.
class ConvolutionalInterleaver {
public:
    static constexpr size_t kMaxDepth = 16;
    static constexpr size_t kMaxCodeword = 255;

    void configure(size_t nfec, size_t depth);
    void reset();
    // Feed one complete RS codeword (nfec bytes) and return one interleaved byte.
    // The internal dummy byte (when nfec is even) is returned as a zero-length
    // skip; callers pop repeatedly until next_byte() returns true.
    void push_codeword(const uint8_t* codeword, size_t len);
    bool next_byte(uint8_t& out);

private:
    size_t nfec_ = 0;
    size_t depth_ = 1;
    size_t total_len_ = 0; // nfec or nfec+1 when dummy inserted
    uint8_t buf_[kMaxCodeword + 1] = {};
    size_t buf_len_ = 0;
    size_t read_pos_ = 0;
    // Per-byte-index delay line implemented as circular buffers sized (depth-1)*i+1.
    uint8_t delays_[kMaxDepth][kMaxCodeword + 1] = {};
    size_t delay_len_[kMaxDepth] = {};
    size_t delay_pos_[kMaxDepth] = {};
    size_t write_idx_ = 0;
    bool dummy_pending_ = false;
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
    int32_t weight_q15(size_t i) const { return i < kTaps ? w_q15_[i] : 0; }

private:
    int32_t w_q15_[kTaps] = {};
    int32_t hist_[kTaps] = {};
    uint32_t updates_ = 0;
};

} // namespace spldsl::g992
