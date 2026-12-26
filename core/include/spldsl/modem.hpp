#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"
#include "spldsl/dsp_utils.hpp"
#include "spldsl/hal.hpp"
#include "spldsl/mac_tdd.hpp"
#include "spldsl/phy_digital.hpp"
#include "spldsl/phy_dmt.hpp"

namespace spldsl {

// Top-level Mini-ADSL (TDD-DMT / OFDM) Modem tying together HAL, DMT PHY, TDD MAC, and BLE GATT.
class Modem {
public:
    using EthRxFn = void (*)(const uint8_t* frame, size_t len, void* user);

    Modem(ILineHal& line_hal, IBleHal& ble_hal, IClockHal& clock_hal, const ModemConfig& cfg = {});

    // Attach optional zero-alloc callback for decoded L2 Ethernet frames from the wire.
    void set_eth_rx_handler(EthRxFn fn, void* user = nullptr) {
        eth_rx_fn_ = fn;
        eth_rx_user_ = user;
    }

    // Enqueue one L2 Ethernet frame for fragmented transmission over the DSL link.
    bool enqueue_eth_tx(const uint8_t* frame, size_t len);
    bool eth_tx_busy() const { return mac_.eth_tx_busy(); }

    // Handle an incoming write to host TX from the host bridge.
    void on_ble_tx_write(const uint8_t* data, size_t len);

    // Periodic tick called from Core 1 real-time loop or desktop simulator.
    void tick();

    // Perform one explicit TX burst (returns number of Q15 baseband samples transmitted).
    size_t transmit_burst();

    // Process an ADC capture buffer from the wire (returns true if a valid frame was decoded).
    bool process_rx_adc(const uint16_t* adc_samples, size_t count);

    // Process a direct PIO digital wire buffer (returns true if a valid frame was decoded).
    bool process_rx_digital(const uint8_t* wire_bytes, size_t count);

    const StatsSnapshot& stats() const { return stats_; }
    uint32_t fail_stage_count(size_t stage) const { return (stage < 7) ? fail_stages_[stage] : 0; }
    uint32_t last_tx_dur_us() const { return last_tx_dur_us_; }
    uint32_t last_demod_us() const { return last_demod_us_; }
    const ModemConfig& config() const { return mac_.config(); }
    uint8_t active_snr_margin_db() const { return mac_.active_snr_margin_db(); }
    uint8_t active_max_mod_bits() const { return mac_.active_max_mod_bits(); }
    uint32_t active_tone_mask() const { return mac_.active_tone_mask(); }
    VoiceCodec active_voice_codec() const { return mac_.active_voice_codec(); }
    VoiceCodecPolicy active_voice_codec_policy() const { return mac_.active_voice_codec_policy(); }
    uint32_t voice_tx_frames_total() const { return mac_.voice_tx_frames_total(); }
    uint32_t voice_rx_frames_total() const { return mac_.voice_rx_frames_total(); }
    uint32_t voice_drops_total() const { return mac_.voice_drops_total(); }
    uint32_t eth_tx_frames_total() const { return mac_.eth_tx_frames_total(); }
    uint32_t eth_rx_frames_total() const { return mac_.eth_rx_frames_total(); }
    uint32_t eth_tx_bytes_total() const { return mac_.eth_tx_bytes_total(); }
    uint32_t eth_rx_bytes_total() const { return mac_.eth_rx_bytes_total(); }
    uint32_t eth_drops_total() const { return mac_.eth_drops_total(); }
    void set_config(const ModemConfig& cfg);
    void retrain();

private:
    void publish_stats_if_due(uint64_t now_us);
    void reset_line();
    void sync_stats_from_mac();

    ILineHal& line_hal_;
    IBleHal& ble_hal_;
    IClockHal& clock_hal_;
    EthRxFn eth_rx_fn_ = nullptr;
    void* eth_rx_user_ = nullptr;
    MacTdd mac_;
    DcBlocker dc_blocker_;
    StatsSnapshot stats_;

    std::array<uint16_t, kMaxBurstSamples> rx_adc_buf_ = {};
    std::array<int16_t, kMaxBurstSamples> rx_q12_buf_ = {};
    std::array<uint8_t, PhyDigital::kMaxWireBytes + 16> rx_dig_buf_ = {};
    PhyWorkspace phy_ws_{};
    uint8_t host_pkt_buf_[256] = {};
    uint64_t last_tx_us_ = 0;
    uint64_t next_master_tx_us_ = 0;
    uint64_t last_stats_us_ = 0;
    uint64_t last_waveform_us_ = 0;
    uint64_t slave_probe_switch_us_ = 0;
    bool slave_probe_digital_ = false;
    bool awaiting_reply_ = false;
    uint32_t fail_stages_[7] = {};
    uint32_t last_tx_dur_us_ = 0;
    uint32_t last_demod_us_ = 0;
    SpeedTestState last_reported_st_state_ = SpeedTestState::Idle;
};

} // namespace spldsl
