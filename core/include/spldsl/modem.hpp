#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"
#include "spldsl/dsp_utils.hpp"
#include "spldsl/hal.hpp"
#include "spldsl/mac_tdd.hpp"
#include "spldsl/phy_dmt.hpp"

namespace spldsl {

// Top-level SPLDSL (TDD-DMT / OFDM) Modem tying together HAL, DMT PHY, TDD MAC, and BLE GATT.
class Modem {
public:
    Modem(ILineHal& line_hal, IBleHal& ble_hal, IClockHal& clock_hal, const ModemConfig& cfg = {});

    // Handle an incoming write to host TX from the host bridge.
    void on_ble_tx_write(const uint8_t* data, size_t len);

    // Periodic tick called from Core 1 real-time loop or desktop simulator.
    void tick();

    // Perform one explicit TX burst (returns number of Q15 baseband samples transmitted).
    size_t transmit_burst();

    // Process an ADC capture buffer from the wire (returns true if a valid frame was decoded).
    bool process_rx_adc(const uint16_t* adc_samples, size_t count);

    const StatsSnapshot& stats() const { return stats_; }
    uint32_t fail_stage_count(size_t stage) const { return (stage < 7) ? fail_stages_[stage] : 0; }
    uint32_t last_tx_dur_us() const { return last_tx_dur_us_; }
    uint32_t last_demod_us() const { return last_demod_us_; }

    // Status LED inputs (see StatusLed): last failure code/seq, Showtime entry and data activity.
    uint8_t last_failure_code() const { return mac_.last_failure_code(); }
    uint32_t last_failure_seq() const { return mac_.last_failure_seq(); }
    uint64_t showtime_since_us() const { return mac_.showtime_since_us(); }
    uint64_t last_data_activity_us() const { return mac_.last_data_activity_us(); }
    const ModemConfig& config() const { return mac_.config(); }
    uint8_t active_snr_margin_db() const { return mac_.active_snr_margin_db(); }
    uint8_t active_max_mod_bits() const { return mac_.active_max_mod_bits(); }
    uint32_t active_tone_mask() const { return mac_.active_tone_mask(); }
    VoiceCodec active_voice_codec() const { return mac_.active_voice_codec(); }
    VoiceCodecPolicy active_voice_codec_policy() const { return mac_.active_voice_codec_policy(); }
    uint32_t voice_tx_frames_total() const { return mac_.voice_tx_frames_total(); }
    uint32_t voice_rx_frames_total() const { return mac_.voice_rx_frames_total(); }
    uint32_t voice_drops_total() const { return mac_.voice_drops_total(); }
    void set_config(const ModemConfig& cfg);
    void retrain();
    void set_raw_atm_callbacks(MacTdd::RawAtmRxCallback rx_cb, MacTdd::RawAtmTxCallback tx_cb, void* user = nullptr) {
        mac_.set_raw_atm_callbacks(rx_cb, tx_cb, user);
    }

private:
    void publish_stats_if_due(uint64_t now_us);
    void reset_line();
    void sync_stats_from_mac();

    ILineHal& line_hal_;
    IBleHal& ble_hal_;
    IClockHal& clock_hal_;
    MacTdd mac_;
    DcBlocker dc_blocker_;
    StatsSnapshot stats_;

    union RxBuffer {
        uint16_t adc[kMaxBurstSamples];
        int16_t q12[kMaxBurstSamples];
    };
    RxBuffer rx_buf_ = {};
    PhyWorkspace phy_ws_{};
    DmtStreamRx stream_rx_{};
    size_t stream_read_pos_ = 0;
    int32_t stream_dc_px_ = 2048;
    int32_t stream_dc_py_ = 0;
    bool stream_dc_init_ = false;
    uint8_t host_pkt_buf_[256] = {};
    uint64_t last_tx_us_ = 0;
    uint64_t next_master_tx_us_ = 0;
    uint64_t last_stats_us_ = 0;
    uint64_t last_waveform_us_ = 0;
    bool awaiting_reply_ = false;
    uint32_t fail_stages_[7] = {};
    uint32_t last_tx_dur_us_ = 0;
    uint32_t last_demod_us_ = 0;
    SpeedTestState last_reported_st_state_ = SpeedTestState::Idle;
    bool pending_ping_active_ = false;
    uint16_t pending_ping_seq_ = 0;
    uint8_t pending_ping_id_ = 0;
};

} // namespace spldsl
