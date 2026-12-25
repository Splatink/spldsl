#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"

namespace spldsl {

enum class AudioProfile : uint8_t {
    All = 0,       // Handshake, SRA, alerts, pings, tests, manual commands
    Handshake = 1, // Link state transitions + manual commands
    Alerts = 2,    // Incoming messages, rings, test pass/fail + manual commands
    Off = 3,       // Muted (no automatic or manual tones)
};

// Non-blocking passive-piezo tone sequencer & EU/Greece (ETSI/OTE) modem audio synthesizer.
// Runs purely on Core 0 and invokes ToneOutputFn only when output frequency changes.
class ModemAudio {
public:
    using ToneOutputFn = void (*)(uint16_t freq_hz, void* user);

    static constexpr uint16_t kEuBaseToneHz = 425; // ETSI / Greece OTE standard 425 Hz

    ModemAudio() = default;

    void set_output(ToneOutputFn fn, void* user = nullptr) {
        tone_fn_ = fn;
        user_ = user;
        last_freq_hz_ = 0;
    }

    void set_profile(AudioProfile profile, uint64_t now_us);
    AudioProfile profile() const { return profile_; }
    static const char* profile_name(AudioProfile p);

    // Immediately silence output and stop queued sequence + live SNR monitor.
    void stop();

    // Advance sequencer / live SNR monitor; call periodically from Core 0 loop.
    void tick(uint64_t now_us);

    // --- Direct / Manual CLI Audio ---
    void play_tone(uint16_t freq_hz, uint16_t duration_ms, uint64_t now_us);
    void play_dial_sequence(const char* digits, bool with_answer_handshake, uint64_t now_us);
    bool play_named(const char* name, const StatsSnapshot* stats, bool has_stats, uint64_t now_us);
    void play_morse(const char* text, uint64_t now_us);
    void play_spectrum_sweep(const StatsSnapshot& stats, uint64_t now_us);
    void play_ring(uint64_t now_us);
    void play_boot_chime(uint64_t now_us);

    // --- Live SNR "Cable Finder" Audio Monitor ---
    void set_snr_monitor(bool enable, uint64_t now_us);
    bool snr_monitor_active() const { return snr_monitor_; }
    void update_live_stats(const StatsSnapshot& snap, uint64_t now_us);

    // --- Automatic Event Hooks (respect AudioProfile) ---
    void on_link_state_change(LinkState prev, LinkState next, uint64_t now_us);
    void on_sra_rate_change(uint32_t prev_bps, uint32_t next_bps, uint64_t now_us);
    void on_message_rx(uint64_t now_us);
    void on_ping_tx(uint64_t now_us);
    void on_ping_rx(uint64_t now_us);
    void on_ping_timeout(uint64_t now_us);
    void on_test_result(bool pass, uint64_t now_us);
    void on_config_saved(uint64_t now_us);

    // --- Inspection ---
    bool is_playing() const { return active_ || q_count_ > 0 || snr_monitor_; }
    uint16_t current_freq_hz() const { return last_freq_hz_; }
    size_t queued_steps() const { return q_count_; }

private:
    struct Step {
        uint16_t freq_a = 0;      // Primary frequency in Hz (0 = silence)
        uint16_t freq_b = 0;      // Secondary frequency in Hz for dual-tone/warble (0 = single)
        uint16_t duration_ms = 0; // Total step duration
        uint16_t alt_ms = 0;      // Alternation period in ms when freq_b > 0
    };

    static constexpr size_t kQueueCap = 128;

    void clear_queue();
    bool push_step(uint16_t freq_a, uint16_t duration_ms, uint16_t freq_b = 0, uint16_t alt_ms = 0);
    void start_if_idle(uint64_t now_us);
    void emit_freq(uint16_t freq_hz);
    void queue_dtmf_string(const char* digits);
    void queue_eu_ringback(uint8_t cycles);
    void queue_eu_busy(uint8_t cycles);
    void queue_eu_congestion(uint8_t cycles);
    void queue_eu_sit();
    void queue_answer_and_training();
    void queue_showtime_chime();
    void queue_ring_burst(uint8_t cycles);

    bool allow_handshake() const {
        return profile_ == AudioProfile::All || profile_ == AudioProfile::Handshake;
    }
    bool allow_alerts() const {
        return profile_ == AudioProfile::All || profile_ == AudioProfile::Alerts;
    }

    ToneOutputFn tone_fn_ = nullptr;
    void* user_ = nullptr;
    AudioProfile profile_ = AudioProfile::All;

    Step queue_[kQueueCap] = {};
    size_t q_head_ = 0;
    size_t q_tail_ = 0;
    size_t q_count_ = 0;

    bool active_ = false;
    Step current_ = {};
    uint64_t step_start_us_ = 0;
    uint16_t last_freq_hz_ = 0;

    // Live SNR monitor state
    bool snr_monitor_ = false;
    bool snr_has_stats_ = false;
    LinkState snr_link_state_ = LinkState::Idle;
    float snr_db_ = 0.0f;
    uint32_t last_crc_errors_ = 0;
    uint64_t crc_tick_until_us_ = 0;
    uint64_t last_sra_blip_us_ = 0;
};

} // namespace spldsl
