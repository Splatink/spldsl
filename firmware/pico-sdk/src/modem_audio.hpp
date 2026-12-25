#pragma once

#include <cstddef>
#include <cstdint>
#include "spldsl/config.hpp"

namespace spldsl {

// Non-blocking passive-piezo tone driver for Master GPIO14.
// Plays only two real hardware/protocol events:
//   1. Real DSL handshake audio while the link is in Dialing or Training (silent in Showtime/Idle).
//   2. Real Greek OTE telephone ring cadence when phoned by the Slave via `dial`.
class ModemAudio {
public:
    using ToneOutputFn = void (*)(uint16_t freq_hz, void* user);

    static constexpr uint16_t kOteBaseToneHz = 425; // ETSI / Greece OTE 425 Hz

    ModemAudio() = default;

    void set_output(ToneOutputFn fn, void* user = nullptr) {
        tone_fn_ = fn;
        user_ = user;
        last_freq_hz_ = 0;
    }

    // Immediately silence output and clear active sound.
    void stop();

    // Advance active handshake or OTE ring sound; call periodically from Core 0 loop.
    void tick(uint64_t now_us);

    // Driven by real Core 1 link state transitions.
    // Sound plays during Dialing/Training and goes silent on Showtime or Idle.
    void on_link_state_change(LinkState next, uint64_t now_us);

    // Triggered on Master when the Slave phones it over the copper line (`dial`).
    void play_ote_ring(uint64_t now_us);

    // Inspection
    bool is_playing() const { return mode_ != Mode::Silent; }
    uint16_t current_freq_hz() const { return last_freq_hz_; }

private:
    enum class Mode : uint8_t {
        Silent = 0,
        Dialing = 1,
        Training = 2,
        OteRing = 3,
    };

    void emit_freq(uint16_t freq_hz);

    ToneOutputFn tone_fn_ = nullptr;
    void* user_ = nullptr;
    Mode mode_ = Mode::Silent;
    uint64_t mode_start_us_ = 0;
    uint16_t last_freq_hz_ = 0;
};

} // namespace spldsl
