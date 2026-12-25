#include "modem_audio.hpp"

namespace spldsl {

namespace {

// Deterministic pseudo-random frequency table for authentic ADSL/V.34 training screech.
constexpr uint16_t kTrainingFreqs[] = {
    1200, 2400, 1650, 980, 2225, 1400, 2800, 1850,
    1100, 2550, 1500, 2100, 1300, 2650, 1750, 920,
    2350, 1450, 2900, 1600, 1050, 2450, 1950, 1250,
};
constexpr size_t kNumTrainingFreqs = sizeof(kTrainingFreqs) / sizeof(kTrainingFreqs[0]);

} // namespace

void ModemAudio::stop() {
    mode_ = Mode::Silent;
    emit_freq(0);
}

void ModemAudio::emit_freq(uint16_t freq_hz) {
    if (freq_hz == last_freq_hz_) return;
    last_freq_hz_ = freq_hz;
    if (tone_fn_) {
        tone_fn_(freq_hz, user_);
    }
}

void ModemAudio::on_link_state_change(LinkState next, uint64_t now_us) {
    switch (next) {
        case LinkState::Dialing:
            mode_ = Mode::Dialing;
            mode_start_us_ = now_us;
            tick(now_us);
            break;
        case LinkState::Training:
            mode_ = Mode::Training;
            mode_start_us_ = now_us;
            tick(now_us);
            break;
        case LinkState::Showtime:
        case LinkState::Idle:
            // Go silent immediately once handshake finishes or link drops.
            stop();
            break;
    }
}

void ModemAudio::play_ote_ring(uint64_t now_us) {
    mode_ = Mode::OteRing;
    mode_start_us_ = now_us;
    tick(now_us);
}

void ModemAudio::tick(uint64_t now_us) {
    if (mode_ == Mode::Silent) {
        emit_freq(0);
        return;
    }

    uint64_t elapsed_ms = (now_us >= mode_start_us_) ? ((now_us - mode_start_us_) / 1000ULL) : 0;

    if (mode_ == Mode::Dialing) {
        // Real ITU-T E.180 Greece (OTE) dial tone: 425 Hz, 0.2s ON / 0.3s OFF / 0.7s ON / 0.8s OFF.
        uint64_t phase = elapsed_ms % 2000ULL;
        bool on = (phase < 200ULL) || (phase >= 500ULL && phase < 1200ULL);
        emit_freq(on ? kOteBaseToneHz : 0);
        return;
    }

    if (mode_ == Mode::Training) {
        // Authentic DSL/modem handshake training sound while Training is active:
        // 0..900 ms: ITU-T V.25/V.8 2100 Hz answer tone with a brief 450 ms phase-reversal click.
        if (elapsed_ms < 440ULL) {
            emit_freq(2100);
        } else if (elapsed_ms < 455ULL) {
            emit_freq(0);
        } else if (elapsed_ms < 880ULL) {
            emit_freq(2100);
        } else if (elapsed_ms < 920ULL) {
            emit_freq(0);
        } else {
            // 920 ms+: rapid DMT/V.34-style channel-sounding warble (every 12 ms) until Showtime.
            uint64_t step = (elapsed_ms - 920ULL) / 12ULL;
            uint16_t base = kTrainingFreqs[step % kNumTrainingFreqs];
            // Slight frequency wobble on alternating 4 ms sub-ticks for gritty modem texture
            uint16_t sub = ((elapsed_ms / 4ULL) & 1ULL) ? static_cast<uint16_t>(base + 180u) : base;
            emit_freq(sub);
        }
        return;
    }

    if (mode_ == Mode::OteRing) {
        // Real Greece OTE / ETSI ringing tone: pure 425 Hz, 1.0 s ON / 4.0 s OFF (2 rings = 6 s, then silent).
        if (elapsed_ms >= 6000ULL) {
            stop();
            return;
        }
        uint64_t cycle_ms = elapsed_ms % 5000ULL;
        emit_freq(cycle_ms < 1000ULL ? kOteBaseToneHz : 0);
        return;
    }
}

} // namespace spldsl
