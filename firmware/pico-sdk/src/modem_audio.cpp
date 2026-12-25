#include "modem_audio.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>

namespace spldsl {

namespace {

bool dtmf_freqs(char ch, uint16_t& row_hz, uint16_t& col_hz) {
    char c = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    switch (c) {
        case '1': row_hz = 697; col_hz = 1209; return true;
        case '2': row_hz = 697; col_hz = 1336; return true;
        case '3': row_hz = 697; col_hz = 1477; return true;
        case 'A': row_hz = 697; col_hz = 1633; return true;
        case '4': row_hz = 770; col_hz = 1209; return true;
        case '5': row_hz = 770; col_hz = 1336; return true;
        case '6': row_hz = 770; col_hz = 1477; return true;
        case 'B': row_hz = 770; col_hz = 1633; return true;
        case '7': row_hz = 852; col_hz = 1209; return true;
        case '8': row_hz = 852; col_hz = 1336; return true;
        case '9': row_hz = 852; col_hz = 1477; return true;
        case 'C': row_hz = 852; col_hz = 1633; return true;
        case '*': row_hz = 941; col_hz = 1209; return true;
        case '0': row_hz = 941; col_hz = 1336; return true;
        case '#': row_hz = 941; col_hz = 1477; return true;
        case 'D': row_hz = 941; col_hz = 1633; return true;
        default: return false;
    }
}

const char* morse_pattern(char ch) {
    char c = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    switch (c) {
        case 'A': return ".-";
        case 'B': return "-...";
        case 'C': return "-.-.";
        case 'D': return "-..";
        case 'E': return ".";
        case 'F': return "..-.";
        case 'G': return "--.";
        case 'H': return "....";
        case 'I': return "..";
        case 'J': return ".---";
        case 'K': return "-.-";
        case 'L': return ".-..";
        case 'M': return "--";
        case 'N': return "-.";
        case 'O': return "---";
        case 'P': return ".--.";
        case 'Q': return "--.-";
        case 'R': return ".-.";
        case 'S': return "...";
        case 'T': return "-";
        case 'U': return "..-";
        case 'V': return "...-";
        case 'W': return ".--";
        case 'X': return "-..-";
        case 'Y': return "-.--";
        case 'Z': return "--..";
        case '0': return "-----";
        case '1': return ".----";
        case '2': return "..---";
        case '3': return "...--";
        case '4': return "....-";
        case '5': return ".....";
        case '6': return "-....";
        case '7': return "--...";
        case '8': return "---..";
        case '9': return "----.";
        default: return nullptr;
    }
}

bool iequals(const char* a, const char* b) {
    if (!a || !b) return false;
    while (*a && *b) {
        if (std::tolower(static_cast<unsigned char>(*a)) !=
            std::tolower(static_cast<unsigned char>(*b))) {
            return false;
        }
        ++a;
        ++b;
    }
    return *a == '\0' && *b == '\0';
}

} // namespace

const char* ModemAudio::profile_name(AudioProfile p) {
    switch (p) {
        case AudioProfile::All:       return "all";
        case AudioProfile::Handshake: return "handshake";
        case AudioProfile::Alerts:    return "alerts";
        case AudioProfile::Off:       return "off";
    }
    return "all";
}

void ModemAudio::set_profile(AudioProfile profile, uint64_t /*now_us*/) {
    profile_ = profile;
    if (profile_ == AudioProfile::Off) {
        stop();
    }
}

void ModemAudio::stop() {
    clear_queue();
    active_ = false;
    snr_monitor_ = false;
    emit_freq(0);
}

void ModemAudio::clear_queue() {
    q_head_ = 0;
    q_tail_ = 0;
    q_count_ = 0;
}

bool ModemAudio::push_step(uint16_t freq_a, uint16_t duration_ms, uint16_t freq_b, uint16_t alt_ms) {
    if (q_count_ >= kQueueCap || duration_ms == 0) return false;
    queue_[q_head_] = Step{freq_a, freq_b, duration_ms, alt_ms};
    q_head_ = (q_head_ + 1) % kQueueCap;
    ++q_count_;
    return true;
}

void ModemAudio::start_if_idle(uint64_t now_us) {
    if (active_ || q_count_ == 0) return;
    current_ = queue_[q_tail_];
    q_tail_ = (q_tail_ + 1) % kQueueCap;
    --q_count_;
    active_ = true;
    step_start_us_ = now_us;
    emit_freq(current_.freq_a);
}

void ModemAudio::emit_freq(uint16_t freq_hz) {
    if (freq_hz == last_freq_hz_) return;
    last_freq_hz_ = freq_hz;
    if (tone_fn_) {
        tone_fn_(freq_hz, user_);
    }
}

void ModemAudio::tick(uint64_t now_us) {
    if (profile_ == AudioProfile::Off) {
        emit_freq(0);
        return;
    }

    if (active_) {
        uint64_t dur_us = static_cast<uint64_t>(current_.duration_ms) * 1000ULL;
        if (now_us >= step_start_us_ + dur_us) {
            if (q_count_ > 0) {
                current_ = queue_[q_tail_];
                q_tail_ = (q_tail_ + 1) % kQueueCap;
                --q_count_;
                step_start_us_ = now_us;
                emit_freq(current_.freq_a);
            } else {
                active_ = false;
                if (!snr_monitor_) {
                    emit_freq(0);
                }
            }
        } else if (current_.freq_b > 0 && current_.alt_ms > 0) {
            uint64_t elapsed_ms = (now_us - step_start_us_) / 1000ULL;
            bool second = ((elapsed_ms / current_.alt_ms) & 1ULL) != 0;
            emit_freq(second ? current_.freq_b : current_.freq_a);
        } else {
            emit_freq(current_.freq_a);
        }
        return;
    }

    if (q_count_ > 0) {
        start_if_idle(now_us);
        return;
    }

    // Live SNR "Cable Finder" mode runs when no higher-priority sequence is playing.
    if (snr_monitor_) {
        if (now_us < crc_tick_until_us_) {
            emit_freq(180); // Low harsh tick on CRC error
            return;
        }
        if (!snr_has_stats_ || snr_link_state_ != LinkState::Showtime) {
            // Slow 425 Hz pulse while offline/training so user knows monitor is active
            bool on = ((now_us / 500000ULL) & 1ULL) == 0;
            emit_freq(on ? kEuBaseToneHz : 0);
            return;
        }
        // Map 0..32 dB SNR smoothly to 300..2200 Hz, gently pulsing (120 ms on / 80 ms off)
        uint64_t phase_ms = (now_us / 1000ULL) % 200ULL;
        if (phase_ms < 120ULL) {
            float clamped = std::clamp(snr_db_, 0.0f, 32.0f);
            uint16_t hz = static_cast<uint16_t>(300.0f + (clamped / 32.0f) * 1900.0f);
            emit_freq(hz);
        } else {
            emit_freq(0);
        }
        return;
    }

    emit_freq(0);
}

void ModemAudio::queue_dtmf_string(const char* digits) {
    if (!digits) return;
    for (const char* p = digits; *p; ++p) {
        if (*p == ',') {
            push_step(0, 500);
            continue;
        }
        uint16_t r = 0, c = 0;
        if (dtmf_freqs(*p, r, c)) {
            // Fast 8 ms TDM alternation on a single passive piezo approximates dual-tone DTMF
            push_step(r, 90, c, 8);
            push_step(0, 55);
        }
    }
}

void ModemAudio::queue_eu_ringback(uint8_t cycles) {
    // ETSI / Greece OTE ringback: 425 Hz, 1.0 s ON / 4.0 s OFF (shortened final gap)
    for (uint8_t i = 0; i < cycles; ++i) {
        push_step(kEuBaseToneHz, 1000);
        push_step(0, (i + 1 < cycles) ? 2000 : 400);
    }
}

void ModemAudio::queue_eu_busy(uint8_t cycles) {
    // Greece OTE busy tone: 425 Hz, 300 ms ON / 300 ms OFF
    for (uint8_t i = 0; i < cycles; ++i) {
        push_step(kEuBaseToneHz, 300);
        push_step(0, 300);
    }
}

void ModemAudio::queue_eu_congestion(uint8_t cycles) {
    // Greece OTE congestion / reorder: 425 Hz, 200 ms ON / 200 ms OFF
    for (uint8_t i = 0; i < cycles; ++i) {
        push_step(kEuBaseToneHz, 200);
        push_step(0, 200);
    }
}

void ModemAudio::queue_eu_sit() {
    // ITU-T / ETSI Special Information Tone: 950 -> 1400 -> 1800 Hz (330 ms each)
    push_step(950, 330);
    push_step(1400, 330);
    push_step(1800, 330);
    push_step(0, 150);
}

void ModemAudio::queue_answer_and_training() {
    // ITU-T V.25/V.8 2100 Hz answer tone with brief phase-reversal clicks
    push_step(2100, 440);
    push_step(0, 12);
    push_step(2100, 440);
    push_step(0, 12);
    push_step(2100, 320);
    push_step(0, 60);
    // Classic modem training negotiation chirps & DMT/FSK-like warble
    push_step(1200, 140, 2400, 14);
    push_step(1650, 140, 1850, 12);
    push_step(980,  160, 2225, 10);
    push_step(1400, 120, 2800, 8);
    push_step(1800, 140, 1100, 7);
    push_step(2400, 120, 1500, 6);
    push_step(0, 80);
}

void ModemAudio::queue_showtime_chime() {
    // Crisp ascending C6-E6-G6 Showtime connected chime
    push_step(1047, 70);
    push_step(1319, 70);
    push_step(1568, 140);
}

void ModemAudio::queue_ring_burst(uint8_t cycles) {
    // Classic EU/Greece telephone ringer warble (425/500 Hz at 25 Hz)
    for (uint8_t i = 0; i < cycles; ++i) {
        push_step(425, 1000, 500, 20);
        if (i + 1 < cycles) {
            push_step(0, 1000);
        }
    }
}

void ModemAudio::play_tone(uint16_t freq_hz, uint16_t duration_ms, uint64_t now_us) {
    if (profile_ == AudioProfile::Off) return;
    clear_queue();
    active_ = false;
    push_step(freq_hz, duration_ms);
    start_if_idle(now_us);
}

void ModemAudio::play_dial_sequence(const char* digits, bool with_answer_handshake, uint64_t now_us) {
    if (profile_ == AudioProfile::Off) return;
    clear_queue();
    active_ = false;
    // 1. EU/Greece 425 Hz continuous dial tone
    push_step(kEuBaseToneHz, 700);
    push_step(0, 120);
    // 2. DTMF digits (default classic Greek OTE ISP-style number if empty)
    const char* num = (digits && digits[0]) ? digits : "0896240000";
    queue_dtmf_string(num);
    push_step(0, 250);
    // 3. EU/Greece 425 Hz ringback
    queue_eu_ringback(with_answer_handshake ? 1 : 2);
    // 4. Optional full modem answer + training + Showtime chime
    if (with_answer_handshake) {
        queue_answer_and_training();
        queue_showtime_chime();
    }
    start_if_idle(now_us);
}

void ModemAudio::play_spectrum_sweep(const StatsSnapshot& stats, uint64_t now_us) {
    if (profile_ == AudioProfile::Off) return;
    clear_queue();
    active_ = false;
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        if (k == kDmtPilotToneA || k == kDmtPilotToneB) {
            push_step(1760, 25);
            push_step(0, 20);
            continue;
        }
        uint8_t bits = stats.bits_per_tone[k];
        uint16_t hz = 0;
        switch (bits) {
            case 1: hz = 440; break;  // BPSK
            case 2: hz = 660; break;  // QPSK
            case 4: hz = 880; break;  // 16-QAM
            case 6: hz = 1320; break; // 64-QAM
            default: hz = 0; break;   // Off / notched
        }
        if (hz > 0) {
            // Slight upward pitch tilt across carrier index so sweep feels spatial
            uint16_t tilted = static_cast<uint16_t>(hz + (k - kDmtFirstTone) * 14u);
            push_step(tilted, 45);
            push_step(0, 15);
        } else {
            push_step(140, 18); // Quiet low tick for inactive/notched tone
            push_step(0, 42);
        }
    }
    start_if_idle(now_us);
}

void ModemAudio::play_ring(uint64_t now_us) {
    if (profile_ == AudioProfile::Off) return;
    clear_queue();
    active_ = false;
    queue_ring_burst(2);
    start_if_idle(now_us);
}

void ModemAudio::play_boot_chime(uint64_t now_us) {
    if (profile_ == AudioProfile::Off) return;
    clear_queue();
    active_ = false;
    push_step(kEuBaseToneHz, 60);
    push_step(850, 60);
    push_step(1275, 100);
    start_if_idle(now_us);
}

void ModemAudio::play_morse(const char* text, uint64_t now_us) {
    if (profile_ == AudioProfile::Off || !text || !text[0]) return;
    clear_queue();
    active_ = false;
    constexpr uint16_t kMorseHz = 650;
    constexpr uint16_t kDotMs = 75;
    for (const char* p = text; *p; ++p) {
        if (*p == ' ') {
            push_step(0, kDotMs * 4);
            continue;
        }
        const char* pat = morse_pattern(*p);
        if (!pat) continue;
        for (const char* s = pat; *s; ++s) {
            if (!push_step(kMorseHz, (*s == '-') ? (kDotMs * 3) : kDotMs)) break;
            if (!push_step(0, kDotMs)) break;
        }
        push_step(0, kDotMs * 2);
    }
    start_if_idle(now_us);
}

bool ModemAudio::play_named(const char* name, const StatsSnapshot* stats, bool has_stats, uint64_t now_us) {
    if (!name || !name[0]) return false;
    if (profile_ == AudioProfile::Off) return true;

    if (iequals(name, "dialup")) {
        play_dial_sequence("0896240000", true, now_us);
        return true;
    }
    if (iequals(name, "dialtone")) {
        clear_queue();
        active_ = false;
        push_step(kEuBaseToneHz, 2000);
        start_if_idle(now_us);
        return true;
    }
    if (iequals(name, "ringback")) {
        clear_queue();
        active_ = false;
        queue_eu_ringback(2);
        start_if_idle(now_us);
        return true;
    }
    if (iequals(name, "busy")) {
        clear_queue();
        active_ = false;
        queue_eu_busy(4);
        start_if_idle(now_us);
        return true;
    }
    if (iequals(name, "congestion")) {
        clear_queue();
        active_ = false;
        queue_eu_congestion(5);
        start_if_idle(now_us);
        return true;
    }
    if (iequals(name, "sit")) {
        clear_queue();
        active_ = false;
        queue_eu_sit();
        start_if_idle(now_us);
        return true;
    }
    if (iequals(name, "ring")) {
        play_ring(now_us);
        return true;
    }
    if (iequals(name, "boot")) {
        play_boot_chime(now_us);
        return true;
    }
    if (iequals(name, "spectrum")) {
        if (stats && has_stats) {
            play_spectrum_sweep(*stats, now_us);
        } else {
            StatsSnapshot empty{};
            play_spectrum_sweep(empty, now_us);
        }
        return true;
    }
    if (iequals(name, "sirtaki")) {
        // Cheerful Greek bouzouki-inspired Zorba/Sirtaki phrase
        clear_queue();
        active_ = false;
        static constexpr uint16_t kNotes[][2] = {
            {330, 140}, {349, 140}, {392, 140}, {440, 220}, {392, 140}, {349, 140},
            {330, 260}, {0, 70},
            {330, 120}, {349, 120}, {392, 120}, {440, 180}, {494, 180}, {440, 140}, {392, 140},
            {349, 220}, {330, 120}, {294, 120}, {330, 320},
        };
        for (const auto& n : kNotes) {
            push_step(n[0], n[1]);
            if (n[0] > 0) push_step(0, 25);
        }
        start_if_idle(now_us);
        return true;
    }
    return false;
}

void ModemAudio::set_snr_monitor(bool enable, uint64_t now_us) {
    if (enable && profile_ == AudioProfile::Off) return;
    snr_monitor_ = enable;
    if (!enable && !active_) {
        emit_freq(0);
    } else if (enable) {
        tick(now_us);
    }
}

void ModemAudio::update_live_stats(const StatsSnapshot& snap, uint64_t now_us) {
    if (snr_has_stats_ && snap.crc_errors_total > last_crc_errors_ && snr_monitor_) {
        crc_tick_until_us_ = now_us + 70000ULL;
    }
    last_crc_errors_ = snap.crc_errors_total;
    snr_link_state_ = snap.link_state;
    snr_db_ = snap.snr_db;
    snr_has_stats_ = true;
}

void ModemAudio::on_link_state_change(LinkState prev, LinkState next, uint64_t now_us) {
    if (!allow_handshake()) return;
    if (prev == next) return;

    clear_queue();
    active_ = false;
    switch (next) {
        case LinkState::Dialing:
            // EU/Greece 425 Hz dial tone pulse
            push_step(kEuBaseToneHz, 350);
            break;
        case LinkState::Training:
            // Brief 2100 Hz V.25 answer tone + training chirp
            push_step(2100, 180);
            push_step(0, 15);
            push_step(1200, 120, 2400, 12);
            push_step(1650, 120, 980, 10);
            break;
        case LinkState::Showtime:
            queue_showtime_chime();
            break;
        case LinkState::Idle:
            if (prev == LinkState::Showtime) {
                // Carrier lost: Greece congestion pulses
                queue_eu_congestion(3);
            } else if (prev == LinkState::Training || prev == LinkState::Dialing) {
                // Failed to connect: brief EU busy tone
                queue_eu_busy(2);
            }
            break;
    }
    start_if_idle(now_us);
}

void ModemAudio::on_sra_rate_change(uint32_t prev_bps, uint32_t next_bps, uint64_t now_us) {
    if (profile_ != AudioProfile::All) return;
    if (active_ || snr_monitor_) return;
    if (now_us < last_sra_blip_us_ + 1500000ULL) return;
    last_sra_blip_us_ = now_us;

    if (next_bps > prev_bps) {
        push_step(1175, 35);
        push_step(1568, 55);
    } else if (next_bps < prev_bps) {
        push_step(1175, 35);
        push_step(880, 55);
    }
    start_if_idle(now_us);
}

void ModemAudio::on_message_rx(uint64_t now_us) {
    if (!allow_alerts()) return;
    if (active_) return;
    push_step(880, 55);
    push_step(0, 30);
    push_step(1319, 85);
    start_if_idle(now_us);
}

void ModemAudio::on_ping_tx(uint64_t now_us) {
    if (profile_ != AudioProfile::All) return;
    if (active_ || snr_monitor_) return;
    push_step(1400, 25);
    start_if_idle(now_us);
}

void ModemAudio::on_ping_rx(uint64_t now_us) {
    if (profile_ != AudioProfile::All) return;
    if (active_ || snr_monitor_) return;
    push_step(950, 35);
    start_if_idle(now_us);
}

void ModemAudio::on_ping_timeout(uint64_t now_us) {
    if (profile_ != AudioProfile::All) return;
    if (active_ || snr_monitor_) return;
    push_step(kEuBaseToneHz, 90);
    start_if_idle(now_us);
}

void ModemAudio::on_test_result(bool pass, uint64_t now_us) {
    if (!allow_alerts()) return;
    clear_queue();
    active_ = false;
    if (pass) {
        push_step(880, 60);
        push_step(1175, 60);
        push_step(1760, 120);
    } else {
        queue_eu_sit();
    }
    start_if_idle(now_us);
}

void ModemAudio::on_config_saved(uint64_t now_us) {
    if (!allow_alerts()) return;
    if (active_) return;
    push_step(1047, 45);
    push_step(1568, 70);
    start_if_idle(now_us);
}

} // namespace spldsl
