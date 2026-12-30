// Status LED pattern tests: live-state patterns, failure codes, repeat/clear timing
// (StatusLed engine) and failure classification (MacTdd state drops).
#include "spldsl/mac_tdd.hpp"
#include "spldsl/phy_dmt.hpp"
#include "spldsl/status_led.hpp"

#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>

using namespace spldsl;
using Bytes = std::vector<uint8_t>;
#define CHECK(x) do { if (!(x)) { std::cerr << __LINE__ << ": " #x "\n"; std::exit(1); } } while (0)

namespace {

constexpr uint64_t MS = 1000; // microseconds per millisecond

// --- StatusLed engine models (mirror the engine's timing constants) ---

bool heartbeat(uint64_t t) {
    return (t % StatusLed::kIdleFlashPeriodUs) < StatusLed::kIdleFlashOnUs;
}

bool blink_1hz(uint64_t t) {
    return (t % StatusLed::kBlinkPeriodUs) < (StatusLed::kBlinkPeriodUs / 2);
}

bool blink_5hz(uint64_t t) {
    return (t % StatusLed::kFastBlinkPeriodUs) < StatusLed::kFastBlinkOnUs;
}

// Level inside a failure-code window that started at `start`: dark 1 s,
// `code` slow flashes (one per second), dark 1 s again.
bool code_level(uint64_t t, uint64_t start, uint8_t code) {
    const uint64_t e = t - start;
    if (e < StatusLed::kCodeGapUs) return false;
    const uint64_t f = e - StatusLed::kCodeGapUs;
    if (f >= static_cast<uint64_t>(code) * StatusLed::kCodeFlashPeriodUs) return false;
    return (f % StatusLed::kCodeFlashPeriodUs) < StatusLed::kCodeFlashOnUs;
}

uint64_t code_length(uint8_t code) {
    return StatusLed::kCodeGapUs + static_cast<uint64_t>(code) * StatusLed::kCodeFlashPeriodUs +
           StatusLed::kCodeGapUs;
}

void sample(StatusLed& led, StatusLed::Inputs& in, uint64_t t, bool expected, const char* what) {
    const bool got = led.update(in, t);
    if (got != expected) {
        std::cerr << __LINE__ << ": t=" << t << " us: " << what << " expected " << expected
                  << " got " << got << "\n";
        std::exit(1);
    }
}

// Powered, no link: one short flash every 2 s, no failure code.
void test_idle_heartbeat() {
    StatusLed led;
    StatusLed::Inputs in; // Idle, no failure
    for (uint64_t t = 0; t < 10000 * MS; t += MS) {
        sample(led, in, t, heartbeat(t), "idle heartbeat");
    }
}

// Handshake: even blink at 1 Hz.
void test_dialing_blink() {
    StatusLed led;
    StatusLed::Inputs in;
    in.state = LinkState::Dialing;
    for (uint64_t t = 0; t < 5000 * MS; t += MS) {
        sample(led, in, t, blink_1hz(t), "dialing blink");
    }
}

// Training: fast blink at 5 Hz.
void test_training_blink() {
    StatusLed led;
    StatusLed::Inputs in;
    in.state = LinkState::Training;
    for (uint64_t t = 0; t < 5000 * MS; t += MS) {
        sample(led, in, t, blink_5hz(t), "training blink");
    }
}

// Showtime younger than 2 s blinks fast; once held 2 s it is solid on.
void test_showtime_young_then_stable() {
    StatusLed led;
    StatusLed::Inputs in;
    in.state = LinkState::Showtime;
    in.showtime_since_us = 1000 * MS;
    for (uint64_t t = 1000 * MS; t < 6000 * MS; t += MS) {
        const bool stable = t >= in.showtime_since_us + StatusLed::kStableShowtimeUs;
        sample(led, in, t, stable ? true : blink_5hz(t), "showtime young/stable");
    }
}

// Stable Showtime: solid on, with brief dips for data.
void test_showtime_data_dips() {
    StatusLed led;
    StatusLed::Inputs in;
    in.state = LinkState::Showtime;
    in.showtime_since_us = 1000 * MS;
    for (uint64_t t = 3000 * MS; t < 5000 * MS; t += MS) {
        sample(led, in, t, true, "showtime idle solid");
    }
    in.data_activity_us = 5000 * MS;
    for (uint64_t t = 5000 * MS; t < 5030 * MS; t += MS) {
        sample(led, in, t, false, "data dip");
    }
    for (uint64_t t = 5030 * MS; t < 6000 * MS; t += MS) {
        sample(led, in, t, true, "showtime after dip");
    }
    // A timestamp slightly ahead of the sample clock (clock skew between cores)
    // must dip rather than underflow.
    in.data_activity_us = 7000 * MS;
    sample(led, in, 6500 * MS, false, "future activity dips");
}

// Each failure code: dark 1 s, N slow flashes, dark 1 s, then ~5 s of live
// status before the code repeats.
void test_failure_code_patterns() {
    for (uint8_t code = 1; code <= 4; ++code) {
        StatusLed led;
        StatusLed::Inputs in; // Idle
        in.failure_code = code;
        in.failure_seq = 1;
        const uint64_t clen = code_length(code);
        const uint64_t cycle = clen + StatusLed::kLiveWindowUs;
        for (uint64_t t = 0; t < 3 * cycle; t += MS) {
            const uint64_t pos = t % cycle;
            const uint64_t win_start = t - pos;
            const bool expect = (pos < clen)
                                    ? code_level(t, win_start, code)
                                    : heartbeat(t); // live window shows the Idle heartbeat
            sample(led, in, t, expect, "failure code pattern");
        }
    }
}

// A new failure replaces the old code and interrupts the live status immediately.
void test_new_failure_replaces_old() {
    StatusLed led;
    StatusLed::Inputs in;
    in.failure_code = 1;
    in.failure_seq = 1;
    for (uint64_t t = 0; t < 26000 * MS; t += MS) {
        if (t == 4000 * MS) {
            in.failure_code = 2;
            in.failure_seq = 2;
        }
        bool expect;
        if (t < 3000 * MS) {
            expect = code_level(t, 0, 1); // code 1 window [0, 3 s)
        } else if (t < 4000 * MS) {
            expect = heartbeat(t); // live status interrupted at 4 s
        } else if (t < 8000 * MS) {
            expect = code_level(t, 4000 * MS, 2); // code 2 window [4 s, 8 s)
        } else if (t < 13000 * MS) {
            expect = heartbeat(t);
        } else if (t < 17000 * MS) {
            expect = code_level(t, 13000 * MS, 2);
        } else if (t < 22000 * MS) {
            expect = heartbeat(t);
        } else {
            expect = code_level(t, 22000 * MS, 2);
        }
        sample(led, in, t, expect, "new failure replaces old");
    }
}

// The code clears once Showtime has held for 2 s and stays cleared.
void test_clear_after_two_seconds_showtime() {
    StatusLed led;
    StatusLed::Inputs in;
    in.failure_code = 1;
    in.failure_seq = 1;
    for (uint64_t t = 0; t < 26000 * MS; t += MS) {
        if (t >= 10000 * MS) {
            in.state = LinkState::Showtime;
            in.showtime_since_us = 10000 * MS;
        }
        bool expect;
        if (t >= 12000 * MS) {
            expect = true; // cleared: solid on, no code flashes ever again
        } else if (t < 3000 * MS) {
            expect = code_level(t, 0, 1);
        } else if (t < 8000 * MS) {
            expect = (t < 10000 * MS) ? heartbeat(t) : blink_5hz(t); // young Showtime
        } else if (t < 11000 * MS) {
            expect = code_level(t, 8000 * MS, 1); // code window rides through the young Showtime
        } else {
            expect = blink_5hz(t); // [11 s, 12 s): young Showtime between codes
        }
        sample(led, in, t, expect, "clear after stable Showtime");
    }

    // A later drop without a new modem failure (e.g. an operator retrain) must
    // not resurrect the cleared code.
    in.state = LinkState::Idle;
    in.showtime_since_us = 0;
    for (uint64_t t = 26000 * MS; t < 32000 * MS; t += MS) {
        sample(led, in, t, heartbeat(t), "cleared code stays cleared");
    }
}

// Without a failure the live status never switches to a code window.
void test_no_failure_never_codes() {
    StatusLed led;
    StatusLed::Inputs in;
    in.failure_code = 4; // latched code ...
    in.failure_seq = 0;  // ... but never announced: nothing to display
    for (uint64_t t = 0; t < 30000 * MS; t += MS) {
        sample(led, in, t, heartbeat(t), "no failure announced");
    }
}

// --- MacTdd failure classification ---

constexpr size_t kMacHeaderBytes = 7;

void fill_snr(float snr[kDmtNumTones], float base_db) {
    std::memset(snr, 0, sizeof(float) * kDmtNumTones);
    for (size_t k = kDmtFirstTone; k <= kDmtLastTone; ++k) {
        snr[k] = base_db;
    }
}

Bytes make_frame(uint8_t ftype, uint8_t session, uint8_t step = 0) {
    Bytes f(kMacHeaderBytes, 0);
    f[0] = ftype;
    f[1] = session;
    f[6] = step;
    return f;
}

// Bit-load frame with a valid robust profile (passes the wire validation).
Bytes make_bitload_frame(uint8_t ftype, uint8_t session, uint8_t step) {
    uint8_t bits[kDmtNumTones];
    uint8_t packed[PhyDmt::kPackedBitloadBytes];
    PhyDmt::make_robust_profile(bits);
    PhyDmt::pack_bit_loading(bits, packed);
    Bytes f(kMacHeaderBytes + 1 + PhyDmt::kPackedBitloadBytes + 6, 0);
    f[0] = ftype;
    f[1] = session;
    f[6] = step;
    f[kMacHeaderBytes] = 2; // SNR margin
    std::memcpy(f.data() + kMacHeaderBytes + 1, packed, sizeof(packed));
    f[kMacHeaderBytes + 1 + PhyDmt::kPackedBitloadBytes] = 2 | (1 << 4); // margin 2, max 1 bit/tone
    const uint32_t mask = kDefaultToneMask;
    size_t o = kMacHeaderBytes + 2 + PhyDmt::kPackedBitloadBytes;
    f[o] = static_cast<uint8_t>(mask);
    f[o + 1] = static_cast<uint8_t>(mask >> 8);
    f[o + 2] = static_cast<uint8_t>(mask >> 16);
    f[o + 3] = static_cast<uint8_t>(mask >> 24);
    return f;
}

// Verify-step frame carrying the wire PRBS pattern (same formula as the MAC).
Bytes make_verify_frame(uint8_t ftype, uint8_t session, uint8_t step) {
    Bytes f = make_frame(ftype, session, step);
    f.resize(kMacHeaderBytes + 16);
    for (size_t i = 0; i < 16; ++i) {
        f[kMacHeaderBytes + i] = static_cast<uint8_t>((step * 37u + i * 73u + 19u) & 0xFFu);
    }
    return f;
}

struct Noop {
    void operator()(uint16_t, const uint8_t*, size_t) {}
    void operator()(uint16_t) {}
    void operator()(uint8_t, uint8_t, const uint8_t*, size_t) {}
} g_noop;

bool rx(MacTdd& m, const Bytes& f, const float* snr, uint64_t now) {
    return m.on_rx_frame(f.data(), f.size(), snr, now, g_noop, g_noop, g_noop);
}

// Drive a Master from Idle to Showtime over synthesized handshake frames.
void master_to_showtime(MacTdd& m, float snr[kDmtNumTones], uint64_t& now) {
    const uint8_t sid = m.session_id();
    now += MS;
    CHECK(rx(m, make_frame(static_cast<uint8_t>(MacFrameType::DialAck), sid), snr, now));
    CHECK(m.link_state() == LinkState::Training);
    for (uint8_t step = 0; step < MacTdd::kTrainingSteps; ++step) {
        now += MS;
        Bytes f;
        if (step == MacTdd::kBitloadStep) {
            f = make_bitload_frame(static_cast<uint8_t>(MacFrameType::TrainAck), sid, step);
        } else if (step > MacTdd::kBitloadStep) {
            f = make_verify_frame(static_cast<uint8_t>(MacFrameType::TrainAck), sid, step);
        } else {
            f = make_frame(static_cast<uint8_t>(MacFrameType::TrainAck), sid, step);
        }
        CHECK(rx(m, f, snr, now));
    }
    CHECK(m.link_state() == LinkState::Showtime);
    CHECK(m.showtime_since_us() == now);
}

// A Master that has never heard a peer only heartbeats: no handshake-failure code.
void test_master_no_peer_is_not_a_failure() {
    MacTdd master({NodeRole::Master});
    uint8_t buf[256];
    bool use_bl = false;
    uint64_t now = 1000 * MS;
    for (int i = 0; i < 4; ++i) {
        now += 200 * MS;
        CHECK(master.build_tx_frame(now, use_bl, buf, sizeof(buf)) > 0);
    }
    CHECK(master.link_state() == LinkState::Idle);
    CHECK(master.last_failure_code() == 0);
    CHECK(master.last_failure_seq() == 0);
}

// Training timeout -> code 2. A later failed re-dial -> code 1 replaces it.
void test_training_failure_then_redial_failure() {
    MacTdd master({NodeRole::Master});
    float snr[kDmtNumTones];
    fill_snr(snr, 20.0f);
    uint64_t now = 1000 * MS;
    const uint8_t sid = master.session_id();
    now += MS;
    CHECK(rx(master, make_frame(static_cast<uint8_t>(MacFrameType::DialAck), sid), snr, now));
    CHECK(master.link_state() == LinkState::Training);
    master.check_timeout(now + 2600 * MS); // 2.5 s of silence drops Training
    CHECK(master.link_state() == LinkState::Idle);
    CHECK(master.last_failure_code() == 2);
    CHECK(master.last_failure_seq() == 1);

    // Re-dial: three unanswered dials give up -> code 1 replaces code 2.
    uint8_t buf[256];
    bool use_bl = false;
    for (int i = 0; i < 4; ++i) {
        now += 200 * MS;
        CHECK(master.build_tx_frame(now, use_bl, buf, sizeof(buf)) > 0);
    }
    CHECK(master.link_state() == LinkState::Idle);
    CHECK(master.last_failure_code() == 1);
    CHECK(master.last_failure_seq() == 2);
}

// Stable Showtime lost to silence -> code 4; a young Showtime lost to a new
// peer session -> code 3.
void test_showtime_drop_codes() {
    float snr[kDmtNumTones];
    fill_snr(snr, 20.0f);
    uint64_t now = 1000 * MS;

    MacTdd master({NodeRole::Master});
    master_to_showtime(master, snr, now);
    master.check_timeout(now + 2600 * MS); // Showtime held 2.6 s -> stable drop
    CHECK(master.link_state() == LinkState::Idle);
    CHECK(master.last_failure_code() == 4);
    CHECK(master.showtime_since_us() == 0);

    // An operator retrain is not a failure: no new code.
    const uint32_t seq_before = master.last_failure_seq();
    master.retrain();
    CHECK(master.link_state() == LinkState::Idle);
    CHECK(master.last_failure_code() == 4);
    CHECK(master.last_failure_seq() == seq_before);

    MacTdd slave({NodeRole::Slave});
    now += 10 * MS;
    CHECK(rx(slave, make_frame(static_cast<uint8_t>(MacFrameType::Dial), 7), snr, now));
    CHECK(slave.link_state() == LinkState::Dialing);
    for (uint8_t step = 0; step < MacTdd::kTrainingSteps; ++step) {
        now += MS;
        Bytes f;
        if (step == MacTdd::kBitloadStep) {
            f = make_bitload_frame(static_cast<uint8_t>(MacFrameType::Train), 7, step);
        } else if (step > MacTdd::kBitloadStep) {
            f = make_verify_frame(static_cast<uint8_t>(MacFrameType::Train), 7, step);
        } else {
            f = make_frame(static_cast<uint8_t>(MacFrameType::Train), 7, step);
        }
        CHECK(rx(slave, f, snr, now));
    }
    CHECK(slave.link_state() == LinkState::Training);
    now += MS;
    CHECK(rx(slave, make_frame(static_cast<uint8_t>(MacFrameType::Data), 7), snr, now));
    CHECK(slave.link_state() == LinkState::Showtime);

    // New session from the peer 1.5 s later: young Showtime dropped -> code 3.
    now += 1500 * MS;
    CHECK(rx(slave, make_frame(static_cast<uint8_t>(MacFrameType::Dial), 8), snr, now));
    CHECK(slave.link_state() == LinkState::Dialing);
    CHECK(slave.last_failure_code() == 3);
    CHECK(slave.last_failure_seq() == 1);

    // Same drop after the Showtime held 2 s -> code 4.
    MacTdd slave2({NodeRole::Slave});
    uint64_t now2 = now + 1000 * MS;
    CHECK(rx(slave2, make_frame(static_cast<uint8_t>(MacFrameType::Dial), 7), snr, now2));
    for (uint8_t step = 0; step < MacTdd::kTrainingSteps; ++step) {
        now2 += MS;
        Bytes f;
        if (step == MacTdd::kBitloadStep) {
            f = make_bitload_frame(static_cast<uint8_t>(MacFrameType::Train), 7, step);
        } else if (step > MacTdd::kBitloadStep) {
            f = make_verify_frame(static_cast<uint8_t>(MacFrameType::Train), 7, step);
        } else {
            f = make_frame(static_cast<uint8_t>(MacFrameType::Train), 7, step);
        }
        CHECK(rx(slave2, f, snr, now2));
    }
    now2 += MS;
    CHECK(rx(slave2, make_frame(static_cast<uint8_t>(MacFrameType::Data), 7), snr, now2));
    CHECK(slave2.link_state() == LinkState::Showtime);
    now2 += 2500 * MS;
    CHECK(rx(slave2, make_frame(static_cast<uint8_t>(MacFrameType::Dial), 8), snr, now2));
    CHECK(slave2.last_failure_code() == 4);
    CHECK(slave2.last_failure_seq() == 1);
}

// Slave whose handshake peer vanished: Dialing times out -> code 1.
void test_slave_handshake_gave_up() {
    MacTdd slave({NodeRole::Slave});
    float snr[kDmtNumTones];
    fill_snr(snr, 20.0f);
    uint64_t now = 1000 * MS;
    CHECK(rx(slave, make_frame(static_cast<uint8_t>(MacFrameType::Dial), 7), snr, now));
    CHECK(slave.link_state() == LinkState::Dialing);
    slave.check_timeout(now + 2600 * MS);
    CHECK(slave.link_state() == LinkState::Idle);
    CHECK(slave.last_failure_code() == 1);
    CHECK(slave.last_failure_seq() == 1);
}

// Stable Showtime dips only for payload frames, not keepalives.
void test_data_activity_tracking() {
    float snr[kDmtNumTones];
    fill_snr(snr, 20.0f);
    uint64_t now = 1000 * MS;
    MacTdd master({NodeRole::Master});
    master_to_showtime(master, snr, now);
    CHECK(master.last_data_activity_us() == 0);

    uint8_t buf[256];
    bool use_bl = false;
    now += MS;
    CHECK(master.build_tx_frame(now, use_bl, buf, sizeof(buf)) > 0); // empty keepalive
    CHECK(master.last_data_activity_us() == 0);

    now += MS;
    const uint8_t text[] = {'h', 'i'};
    master.enqueue_text(1, text, sizeof(text));
    CHECK(master.build_tx_frame(now, use_bl, buf, sizeof(buf)) > 0); // ARQ text slot
    CHECK(master.last_data_activity_us() == now);

    // RX voice payload also counts as data activity.
    Bytes voice = make_frame(static_cast<uint8_t>(MacFrameType::Data), master.session_id());
    voice.push_back(1); // codec mode
    voice.push_back(2); // seq
    voice.push_back(3); // len
    voice.insert(voice.end(), 3, 0x5A);
    voice[0] |= 0x10; // has_voice
    now += MS;
    CHECK(rx(master, voice, snr, now));
    CHECK(master.last_data_activity_us() == now);
}

} // namespace

int main() {
    test_idle_heartbeat();
    test_dialing_blink();
    test_training_blink();
    test_showtime_young_then_stable();
    test_showtime_data_dips();
    test_failure_code_patterns();
    test_new_failure_replaces_old();
    test_clear_after_two_seconds_showtime();
    test_no_failure_never_codes();
    test_master_no_peer_is_not_a_failure();
    test_training_failure_then_redial_failure();
    test_showtime_drop_codes();
    test_slave_handshake_gave_up();
    test_data_activity_tracking();
    std::cout << "test_status_led: all tests passed\n";
    return 0;
}