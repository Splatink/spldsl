#pragma once

#include <cstdint>
#include "spldsl/config.hpp"

namespace spldsl {

// Single status LED (GPIO15) display engine.
//
// The LED shows the live link state most of the time and interrupts it with
// the code of the last failure:
//
//   Live patterns
//     Idle (powered, no link):            one short flash every 2 s
//     Dialing (handshake):                even blink, 1 Hz
//     Training, or Showtime younger than 2 s: fast blink, 5 Hz
//     Stable Showtime (held >= 2 s):      solid on, brief dips for data
//
//   Failure code (dark 1 s, slow flashes, dark 1 s again)
//     1 flash:  handshake started and gave up
//     2 flashes: training failed
//     3 flashes: reached Showtime but dropped within 2 s
//     4 flashes: a stable link was lost later
//
// The code repeats after ~5 s of live status and clears once Showtime has
// held for 2 s. A new failure immediately replaces the displayed code. The
// modem keeps retrying underneath, so displaying the code never delays a
// sync attempt: this class only computes the LED level from inputs sampled
// elsewhere and never feeds back into the modem.
class StatusLed {
public:
    struct Inputs {
        LinkState state = LinkState::Idle;
        uint64_t showtime_since_us = 0;  // Showtime entry time (valid when state == Showtime)
        uint8_t failure_code = 0;        // Last failure code (0 = none, 1..4)
        uint32_t failure_seq = 0;        // Incremented by the modem on every new failure
        uint64_t data_activity_us = 0;   // Last Showtime payload TX/RX (0 = never)
    };

    // Timing constants (microseconds).
    static constexpr uint64_t kLiveWindowUs = 5000000;       // ~5 s of live status per cycle
    static constexpr uint64_t kStableShowtimeUs = 2000000;   // Showtime held 2 s clears the code
    static constexpr uint64_t kIdleFlashPeriodUs = 2000000;  // one short flash every 2 s
    static constexpr uint64_t kIdleFlashOnUs = 100000;
    static constexpr uint64_t kBlinkPeriodUs = 1000000;      // even 1 Hz blink (handshake)
    static constexpr uint64_t kFastBlinkPeriodUs = 200000;   // 5 Hz fast blink
    static constexpr uint64_t kFastBlinkOnUs = 100000;
    static constexpr uint64_t kCodeGapUs = 1000000;          // dark 1 s before/after the flashes
    static constexpr uint64_t kCodeFlashPeriodUs = 1000000;  // slow flash, one per second
    static constexpr uint64_t kCodeFlashOnUs = 200000;
    static constexpr uint64_t kDataDipUs = 30000;            // brief dip for Showtime data

    // Returns the LED level for `now_us`. Call regularly (e.g. from the main loop).
    bool update(const Inputs& in, uint64_t now_us) {
        const bool showtime = (in.state == LinkState::Showtime);
        // Stability needs a real Showtime entry timestamp: right after a new Showtime
        // starts, the entry time published by the other core can momentarily still read 0.
        const bool stable = showtime && in.showtime_since_us != 0 &&
                            now_us >= in.showtime_since_us + kStableShowtimeUs;

        // A new failure replaces the old code and interrupts whatever is showing.
        if (in.failure_seq != seen_seq_) {
            seen_seq_ = in.failure_seq;
            if (in.failure_code != 0) {
                active_ = true;
                code_ = (in.failure_code > 4) ? 4 : in.failure_code;
                phase_ = Phase::Code;
                phase_start_us_ = now_us;
            }
        }

        // Once Showtime has held for 2 s the code clears for good (until a new failure).
        if (active_ && stable) {
            active_ = false;
            if (phase_ == Phase::Code) {
                phase_ = Phase::Live;
                phase_start_us_ = now_us;
            }
        }

        if (phase_ == Phase::Code) {
            if (!active_) {
                phase_ = Phase::Live;
                phase_start_us_ = now_us;
            } else {
                const uint64_t elapsed = now_us - phase_start_us_;
                if (elapsed >= CodeLengthUs(code_)) {
                    phase_ = Phase::Live;
                    phase_start_us_ = now_us;
                } else {
                    return CodeLevel(elapsed, code_);
                }
            }
        }

        if (active_ && (now_us - phase_start_us_) >= kLiveWindowUs) {
            phase_ = Phase::Code;
            phase_start_us_ = now_us;
            return false; // The dark gap opens the code.
        }
        return LiveLevel(in, now_us, stable);
    }

private:
    enum class Phase { Live, Code };

    static uint64_t CodeLengthUs(uint8_t code) {
        return kCodeGapUs + static_cast<uint64_t>(code) * kCodeFlashPeriodUs + kCodeGapUs;
    }

    static bool CodeLevel(uint64_t elapsed_us, uint8_t code) {
        if (elapsed_us < kCodeGapUs) return false;
        const uint64_t e = elapsed_us - kCodeGapUs;
        if (e >= static_cast<uint64_t>(code) * kCodeFlashPeriodUs) return false;
        return (e % kCodeFlashPeriodUs) < kCodeFlashOnUs;
    }

    static bool LiveLevel(const Inputs& in, uint64_t now_us, bool stable) {
        switch (in.state) {
            case LinkState::Idle:
                return (now_us % kIdleFlashPeriodUs) < kIdleFlashOnUs;
            case LinkState::Dialing:
                return (now_us % kBlinkPeriodUs) < (kBlinkPeriodUs / 2);
            case LinkState::Training:
                return (now_us % kFastBlinkPeriodUs) < kFastBlinkOnUs;
            case LinkState::Showtime:
                if (!stable) return (now_us % kFastBlinkPeriodUs) < kFastBlinkOnUs;
                return DataDipUs(in, now_us) >= kDataDipUs;
        }
        return false;
    }

    static uint64_t DataDipUs(const Inputs& in, uint64_t now_us) {
        return (in.data_activity_us > now_us) ? 0 : now_us - in.data_activity_us;
    }

    Phase phase_ = Phase::Live;
    uint64_t phase_start_us_ = 0;
    uint32_t seen_seq_ = 0;
    bool active_ = false;
    uint8_t code_ = 0;
};

} // namespace spldsl