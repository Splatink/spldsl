#pragma once

#include <cstdint>

namespace spldsl::pico {

// All thresholds are in differential 12-bit ADC counts. The eight-sample
// wake probe requires both excursion and slew to reject slow baseline drift.
constexpr bool wake_detected(uint16_t peak_to_peak, uint32_t total_slew) {
    return peak_to_peak >= 400 && total_slew >= 450;
}

// A weak low-band CSS symbol has much less slew than the wake chirp.
// Require two consecutive quiet windows before releasing the capture.
constexpr bool quiet_window(uint32_t slew_over_95_intervals, uint16_t wake_vpp) {
    const uint32_t threshold = wake_vpp < 1200 ? 12u : 40u;
    return slew_over_95_intervals < 95u * threshold;
}

} // namespace spldsl::pico
