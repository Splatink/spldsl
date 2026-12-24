#pragma once

#include <cstddef>
#include <cstdint>

namespace spldsl {

// Hardware Abstraction Layer for the Copper Line (TX via PIO1 1-bit Sigma-Delta DAC on GPIO27
// through 10k + 22pF RC filter, RX via ADC0 on GPIO26, TX switched to High-Z during RX).
class ILineHal {
public:
    virtual ~ILineHal() = default;

    // Transmit Q15 analog baseband samples ([-32768..+32767] mapped to 0..3.3V)
    // at kSampleRateHz (62.5 kHz) via PIO1 1-bit Sigma-Delta DAC on TX pin.
    // Must release TX pin back to High-Z immediately after transmitting.
    virtual bool transmit_analog(const int16_t* samples_q15, size_t count) = 0;

    // Put TX pin into High-Z so the shared copper node is unloaded during RX.
    virtual void set_line_high_z() = 0;

    // Read available 12-bit ADC samples (0..4095 representing 0..3.3V)
    // captured at kSampleRateHz. Returns number of samples written to `out_adc`.
    virtual size_t receive_adc(uint16_t* out_adc, size_t max_count) = 0;

    // Edge/energy-triggered captures can bound the sync search around the preamble.
    virtual size_t max_sync_offset() const { return SIZE_MAX; }
    virtual bool capture_in_progress() const { return false; }

    // Optional hint to size the hardware DMA capture window.
    virtual void set_rx_window_samples(size_t /*samples*/) {}
};

// Hardware Abstraction Layer for BLE GATT (BTstack / Virtual WebSocket).
class IBleHal {
public:
    virtual ~IBleHal() = default;

    // Notify CHAR_RX with a binary packet (text, text ACK, or voice frame).
    virtual bool send_rx_notification(const uint8_t* data, size_t len) = 0;

    // Notify CHAR_STATS with serialized telemetry snapshot.
    virtual bool send_stats_notification(const uint8_t* data, size_t len) = 0;
};

// Monotonic microsecond clock abstraction.
class IClockHal {
public:
    virtual ~IClockHal() = default;
    virtual uint64_t now_us() const = 0;
};

} // namespace spldsl
