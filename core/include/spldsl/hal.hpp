#pragma once

#include <cstddef>
#include <cstdint>

namespace spldsl {

// Hardware Abstraction Layer for the single-pin copper wire / fence interface.
class ILineHal {
public:
    virtual ~ILineHal() = default;

    // Drive LINE_PIN as a pure 1-bit digital push-pull output (0 = 0V, 1 = 3.3V)
    // clocked at kSampleRateHz (32 kHz). Must release LINE_PIN back to High-Z
    // immediately after transmitting `count` samples.
    virtual bool transmit_digital(const uint8_t* samples_01, size_t count) = 0;

    // Put LINE_PIN into High-Z analog ADC input mode.
    virtual void set_line_high_z() = 0;

    // Read available 12-bit ADC samples (0..4095 representing 0..3.3V)
    // captured at kSampleRateHz. Returns number of samples written to `out_adc`.
    virtual size_t receive_adc(uint16_t* out_adc, size_t max_count) = 0;

    // Edge-triggered captures can bound the sync search by the preamble.
    virtual size_t max_sync_offset() const { return SIZE_MAX; }
    virtual bool capture_in_progress() const { return false; }

    // Optional hint to size the hardware DMA capture window for the active PHY tier.
    virtual void set_rx_window_samples(size_t /*samples*/) {}
};

// Hardware Abstraction Layer for BLE GATT (NimBLE / BTstack / Virtual WebSocket).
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
