#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace spldsl {

// Hardware Abstraction Layer for the Copper Line (TX via PIO1 1-bit Sigma-Delta DAC on GPIO27
// through 10k + 22pF RC filter, RX via ADC0 on GPIO26, TX switched to High-Z during RX).
class ILineHal {
public:
    using TxSampleProducer = size_t (*)(void* ctx, int16_t* dst, size_t max_samples);

    virtual ~ILineHal() = default;

    // Transmit Q15 analog baseband samples ([-32768..+32767] mapped to 0..3.3V)
    // at kSampleRateHz (250 kHz) via PIO1 1-bit Sigma-Delta DAC on TX pin.
    // Must release TX pin back to High-Z immediately after transmitting.
    virtual bool transmit_analog(const int16_t* samples_q15, size_t count) = 0;

    // Optional streaming TX: pulls Q15 baseband samples on demand while DMA transmits,
    // overlapping OFDM IFFT synthesis with wire airtime. Default buffers and calls transmit_analog().
    virtual bool transmit_analog_stream(size_t total_samples, TxSampleProducer producer, void* ctx) {
        if (!producer || total_samples == 0) return false;
        std::vector<int16_t> buf(total_samples);
        size_t pos = 0;
        while (pos < total_samples) {
            size_t n = producer(ctx, buf.data() + pos, total_samples - pos);
            if (n == 0) break;
            pos += n;
        }
        return pos > 0 && transmit_analog(buf.data(), pos);
    }

    // Put TX pin into High-Z so the shared copper node is unloaded during RX.
    virtual void set_line_high_z() = 0;

    // Read available 12-bit ADC samples (0..4095 representing 0..3.3V)
    // captured at kSampleRateHz. Returns number of samples written to `out_adc`.
    virtual size_t receive_adc(uint16_t* out_adc, size_t max_count) = 0;

    // Edge/energy-triggered captures can bound the sync search around the preamble.
    virtual size_t max_sync_offset() const { return SIZE_MAX; }
    virtual bool capture_in_progress() const { return false; }

    // Optional streaming RX hooks: allow Core 1 to read DMA samples as they arrive
    // so DMT symbol FFT/demap overlaps with wire airtime instead of waiting for burst end.
    virtual size_t rx_available_samples() const { return 0; }
    virtual size_t read_rx_samples(size_t /*offset*/, uint16_t* /*dst*/, size_t /*count*/) const { return 0; }
    virtual void finish_rx_capture() { set_line_high_z(); }

    // Optional hint to size the hardware DMA capture window.
    virtual void set_rx_window_samples(size_t /*samples*/) {}

    // Direct PIO digital PHY transport (raw framed bytes at PhyDigital::kBaudRate).
    virtual bool transmit_digital(const uint8_t* /*bytes*/, size_t /*count*/) { return false; }
    virtual size_t receive_digital(uint8_t* /*out_bytes*/, size_t /*max_count*/) { return 0; }
    virtual void set_digital_mode(bool /*enabled*/) {}
    virtual void on_digital_sync_fail() {}
};

// Hardware Abstraction Layer for host transport (Core 0 bridge / Virtual Host).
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
