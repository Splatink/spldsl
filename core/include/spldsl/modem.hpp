#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>
#include "spldsl/ble_protocol.hpp"
#include "spldsl/config.hpp"
#include "spldsl/dsp_utils.hpp"
#include "spldsl/hal.hpp"
#include "spldsl/mac_tdd.hpp"

namespace spldsl {

// Top-level SPLDSL Modem tying together HAL, 3-Tier PHY, TDD MAC, and BLE GATT.
class Modem {
public:
    Modem(ILineHal& line_hal, IBleHal& ble_hal, IClockHal& clock_hal, const ModemConfig& cfg = {});

    // Handle an incoming write to BLE CHAR_TX from the Web Frontend.
    void on_ble_tx_write(const uint8_t* data, size_t len);

    // Periodic tick called from the MCU main loop / DSP task or desktop simulator.
    void tick();

    // Perform one explicit TX burst (returns number of digital samples transmitted).
    size_t transmit_burst();

    // Process an ADC capture buffer from the wire (returns true if a valid frame was decoded).
    bool process_rx_adc(const uint16_t* adc_samples, size_t count);

    const StatsSnapshot& stats() const { return stats_; }
    const ModemConfig& config() const { return mac_.config(); }
    void set_config(const ModemConfig& cfg);

private:
    void publish_stats_if_due(uint64_t now_us);

    ILineHal& line_hal_;
    IBleHal& ble_hal_;
    IClockHal& clock_hal_;
    MacTdd mac_;
    DcBlocker dc_blocker_;
    StatsSnapshot stats_;

    std::vector<uint16_t> rx_adc_buf_;
    std::vector<float> rx_float_buf_;
    uint64_t last_tx_us_ = 0;
    uint64_t next_master_tx_us_ = 0;
    uint64_t last_stats_us_ = 0;
    bool awaiting_reply_ = false;
};

} // namespace spldsl
