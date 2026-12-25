#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <functional>
#include <vector>
#include "channel_model.hpp"
#include "spldsl/hal.hpp"

namespace spldsl::sim {

class VirtualClockHal : public IClockHal {
public:
    uint64_t now_us() const override { return now_us_; }
    void advance_us(uint64_t delta) { now_us_ += delta; }
    void set_us(uint64_t v) { now_us_ = v; }

private:
    uint64_t now_us_ = 0;
};

class VirtualBleHal : public IBleHal {
public:
    std::function<void(const uint8_t*, size_t)> on_rx_notify;
    std::function<void(const uint8_t*, size_t)> on_stats_notify;

    bool send_rx_notification(const uint8_t* data, size_t len) override {
        rx_packets.emplace_back(data, data + len);
        if (on_rx_notify) on_rx_notify(data, len);
        return true;
    }

    bool send_stats_notification(const uint8_t* data, size_t len) override {
        last_stats.assign(data, data + len);
        if (on_stats_notify) on_stats_notify(data, len);
        return true;
    }

    std::vector<std::vector<uint8_t>> rx_packets;
    std::vector<uint8_t> last_stats;
};

// Connects two virtual nodes over a shared ChannelModel.
class VirtualLineHal : public ILineHal {
public:
    explicit VirtualLineHal(ChannelModel& channel) : channel_(channel) {}

    void connect_peer(VirtualLineHal* peer) { peer_ = peer; }

    bool transmit_analog(const int16_t* samples_q15, size_t count) override {
        if (!peer_) return false;
        auto rx_adc = channel_.transmit_through_wire(samples_q15, count);
        peer_->rx_queue_.push_back(std::move(rx_adc));
        return true;
    }

    void set_line_high_z() override {}

    size_t receive_adc(uint16_t* out_adc, size_t max_count) override {
        if (digital_mode_ || rx_queue_.empty()) return 0;
        auto burst = std::move(rx_queue_.front());
        rx_queue_.pop_front();
        size_t n = std::min(burst.size(), max_count);
        std::copy(burst.begin(), burst.begin() + n, out_adc);
        return n;
    }

    bool transmit_digital(const uint8_t* bytes, size_t count) override {
        if (!peer_ || !bytes || count == 0) return false;
        auto rx_bytes = channel_.transmit_digital_through_wire(bytes, count);
        peer_->rx_dig_queue_.push_back(std::move(rx_bytes));
        return true;
    }

    size_t receive_digital(uint8_t* out_bytes, size_t max_count) override {
        if (!digital_mode_ || rx_dig_queue_.empty()) return 0;
        auto burst = std::move(rx_dig_queue_.front());
        rx_dig_queue_.pop_front();
        size_t n = std::min(burst.size(), max_count);
        std::copy(burst.begin(), burst.begin() + n, out_bytes);
        return n;
    }

    void set_digital_mode(bool enabled) override {
        digital_mode_ = enabled;
    }

private:
    ChannelModel& channel_;
    VirtualLineHal* peer_ = nullptr;
    bool digital_mode_ = false;
    std::deque<std::vector<uint16_t>> rx_queue_;
    std::deque<std::vector<uint8_t>> rx_dig_queue_;
};

} // namespace spldsl::sim
