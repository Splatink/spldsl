#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include "spldsl/hal.hpp"

namespace spldsl::pico {

// IRQ-safe, lock-free BTstack BLE GATT Server for Pico W (RP2040) & Pico 2 W (RP2350).
// pico_cyw43_arch_none runs BTstack inside async_context_threadsafe_background (PendSV IRQ),
// so att_write_cb() uses a lock-free SPSC ring buffer (no mutexes -> zero deadlock risk)
// and poll() acquires cyw43_arch_async_context() lock around all BTstack API calls.
class PicoBleGatt : public IBleHal {
public:
    using TxCallback = std::function<void(const uint8_t*, size_t)>;

    bool init(const char* device_name, TxCallback on_tx_write);
    void poll();

    bool send_rx_notification(const uint8_t* data, size_t len) override;
    bool send_stats_notification(const uint8_t* data, size_t len) override;

    bool pop_ble_tx(uint8_t* out_buf, size_t max_len, size_t& out_len);

private:
    struct PacketSlot {
        uint8_t data[256];
        uint16_t len = 0;
        bool valid = false;
    };

    static int att_write_cb(uint16_t con_handle, uint16_t att_handle, uint16_t transaction_mode,
                            uint16_t offset, uint8_t* buffer, uint16_t buffer_size);
    static void packet_handler(uint8_t packet_type, uint16_t channel, uint8_t* packet, uint16_t size);

    TxCallback on_tx_write_;
    volatile uint16_t con_handle_ = 0xFFFF;
    volatile bool rx_notify_enabled_ = false;
    volatile bool stats_notify_enabled_ = false;

    static constexpr size_t kQueueDepth = 8;
    // Lock-free SPSC queue: producer = att_write_cb (BTstack IRQ), consumer = pop_ble_tx (main).
    PacketSlot tx_q_[kQueueDepth] = {};
    volatile size_t tx_head_ = 0;
    volatile size_t tx_tail_ = 0;

    // The disconnect callback drops pending notifications under the BTstack lock.
    PacketSlot rx_q_[kQueueDepth] = {};
    size_t rx_head_ = 0;
    volatile size_t rx_tail_ = 0;

    PacketSlot stats_latest_ = {};
};

} // namespace spldsl::pico
