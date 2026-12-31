#pragma once

#include <cstddef>
#include <cstdint>
#include "net_types.hpp"
#include "spldsl/cpe_net.hpp"

namespace spldsl::pico {

// TinyUSB CDC-NCM USB Ethernet LAN port for Slave CPE (runs on Core 0).
class UsbNet {
public:
    void init(cpe::CpeNet* cpe_net, const uint8_t dev_mac[6]);

    // Queue an outgoing Ethernet frame toward the USB host.
    bool tx_eth(const uint8_t* frame, size_t len);

    // Flush queued TX frames to TinyUSB whenever the IN endpoint is ready.
    void poll();

    UsbNetStatus status() const;
    void clear_counters();

    // Internal callbacks invoked from TinyUSB C hooks.
    bool on_usb_rx(const uint8_t* src, uint16_t size);
    uint16_t on_usb_xmit(uint8_t* dst, void* ref, uint16_t arg);
    void on_usb_init();

private:
    static constexpr size_t kTxQueueDepth = 6;
    static constexpr size_t kMaxEthBytes  = 1536;

    struct TxSlot {
        uint8_t data[kMaxEthBytes];
        uint16_t len = 0;
    };

    cpe::CpeNet* cpe_net_ = nullptr;
    uint8_t dev_mac_[6] = {};
    TxSlot tx_q_[kTxQueueDepth] = {};
    size_t tx_head_ = 0;
    size_t tx_tail_ = 0;
    bool inited_ = false;
    uint32_t rx_frames_ = 0;
    uint32_t tx_frames_ = 0;
    uint32_t tx_drops_ = 0;
};

} // namespace spldsl::pico
