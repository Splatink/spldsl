#include "usb_net.hpp"

#include <cstring>
#include "hardware/timer.h"
#include "tusb.h"

extern "C" {
uint8_t tud_network_mac_address[6] = {0x02, 0x53, 0x50, 0x48, 0x53, 0x01};
}

namespace spldsl::pico {

namespace {
UsbNet* g_usb_net = nullptr;
} // namespace

void UsbNet::init(cpe::CpeNet* cpe_net, const uint8_t dev_mac[6]) {
    cpe_net_ = cpe_net;
    std::memcpy(dev_mac_, dev_mac, 6);
    // Derive host-side USB NIC MAC distinct from CPE LAN MAC (locally administered unicast).
    std::memcpy(tud_network_mac_address, dev_mac, 6);
    tud_network_mac_address[0] = static_cast<uint8_t>((dev_mac[0] | 0x02u) & 0xFEu);
    tud_network_mac_address[5] = static_cast<uint8_t>(dev_mac[5] ^ 0x01u);
    tx_head_ = tx_tail_ = 0;
    rx_frames_ = tx_frames_ = tx_drops_ = 0;
    inited_ = true;
    g_usb_net = this;
}

bool UsbNet::tx_eth(const uint8_t* frame, size_t len) {
    if (!inited_ || !frame || len < 14 || len > kMaxEthBytes || !tud_mounted()) {
        ++tx_drops_;
        return false;
    }
    const size_t next = (tx_head_ + 1u) % kTxQueueDepth;
    if (next == tx_tail_) {
        ++tx_drops_;
        return false;
    }
    std::memcpy(tx_q_[tx_head_].data, frame, len);
    tx_q_[tx_head_].len = static_cast<uint16_t>(len);
    tx_head_ = next;
    return true;
}

void UsbNet::poll() {
    if (!inited_ || !tud_mounted()) {
        tx_head_ = tx_tail_ = 0;
        return;
    }
    while (tx_tail_ != tx_head_) {
        TxSlot& slot = tx_q_[tx_tail_];
        if (!tud_network_can_xmit(slot.len)) break;
        tud_network_xmit(&slot, slot.len);
        tx_tail_ = (tx_tail_ + 1u) % kTxQueueDepth;
        ++tx_frames_;
    }
}

bool UsbNet::on_usb_rx(const uint8_t* src, uint16_t size) {
    if (!inited_ || !src || size < 14) {
        tud_network_recv_renew();
        return true;
    }
    ++rx_frames_;
    if (cpe_net_) {
        cpe_net_->on_lan_rx_eth(cpe::LanPort::Usb, src, size, time_us_64());
    }
    tud_network_recv_renew();
    return true;
}

uint16_t UsbNet::on_usb_xmit(uint8_t* dst, void* ref, uint16_t arg) {
    if (!dst || !ref || arg == 0) return 0;
    const auto* slot = static_cast<const TxSlot*>(ref);
    const uint16_t n = (arg <= slot->len) ? arg : slot->len;
    std::memcpy(dst, slot->data, n);
    return n;
}

void UsbNet::on_usb_init() {
    tx_head_ = tx_tail_ = 0;
}

UsbNetStatus UsbNet::status() const {
    UsbNetStatus st{};
    st.mounted = tud_mounted();
    st.link_up = st.mounted && inited_;
    std::memcpy(st.host_mac, tud_network_mac_address, 6);
    std::memcpy(st.dev_mac, dev_mac_, 6);
    st.rx_frames = rx_frames_;
    st.tx_frames = tx_frames_;
    st.tx_drops = tx_drops_;
    return st;
}

void UsbNet::clear_counters() {
    rx_frames_ = 0;
    tx_frames_ = 0;
    tx_drops_ = 0;
}

} // namespace spldsl::pico

extern "C" bool tud_network_recv_cb(const uint8_t* src, uint16_t size) {
    if (!spldsl::pico::g_usb_net) {
        tud_network_recv_renew();
        return true;
    }
    return spldsl::pico::g_usb_net->on_usb_rx(src, size);
}

extern "C" uint16_t tud_network_xmit_cb(uint8_t* dst, void* ref, uint16_t arg) {
    if (!spldsl::pico::g_usb_net) return 0;
    return spldsl::pico::g_usb_net->on_usb_xmit(dst, ref, arg);
}

extern "C" void tud_network_init_cb(void) {
    if (spldsl::pico::g_usb_net) {
        spldsl::pico::g_usb_net->on_usb_init();
    }
}
