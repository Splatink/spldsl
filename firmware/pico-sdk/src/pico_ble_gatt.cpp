#include "pico_ble_gatt.hpp"

#include <cstring>
#include "btstack.h"
#include "hardware/sync.h"
#include "pico/async_context.h"
#include "pico/cyw43_arch.h"
#include "spldsl.h" // Generated from spldsl.gatt.in

namespace spldsl::pico {

namespace {

PicoBleGatt* g_ble = nullptr;
btstack_packet_callback_registration_t g_hci_cb;
uint8_t g_adv_data[31];
uint8_t g_adv_len = 0;

void build_adv_data(const char* name) {
    size_t nlen = std::strlen(name);
    if (nlen > 24) nlen = 24;
    size_t idx = 0;
    g_adv_data[idx++] = 0x02;
    g_adv_data[idx++] = BLUETOOTH_DATA_TYPE_FLAGS;
    g_adv_data[idx++] = 0x06;
    g_adv_data[idx++] = static_cast<uint8_t>(nlen + 1);
    g_adv_data[idx++] = BLUETOOTH_DATA_TYPE_COMPLETE_LOCAL_NAME;
    std::memcpy(g_adv_data + idx, name, nlen);
    idx += nlen;
    g_adv_len = static_cast<uint8_t>(idx);
}

} // namespace

int PicoBleGatt::att_write_cb(uint16_t con_handle, uint16_t att_handle, uint16_t,
                              uint16_t, uint8_t* buffer, uint16_t buffer_size) {
    if (!g_ble || !buffer || buffer_size == 0) return 0;
    g_ble->con_handle_ = con_handle;

    if (att_handle == ATT_CHARACTERISTIC_7E570002_5B1D_4D51_A100_000000000001_01_VALUE_HANDLE) {
        // Lock-free SPSC push (runs in BTstack PendSV IRQ — never block on a mutex!).
        size_t head = g_ble->tx_head_;
        size_t next = (head + 1) % kQueueDepth;
        if (next != g_ble->tx_tail_) {
            uint16_t n = (buffer_size > 256) ? 256 : buffer_size;
            std::memcpy(g_ble->tx_q_[head].data, buffer, n);
            g_ble->tx_q_[head].len = n;
            __dmb();
            g_ble->tx_head_ = next;
        }
    } else if (att_handle == ATT_CHARACTERISTIC_7E570003_5B1D_4D51_A100_000000000001_01_CLIENT_CONFIGURATION_HANDLE) {
        if (buffer_size >= 2) {
            g_ble->rx_notify_enabled_ =
                (little_endian_read_16(buffer, 0) == GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION);
        }
    } else if (att_handle == ATT_CHARACTERISTIC_7E570004_5B1D_4D51_A100_000000000001_01_CLIENT_CONFIGURATION_HANDLE) {
        if (buffer_size >= 2) {
            g_ble->stats_notify_enabled_ =
                (little_endian_read_16(buffer, 0) == GATT_CLIENT_CHARACTERISTICS_CONFIGURATION_NOTIFICATION);
        }
    }
    return 0;
}

void PicoBleGatt::packet_handler(uint8_t packet_type, uint16_t, uint8_t* packet, uint16_t) {
    if (packet_type != HCI_EVENT_PACKET) return;
    switch (hci_event_packet_get_type(packet)) {
        case BTSTACK_EVENT_STATE:
            if (btstack_event_state_get_state(packet) == HCI_STATE_WORKING) {
                bd_addr_t null_addr = {};
                gap_advertisements_set_params(0x0030, 0x0060, 0, 0, null_addr, 0x07, 0x00);
                gap_advertisements_set_data(g_adv_len, g_adv_data);
                gap_advertisements_enable(1);
            }
            break;
        case HCI_EVENT_DISCONNECTION_COMPLETE:
            if (g_ble) {
                g_ble->con_handle_ = 0xFFFF;
                g_ble->rx_notify_enabled_ = false;
                g_ble->stats_notify_enabled_ = false;
                g_ble->rx_tail_ = g_ble->rx_head_;
            }
            gap_advertisements_enable(1);
            break;
        default:
            break;
    }
}

bool PicoBleGatt::init(const char* device_name, TxCallback on_tx_write) {
    g_ble = this;
    on_tx_write_ = std::move(on_tx_write);
    build_adv_data(device_name);

    if (cyw43_arch_init()) return false;

    async_context_t* ctx = cyw43_arch_async_context();
    async_context_acquire_lock_blocking(ctx);
    l2cap_init();
    sm_init();
    att_server_init(profile_data, nullptr, att_write_cb);

    g_hci_cb.callback = &packet_handler;
    hci_add_event_handler(&g_hci_cb);
    hci_power_control(HCI_POWER_ON);
    async_context_release_lock(ctx);
    return true;
}

bool PicoBleGatt::send_rx_notification(const uint8_t* data, size_t len) {
    if (!data || len == 0 || len > 256) return false;
    if (!rx_notify_enabled_) return false;
    // Serialize with the disconnect callback so a new subscriber never
    // receives another connection's queued text, ACKs or audio.
    auto* ctx = cyw43_arch_async_context();
    async_context_acquire_lock_blocking(ctx);
    const size_t next = (rx_head_ + 1) % kQueueDepth;
    const bool queued = rx_notify_enabled_ && next != rx_tail_;
    if (queued) {
        std::memcpy(rx_q_[rx_head_].data, data, len);
        rx_q_[rx_head_].len = static_cast<uint16_t>(len);
        rx_head_ = next;
    }
    async_context_release_lock(ctx);
    return queued;
}

bool PicoBleGatt::send_stats_notification(const uint8_t* data, size_t len) {
    if (!data || len == 0 || len > 256) return false;
    std::memcpy(stats_latest_.data, data, len);
    stats_latest_.len = static_cast<uint16_t>(len);
    stats_latest_.valid = true;
    return true;
}

bool PicoBleGatt::pop_ble_tx(uint8_t* out_buf, size_t max_len, size_t& out_len) {
    size_t tail = tx_tail_;
    if (tail == tx_head_) return false;
    __dmb();
    uint16_t n = tx_q_[tail].len;
    if (n > max_len) n = static_cast<uint16_t>(max_len);
    std::memcpy(out_buf, tx_q_[tail].data, n);
    out_len = n;
    __dmb();
    tx_tail_ = (tail + 1) % kQueueDepth;
    return true;
}

void PicoBleGatt::poll() {
    uint16_t handle = con_handle_;
    if (handle == 0xFFFF) return;

    // Check if we even have anything to notify before acquiring the BTstack lock.
    bool has_rx = rx_notify_enabled_ && (rx_tail_ != rx_head_);
    bool has_stats = stats_notify_enabled_ && stats_latest_.valid;
    if (!has_rx && !has_stats) return;

    async_context_t* ctx = cyw43_arch_async_context();
    async_context_acquire_lock_blocking(ctx);

    handle = con_handle_;
    if (handle != 0xFFFF && att_server_can_send_packet_now(handle)) {
        if (rx_notify_enabled_ && rx_tail_ != rx_head_) {
            uint16_t len = rx_q_[rx_tail_].len;
            const auto status = att_server_notify(handle,
                              ATT_CHARACTERISTIC_7E570003_5B1D_4D51_A100_000000000001_01_VALUE_HANDLE,
                              rx_q_[rx_tail_].data, len);
            if (status == ERROR_CODE_SUCCESS) rx_tail_ = (rx_tail_ + 1) % kQueueDepth;
        } else if (stats_notify_enabled_ && stats_latest_.valid) {
            const auto status = att_server_notify(handle,
                              ATT_CHARACTERISTIC_7E570004_5B1D_4D51_A100_000000000001_01_VALUE_HANDLE,
                              stats_latest_.data, stats_latest_.len);
            if (status == ERROR_CODE_SUCCESS) stats_latest_.valid = false;
        }
    }

    async_context_release_lock(ctx);
}

} // namespace spldsl::pico
