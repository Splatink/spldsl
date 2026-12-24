#include <cstdio>
#include <cstring>
#include "pico/stdlib.h"
#include "pico_ble_gatt.hpp"
#include "pico_line_hal.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/modem.hpp"

namespace {

spldsl::pico::PicoClockHal g_clock_hal;
spldsl::pico::PicoLineHal g_line_hal(26); // GPIO26 (ADC0) + GND
spldsl::pico::PicoBleGatt g_ble_hal;

class LoggingBleBridge : public spldsl::IBleHal {
public:
    bool send_rx_notification(const uint8_t* data, size_t len) override {
        if (len >= 3) {
            auto type = static_cast<spldsl::BleMsgType>(data[0]);
            if (type == spldsl::BleMsgType::Text) {
                uint16_t seq = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
                std::printf("[%s] RX_TEXT seq=%u msg=\"%.*s\"\n",
                            SPLDSL_BLE_NAME, (unsigned)seq, (int)(len - 3),
                            reinterpret_cast<const char*>(data + 3));
            } else if (type == spldsl::BleMsgType::TextAck) {
                uint16_t seq = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
                std::printf("[%s] RX_ACK seq=%u\n", SPLDSL_BLE_NAME, (unsigned)seq);
            } else if (type == spldsl::BleMsgType::Voice) {
                std::printf("[%s] RX_VOICE mode=%u seq=%u len=%u\n",
                            SPLDSL_BLE_NAME, (unsigned)data[1], (unsigned)data[2], (unsigned)(len - 3));
            }
        }
        return g_ble_hal.send_rx_notification(data, len);
    }

    bool send_stats_notification(const uint8_t* data, size_t len) override {
        return g_ble_hal.send_stats_notification(data, len);
    }
};

LoggingBleBridge g_ble_bridge;

} // namespace

int main() {
    stdio_init_all();

    g_ble_hal.init(SPLDSL_BLE_NAME, nullptr);
    g_line_hal.init();

    spldsl::ModemConfig cfg;
#if SPLDSL_IS_MASTER
    cfg.role = spldsl::NodeRole::Master;
#else
    cfg.role = spldsl::NodeRole::Slave;
#endif
    cfg.active_tier = spldsl::PhyTier::Tier3_Manchester; // Manual selection (default Tier 3)
    cfg.tdd_slot_us = 360000; // 360 ms timeout fallback (> full sync RTT so Master never aborts its own RX)

    static spldsl::Modem modem(g_line_hal, g_ble_bridge, g_clock_hal, cfg);

    uint8_t ble_rx_buf[256];
    uint16_t test_seq = 1;
    uint8_t voice_test_seq = 1;
    uint64_t last_log_us = 0;

    while (true) {
        g_ble_hal.poll();

        size_t len = 0;
        while (g_ble_hal.pop_ble_tx(ble_rx_buf, sizeof(ble_rx_buf), len)) {
            modem.on_ble_tx_write(ble_rx_buf, len);
        }

        // Non-blocking USB serial test commands: '1'/'2'/'3' switch manual PHY tier, 't' sends ARQ test message.
        int ch = getchar_timeout_us(0);
        if (ch != PICO_ERROR_TIMEOUT) {
            if (ch == '1' || ch == '2' || ch == '3') {
                uint8_t cfg_pkt[3] = {
                    static_cast<uint8_t>(spldsl::BleMsgType::Config),
                    static_cast<uint8_t>(ch - '0'),
#if SPLDSL_IS_MASTER
                    static_cast<uint8_t>(spldsl::NodeRole::Master)
#else
                    static_cast<uint8_t>(spldsl::NodeRole::Slave)
#endif
                };
                modem.on_ble_tx_write(cfg_pkt, sizeof(cfg_pkt));
                std::printf("[%s] MANUAL_TIER=%c\n", SPLDSL_BLE_NAME, (char)ch);
            } else if (ch == 't') {
                const char* msg = "PING_WIRE_OK";
                auto pkt = spldsl::make_ble_text_packet(test_seq++, reinterpret_cast<const uint8_t*>(msg), std::strlen(msg));
                modem.on_ble_tx_write(pkt.data(), pkt.size());
                std::printf("[%s] TX_TEST_SENT seq=%u\n", SPLDSL_BLE_NAME, (unsigned)(test_seq - 1));
            } else if (ch == 'v') {
                // Inject a real 8-byte LPC-1280 voice frame onto the wire for hardware voice testing.
                uint8_t lpc_frame[8] = {180, static_cast<uint8_t>(0x80 | 48), 0x82, 0x08, 0x20, 0x82, 0x08, 0x20};
                auto pkt = spldsl::make_ble_voice_packet(0x02, voice_test_seq++, lpc_frame, sizeof(lpc_frame));
                modem.on_ble_tx_write(pkt.data(), pkt.size());
                std::printf("[%s] TX_VOICE_SENT seq=%u\n", SPLDSL_BLE_NAME, (unsigned)(voice_test_seq - 1));
            }
        }

        modem.tick();

        uint64_t now = g_clock_hal.now_us();
        if (now - last_log_us >= 1000000) {
            last_log_us = now;
            const auto& st = modem.stats();
            std::printf("[%s] link=%d tier=%d tx=%lu rx=%lu crc=%lu vpp=%.0fmV dc=%.0fmV snr=%.1fdB rtt=%ums\n",
                        SPLDSL_BLE_NAME, (int)st.link_state, (int)st.active_tier,
                        (unsigned long)st.tx_frames_total, (unsigned long)st.rx_frames_total,
                        (unsigned long)st.crc_errors_total, st.signal_vpp_mv, st.dc_offset_mv,
                        st.snr_db, (unsigned)st.rtt_ms);
        }
        tight_loop_contents();
    }
    return 0;
}
