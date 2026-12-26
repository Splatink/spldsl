#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include "spldsl/config.hpp"
#include "usb_net.hpp"

namespace spldsl {

struct PersistedConfig {
    static constexpr uint32_t kMagic = 0x53504C43u; // "SPLC"
    static constexpr uint16_t kVersion = 4;
    static constexpr size_t kHostnameBytes = 25;

    uint32_t magic = kMagic;
    uint16_t version = kVersion;
    uint16_t reserved = 0;
    char hostname[kHostnameBytes] = {};
    uint8_t role = static_cast<uint8_t>(NodeRole::Master);
    uint8_t admin_up = 1;
    uint8_t snr_margin_db = 2;
    uint8_t max_mod_bits = 6;
    uint8_t sra_enabled = 1;
    uint8_t phy_mode = static_cast<uint8_t>(PhyMode::Dmt);
    uint8_t dhcp_enabled = 1;
    uint8_t eth_admin_up = 1;
    uint8_t padding[3] = {}; // Preserve v4 offsets and make CRC comparisons deterministic.
    uint32_t tone_mask = kDefaultToneMask;
    uint32_t tdd_slot_us = 120000;
    uint32_t stats_interval_us = 250000;
    uint32_t ip_addr = 0x0A4D0001u; // 10.77.0.1 (Master) / 10.77.0.2 (Slave)
    uint32_t netmask = 0xFFFFFF00u; // 255.255.255.0
    uint32_t gateway = 0;           // 0.0.0.0 (omitted from DHCP)
    uint32_t crc32 = 0;

    static uint32_t compute_crc32(const uint8_t* data, size_t len) {
        uint32_t crc = 0xFFFFFFFFu;
        for (size_t i = 0; i < len; ++i) {
            crc ^= data[i];
            for (int b = 0; b < 8; ++b) {
                crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
            }
        }
        return ~crc;
    }

    void finalize_crc() {
        magic = kMagic;
        version = kVersion;
        reserved = 0;
        hostname[kHostnameBytes - 1] = '\0';
        crc32 = compute_crc32(reinterpret_cast<const uint8_t*>(this), offsetof(PersistedConfig, crc32));
    }

    bool is_valid() const {
        if (magic != kMagic || version != kVersion) return false;
        if (role != static_cast<uint8_t>(NodeRole::Master) && role != static_cast<uint8_t>(NodeRole::Slave)) {
            return false;
        }
        if (snr_margin_db > 12) return false;
        if (max_mod_bits != 1 && max_mod_bits != 2 && max_mod_bits != 4 && max_mod_bits != 6) return false;
        if (phy_mode > static_cast<uint8_t>(PhyMode::Digital)) return false;
        if (tdd_slot_us < 50000 || tdd_slot_us > 500000) return false;
        if (stats_interval_us < 100000 || stats_interval_us > 2000000) return false;
        if (ip_addr != 0 && !is_valid_netmask(netmask)) return false;
        uint32_t expected = compute_crc32(reinterpret_cast<const uint8_t*>(this), offsetof(PersistedConfig, crc32));
        return crc32 == expected;
    }

    ModemConfig to_modem_config() const {
        ModemConfig cfg;
        cfg.role = static_cast<NodeRole>(role);
        cfg.admin_up = (admin_up != 0);
        cfg.snr_margin_db = snr_margin_db;
        cfg.max_mod_bits = max_mod_bits;
        cfg.sra_enabled = (sra_enabled != 0);
        cfg.phy_mode = static_cast<PhyMode>(phy_mode);
        cfg.tone_mask = tone_mask & kDefaultToneMask;
        cfg.tdd_slot_us = tdd_slot_us;
        cfg.stats_interval_us = stats_interval_us;
        return cfg;
    }

    NetConfig to_net_config() const {
        NetConfig nc;
        nc.ip_addr = ip_addr;
        nc.netmask = (netmask != 0) ? netmask : 0xFFFFFF00u;
        nc.gateway = gateway;
        nc.dhcp_enabled = (dhcp_enabled != 0);
        nc.admin_up = (eth_admin_up != 0);
        return nc;
    }

    static PersistedConfig from_state(const char* host, const ModemConfig& cfg,
                                      const NetConfig& net_cfg = NetConfig{}) {
        PersistedConfig out{};
        if (host) {
            std::strncpy(out.hostname, host, kHostnameBytes - 1);
            out.hostname[kHostnameBytes - 1] = '\0';
        }
        out.role = static_cast<uint8_t>(cfg.role == NodeRole::Slave ? NodeRole::Slave : NodeRole::Master);
        out.admin_up = cfg.admin_up ? 1 : 0;
        out.snr_margin_db = cfg.snr_margin_db;
        out.max_mod_bits = cfg.max_mod_bits;
        out.sra_enabled = cfg.sra_enabled ? 1 : 0;
        out.phy_mode = static_cast<uint8_t>(cfg.phy_mode);
        out.dhcp_enabled = net_cfg.dhcp_enabled ? 1 : 0;
        out.eth_admin_up = net_cfg.admin_up ? 1 : 0;
        out.tone_mask = cfg.tone_mask & kDefaultToneMask;
        out.tdd_slot_us = cfg.tdd_slot_us;
        out.stats_interval_us = cfg.stats_interval_us;
        out.ip_addr = net_cfg.ip_addr;
        out.netmask = net_cfg.netmask;
        out.gateway = net_cfg.gateway;
        out.finalize_crc();
        return out;
    }
};

struct ConfigStoreOps {
    bool (*load)(PersistedConfig& out, void* user) = nullptr;
    bool (*save)(const PersistedConfig& cfg, void* user) = nullptr;
    bool (*erase)(void* user) = nullptr;
    void* user = nullptr;
};

} // namespace spldsl
