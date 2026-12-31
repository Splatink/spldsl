#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include "net_types.hpp"
#include "spldsl/config.hpp"

namespace spldsl {

struct PersistedConfigV7 {
    static constexpr uint32_t kMagic = 0x53504C43u; // "SPLC"
    static constexpr uint16_t kVersion = 7;
    static constexpr size_t kHostnameBytes = 25;

    uint32_t magic = kMagic;
    uint16_t version = kVersion;
    uint16_t reserved = 0;
    char hostname[kHostnameBytes] = {};
    uint8_t role = static_cast<uint8_t>(NodeRole::Master);
    uint8_t admin_up = 1;
    uint8_t snr_margin_db = 4;
    uint8_t max_mod_bits = 6;
    uint8_t sra_enabled = 1;
    uint8_t phy_mode = static_cast<uint8_t>(PhyMode::Dmt);
    uint8_t operating_mode = static_cast<uint8_t>(OperatingMode::Glite);
    uint32_t tone_mask = kDefaultToneMask;
    uint32_t tdd_slot_us = 120000;
    uint32_t stats_interval_us = 250000;

    uint8_t wifi_admin_up = 0;
    char wifi_ssid[kMaxWifiSsidLen + 1] = {};
    char wifi_psk[kMaxWifiPskLen + 1] = {};

    uint8_t dslam_vpi = 8;
    uint16_t dslam_vci = 35;
    uint8_t dslam_encap = static_cast<uint8_t>(dslam::AtmEncap::Auto);
    uint32_t dslam_local_ip = dslam::kDefaultLocalIp;
    uint32_t dslam_peer_ip = dslam::kDefaultPeerIp;
    dslam::PppAccount ppp_accounts[dslam::kMaxPppAccounts] = {};

    uint32_t crc32 = 0;
};

struct PersistedConfig {
    static constexpr uint32_t kMagic = 0x53504C43u; // "SPLC"
    static constexpr uint16_t kVersion = 8;
    static constexpr size_t kHostnameBytes = 25;

    uint32_t magic = kMagic;
    uint16_t version = kVersion;
    uint16_t reserved = 0;
    char hostname[kHostnameBytes] = {};
    uint8_t role = static_cast<uint8_t>(NodeRole::Master);
    uint8_t admin_up = 1;
    uint8_t snr_margin_db = 4;
    uint8_t max_mod_bits = 6;
    uint8_t sra_enabled = 1;
    uint8_t phy_mode = static_cast<uint8_t>(PhyMode::Dmt);
    uint8_t operating_mode = static_cast<uint8_t>(OperatingMode::Glite);
    uint32_t tone_mask = kDefaultToneMask;
    uint32_t tdd_slot_us = 120000;
    uint32_t stats_interval_us = 250000;

    // Master Wi-Fi uplink configuration (interface Wlan0)
    uint8_t wifi_admin_up = 0;
    char wifi_ssid[kMaxWifiSsidLen + 1] = {};
    char wifi_psk[kMaxWifiPskLen + 1] = {};

    // Master DSLAM ATM PVC + PPPoE BRAS configuration (interface DSL0 + global username)
    uint8_t dslam_vpi = 8;
    uint16_t dslam_vci = 35;
    uint8_t dslam_encap = static_cast<uint8_t>(dslam::AtmEncap::Auto);
    uint32_t dslam_local_ip = dslam::kDefaultLocalIp;
    uint32_t dslam_peer_ip = dslam::kDefaultPeerIp;
    dslam::PppAccount ppp_accounts[dslam::kMaxPppAccounts] = {
        {"otenet@otenet.gr", "otenet"},
        {},
        {},
        {},
    };

    // IPv6 configuration (Master: Disabled/NdpProxy/Nat66/UlaOnly; Slave: 0=disabled, non-zero=enabled)
    uint8_t ipv6_mode = static_cast<uint8_t>(ipv6::Ipv6Mode::NdpProxy);
    uint8_t ipv6_ula_prefix[16] = {
        0xFD, 0x53, 0x50, 0x4C, 0x44, 0x53, 0x00, 0x01,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };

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
        wifi_ssid[kMaxWifiSsidLen] = '\0';
        wifi_psk[kMaxWifiPskLen] = '\0';
        for (size_t i = 0; i < dslam::kMaxPppAccounts; ++i) {
            ppp_accounts[i].username[dslam::kMaxPppUserLen] = '\0';
            ppp_accounts[i].password[dslam::kMaxPppPassLen] = '\0';
        }
        crc32 = compute_crc32(reinterpret_cast<const uint8_t*>(this), offsetof(PersistedConfig, crc32));
    }

    bool is_valid() const {
        if (magic != kMagic || version != kVersion) return false;
        if (role != static_cast<uint8_t>(NodeRole::Master) && role != static_cast<uint8_t>(NodeRole::Slave)) {
            return false;
        }
        if (snr_margin_db > 12) return false;
        if (max_mod_bits < 1 || max_mod_bits > 8) return false;
        if (phy_mode > static_cast<uint8_t>(PhyMode::Css)) return false;
        if (operating_mode > static_cast<uint8_t>(OperatingMode::Auto)) return false;
        if (tdd_slot_us < 50000 || tdd_slot_us > 500000) return false;
        if (stats_interval_us < 100000 || stats_interval_us > 2000000) return false;
        if (dslam_vci < 32) return false;
        if (dslam_encap > static_cast<uint8_t>(dslam::AtmEncap::VcMux)) return false;
        if (dslam_local_ip == 0 || dslam_peer_ip == 0 || dslam_local_ip == dslam_peer_ip) return false;
        if (ipv6_mode > static_cast<uint8_t>(ipv6::Ipv6Mode::UlaOnly)) return false;
        uint32_t expected = compute_crc32(reinterpret_cast<const uint8_t*>(this), offsetof(PersistedConfig, crc32));
        return crc32 == expected;
    }

    static bool migrate_v7(const uint8_t* raw, size_t raw_len, PersistedConfig& out) {
        if (!raw || raw_len < sizeof(PersistedConfigV7)) return false;
        PersistedConfigV7 v7{};
        std::memcpy(&v7, raw, sizeof(PersistedConfigV7));
        if (v7.magic != PersistedConfigV7::kMagic || v7.version != PersistedConfigV7::kVersion) {
            return false;
        }
        const uint32_t expected = compute_crc32(reinterpret_cast<const uint8_t*>(&v7),
                                                offsetof(PersistedConfigV7, crc32));
        if (v7.crc32 != expected) return false;

        out = PersistedConfig{};
        std::memcpy(out.hostname, v7.hostname, sizeof(out.hostname));
        out.role = v7.role;
        out.admin_up = v7.admin_up;
        out.snr_margin_db = v7.snr_margin_db;
        out.max_mod_bits = v7.max_mod_bits;
        out.sra_enabled = v7.sra_enabled;
        out.phy_mode = v7.phy_mode;
        out.operating_mode = v7.operating_mode;
        out.tone_mask = v7.tone_mask;
        out.tdd_slot_us = v7.tdd_slot_us;
        out.stats_interval_us = v7.stats_interval_us;
        out.wifi_admin_up = v7.wifi_admin_up;
        std::memcpy(out.wifi_ssid, v7.wifi_ssid, sizeof(out.wifi_ssid));
        std::memcpy(out.wifi_psk, v7.wifi_psk, sizeof(out.wifi_psk));
        out.dslam_vpi = v7.dslam_vpi;
        out.dslam_vci = v7.dslam_vci;
        out.dslam_encap = v7.dslam_encap;
        out.dslam_local_ip = v7.dslam_local_ip;
        out.dslam_peer_ip = v7.dslam_peer_ip;
        std::memcpy(out.ppp_accounts, v7.ppp_accounts, sizeof(out.ppp_accounts));
        out.ipv6_mode = static_cast<uint8_t>(ipv6::Ipv6Mode::NdpProxy);
        std::memcpy(out.ipv6_ula_prefix, ipv6::kDefaultUlaPrefix.b, 16);
        out.finalize_crc();
        return out.is_valid();
    }

    ModemConfig to_modem_config() const {
        ModemConfig cfg;
        cfg.role = static_cast<NodeRole>(role);
        cfg.admin_up = (admin_up != 0);
        cfg.snr_margin_db = snr_margin_db;
        cfg.max_mod_bits = max_mod_bits;
        cfg.sra_enabled = (sra_enabled != 0);
        cfg.phy_mode = static_cast<PhyMode>(phy_mode);
        cfg.operating_mode = static_cast<OperatingMode>(operating_mode);
        cfg.tone_mask = tone_mask & kDefaultToneMask;
        cfg.tdd_slot_us = tdd_slot_us;
        cfg.stats_interval_us = stats_interval_us;
        return cfg;
    }

    WifiConfig to_wifi_config() const {
        WifiConfig out{};
        out.admin_up = (wifi_admin_up != 0);
        std::strncpy(out.ssid, wifi_ssid, kMaxWifiSsidLen);
        out.ssid[kMaxWifiSsidLen] = '\0';
        std::strncpy(out.psk, wifi_psk, kMaxWifiPskLen);
        out.psk[kMaxWifiPskLen] = '\0';
        return out;
    }

    dslam::DslamConfig to_dslam_config() const {
        dslam::DslamConfig out{};
        out.enabled = true;
        out.vpi = dslam_vpi;
        out.vci = dslam_vci;
        out.encap = static_cast<dslam::AtmEncap>(dslam_encap);
        out.local_ip = dslam_local_ip;
        out.peer_ip = dslam_peer_ip;
        out.ipv6_mode = static_cast<ipv6::Ipv6Mode>(ipv6_mode);
        std::memcpy(out.ipv6_ula_prefix.b, ipv6_ula_prefix, 16);
        if (out.ipv6_ula_prefix.is_zero()) out.ipv6_ula_prefix = ipv6::kDefaultUlaPrefix;
        for (size_t i = 0; i < dslam::kMaxPppAccounts; ++i) {
            std::strncpy(out.accounts[i].username, ppp_accounts[i].username, dslam::kMaxPppUserLen);
            out.accounts[i].username[dslam::kMaxPppUserLen] = '\0';
            std::strncpy(out.accounts[i].password, ppp_accounts[i].password, dslam::kMaxPppPassLen);
            out.accounts[i].password[dslam::kMaxPppPassLen] = '\0';
        }
        return out;
    }

    cpe::CpeConfig to_cpe_config() const {
        cpe::CpeConfig out{};
        out.enabled = true;
        out.vpi = dslam_vpi;
        out.vci = dslam_vci;
        out.encap = static_cast<dslam::AtmEncap>(dslam_encap);
        out.lan_ip = (dslam_local_ip != 0 && dslam_local_ip != dslam::kDefaultLocalIp)
                         ? dslam_local_ip
                         : cpe::kDefaultLanIp;
        out.ipv6_enabled = (ipv6_mode != static_cast<uint8_t>(ipv6::Ipv6Mode::Disabled));
        if (ppp_accounts[0].username[0]) {
            std::strncpy(out.username, ppp_accounts[0].username, dslam::kMaxPppUserLen);
            out.username[dslam::kMaxPppUserLen] = '\0';
            std::strncpy(out.password, ppp_accounts[0].password, dslam::kMaxPppPassLen);
            out.password[dslam::kMaxPppPassLen] = '\0';
        }
        return out;
    }

    static PersistedConfig from_state(const char* host,
                                      const ModemConfig& cfg,
                                      const WifiConfig& wifi = WifiConfig{},
                                      const dslam::DslamConfig& dslam = dslam::DslamConfig{}) {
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
        out.operating_mode = static_cast<uint8_t>(cfg.operating_mode);
        out.tone_mask = cfg.tone_mask & kDefaultToneMask;
        out.tdd_slot_us = cfg.tdd_slot_us;
        out.stats_interval_us = cfg.stats_interval_us;

        out.wifi_admin_up = wifi.admin_up ? 1 : 0;
        std::strncpy(out.wifi_ssid, wifi.ssid, kMaxWifiSsidLen);
        out.wifi_ssid[kMaxWifiSsidLen] = '\0';
        std::strncpy(out.wifi_psk, wifi.psk, kMaxWifiPskLen);
        out.wifi_psk[kMaxWifiPskLen] = '\0';

        out.dslam_vpi = dslam.vpi;
        out.dslam_vci = dslam.vci;
        out.dslam_encap = static_cast<uint8_t>(dslam.encap);
        out.dslam_local_ip = dslam.local_ip;
        out.dslam_peer_ip = dslam.peer_ip;
        out.ipv6_mode = static_cast<uint8_t>(dslam.ipv6_mode);
        std::memcpy(out.ipv6_ula_prefix,
                    dslam.ipv6_ula_prefix.is_zero() ? ipv6::kDefaultUlaPrefix.b : dslam.ipv6_ula_prefix.b, 16);
        for (size_t i = 0; i < dslam::kMaxPppAccounts; ++i) {
            std::strncpy(out.ppp_accounts[i].username, dslam.accounts[i].username, dslam::kMaxPppUserLen);
            out.ppp_accounts[i].username[dslam::kMaxPppUserLen] = '\0';
            std::strncpy(out.ppp_accounts[i].password, dslam.accounts[i].password, dslam::kMaxPppPassLen);
            out.ppp_accounts[i].password[dslam::kMaxPppPassLen] = '\0';
        }

        out.finalize_crc();
        return out;
    }

    static PersistedConfig from_slave_state(const char* host,
                                            const ModemConfig& cfg,
                                            const WifiConfig& wifi,
                                            const cpe::CpeConfig& cpe) {
        dslam::DslamConfig d{};
        d.vpi = cpe.vpi;
        d.vci = cpe.vci;
        d.encap = cpe.encap;
        d.local_ip = cpe.lan_ip ? cpe.lan_ip : cpe::kDefaultLanIp;
        d.peer_ip = d.local_ip ^ 1u;
        if (d.peer_ip == 0) d.peer_ip = d.local_ip ^ 2u;
        d.ipv6_mode = cpe.ipv6_enabled ? ipv6::Ipv6Mode::NdpProxy : ipv6::Ipv6Mode::Disabled;
        d.ipv6_ula_prefix = ipv6::kDefaultUlaPrefix;
        std::strncpy(d.accounts[0].username, cpe.username, dslam::kMaxPppUserLen);
        d.accounts[0].username[dslam::kMaxPppUserLen] = '\0';
        std::strncpy(d.accounts[0].password, cpe.password, dslam::kMaxPppPassLen);
        d.accounts[0].password[dslam::kMaxPppPassLen] = '\0';
        for (size_t i = 1; i < dslam::kMaxPppAccounts; ++i) d.accounts[i] = dslam::PppAccount{};
        return from_state(host, cfg, wifi, d);
    }
};

struct ConfigStoreOps {
    bool (*load)(PersistedConfig& out, void* user) = nullptr;
    bool (*save)(const PersistedConfig& cfg, void* user) = nullptr;
    bool (*erase)(void* user) = nullptr;
    void* user = nullptr;
};

} // namespace spldsl
