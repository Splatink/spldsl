// Standalone zero-dependency RFC 6455 WebSocket 2-node Copper/Fence Simulator Server.
// Hosts two virtual SPLDSL nodes (Node A on /nodeA, Node B on /nodeB) connected over a live
// ChannelModel so two browser tabs can connect, chat, voice-call, and drag wire-impairment sliders.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "channel_model.hpp"
#include "spldsl/ble_protocol.hpp"
#include "spldsl/modem.hpp"
#include "virtual_hal.hpp"

using namespace spldsl;
using namespace spldsl::sim;

namespace {

// Minimal SHA-1 for RFC 6455 WebSocket handshake.
void sha1(const uint8_t* data, size_t len, uint8_t out[20]) {
    uint32_t h0 = 0x67452301, h1 = 0xEFCDAB89, h2 = 0x98BADCFE, h3 = 0x10325476, h4 = 0xC3D2E1F0;
    std::vector<uint8_t> msg(data, data + len);
    msg.push_back(0x80);
    while ((msg.size() % 64) != 56) msg.push_back(0);
    uint64_t bit_len = static_cast<uint64_t>(len) * 8;
    for (int i = 7; i >= 0; --i) msg.push_back(static_cast<uint8_t>((bit_len >> (i * 8)) & 0xFF));

    auto rol = [](uint32_t v, int bits) { return (v << bits) | (v >> (32 - bits)); };

    for (size_t chunk = 0; chunk < msg.size(); chunk += 64) {
        uint32_t w[80];
        for (int i = 0; i < 16; ++i) {
            w[i] = (uint32_t(msg[chunk + i * 4]) << 24) | (uint32_t(msg[chunk + i * 4 + 1]) << 16) |
                   (uint32_t(msg[chunk + i * 4 + 2]) << 8) | uint32_t(msg[chunk + i * 4 + 3]);
        }
        for (int i = 16; i < 80; ++i) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        uint32_t a = h0, b = h1, c = h2, d = h3, e = h4;
        for (int i = 0; i < 80; ++i) {
            uint32_t f = 0, k = 0;
            if (i < 20) { f = (b & c) | ((~b) & d); k = 0x5A827999; }
            else if (i < 40) { f = b ^ c ^ d; k = 0x6ED9EBA1; }
            else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDC; }
            else { f = b ^ c ^ d; k = 0xCA62C1D6; }
            uint32_t temp = rol(a, 5) + f + e + k + w[i];
            e = d; d = c; c = rol(b, 30); b = a; a = temp;
        }
        h0 += a; h1 += b; h2 += c; h3 += d; h4 += e;
    }
    uint32_t hs[5] = {h0, h1, h2, h3, h4};
    for (int i = 0; i < 5; ++i) {
        out[i * 4] = (hs[i] >> 24) & 0xFF;
        out[i * 4 + 1] = (hs[i] >> 16) & 0xFF;
        out[i * 4 + 2] = (hs[i] >> 8) & 0xFF;
        out[i * 4 + 3] = hs[i] & 0xFF;
    }
}

std::string base64_encode(const uint8_t* data, size_t len) {
    static const char* kTbl = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    for (size_t i = 0; i < len; i += 3) {
        uint32_t v = uint32_t(data[i]) << 16;
        if (i + 1 < len) v |= uint32_t(data[i + 1]) << 8;
        if (i + 2 < len) v |= uint32_t(data[i + 2]);
        out.push_back(kTbl[(v >> 18) & 0x3F]);
        out.push_back(kTbl[(v >> 12) & 0x3F]);
        out.push_back((i + 1 < len) ? kTbl[(v >> 6) & 0x3F] : '=');
        out.push_back((i + 2 < len) ? kTbl[v & 0x3F] : '=');
    }
    return out;
}

bool ws_send_frame(int fd, uint8_t opcode, const uint8_t* data, size_t len) {
    if (fd < 0) return false;
    std::vector<uint8_t> frame;
    frame.push_back(0x80 | (opcode & 0x0F));
    if (len < 126) {
        frame.push_back(static_cast<uint8_t>(len));
    } else if (len < 65536) {
        frame.push_back(126);
        frame.push_back(static_cast<uint8_t>((len >> 8) & 0xFF));
        frame.push_back(static_cast<uint8_t>(len & 0xFF));
    } else {
        return false;
    }
    frame.insert(frame.end(), data, data + len);
    ssize_t sent = send(fd, frame.data(), frame.size(), MSG_NOSIGNAL);
    return sent == static_cast<ssize_t>(frame.size());
}

bool read_exact(int fd, uint8_t* buf, size_t n) {
    size_t got = 0;
    while (got < n) {
        ssize_t r = recv(fd, buf + got, n - got, 0);
        if (r <= 0) return false;
        got += static_cast<size_t>(r);
    }
    return true;
}

bool ws_read_frame(int fd, uint8_t& opcode, std::vector<uint8_t>& payload) {
    uint8_t hdr[2];
    if (!read_exact(fd, hdr, 2)) return false;
    opcode = hdr[0] & 0x0F;
    bool masked = (hdr[1] & 0x80) != 0;
    size_t len = hdr[1] & 0x7F;
    if (len == 126) {
        uint8_t ext[2];
        if (!read_exact(fd, ext, 2)) return false;
        len = (size_t(ext[0]) << 8) | ext[1];
    } else if (len == 127) {
        uint8_t ext[8];
        if (!read_exact(fd, ext, 8)) return false;
        len = (size_t(ext[6]) << 8) | ext[7];
    }
    uint8_t mask[4] = {0, 0, 0, 0};
    if (masked && !read_exact(fd, mask, 4)) return false;
    payload.resize(len);
    if (len > 0 && !read_exact(fd, payload.data(), len)) return false;
    if (masked) {
        for (size_t i = 0; i < len; ++i) payload[i] ^= mask[i % 4];
    }
    return true;
}

float parse_json_float(const std::string& s, const std::string& key, float fallback) {
    auto pos = s.find("\"" + key + "\"");
    if (pos == std::string::npos) return fallback;
    pos = s.find(':', pos);
    if (pos == std::string::npos) return fallback;
    try { return std::stof(s.substr(pos + 1)); } catch (...) { return fallback; }
}

class RealClockHal : public IClockHal {
public:
    RealClockHal() : start_(std::chrono::steady_clock::now()) {}
    uint64_t now_us() const override {
        auto d = std::chrono::steady_clock::now() - start_;
        return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(d).count());
    }
private:
    std::chrono::steady_clock::time_point start_;
};

} // namespace

int main(int argc, char** argv) {
    int port = (argc > 1) ? std::atoi(argv[1]) : 8765;

    ChannelModel wire(ChannelParams::bench_10cm(), 1337);
    RealClockHal clock;
    VirtualLineHal lineA(wire), lineB(wire);
    lineA.connect_peer(&lineB);
    lineB.connect_peer(&lineA);

    VirtualBleHal bleA, bleB;
    ModemConfig cfgA; cfgA.role = NodeRole::Master; cfgA.active_tier = PhyTier::Tier3_Manchester;
    ModemConfig cfgB; cfgB.role = NodeRole::Slave;  cfgB.active_tier = PhyTier::Tier3_Manchester;

    Modem nodeA(lineA, bleA, clock, cfgA);
    Modem nodeB(lineB, bleB, clock, cfgB);

    std::mutex sim_mtx;
    std::mutex sock_mtx;
    int fdA = -1, fdB = -1;

    auto send_tagged = [&](int& fd, uint8_t tag, const uint8_t* data, size_t len) {
        std::lock_guard<std::mutex> lk(sock_mtx);
        if (fd < 0) return;
        std::vector<uint8_t> pkt;
        pkt.reserve(1 + len);
        pkt.push_back(tag);
        pkt.insert(pkt.end(), data, data + len);
        if (!ws_send_frame(fd, 0x02, pkt.data(), pkt.size())) {
            close(fd);
            fd = -1;
        }
    };

    bleA.on_rx_notify    = [&](const uint8_t* d, size_t l) { send_tagged(fdA, 0x01, d, l); };
    bleA.on_stats_notify = [&](const uint8_t* d, size_t l) { send_tagged(fdA, 0x02, d, l); };
    bleB.on_rx_notify    = [&](const uint8_t* d, size_t l) { send_tagged(fdB, 0x01, d, l); };
    bleB.on_stats_notify = [&](const uint8_t* d, size_t l) { send_tagged(fdB, 0x02, d, l); };

    // Background real-time TDD simulation loop (~20 Hz tick).
    std::atomic<bool> running{true};
    std::thread sim_thread([&]() {
        while (running) {
            {
                std::lock_guard<std::mutex> lk(sim_mtx);
                nodeA.tick();
                nodeB.tick();
                nodeA.tick();
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });

    int srv = socket(AF_INET, SOCK_STREAM, 0);
    int opt = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = INADDR_ANY;
    addr.sin_port = htons(static_cast<uint16_t>(port));

    if (bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 || listen(srv, 8) < 0) {
        std::cerr << "Failed to bind/listen on port " << port << "\n";
        return 1;
    }

    std::cout << "SPLDSL 2-Node Copper/Fence Simulator running on ws://localhost:" << port << "\n"
              << "  Connect Browser Tab 1 -> ws://localhost:" << port << "/nodeA\n"
              << "  Connect Browser Tab 2 -> ws://localhost:" << port << "/nodeB\n";

    while (running) {
        int client = accept(srv, nullptr, nullptr);
        if (client < 0) continue;

        std::thread([&, client]() {
            char buf[2048];
            ssize_t r = recv(client, buf, sizeof(buf) - 1, 0);
            if (r <= 0) { close(client); return; }
            buf[r] = '\0';
            std::string req(buf);

            bool is_node_b = (req.find("GET /nodeB") != std::string::npos);
            auto kpos = req.find("Sec-WebSocket-Key:");
            if (kpos == std::string::npos) { close(client); return; }
            auto kend = req.find("\r\n", kpos);
            std::string key = req.substr(kpos + 18, kend - (kpos + 18));
            while (!key.empty() && key.front() == ' ') key.erase(key.begin());

            std::string accept_src = key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
            uint8_t digest[20];
            sha1(reinterpret_cast<const uint8_t*>(accept_src.data()), accept_src.size(), digest);
            std::string accept_val = base64_encode(digest, 20);

            std::string resp =
                "HTTP/1.1 101 Switching Protocols\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                "Sec-WebSocket-Accept: " + accept_val + "\r\n\r\n";
            send(client, resp.data(), resp.size(), 0);

            {
                std::lock_guard<std::mutex> lk(sock_mtx);
                int& slot = is_node_b ? fdB : fdA;
                if (slot >= 0) close(slot);
                slot = client;
            }
            std::cout << "Client connected to " << (is_node_b ? "Node B" : "Node A") << "\n";

            uint8_t op = 0;
            std::vector<uint8_t> payload;
            while (ws_read_frame(client, op, payload)) {
                if (op == 0x08) break; // Close
                if (op == 0x09) { ws_send_frame(client, 0x0A, payload.data(), payload.size()); continue; }

                std::lock_guard<std::mutex> lk(sim_mtx);
                if (op == 0x02 && payload.size() >= 2 && payload[0] == 0x01) {
                    // Binary BLE CHAR_TX write
                    Modem& target = is_node_b ? nodeB : nodeA;
                    target.on_ble_tx_write(payload.data() + 1, payload.size() - 1);
                } else if (op == 0x01) {
                    // JSON channel control from UI sliders/presets
                    std::string js(payload.begin(), payload.end());
                    ChannelParams p = wire.params();
                    if (js.find("\"bench\"") != std::string::npos) p = ChannelParams::bench_10cm();
                    else if (js.find("\"copper200\"") != std::string::npos) p = ChannelParams::copper_200m();
                    else if (js.find("\"fence500\"") != std::string::npos) p = ChannelParams::fence_500m_earth();
                    else if (js.find("\"survival\"") != std::string::npos) p = ChannelParams::survival_extreme();
                    else {
                        p.attenuation = parse_json_float(js, "attenuation", p.attenuation);
                        p.rc_cutoff_hz = parse_json_float(js, "rc_cutoff_hz", p.rc_cutoff_hz);
                        p.dc_offset_v = parse_json_float(js, "dc_offset_v", p.dc_offset_v);
                        p.mains_hum_vpp = parse_json_float(js, "mains_hum_vpp", p.mains_hum_vpp);
                        p.noise_vrms = parse_json_float(js, "noise_vrms", p.noise_vrms);
                        p.impulse_prob = parse_json_float(js, "impulse_prob", p.impulse_prob);
                        p.clock_drift_ppm = parse_json_float(js, "clock_drift_ppm", p.clock_drift_ppm);
                    }
                    wire.set_params(p);
                }
            }

            {
                std::lock_guard<std::mutex> lk(sock_mtx);
                int& slot = is_node_b ? fdB : fdA;
                if (slot == client) slot = -1;
            }
            close(client);
            std::cout << "Client disconnected from " << (is_node_b ? "Node B" : "Node A") << "\n";
        }).detach();
    }

    running = false;
    sim_thread.join();
    close(srv);
    return 0;
}
