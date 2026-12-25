#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace spldsl::host {

struct SerialPortInfo {
    std::string path;
    std::string label;
};

// Discover connected SPLDSL Data (CDC 1, *-if02) serial ports, falling back to /dev/ttyACM*.
std::vector<SerialPortInfo> discover_data_ports();

// General-purpose POSIX serial transport for CDC 1 ("SPLDSL Data").
// Frames arbitrary typed packets using COBS + 0x00 delimiter so voice,
// telemetry, ARQ text, and future image/file transfer tools share one link.
class SerialLink {
public:
    using PacketCallback = std::function<void(const uint8_t* data, size_t len)>;

    SerialLink() = default;
    ~SerialLink();

    SerialLink(const SerialLink&) = delete;
    SerialLink& operator=(const SerialLink&) = delete;

    bool open(const std::string& device_path, std::string* err = nullptr);
    void close();
    bool is_open() const { return fd_ >= 0; }
    int fd() const { return fd_; }

    bool send_packet(const uint8_t* data, size_t len);
    bool send_call_control(uint8_t action);
    bool send_text(uint16_t seq, const std::string& text);
    bool send_bulk(uint16_t seq, const uint8_t* data, size_t len);

    // Poll up to timeout_ms for incoming bytes and invoke cb for each decoded frame.
    // Returns false if the device disconnected or hit a fatal I/O error.
    bool poll(int timeout_ms, const PacketCallback& cb);

    // Feed raw bytes directly (exposed for unit tests).
    void feed_bytes(const uint8_t* data, size_t len, const PacketCallback& cb);

private:
    int fd_ = -1;
    std::vector<uint8_t> rx_raw_;
    std::vector<uint8_t> rx_decoded_;
};

} // namespace spldsl::host
