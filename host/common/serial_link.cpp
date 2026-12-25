#include "common/serial_link.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include "spldsl/ble_protocol.hpp"
#include "spldsl/cobs.hpp"

namespace spldsl::host {

SerialLink::~SerialLink() {
    close();
}

bool SerialLink::open(const std::string& device_path, std::string* err) {
    close();
    int fd = ::open(device_path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        if (err) *err = std::string("open(") + device_path + "): " + std::strerror(errno);
        return false;
    }

    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
        if (err) *err = std::string("tcgetattr: ") + std::strerror(errno);
        ::close(fd);
        return false;
    }

    cfmakeraw(&tio);
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        if (err) *err = std::string("tcsetattr: ") + std::strerror(errno);
        ::close(fd);
        return false;
    }

    // Assert DTR & RTS so TinyUSB tud_cdc_n_connected(1) reports connected immediately.
    int modem_bits = TIOCM_DTR | TIOCM_RTS;
    ::ioctl(fd, TIOCMBIS, &modem_bits);

    tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    rx_raw_.clear();
    rx_raw_.reserve(1024);
    rx_decoded_.resize(1024);
    return true;
}

void SerialLink::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    rx_raw_.clear();
}

bool SerialLink::send_packet(const uint8_t* data, size_t len) {
    if (fd_ < 0 || !data || len == 0) return false;
    size_t max_enc = cobs_max_encoded_size(len) + 1;
    std::vector<uint8_t> enc(max_enc);
    size_t n = cobs_encode(data, len, enc.data(), max_enc - 1);
    if (n == 0) return false;
    enc[n++] = 0x00;

    size_t sent = 0;
    while (sent < n) {
        ssize_t w = ::write(fd_, enc.data() + sent, n - sent);
        if (w > 0) {
            sent += static_cast<size_t>(w);
        } else if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            struct pollfd pfd{fd_, POLLOUT, 0};
            if (::poll(&pfd, 1, 50) <= 0) return false;
        } else {
            return false;
        }
    }
    return true;
}

bool SerialLink::send_call_control(uint8_t action) {
    const uint8_t pkt[2] = {static_cast<uint8_t>(BleMsgType::CallControl), action};
    return send_packet(pkt, sizeof(pkt));
}

void SerialLink::feed_bytes(const uint8_t* data, size_t len, const PacketCallback& cb) {
    if (rx_decoded_.size() < 1024) rx_decoded_.resize(1024);
    for (size_t i = 0; i < len; ++i) {
        uint8_t b = data[i];
        if (b == 0x00) {
            if (!rx_raw_.empty()) {
                if (rx_decoded_.size() < rx_raw_.size()) {
                    rx_decoded_.resize(rx_raw_.size());
                }
                size_t dn = cobs_decode(rx_raw_.data(), rx_raw_.size(),
                                        rx_decoded_.data(), rx_decoded_.size());
                rx_raw_.clear();
                if (dn > 0 && cb) {
                    cb(rx_decoded_.data(), dn);
                }
            }
        } else if (rx_raw_.size() < 2048) {
            rx_raw_.push_back(b);
        } else {
            rx_raw_.clear();
        }
    }
}

bool SerialLink::poll(int timeout_ms, const PacketCallback& cb) {
    if (fd_ < 0) return false;
    struct pollfd pfd{fd_, POLLIN, 0};
    int rc = ::poll(&pfd, 1, timeout_ms);
    if (rc < 0) {
        if (errno == EINTR) return true;
        return false;
    }
    if (rc == 0) return true;
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        return false;
    }
    if (pfd.revents & POLLIN) {
        uint8_t buf[512];
        while (true) {
            ssize_t r = ::read(fd_, buf, sizeof(buf));
            if (r > 0) {
                feed_bytes(buf, static_cast<size_t>(r), cb);
            } else if (r == 0) {
                break; // Non-blocking VMIN=0, VTIME=0: buffer drained, not EOF
            } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
                break;
            } else if (errno == EINTR) {
                continue;
            } else {
                return false;
            }
        }
    }
    return true;
}

} // namespace spldsl::host
