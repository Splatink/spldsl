#include "files/file_transfer.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>

#include "spldsl/config.hpp"

namespace spldsl::host {

namespace {

namespace fs = std::filesystem;

void write_u16_le(std::vector<uint8_t>& out, uint16_t v) {
    out.push_back(static_cast<uint8_t>(v & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
}

void write_u32_le(std::vector<uint8_t>& out, uint32_t v) {
    out.push_back(static_cast<uint8_t>(v & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 16) & 0xFFu));
    out.push_back(static_cast<uint8_t>((v >> 24) & 0xFFu));
}

uint16_t read_u16_le(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t read_u32_le(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

} // namespace

uint32_t FileTransferManager::compute_crc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xEDB88320u : 0u);
        }
    }
    return ~crc;
}

std::string FileTransferManager::sanitize_filename(const std::string& raw) {
    std::string base = raw;
    auto slash = base.find_last_of("/\\");
    if (slash != std::string::npos) base = base.substr(slash + 1);
    std::string clean;
    for (char c : base) {
        unsigned char uc = static_cast<unsigned char>(c);
        if (uc >= 32 && uc != '/' && uc != '\\' && uc != ':') {
            clean.push_back(c);
        }
    }
    if (clean.empty() || clean == "." || clean == "..") {
        clean = "received.bin";
    }
    if (clean.size() > 120) clean.resize(120);
    return clean;
}

std::string FileTransferManager::default_download_dir() {
    const char* home = std::getenv("HOME");
    if (home && home[0]) {
        return std::string(home) + "/Downloads/SPLDSL";
    }
    return "/tmp/spldsl-downloads";
}

FileTransferManager::FileTransferManager(std::string download_dir)
    : download_dir_(download_dir.empty() ? default_download_dir() : std::move(download_dir)) {}

void FileTransferManager::set_callbacks(SendBulkFn send_fn, CompleteFn complete_fn) {
    send_fn_ = std::move(send_fn);
    complete_fn_ = std::move(complete_fn);
}

void FileTransferManager::set_download_dir(const std::string& dir) {
    download_dir_ = dir.empty() ? default_download_dir() : dir;
}

std::string FileTransferManager::make_unique_path(const std::string& filename) const {
    fs::path dir(download_dir_);
    std::error_code ec;
    fs::create_directories(dir, ec);

    fs::path p = dir / filename;
    if (!fs::exists(p, ec)) return p.string();

    std::string stem = p.stem().string();
    std::string ext = p.extension().string();
    for (int i = 1; i < 1000; ++i) {
        fs::path cand = dir / (stem + " (" + std::to_string(i) + ")" + ext);
        if (!fs::exists(cand, ec)) return cand.string();
    }
    return p.string();
}

bool FileTransferManager::start_send(const std::string& filepath, uint64_t now_ms, std::string* err) {
    std::ifstream ifs(filepath, std::ios::binary | std::ios::ate);
    if (!ifs) {
        if (err) *err = "Could not open file";
        return false;
    }
    std::streamsize size = ifs.tellg();
    if (size < 0 || static_cast<uint64_t>(size) > kMaxFileSizeBytes) {
        if (err) *err = "File is too large (max 16 MB)";
        return false;
    }
    ifs.seekg(0, std::ios::beg);
    std::vector<uint8_t> data(static_cast<size_t>(size));
    if (size > 0 && !ifs.read(reinterpret_cast<char*>(data.data()), size)) {
        if (err) *err = "Failed to read file";
        return false;
    }
    return start_send_bytes(fs::path(filepath).filename().string(), data, now_ms, err);
}

bool FileTransferManager::start_send_bytes(const std::string& filename, const std::vector<uint8_t>& data,
                                           uint64_t now_ms, std::string* err) {
    if (state_ != TransferState::Idle) {
        if (err) *err = "Another transfer is already in progress";
        return false;
    }
    if (!send_fn_) {
        if (err) *err = "Not connected";
        return false;
    }
    if (data.size() > kMaxFileSizeBytes) {
        if (err) *err = "File is too large (max 16 MB)";
        return false;
    }

    active_xfer_id_ = next_xfer_id_++;
    if (next_xfer_id_ == 0) next_xfer_id_ = 1;
    active_name_ = sanitize_filename(filename);
    if (active_name_.size() > 120) active_name_.resize(120);
    buf_ = data;
    total_bytes_ = static_cast<uint32_t>(buf_.size());
    offset_bytes_ = 0;
    expected_crc32_ = compute_crc32(buf_.data(), buf_.size());
    start_ms_ = now_ms;
    last_activity_ms_ = now_ms;
    awaiting_ack_ = false;
    tx_done_sent_ = false;
    state_ = TransferState::Sending;

    // Send FileOffer packet
    std::vector<uint8_t> pkt;
    pkt.reserve(12 + active_name_.size());
    pkt.push_back(static_cast<uint8_t>(FileMsgType::Offer));
    write_u16_le(pkt, active_xfer_id_);
    write_u32_le(pkt, total_bytes_);
    write_u32_le(pkt, expected_crc32_);
    pkt.push_back(static_cast<uint8_t>(active_name_.size()));
    pkt.insert(pkt.end(), active_name_.begin(), active_name_.end());

    uint16_t seq = next_bulk_seq_;
    next_bulk_seq_ = static_cast<uint16_t>((next_bulk_seq_ + 1u) & 0x01FFu);
    if (!send_fn_(seq, pkt.data(), pkt.size())) {
        finish_transfer(false, "Send failed");
        if (err) *err = "Failed to send file offer";
        return false;
    }
    in_flight_seq_ = seq;
    awaiting_ack_ = true;
    return true;
}

void FileTransferManager::send_next_tx_step(uint64_t now_ms) {
    if (state_ != TransferState::Sending || !send_fn_) return;
    last_activity_ms_ = now_ms;

    if (offset_bytes_ < total_bytes_) {
        size_t chunk = std::min<size_t>(kChunkDataBytes, total_bytes_ - offset_bytes_);
        std::vector<uint8_t> pkt;
        pkt.reserve(7 + chunk);
        pkt.push_back(static_cast<uint8_t>(FileMsgType::Chunk));
        write_u16_le(pkt, active_xfer_id_);
        write_u32_le(pkt, offset_bytes_);
        pkt.insert(pkt.end(), buf_.data() + offset_bytes_, buf_.data() + offset_bytes_ + chunk);

        uint16_t seq = next_bulk_seq_;
        next_bulk_seq_ = static_cast<uint16_t>((next_bulk_seq_ + 1u) & 0x01FFu);
        if (!send_fn_(seq, pkt.data(), pkt.size())) {
            finish_transfer(false, "Send failed");
            return;
        }
        offset_bytes_ += static_cast<uint32_t>(chunk);
        in_flight_seq_ = seq;
        awaiting_ack_ = true;
    } else if (!tx_done_sent_) {
        std::vector<uint8_t> pkt;
        pkt.reserve(7);
        pkt.push_back(static_cast<uint8_t>(FileMsgType::Done));
        write_u16_le(pkt, active_xfer_id_);
        write_u32_le(pkt, expected_crc32_);

        uint16_t seq = next_bulk_seq_;
        next_bulk_seq_ = static_cast<uint16_t>((next_bulk_seq_ + 1u) & 0x01FFu);
        if (!send_fn_(seq, pkt.data(), pkt.size())) {
            finish_transfer(false, "Send failed");
            return;
        }
        in_flight_seq_ = seq;
        awaiting_ack_ = true;
        tx_done_sent_ = true;
    } else {
        finish_transfer(true, "Sent (CRC-32 OK)");
    }
}

void FileTransferManager::cancel(uint64_t now_ms, bool notify_peer) {
    if (state_ == TransferState::Idle) return;
    if (notify_peer && send_fn_) {
        std::vector<uint8_t> pkt;
        pkt.push_back(static_cast<uint8_t>(FileMsgType::Cancel));
        write_u16_le(pkt, active_xfer_id_);
        uint16_t seq = next_bulk_seq_;
        next_bulk_seq_ = static_cast<uint16_t>((next_bulk_seq_ + 1u) & 0x01FFu);
        send_fn_(seq, pkt.data(), pkt.size());
    }
    (void)now_ms;
    finish_transfer(false, "Cancelled");
}

void FileTransferManager::on_bulk_ack(uint16_t seq, uint64_t now_ms) {
    if (state_ != TransferState::Sending || !awaiting_ack_) return;
    if (seq != in_flight_seq_) return;
    awaiting_ack_ = false;
    send_next_tx_step(now_ms);
}

void FileTransferManager::on_bulk_data(uint16_t /*seq*/, const uint8_t* data, size_t len, uint64_t now_ms) {
    if (!data || len < 3) return;
    auto type = static_cast<FileMsgType>(data[0]);
    uint16_t xfer_id = read_u16_le(data + 1);

    if (type == FileMsgType::Offer) {
        if (len < 12) return;
        uint32_t fsize = read_u32_le(data + 3);
        uint32_t fcrc = read_u32_le(data + 7);
        uint8_t nlen = data[11];
        if (len < 12 + nlen || fsize > kMaxFileSizeBytes) return;
        std::string raw_name(reinterpret_cast<const char*>(data + 12), nlen);
        active_xfer_id_ = xfer_id;
        active_name_ = sanitize_filename(raw_name);
        total_bytes_ = fsize;
        offset_bytes_ = 0;
        expected_crc32_ = fcrc;
        buf_.assign(total_bytes_, 0);
        start_ms_ = now_ms;
        last_activity_ms_ = now_ms;
        awaiting_ack_ = false;
        state_ = TransferState::Receiving;
    } else if (type == FileMsgType::Chunk) {
        if (state_ != TransferState::Receiving || xfer_id != active_xfer_id_ || len < 7) return;
        uint32_t off = read_u32_le(data + 3);
        size_t clen = len - 7;
        if (off + clen > total_bytes_) return;
        if (clen > 0) std::memcpy(buf_.data() + off, data + 7, clen);
        offset_bytes_ = std::max(offset_bytes_, off + static_cast<uint32_t>(clen));
        last_activity_ms_ = now_ms;
    } else if (type == FileMsgType::Done) {
        if (state_ != TransferState::Receiving || xfer_id != active_xfer_id_ || len < 7) return;
        uint32_t done_crc = read_u32_le(data + 3);
        uint32_t actual_crc = compute_crc32(buf_.data(), buf_.size());
        if (actual_crc != done_crc || actual_crc != expected_crc32_) {
            finish_transfer(false, "CRC-32 mismatch");
            return;
        }
        std::string path = make_unique_path(active_name_);
        std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
        if (!ofs) {
            finish_transfer(false, "Write failed");
            return;
        }
        if (!buf_.empty()) {
            ofs.write(reinterpret_cast<const char*>(buf_.data()), static_cast<std::streamsize>(buf_.size()));
        }
        ofs.close();
        finish_transfer(true, "Saved (CRC-32 OK)", path);
    } else if (type == FileMsgType::Cancel) {
        if (state_ != TransferState::Idle && xfer_id == active_xfer_id_) {
            finish_transfer(false, "Peer cancelled");
        }
    }
}

void FileTransferManager::tick(uint64_t now_ms) {
    if (state_ != TransferState::Idle && now_ms >= last_activity_ms_ &&
        (now_ms - last_activity_ms_) >= kInactivityTimeoutMs) {
        finish_transfer(false, "Timed out");
    }
}

TransferStatus FileTransferManager::status(uint64_t now_ms) const {
    TransferStatus s;
    s.state = state_;
    s.filename = active_name_;
    s.bytes_done = offset_bytes_;
    s.bytes_total = total_bytes_;
    if (state_ != TransferState::Idle && now_ms > start_ms_) {
        uint64_t dt_ms = now_ms - start_ms_;
        s.speed_bps = static_cast<uint32_t>((static_cast<uint64_t>(offset_bytes_) * 8000ULL) / dt_ms);
    }
    return s;
}

void FileTransferManager::finish_transfer(bool ok, const std::string& note, const std::string& saved_path) {
    TransferHistoryItem item;
    item.sending = (state_ == TransferState::Sending);
    item.ok = ok;
    item.filename = active_name_;
    item.saved_path = saved_path;
    item.bytes = total_bytes_;
    item.note = note;

    state_ = TransferState::Idle;
    awaiting_ack_ = false;
    tx_done_sent_ = false;
    buf_.clear();
    offset_bytes_ = 0;
    total_bytes_ = 0;

    history_.push_back(item);
    if (complete_fn_) complete_fn_(item);
}

} // namespace spldsl::host
