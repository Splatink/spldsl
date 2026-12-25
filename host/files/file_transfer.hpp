#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace spldsl::host {

enum class FileMsgType : uint8_t {
    Offer = 0x01,  // [0x01][xfer_id:u16][file_size:u32][crc32:u32][name_len:u8][utf8_name...]
    Chunk = 0x02,  // [0x02][xfer_id:u16][offset:u32][data...]
    Done = 0x03,   // [0x03][xfer_id:u16][crc32:u32]
    Cancel = 0x04, // [0x04][xfer_id:u16]
};

enum class TransferState : uint8_t {
    Idle = 0,
    Sending = 1,
    Receiving = 2,
};

struct TransferHistoryItem {
    bool sending = false;
    bool ok = false;
    std::string filename;
    std::string saved_path;
    uint32_t bytes = 0;
    std::string note;
};

struct TransferStatus {
    TransferState state = TransferState::Idle;
    std::string filename;
    uint32_t bytes_done = 0;
    uint32_t bytes_total = 0;
    uint32_t speed_bps = 0;
};

// Stop-and-wait reliable file transfer manager layered on top of BleMsgType::BulkData / BulkAck.
class FileTransferManager {
public:
    using SendBulkFn = std::function<bool(uint16_t seq, const uint8_t* data, size_t len)>;
    using CompleteFn = std::function<void(const TransferHistoryItem& item)>;

    static constexpr uint32_t kMaxFileSizeBytes = 16u * 1024u * 1024u;
    static constexpr size_t kChunkDataBytes = 233; // 1B type + 2B xfer_id + 4B offset + 233B = 240B
    static constexpr uint64_t kInactivityTimeoutMs = 10000;

    explicit FileTransferManager(std::string download_dir = "");

    void set_callbacks(SendBulkFn send_fn, CompleteFn complete_fn = {});
    void set_download_dir(const std::string& dir);
    const std::string& download_dir() const { return download_dir_; }

    bool start_send(const std::string& filepath, uint64_t now_ms, std::string* err = nullptr);
    bool start_send_bytes(const std::string& filename, const std::vector<uint8_t>& data,
                          uint64_t now_ms, std::string* err = nullptr);
    void cancel(uint64_t now_ms, bool notify_peer = true);

    void on_bulk_data(uint16_t seq, const uint8_t* data, size_t len, uint64_t now_ms);
    void on_bulk_ack(uint16_t seq, uint64_t now_ms);
    void tick(uint64_t now_ms);

    TransferStatus status(uint64_t now_ms) const;
    const std::vector<TransferHistoryItem>& history() const { return history_; }

    static uint32_t compute_crc32(const uint8_t* data, size_t len);
    static std::string sanitize_filename(const std::string& raw);
    static std::string default_download_dir();

private:
    void send_next_tx_step(uint64_t now_ms);
    void finish_transfer(bool ok, const std::string& note, const std::string& saved_path = "");
    std::string make_unique_path(const std::string& filename) const;

    SendBulkFn send_fn_;
    CompleteFn complete_fn_;
    std::string download_dir_;

    TransferState state_ = TransferState::Idle;
    uint16_t next_xfer_id_ = 1;
    uint16_t next_bulk_seq_ = 0;

    // Active transfer metadata
    uint16_t active_xfer_id_ = 0;
    std::string active_name_;
    std::vector<uint8_t> buf_;
    uint32_t total_bytes_ = 0;
    uint32_t offset_bytes_ = 0;
    uint32_t expected_crc32_ = 0;
    uint64_t start_ms_ = 0;
    uint64_t last_activity_ms_ = 0;

    // TX state machine
    bool awaiting_ack_ = false;
    uint16_t in_flight_seq_ = 0;
    bool tx_done_sent_ = false;

    std::vector<TransferHistoryItem> history_;
};

} // namespace spldsl::host
