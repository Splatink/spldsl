#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <vector>

#include "files/file_transfer.hpp"

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            std::exit(1);                                                        \
        }                                                                        \
    } while (0)

int main() {
    using namespace spldsl::host;
    namespace fs = std::filesystem;

    const fs::path tmp_dir = fs::temp_directory_path() / "spldsl_ft_test";
    std::error_code ec;
    fs::remove_all(tmp_dir, ec);

    FileTransferManager tx(tmp_dir.string());
    FileTransferManager rx(tmp_dir.string());
    uint64_t t = 1000;

    struct Queued {
        uint16_t seq;
        std::vector<uint8_t> data;
    };
    std::vector<Queued> wire;

    tx.set_callbacks([&](uint16_t seq, const uint8_t* data, size_t len) {
        wire.push_back({seq, std::vector<uint8_t>(data, data + len)});
        return true;
    });

    // Build a 5 KB deterministic binary payload
    std::vector<uint8_t> payload(5120);
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>((i * 37u + 13u) & 0xFFu);
    }

    std::string err;
    CHECK(tx.start_send_bytes("../evil/sample_image.bin", payload, t, &err));

    // Deliver all stop-and-wait chunks + ACKs
    while (!wire.empty()) {
        Queued q = wire.front();
        wire.erase(wire.begin());
        rx.on_bulk_data(q.seq, q.data.data(), q.data.size(), t += 20);
        tx.on_bulk_ack(q.seq, t += 5);
    }

    CHECK(tx.history().size() == 1 && tx.history()[0].ok);
    CHECK(rx.history().size() == 1 && rx.history()[0].ok);
    CHECK(rx.history()[0].filename == "sample_image.bin");

    // Verify saved file contents match byte-for-byte
    std::ifstream ifs(rx.history()[0].saved_path, std::ios::binary);
    std::vector<uint8_t> got((std::istreambuf_iterator<char>(ifs)),
                              std::istreambuf_iterator<char>());
    CHECK(got == payload);

    fs::remove_all(tmp_dir, ec);
    std::printf("test_file_transfer: PASS (5120 B round-trip, CRC-32 verified)\n");
    return 0;
}
