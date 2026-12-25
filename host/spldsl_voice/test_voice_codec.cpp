#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

#include "common/serial_link.hpp"
#include "spldsl/cobs.hpp"
#include "spldsl_voice/voice_codec.hpp"

int main() {
    using namespace spldsl;
    using namespace spldsl::host;

    VoiceCodecEngine engine;

    const VoiceCodec opus_tiers[] = {
        VoiceCodec::Opus48,
        VoiceCodec::Opus24,
        VoiceCodec::Opus12,
        VoiceCodec::Opus6,
    };

    for (VoiceCodec tier : opus_tiers) {
        const size_t n = VoiceCodecEngine::frame_samples_48k(tier);
        std::vector<int16_t> pcm(n);
        for (size_t i = 0; i < n; ++i) {
            pcm[i] = static_cast<int16_t>(8000.0 * std::sin(2.0 * 3.14159265 * 440.0 * i / 48000.0));
        }

        std::vector<uint8_t> encoded;
        VoiceCodec used = engine.encode_frame(tier, pcm.data(), pcm.size(), encoded);
        assert(used == tier);
        assert(!encoded.empty());
        assert(encoded.size() <= 251);

        // Wrap in MAC-style length-prefixed coalesced format (2 frames back-to-back).
        std::vector<uint8_t> coalesced;
        coalesced.push_back(static_cast<uint8_t>(encoded.size()));
        coalesced.insert(coalesced.end(), encoded.begin(), encoded.end());
        std::vector<int16_t> decoded;
        bool ok = engine.decode_payload(static_cast<uint8_t>(tier),
                                        coalesced.data(), coalesced.size(), decoded);
        assert(ok);
        assert(decoded.size() == n);

        // Also test raw single-packet decode path.
        decoded.clear();
        ok = engine.decode_payload(static_cast<uint8_t>(tier),
                                   encoded.data(), encoded.size(), decoded);
        assert(ok);
        assert(decoded.size() == n);
    }

    // PLC produces expected sample count.
    std::vector<int16_t> plc;
    engine.decode_plc(960, plc);
    assert(plc.size() == 960);

    // SerialLink COBS stream reassembly test (including embedded 0x00 bytes).
    const uint8_t msg1[] = {0x03, 0x01, 0x00, 0xAA, 0x00, 0x55};
    const uint8_t msg2[] = {0x07, 0x03, 0x01, 0x00};
    uint8_t enc1[32], enc2[32];
    size_t e1 = cobs_encode(msg1, sizeof(msg1), enc1, sizeof(enc1) - 1);
    size_t e2 = cobs_encode(msg2, sizeof(msg2), enc2, sizeof(enc2) - 1);
    enc1[e1++] = 0x00;
    enc2[e2++] = 0x00;

    SerialLink link;
    std::vector<std::vector<uint8_t>> received;
    auto cb = [&](const uint8_t* data, size_t len) {
        received.emplace_back(data, data + len);
    };
    link.feed_bytes(enc1, e1 - 2, cb);
    assert(received.empty());
    link.feed_bytes(enc1 + e1 - 2, 2, cb);
    link.feed_bytes(enc2, e2, cb);
    assert(received.size() == 2);
    assert(received[0].size() == sizeof(msg1));
    assert(received[1].size() == sizeof(msg2));
    for (size_t i = 0; i < sizeof(msg1); ++i) assert(received[0][i] == msg1[i]);
    for (size_t i = 0; i < sizeof(msg2); ++i) assert(received[1][i] == msg2[i]);

    std::printf("test_voice_codec: PASS (codec2=%s)\n", engine.has_codec2() ? "on" : "off");
    return 0;
}
