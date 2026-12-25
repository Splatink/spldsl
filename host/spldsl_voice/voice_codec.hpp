#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "spldsl/config.hpp"

struct OpusEncoder;
struct OpusDecoder;
#if SPLDSL_HAS_CODEC2
struct CODEC2;
#endif

namespace spldsl::host {

// Host-side voice codec engine supporting:
// - Opus 48k (20 ms), 24k (40 ms), 12k (60 ms), 6k (60 ms) @ 48 kHz mono
// - Codec2 2400 bps (3x 20 ms = 18 B) and 450 bps (2x 40 ms = 5 B packed) when SPLDSL_HAS_CODEC2=1
class VoiceCodecEngine {
public:
    static constexpr int kSampleRate = 48000;
    static constexpr size_t kCodec2_450PackedBytes = 5;

    VoiceCodecEngine();
    ~VoiceCodecEngine();

    VoiceCodecEngine(const VoiceCodecEngine&) = delete;
    VoiceCodecEngine& operator=(const VoiceCodecEngine&) = delete;

    bool has_codec2() const {
#if SPLDSL_HAS_CODEC2
        return true;
#else
        return false;
#endif
    }

    // Desired input PCM frame length (in 48 kHz mono int16_t samples) for the given codec.
    static size_t frame_samples_48k(VoiceCodec codec);

    // Encode a single frame of 48 kHz mono PCM into wire payload bytes (without BLE header).
    // Returns the actual codec used (falls back to Opus6 if Codec2 is unavailable).
    VoiceCodec encode_frame(VoiceCodec requested, const int16_t* pcm_48k, size_t samples,
                            std::vector<uint8_t>& out_payload);

    // Decode a received voice payload (from BleMsgType::Voice data[3..]) into 48 kHz mono PCM.
    bool decode_payload(uint8_t codec_mode, const uint8_t* data, size_t len,
                        std::vector<int16_t>& out_pcm_48k);

    // Generate Opus packet-loss concealment audio for the given sample count.
    bool decode_plc(size_t samples_48k, std::vector<int16_t>& out_pcm_48k);

private:
    bool ensure_opus_encoder(VoiceCodec codec);
    bool ensure_opus_decoder();

    OpusEncoder* opus_enc_ = nullptr;
    OpusDecoder* opus_dec_ = nullptr;
    VoiceCodec enc_codec_ = VoiceCodec::None;
#if SPLDSL_HAS_CODEC2
    CODEC2* c2_2400_ = nullptr;
    CODEC2* c2_450_ = nullptr;
#endif
};

} // namespace spldsl::host
