#include "spldsl_voice/voice_codec.hpp"

#include <algorithm>
#include <cstring>

#include <opus/opus.h>
#if SPLDSL_HAS_CODEC2
#include <codec2/codec2.h>
#endif

namespace spldsl::host {

namespace {

int opus_bitrate_for(VoiceCodec c) {
    switch (c) {
        case VoiceCodec::Opus48: return 48000;
        case VoiceCodec::Opus24: return 24000;
        case VoiceCodec::Opus12: return 12000;
        case VoiceCodec::Opus6:  return 6000;
        default:                 return 12000;
    }
}

void downsample_48k_to_8k(const int16_t* in, size_t in_count, std::vector<int16_t>& out) {
    const size_t n = in_count / 6;
    out.resize(n);
    for (size_t i = 0; i < n; ++i) {
        int32_t sum = 0;
        for (size_t j = 0; j < 6; ++j) sum += in[i * 6 + j];
        out[i] = static_cast<int16_t>(sum / 6);
    }
}

void upsample_8k_to_48k(const int16_t* in, size_t in_count, std::vector<int16_t>& out) {
    if (in_count == 0) return;
    size_t base = out.size();
    out.resize(base + in_count * 6);
    for (size_t i = 0; i < in_count; ++i) {
        int16_t a = in[i];
        int16_t b = (i + 1 < in_count) ? in[i + 1] : a;
        for (int j = 0; j < 6; ++j) {
            out[base + i * 6 + j] = static_cast<int16_t>(a + ((b - a) * j) / 6);
        }
    }
}

} // namespace

VoiceCodecEngine::VoiceCodecEngine() {
    ensure_opus_decoder();
#if SPLDSL_HAS_CODEC2
    c2_2400_ = codec2_create(CODEC2_MODE_2400);
    c2_450_ = codec2_create(CODEC2_MODE_450);
#endif
}

VoiceCodecEngine::~VoiceCodecEngine() {
    if (opus_enc_) opus_encoder_destroy(opus_enc_);
    if (opus_dec_) opus_decoder_destroy(opus_dec_);
#if SPLDSL_HAS_CODEC2
    if (c2_2400_) codec2_destroy(c2_2400_);
    if (c2_450_) codec2_destroy(c2_450_);
#endif
}

size_t VoiceCodecEngine::frame_samples_48k(VoiceCodec codec) {
    switch (codec) {
        case VoiceCodec::Opus48:      return 960;  // 20 ms
        case VoiceCodec::Opus24:      return 1920; // 40 ms
        case VoiceCodec::Opus12:      return 2880; // 60 ms
        case VoiceCodec::Opus6:       return 2880; // 60 ms
        case VoiceCodec::Codec2_2400: return 2880; // 60 ms (3 x 20 ms)
        case VoiceCodec::Codec2_450:  return 3840; // 80 ms (2 x 40 ms)
        default:                      return 960;
    }
}

bool VoiceCodecEngine::ensure_opus_encoder(VoiceCodec codec) {
    if (!opus_enc_) {
        int err = 0;
        opus_enc_ = opus_encoder_create(kSampleRate, 1, OPUS_APPLICATION_VOIP, &err);
        if (err != OPUS_OK || !opus_enc_) {
            opus_enc_ = nullptr;
            return false;
        }
        opus_encoder_ctl(opus_enc_, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE));
        opus_encoder_ctl(opus_enc_, OPUS_SET_DTX(0));
        opus_encoder_ctl(opus_enc_, OPUS_SET_INBAND_FEC(1));
        opus_encoder_ctl(opus_enc_, OPUS_SET_PACKET_LOSS_PERC(5));
        opus_encoder_ctl(opus_enc_, OPUS_SET_COMPLEXITY(5));
    }
    if (enc_codec_ != codec) {
        opus_encoder_ctl(opus_enc_, OPUS_SET_BITRATE(opus_bitrate_for(codec)));
        enc_codec_ = codec;
    }
    return true;
}

bool VoiceCodecEngine::ensure_opus_decoder() {
    if (!opus_dec_) {
        int err = 0;
        opus_dec_ = opus_decoder_create(kSampleRate, 1, &err);
        if (err != OPUS_OK || !opus_dec_) {
            opus_dec_ = nullptr;
            return false;
        }
    }
    return true;
}

VoiceCodec VoiceCodecEngine::encode_frame(VoiceCodec requested, const int16_t* pcm_48k, size_t samples,
                                          std::vector<uint8_t>& out_payload) {
    out_payload.clear();
    if (!pcm_48k || samples == 0) return VoiceCodec::None;

    VoiceCodec effective = requested;
#if !SPLDSL_HAS_CODEC2
    if (effective == VoiceCodec::Codec2_2400 || effective == VoiceCodec::Codec2_450) {
        effective = VoiceCodec::Opus6;
    }
#endif
    if (effective == VoiceCodec::None) effective = VoiceCodec::Opus12;

    if (is_opus_codec(static_cast<uint8_t>(effective))) {
        if (!ensure_opus_encoder(effective)) return VoiceCodec::None;
        out_payload.resize(252);
        int nb = opus_encode(opus_enc_, pcm_48k, static_cast<int>(samples),
                             out_payload.data(), static_cast<opus_int32>(out_payload.size()));
        if (nb <= 0) {
            out_payload.clear();
            return VoiceCodec::None;
        }
        out_payload.resize(static_cast<size_t>(nb));
        return effective;
    }

#if SPLDSL_HAS_CODEC2
    std::vector<int16_t> pcm_8k;
    downsample_48k_to_8k(pcm_48k, samples, pcm_8k);

    if (effective == VoiceCodec::Codec2_2400 && c2_2400_) {
        const size_t spf = static_cast<size_t>(codec2_samples_per_frame(c2_2400_)); // 160
        const size_t bpf = static_cast<size_t>(codec2_bytes_per_frame(c2_2400_));   // 6
        const size_t frames = pcm_8k.size() / spf;
        out_payload.resize(frames * bpf);
        for (size_t i = 0; i < frames; ++i) {
            codec2_encode(c2_2400_, out_payload.data() + i * bpf, pcm_8k.data() + i * spf);
        }
        return effective;
    }
    if (effective == VoiceCodec::Codec2_450 && c2_450_) {
        const size_t spf = static_cast<size_t>(codec2_samples_per_frame(c2_450_)); // 320
        const int bits_pf = codec2_bits_per_frame(c2_450_);                          // 18
        if (pcm_8k.size() < spf * 2) return VoiceCodec::None;
        uint8_t b0[4] = {}, b1[4] = {};
        codec2_encode(c2_450_, b0, pcm_8k.data());
        codec2_encode(c2_450_, b1, pcm_8k.data() + spf);
        // Pack two 18-bit frames MSB-first into 5 bytes (36 bits + 4 zero pad bits).
        out_payload.assign(kCodec2_450PackedBytes, 0);
        auto get_bit = [](const uint8_t* src, int idx) -> uint8_t {
            return (src[idx >> 3] >> (7 - (idx & 7))) & 1u;
        };
        auto set_bit = [&](int dst_idx, uint8_t v) {
            out_payload[dst_idx >> 3] |= static_cast<uint8_t>((v & 1u) << (7 - (dst_idx & 7)));
        };
        for (int i = 0; i < bits_pf; ++i) set_bit(i, get_bit(b0, i));
        for (int i = 0; i < bits_pf; ++i) set_bit(bits_pf + i, get_bit(b1, i));
        return effective;
    }
#endif
    return VoiceCodec::None;
}

bool VoiceCodecEngine::decode_payload(uint8_t codec_mode, const uint8_t* data, size_t len,
                                      std::vector<int16_t>& out_pcm_48k) {
    out_pcm_48k.clear();
    if (!data || len == 0) return false;

    if (is_opus_codec(codec_mode)) {
        if (!ensure_opus_decoder()) return false;
        // Handle both MAC-coalesced ([len][frame]...) and raw single Opus packet.
        std::vector<int16_t> tmp(5760);
        size_t pos = 0;
        bool coalesced_ok = true;
        while (pos < len) {
            uint8_t flen = data[pos++];
            if (flen == 0 || pos + flen > len) {
                coalesced_ok = false;
                break;
            }
            pos += flen;
        }
        if (coalesced_ok && pos == len) {
            pos = 0;
            while (pos < len) {
                uint8_t flen = data[pos++];
                int n = opus_decode(opus_dec_, data + pos, static_cast<opus_int32>(flen),
                                    tmp.data(), static_cast<int>(tmp.size()), 0);
                pos += flen;
                if (n > 0) out_pcm_48k.insert(out_pcm_48k.end(), tmp.data(), tmp.data() + n);
            }
            return !out_pcm_48k.empty();
        }
        int n = opus_decode(opus_dec_, data, static_cast<opus_int32>(len),
                            tmp.data(), static_cast<int>(tmp.size()), 0);
        if (n <= 0) return false;
        out_pcm_48k.assign(tmp.data(), tmp.data() + n);
        return true;
    }

#if SPLDSL_HAS_CODEC2
    if (codec_mode == static_cast<uint8_t>(VoiceCodec::Codec2_2400) && c2_2400_) {
        const size_t spf = static_cast<size_t>(codec2_samples_per_frame(c2_2400_));
        const size_t bpf = static_cast<size_t>(codec2_bytes_per_frame(c2_2400_));
        const size_t frames = len / bpf;
        if (frames == 0) return false;
        std::vector<int16_t> pcm_8k(spf);
        for (size_t i = 0; i < frames; ++i) {
            codec2_decode(c2_2400_, pcm_8k.data(), data + i * bpf);
            upsample_8k_to_48k(pcm_8k.data(), spf, out_pcm_48k);
        }
        return !out_pcm_48k.empty();
    }
    if (codec_mode == static_cast<uint8_t>(VoiceCodec::Codec2_450) && c2_450_ &&
        len >= kCodec2_450PackedBytes) {
        const size_t spf = static_cast<size_t>(codec2_samples_per_frame(c2_450_));
        const int bits_pf = codec2_bits_per_frame(c2_450_);
        uint8_t b0[4] = {}, b1[4] = {};
        auto get_bit = [&](int idx) -> uint8_t {
            return (data[idx >> 3] >> (7 - (idx & 7))) & 1u;
        };
        auto set_bit = [](uint8_t* dst, int idx, uint8_t v) {
            dst[idx >> 3] |= static_cast<uint8_t>((v & 1u) << (7 - (idx & 7)));
        };
        for (int i = 0; i < bits_pf; ++i) set_bit(b0, i, get_bit(i));
        for (int i = 0; i < bits_pf; ++i) set_bit(b1, i, get_bit(bits_pf + i));
        std::vector<int16_t> pcm_8k(spf);
        codec2_decode(c2_450_, pcm_8k.data(), b0);
        upsample_8k_to_48k(pcm_8k.data(), spf, out_pcm_48k);
        codec2_decode(c2_450_, pcm_8k.data(), b1);
        upsample_8k_to_48k(pcm_8k.data(), spf, out_pcm_48k);
        return !out_pcm_48k.empty();
    }
#endif
    return false;
}

bool VoiceCodecEngine::decode_plc(size_t samples_48k, std::vector<int16_t>& out_pcm_48k) {
    if (!ensure_opus_decoder()) return false;
    size_t n_req = std::clamp<size_t>(samples_48k, 120, 2880);
    out_pcm_48k.resize(n_req);
    int n = opus_decode(opus_dec_, nullptr, 0, out_pcm_48k.data(), static_cast<int>(n_req), 0);
    if (n <= 0) {
        out_pcm_48k.assign(n_req, 0);
        return false;
    }
    out_pcm_48k.resize(static_cast<size_t>(n));
    return true;
}

} // namespace spldsl::host
