#include "sigma_delta_tx.hpp"
#include "analog_rx.hpp"
#include "spldsl/phy_css.hpp"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <vector>

using namespace spldsl::pico;
#define CHECK(x) do { if (!(x)) { std::cerr << __LINE__ << ": " #x "\n"; std::exit(1); } } while (0)

static std::vector<uint32_t> render(const std::vector<int16_t>& samples, size_t chunk) {
    size_t total = kWakeChirpSamples + kLeadInSamples + samples.size() + kTailSamples;
    SigmaDeltaTxState state{samples.data(), samples.size(), 0, total, 4096, 0, 0};
    std::vector<uint32_t> words(total * kWordsPerSample);
    size_t offset = 0;
    while (offset < words.size()) {
        size_t n = fill_pdm_chunk(state, words.data() + offset, chunk);
        CHECK(n && n <= chunk && n % kWordsPerSample == 0);
        offset += n;
    }
    CHECK(state.pos == total && !state.e1 && !state.e2);
    return words;
}

static void test_common_mode_wake() {
    // Ideal 12-bit conversion of an alternating weak signal, ignoring ADC skew.
    auto probe = [](int common) {
        auto adc = [](int v) { return static_cast<uint16_t>(std::clamp(v, 0, 4095)); };
        const auto high = adc(common + 205);
        const auto low = adc(common - 205);
        const int span = combine_diff_sample(high, low) - combine_diff_sample(low, high);
        return wake_detected(span, 7 * span);
    };
    CHECK(probe(2048));
    CHECK(probe(512));
    CHECK(probe(3584));
    // Clipping either peak reduces the span below the 400-count wake threshold.
    CHECK(!probe(100));
    CHECK(!probe(3995));
}

static void test_weak_css_capture() {
    // At 1/10 amplitude the full-swing wake is ~410 ADC counts p-p.
    CHECK(wake_detected(410, 3 * 410));
    CHECK(!wake_detected(240, 720));
    CHECK(!wake_detected(205, 100));
    CHECK(!wake_detected(24, 150));
    CHECK(quiet_window(95 * 5, 410));

    const uint8_t bytes[] = {0, 0xff, 0x55, 0xaa};
    auto samples = spldsl::PhyCss::modulate(bytes, sizeof(bytes));
    CHECK(!samples.empty());
    bool previous_quiet = false;
    bool below_old_threshold = false;
    for (size_t i = 0; i + 96 <= samples.size(); i += 96) {
        uint32_t slew = 0;
        for (size_t j = i + 1; j < i + 96; ++j)
            slew += std::abs(samples[j] / 160 - samples[j - 1] / 160);
        below_old_threshold |= slew < 95 * 40;
        CHECK(!(previous_quiet && quiet_window(slew, 410)));
        previous_quiet = quiet_window(slew, 410);
    }
    CHECK(below_old_threshold);
}

int main() {
    test_common_mode_wake();
    test_weak_css_capture();
    std::vector<int16_t> samples(1024);
    for (size_t i = 0; i < samples.size(); ++i)
        samples[i] = static_cast<int16_t>(static_cast<int>(i * 3719 % 56000) - 28000);
    auto words = render(samples, 512);
    CHECK(words == render(samples, 12));
    CHECK(words.size() == (samples.size() + 74) * 4);
    size_t pos = (kWakeChirpSamples + kLeadInSamples) * 4;
    // Twice integrating the density error must reconstruct a bounded
    // rounding residual, including across every DMA buffer boundary.
    int32_t first = 0, second = 0, prev = 4096;
    for (auto sample : samples) {
        int32_t cur = (sample + 32768) >> 3;
        for (int sub = 1; sub <= 4; ++sub) {
            int32_t target = prev + (((cur - prev) * sub) >> 2);
            first += target - 256 * __builtin_popcount(words[pos++]);
            second += first;
            CHECK(second >= -128 && second <= 127);
        }
        prev = cur;
    }
    while (pos < words.size()) CHECK(__builtin_popcount(words[pos++]) == 16);
    CHECK(render({-32768, 32767, 0}, 4) == render({-32768, 32767, 0}, 512));

    // Verify differential 2-pin complementary PDM expansion (every bit-pair is strictly 0b01 or 0b10,
    // and TX+ matches kPdm32 bit-for-bit across DMA chunk boundaries).
    size_t total = kWakeChirpSamples + kLeadInSamples + samples.size() + kTailSamples;
    SigmaDeltaTxState diff_st{samples.data(), samples.size(), 0, total, 4096, 0, 0};
    std::vector<uint32_t> diff_words(total * kDiffWordsPerSample);
    size_t off = 0;
    while (off < diff_words.size()) {
        size_t n = fill_pdm_chunk_diff(diff_st, diff_words.data() + off, 1024);
        CHECK(n && n <= 1024 && n % kDiffWordsPerSample == 0);
        off += n;
    }
    CHECK(diff_st.pos == total && !diff_st.e1 && !diff_st.e2);
    for (size_t i = 0; i < words.size(); ++i) {
        uint32_t w0 = diff_words[i * 2];
        uint32_t w1 = diff_words[i * 2 + 1];
        uint32_t recon_pos = 0;
        for (uint32_t b = 0; b < 16; ++b) {
            uint32_t p0 = (w0 >> (2u * b)) & 3u;
            uint32_t p1 = (w1 >> (2u * b)) & 3u;
            CHECK(p0 == 1u || p0 == 2u);
            CHECK(p1 == 1u || p1 == 2u);
            if (p0 == 1u) recon_pos |= (1u << b);
            if (p1 == 1u) recon_pos |= (1u << (16u + b));
        }
        CHECK(recon_pos == words[i]);
    }
}
