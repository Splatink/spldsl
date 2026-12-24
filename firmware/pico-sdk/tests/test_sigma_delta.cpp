#include "sigma_delta_tx.hpp"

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

int main() {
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
}
