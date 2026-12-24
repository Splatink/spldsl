// Sweep the ADC phase against the firmware's actual PDM words. No cable
// attenuation, additive noise, ADC aperture, reference noise or PIO jitter.
// Capacitance is the total at the shared node, including both boards.
#include "sigma_delta_tx.hpp"
#include "spldsl/dsp_utils.hpp"
#include "spldsl/phy_dmt.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace spldsl;
using namespace spldsl::pico;

static void sweep(const std::vector<uint32_t>& words, const uint8_t* bits,
                  double capacitance_pf, double drift_ppm) {
    constexpr size_t osr = kSigmaDeltaClockHz / kSampleRateHz;
    const double tau_ticks = 10000.0 * capacitance_pf * 1e-12 * kSigmaDeltaClockHz;
    const double decay = std::exp(-1.0 / tau_ticks);
    // Exact 1-pole response, including fractional delay at the ADC instant.
    std::vector<double> voltage(words.size() * 32 + 1);
    voltage[0] = 2047.5;
    auto drive = [&](size_t i) { return ((words[i / 32] >> (i % 32)) & 1u) * 4095.0; };
    for (size_t i = 0; i + 1 < voltage.size(); ++i)
        voltage[i + 1] = drive(i) + (voltage[i] - drive(i)) * decay;

    double low = 100, high = 0, sum = 0, noise = 0;
    size_t valid = 0;
    for (size_t phase = 0; phase < osr; ++phase) {
        std::vector<uint16_t> adc;
        const double step = osr * (1.0 + drift_ppm * 1e-6);
        for (double t = osr * kWakeChirpSamples + phase; t < voltage.size() - 1; t += step) {
            const size_t i = static_cast<size_t>(t);
            const double v = drive(i) + (voltage[i] - drive(i)) * std::exp(-(t - i) / tau_ticks);
            adc.push_back(static_cast<uint16_t>(std::lround(v)));
        }
        DcBlocker hp;
        float dc;
        std::vector<int16_t> raw(adc.size());
        hp.process_block_q12(adc.data(), raw.data(), raw.size(), dc);
        auto r = PhyDmt::demodulate_q12(raw.data(), raw.size(), bits, 144);
        if (!r.valid) continue;
        ++valid;
        low = std::min<double>(low, r.snr_db);
        high = std::max<double>(high, r.snr_db);
        sum += r.snr_db;
        noise += r.preamble_noise_mv;
    }
    std::printf("%3.0f pF  %2.0f ppm  %zu/%zu valid", capacitance_pf, drift_ppm, valid, osr);
    if (valid) std::printf("  SNR %.1f..%.1f dB (mean %.1f)  residual %.1f mV RMS",
                           low, high, sum / valid, noise / valid);
    std::puts("");
}

int main() {
    uint8_t bits[kDmtNumTones];
    PhyDmt::make_robust_profile(bits);
    const uint8_t payload[] = {1, 2, 3};
    auto tx = PhyDmt::modulate(payload, sizeof(payload), bits, false);
    const size_t total = kWakeChirpSamples + kLeadInSamples + tx.size() + kTailSamples;
    SigmaDeltaTxState state{tx.data(), tx.size(), 0, total, 4096, 0, 0};
    std::vector<uint32_t> words(total * kWordsPerSample);
    if (fill_pdm_chunk(state, words.data(), words.size()) != words.size()) return 1;
    for (double c : {22., 44., 66., 100.})
        for (double ppm : {0., 20., 40.}) sweep(words, bits, c, ppm);
}
