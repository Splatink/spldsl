import type { StatsSnapshot } from '../protocol/codec';

const smoothingMs = 1000;

export class TelemetryDisplay {
  private latest?: StatsSnapshot;
  private lastSampleMs = 0;
  private pending = false;

  reset(): void {
    this.latest = undefined;
    this.pending = false;
  }

  push(sample: StatsSnapshot, now = performance.now()): void {
    const prev = this.latest;
    // Weight by elapsed time so serial bursts don't accelerate the filter.
    const alpha = 1 - Math.exp(-(now - this.lastSampleMs) / smoothingMs);
    this.lastSampleMs = now;
    this.pending = true;
    if (!prev) {
      this.latest = sample;
      return;
    }

    const blend = (a: number, b: number) => Number.isFinite(a) ? a + alpha * (b - a) : b;
    const optional = (a: number | null, b: number | null) =>
      a === null || b === null ? b : blend(a, b);

    // Keep counters, negotiated rates, bit loading and the scope capture exact.
    this.latest = {
      ...sample,
      snrDb: blend(prev.snrDb, sample.snrDb),
      snrPerTone: sample.snrPerTone.map((db, i) => blend(prev.snrPerTone[i], db)),
      signalVppMv: blend(prev.signalVppMv, sample.signalVppMv),
      dcOffsetMv: blend(prev.dcOffsetMv, sample.dcOffsetMv),
      noiseFloorDb: blend(prev.noiseFloorDb, sample.noiseFloorDb),
      rcRiseTimeUs: blend(prev.rcRiseTimeUs, sample.rcRiseTimeUs),
      clockDriftPpm: blend(prev.clockDriftPpm, sample.clockDriftPpm),
      rttMs: blend(prev.rttMs, sample.rttMs),
      attenuationDb: optional(prev.attenuationDb, sample.attenuationDb),
      preambleNoiseMv: optional(prev.preambleNoiseMv, sample.preambleNoiseMv),
      txDurationUs: optional(prev.txDurationUs, sample.txDurationUs),
      demodUs: optional(prev.demodUs, sample.demodUs),
    };
  }

  take(): StatsSnapshot | undefined {
    if (!this.pending) return;
    this.pending = false;
    return this.latest;
  }
}
