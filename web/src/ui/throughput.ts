interface ByteSample {
  ts: number;
  bytes: number;
}

export interface ThroughputSnapshot {
  txKbps: number;
  rxKbps: number;
  totalKbps: number;
}

export class ThroughputMeter {
  private txSamples: ByteSample[] = [];
  private rxSamples: ByteSample[] = [];

  constructor(private readonly windowMs = 1000) {}

  recordTx(bytes: number, now = performance.now()): void {
    if (bytes > 0) this.txSamples.push({ ts: now, bytes });
  }

  recordRx(bytes: number, now = performance.now()): void {
    if (bytes > 0) this.rxSamples.push({ ts: now, bytes });
  }

  snapshot(now = performance.now()): ThroughputSnapshot {
    const cutoff = now - this.windowMs;
    this.prune(this.txSamples, cutoff);
    this.prune(this.rxSamples, cutoff);

    const txBytes = this.sum(this.txSamples);
    const rxBytes = this.sum(this.rxSamples);

    // (bytes * 8 bits) / (windowMs / 1000 s) / 1000 = (bytes * 8) / windowMs kbps
    const txKbps = (txBytes * 8) / this.windowMs;
    const rxKbps = (rxBytes * 8) / this.windowMs;
    return { txKbps, rxKbps, totalKbps: txKbps + rxKbps };
  }

  reset(): void {
    this.txSamples.length = 0;
    this.rxSamples.length = 0;
  }

  private prune(samples: ByteSample[], cutoff: number): void {
    let drop = 0;
    while (drop < samples.length && samples[drop].ts < cutoff) drop++;
    if (drop > 0) samples.splice(0, drop);
  }

  private sum(samples: ByteSample[]): number {
    let total = 0;
    for (let i = 0; i < samples.length; i++) total += samples[i].bytes;
    return total;
  }
}
