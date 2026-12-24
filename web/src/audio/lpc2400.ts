// Ultra-low-bitrate LPC-1280 speech codec (8th-order Linear Predictive Coding)
// 8 kHz mono, 400 samples/frame (50 ms) -> 8 bytes/frame (1.28 kbps)!
// 3 frames (24 bytes = 150 ms of speech) pack cleanly into a single Tier 3 TDD burst
// for continuous, gap-free real-time voice over single-wire copper/fence links.

export class Lpc2400Codec {
  static readonly SAMPLE_RATE = 8000;
  static readonly FRAME_SAMPLES = 400; // 50 ms
  static readonly ORDER = 8;
  static readonly PACKED_BYTES = 8; // [logGain:1][voiced:1|pitch:7][8x 6-bit arcsin-warped kRef:6]

  private static readonly MAX_K = 0.96;
  private static readonly ASIN_MAX_K = Math.asin(Lpc2400Codec.MAX_K);

  private preemphMem = 0;
  private synthMem = new Float32Array(Lpc2400Codec.ORDER);
  private deemphMem = 0;
  private pitchPhase = 0;
  private rngState = 0x12345678;

  reset(): void {
    this.preemphMem = 0;
    this.synthMem.fill(0);
    this.deemphMem = 0;
    this.pitchPhase = 0;
  }

  encode(pcm: Float32Array): Uint8Array {
    const N = Lpc2400Codec.FRAME_SAMPLES;
    const P = Lpc2400Codec.ORDER;

    // 1. Pre-emphasis (0.93) with persistent state + Hann window for autocorrelation.
    const x = new Float32Array(N);
    let prev = this.preemphMem;
    for (let i = 0; i < N; i++) {
      const s = i < pcm.length ? pcm[i] : 0;
      const pe = s - 0.93 * prev;
      prev = s;
      const w = 0.5 * (1 - Math.cos((2 * Math.PI * i) / (N - 1)));
      x[i] = pe * w;
    }
    this.preemphMem = prev;

    // 2. Autocorrelation r[0..P].
    const r = new Float32Array(P + 1);
    for (let k = 0; k <= P; k++) {
      let sum = 0;
      for (let i = 0; i < N - k; i++) sum += x[i] * x[i + k];
      r[k] = sum;
    }

    const out = new Uint8Array(Lpc2400Codec.PACKED_BYTES);
    if (r[0] < 1e-6) return out; // Silence frame

    // 3. Levinson-Durbin recursion -> reflection coefficients k[1..P] (guaranteed stable if |k| < 1).
    const a = new Float32Array(P + 1);
    const aPrev = new Float32Array(P + 1);
    const kRef = new Float32Array(P);
    let err = r[0];

    for (let m = 1; m <= P; m++) {
      let acc = r[m];
      for (let j = 1; j < m; j++) acc += aPrev[j] * r[m - j];
      let km = -acc / (err + 1e-9);
      km = Math.max(-Lpc2400Codec.MAX_K, Math.min(Lpc2400Codec.MAX_K, km));
      kRef[m - 1] = km;

      a[m] = km;
      for (let j = 1; j < m; j++) a[j] = aPrev[j] + km * aPrev[m - j];
      for (let j = 1; j <= m; j++) aPrev[j] = a[j];
      err *= 1 - km * km;
    }

    // 4. Pitch & voicing detection via normalized autocorrelation in [20..120] samples (66..400 Hz).
    let bestLag = 50;
    let bestCorr = 0;
    for (let lag = 20; lag <= 120; lag++) {
      let dot = 0;
      let e1 = 1e-9;
      let e2 = 1e-9;
      for (let i = 0; i < N - lag; i++) {
        dot += pcm[i] * pcm[i + lag];
        e1 += pcm[i] * pcm[i];
        e2 += pcm[i + lag] * pcm[i + lag];
      }
      const c = dot / Math.sqrt(e1 * e2);
      if (c > bestCorr) {
        bestCorr = c;
        bestLag = lag;
      }
    }

    const voiced = bestCorr > 0.38 ? 1 : 0;

    // Compensate for Hann window power loss (mean(w^2) = 0.375) and log-quantize gain [-55..0 dB].
    const gain = Math.sqrt(Math.max(err, 0) / (N * 0.375));
    const gainDb = 20 * Math.log10(gain + 1e-6);
    const gainByte = gainDb <= -55
      ? 0
      : Math.max(1, Math.min(255, Math.round(((gainDb + 55) / 55) * 254) + 1));

    out[0] = gainByte;
    out[1] = (voiced ? 0x80 : 0) | (bestLag & 0x7f);

    // Pack 8x 6-bit arcsin-warped reflection coefficients (48 bits -> 6 bytes).
    let bitBuf = 0;
    let bitCount = 0;
    let bytePos = 2;
    for (let i = 0; i < P; i++) {
      const warped = Math.asin(kRef[i]) / Lpc2400Codec.ASIN_MAX_K; // [-1 .. +1]
      const q = Math.max(0, Math.min(63, Math.round((warped + 1) * 0.5 * 63)));
      bitBuf = (bitBuf << 6) | q;
      bitCount += 6;
      while (bitCount >= 8) {
        bitCount -= 8;
        out[bytePos++] = (bitBuf >>> bitCount) & 0xff;
      }
    }
    return out;
  }

  decode(packet: Uint8Array): Float32Array {
    const N = Lpc2400Codec.FRAME_SAMPLES;
    const P = Lpc2400Codec.ORDER;
    const out = new Float32Array(N);
    if (packet.length < Lpc2400Codec.PACKED_BYTES) return out;

    const gainByte = packet[0];
    const voiced = (packet[1] & 0x80) !== 0;
    const pitchLag = Math.max(20, Math.min(120, packet[1] & 0x7f || 50));

    // Smooth click-free decay on silence frames.
    if (gainByte === 0) {
      let deemph = this.deemphMem;
      for (let i = 0; i < N; i++) {
        deemph *= 0.85;
        out[i] = deemph * 0.7;
      }
      this.deemphMem = deemph;
      for (let j = 0; j < P; j++) this.synthMem[j] *= 0.1;
      return out;
    }

    const gainDb = ((gainByte - 1) / 254) * 55 - 55;
    const gain = Math.pow(10, gainDb / 20);

    // Unpack 8x 6-bit arcsin-warped reflection coefficients and reconstruct predictor a[1..P].
    const a = new Float32Array(P + 1);
    const aPrev = new Float32Array(P + 1);
    let bitBuf = 0;
    let bitCount = 0;
    let bytePos = 2;

    for (let m = 1; m <= P; m++) {
      while (bitCount < 6) {
        bitBuf = (bitBuf << 8) | packet[bytePos++];
        bitCount += 8;
      }
      bitCount -= 6;
      const q = (bitBuf >>> bitCount) & 0x3f;
      const warped = (q / 63) * 2 - 1;
      const km = Math.sin(warped * Lpc2400Codec.ASIN_MAX_K);

      a[m] = km;
      for (let j = 1; j < m; j++) a[j] = aPrev[j] + km * aPrev[m - j];
      for (let j = 1; j <= m; j++) aPrev[j] = a[j];
    }

    // Synthesize excitation (voiced impulse train or RMS-matched unvoiced noise) through all-pole filter.
    let deemph = this.deemphMem;
    for (let i = 0; i < N; i++) {
      let exc = 0;
      if (voiced) {
        this.pitchPhase += 1;
        if (this.pitchPhase >= pitchLag) {
          this.pitchPhase -= pitchLag;
          exc = Math.sqrt(pitchLag);
        }
      } else {
        // Fast xorshift32 noise scaled to ~unit RMS to match voiced energy
        this.rngState ^= this.rngState << 13;
        this.rngState ^= this.rngState >>> 17;
        this.rngState ^= this.rngState << 5;
        exc = (((this.rngState >>> 0) / 0xffffffff) * 2 - 1) * 1.5;
      }

      let y = exc * gain;
      for (let j = 1; j <= P; j++) {
        y -= a[j] * this.synthMem[j - 1];
      }
      y = Math.max(-1.0, Math.min(1.0, y));

      for (let j = P - 1; j > 0; j--) this.synthMem[j] = this.synthMem[j - 1];
      this.synthMem[0] = y;

      // Persistent de-emphasis filter (matches 0.93 pre-emphasis without frame-boundary clicks)
      deemph = y + 0.85 * deemph;
      out[i] = Math.max(-0.95, Math.min(0.95, deemph * 0.7));
    }
    this.deemphMem = deemph;
    return out;
  }
}
