import type { StatsSnapshot } from '../protocol/codec';

// Recessed P31 Green Phosphor CRT Renderer for Mini-ADSL (TDD-DMT / OFDM).
// Panes: Wire Voltage Oscilloscope, Per-Tone SNR (dB), and Per-Tone Bit-Loading (0/1/2/4/6 bits).
export class SignalDashboard {
  private scopeCtx: CanvasRenderingContext2D;
  private snrCtx: CanvasRenderingContext2D;
  private bitsCtx: CanvasRenderingContext2D;

  constructor(
    private scopeCanvas: HTMLCanvasElement,
    private snrCanvas: HTMLCanvasElement,
    private bitsCanvas: HTMLCanvasElement,
  ) {
    this.scopeCtx = scopeCanvas.getContext('2d')!;
    this.snrCtx = snrCanvas.getContext('2d')!;
    this.bitsCtx = bitsCanvas.getContext('2d')!;
    this.clearAll();
    window.addEventListener('resize', () => this.clearAll());
  }

  private resizeCanvas(cv: HTMLCanvasElement): { w: number; h: number } {
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = cv.getBoundingClientRect();
    const w = Math.max(180, Math.round(rect.width));
    const h = Math.max(120, Math.round(rect.height));
    if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
      cv.width = Math.round(w * dpr);
      cv.height = Math.round(h * dpr);
    }
    const ctx = cv.getContext('2d')!;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { w, h };
  }

  clearAll(): void {
    const s = this.resizeCanvas(this.scopeCanvas);
    this.drawGraticule(this.scopeCtx, s.w, s.h, ['3.3 V', '1.65 V', '0.0 V']);

    const sn = this.resizeCanvas(this.snrCanvas);
    this.drawGraticule(this.snrCtx, sn.w, sn.h, ['40 dB', '20 dB', '0 dB']);

    const b = this.resizeCanvas(this.bitsCanvas);
    this.drawGraticule(this.bitsCtx, b.w, b.h, ['6b', '3b', '0b']);
  }

  render(stats: StatsSnapshot): void {
    this.renderScope(stats.scope, stats.dcOffsetMv);
    this.renderSnrPerTone(stats.snrPerTone);
    this.renderBitsPerTone(stats.bitsPerTone);
  }

  private drawGraticule(ctx: CanvasRenderingContext2D, w: number, h: number, yLabels?: string[]): void {
    ctx.fillStyle = '#0b1611';
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = 'rgba(62, 227, 143, 0.12)';
    ctx.lineWidth = 1;
    for (let i = 1; i < 8; i++) {
      const x = Math.round((i / 8) * w) + 0.5;
      ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke();
    }
    for (let i = 1; i < 4; i++) {
      const y = Math.round((i / 4) * h) + 0.5;
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
    }

    ctx.strokeStyle = 'rgba(62, 227, 143, 0.22)';
    const midY = Math.round(h * 0.5) + 0.5;
    ctx.beginPath(); ctx.moveTo(0, midY); ctx.lineTo(w, midY); ctx.stroke();

    if (yLabels && yLabels.length === 3) {
      ctx.fillStyle = 'rgba(135, 198, 163, 0.72)';
      ctx.font = '10px "IBM Plex Mono", monospace';
      ctx.fillText(yLabels[0], 6, 12);
      ctx.fillText(yLabels[1], 6, h * 0.5 - 4);
      ctx.fillText(yLabels[2], 6, h - 5);
    }
  }

  private renderScope(samples: Int8Array, dcOffsetMv: number): void {
    const { w, h } = this.resizeCanvas(this.scopeCanvas);
    const ctx = this.scopeCtx;
    this.drawGraticule(ctx, w, h, ['3.3 V', '1.65 V', '0.0 V']);

    const dcY = h - Math.max(0, Math.min(1, dcOffsetMv / 3300)) * h;
    ctx.strokeStyle = 'rgba(244, 179, 80, 0.65)';
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(0, dcY); ctx.lineTo(w, dcY); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = '#f4b350';
    ctx.font = '10px "IBM Plex Mono", monospace';
    ctx.fillText(`DC ${(dcOffsetMv / 1000).toFixed(2)} V`, w - 76, Math.max(12, dcY - 5));

    ctx.save();
    ctx.strokeStyle = '#3ee38f';
    ctx.lineWidth = 2;
    ctx.shadowColor = 'rgba(62, 227, 143, 0.65)';
    ctx.shadowBlur = 7;
    ctx.beginPath();
    for (let i = 0; i < samples.length; i++) {
      const x = (i / (samples.length - 1)) * w;
      const norm = (samples[i] + 128) / 255;
      const y = h - norm * h;
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
    ctx.restore();
  }

  private renderSnrPerTone(snrPerTone: Float32Array): void {
    const { w, h } = this.resizeCanvas(this.snrCanvas);
    const ctx = this.snrCtx;
    this.drawGraticule(ctx, w, h, ['40 dB', '20 dB', '0 dB']);

    const plotH = h - 18;
    const barW = w / snrPerTone.length;

    // Nominal training thresholds include the 2 dB margin. Negotiated bits
    // also depend on sounding history, verification backoff and hysteresis.
    const trainingDb = { bpsk: 6, qpsk: 12, qam16: 19, qam64: 26 };
    const drawThresh = (db: number, color: string) => {
      const y = plotH - (db / 40) * plotH;
      ctx.strokeStyle = color;
      ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
      ctx.setLineDash([]);
    };
    drawThresh(trainingDb.qam64, 'rgba(56, 248, 200, 0.42)');
    drawThresh(trainingDb.qam16, 'rgba(62, 227, 143, 0.35)');
    drawThresh(trainingDb.qpsk, 'rgba(244, 179, 80, 0.30)');

    for (let k = 0; k < snrPerTone.length; k++) {
      const db = Math.min(40, Math.max(0, snrPerTone[k]));
      const bh = (db / 40) * plotH;
      const x = k * barW;
      const isPilot = k === 8 || k === 24;
      if (k < 2 || k > 29) {
        ctx.fillStyle = 'rgba(135, 198, 163, 0.16)';
      } else if (isPilot) {
        ctx.fillStyle = 'rgba(96, 211, 255, 0.72)';
      } else if (db >= trainingDb.qam64) {
        ctx.fillStyle = 'rgba(56, 248, 200, 0.90)';
      } else if (db >= trainingDb.qam16) {
        ctx.fillStyle = 'rgba(62, 227, 143, 0.82)';
      } else if (db >= trainingDb.qpsk) {
        ctx.fillStyle = 'rgba(134, 239, 172, 0.72)';
      } else if (db >= trainingDb.bpsk) {
        ctx.fillStyle = 'rgba(244, 179, 80, 0.75)';
      } else {
        ctx.fillStyle = 'rgba(248, 113, 113, 0.45)';
      }
      ctx.fillRect(x + 1, plotH - bh, Math.max(2, barW - 2), bh);
    }

    ctx.fillStyle = 'rgba(135, 198, 163, 0.75)';
    ctx.font = '10px "IBM Plex Mono", monospace';
    for (const tone of [0, 8, 16, 24, 31]) {
      const x = Math.min(w - 28, (tone / 31) * (w - 20) + 2);
      ctx.fillText(`T${tone}`, x, h - 4);
    }
  }

  private renderBitsPerTone(bitsPerTone: Uint8Array): void {
    const { w, h } = this.resizeCanvas(this.bitsCanvas);
    const ctx = this.bitsCtx;
    this.drawGraticule(ctx, w, h, ['64QAM', '3b', 'OFF']);

    const plotH = h - 18;
    const barW = w / bitsPerTone.length;

    for (let k = 0; k < bitsPerTone.length; k++) {
      const bits = bitsPerTone[k];
      const isPilot = k === 8 || k === 24;
      const x = k * barW;

      if (isPilot) {
        const bh = (1 / 6) * plotH;
        ctx.fillStyle = 'rgba(96, 211, 255, 0.65)';
        ctx.fillRect(x + 1, plotH - bh, Math.max(2, barW - 2), bh);
        continue;
      }

      if (bits === 0) continue;
      const bh = (Math.min(6, bits) / 6) * plotH;
      if (bits >= 6) {
        ctx.fillStyle = '#38f8c8';
      } else if (bits >= 4) {
        ctx.fillStyle = '#3ee38f';
      } else if (bits >= 2) {
        ctx.fillStyle = '#86efac';
      } else {
        ctx.fillStyle = '#f4b350';
      }
      ctx.fillRect(x + 1, plotH - bh, Math.max(2, barW - 2), bh);
    }

    ctx.fillStyle = 'rgba(135, 198, 163, 0.75)';
    ctx.font = '10px "IBM Plex Mono", monospace';
    for (const khz of [0, 31, 62, 94, 125]) {
      const x = Math.min(w - 34, (khz / 125) * (w - 26) + 2);
      ctx.fillText(`${khz}k`, x, h - 4);
    }
  }
}
