import type { StatsSnapshot } from '../protocol/codec';

// Recessed P31 Green Phosphor CRT Renderer (high-DPI Canvas 2D).
export class SignalDashboard {
  private scopeCtx: CanvasRenderingContext2D;
  private eyeCtx: CanvasRenderingContext2D;
  private specCtx: CanvasRenderingContext2D;
  private peakHold = new Float32Array(32);

  constructor(
    private scopeCanvas: HTMLCanvasElement,
    private eyeCanvas: HTMLCanvasElement,
    private specCanvas: HTMLCanvasElement,
  ) {
    this.scopeCtx = scopeCanvas.getContext('2d')!;
    this.eyeCtx = eyeCanvas.getContext('2d')!;
    this.specCtx = specCanvas.getContext('2d')!;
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
    this.peakHold.fill(0);
    const s = this.resizeCanvas(this.scopeCanvas);
    this.drawGraticule(this.scopeCtx, s.w, s.h, ['3.3 V', '1.65 V', '0.0 V']);

    const e = this.resizeCanvas(this.eyeCanvas);
    this.drawGraticule(this.eyeCtx, e.w, e.h);

    const sp = this.resizeCanvas(this.specCanvas);
    this.drawGraticule(this.specCtx, sp.w, sp.h);
  }

  render(stats: StatsSnapshot): void {
    this.renderScope(stats.scope, stats.dcOffsetMv);
    this.renderEyeOrDiag(stats.eyeOrDiag, stats.activeTier);
    this.renderSpectrum(stats.spectrum);
  }

  private drawGraticule(ctx: CanvasRenderingContext2D, w: number, h: number, yLabels?: string[]): void {
    ctx.fillStyle = '#0b1611';
    ctx.fillRect(0, 0, w, h);

    // Subtle etched CRT graticule divisions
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

    // Center crosshair ticks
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

    // Copper-amber earth DC cursor
    const dcY = h - Math.max(0, Math.min(1, dcOffsetMv / 3300)) * h;
    ctx.strokeStyle = 'rgba(244, 179, 80, 0.65)';
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(0, dcY); ctx.lineTo(w, dcY); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = '#f4b350';
    ctx.font = '10px "IBM Plex Mono", monospace';
    ctx.fillText(`Earth DC ${(dcOffsetMv / 1000).toFixed(2)} V`, w - 102, Math.max(12, dcY - 5));

    // P31 Phosphor beam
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

  private renderEyeOrDiag(data: Int8Array, tier: number): void {
    const { w, h } = this.resizeCanvas(this.eyeCanvas);
    const ctx = this.eyeCtx;
    this.drawGraticule(ctx, w, h);

    if (tier === 3) {
      ctx.save();
      ctx.strokeStyle = 'rgba(62, 227, 143, 0.72)';
      ctx.lineWidth = 1.5;
      ctx.shadowColor = 'rgba(62, 227, 143, 0.45)';
      ctx.shadowBlur = 5;
      const win = 8;
      for (let start = 0; start + win <= data.length; start += 4) {
        ctx.beginPath();
        for (let i = 0; i < win; i++) {
          const x = (i / (win - 1)) * w;
          const y = h * 0.5 - (data[start + i] / 127) * (h * 0.4);
          if (i === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        }
        ctx.stroke();
      }
      ctx.restore();
    } else if (tier === 2) {
      const labels = ['2 kHz', '3 kHz', '4 kHz', '5 kHz'];
      const slotW = w / 4;
      const barW = Math.max(16, slotW - 22);
      for (let t = 0; t < 4; t++) {
        const val = Math.max(0, data[t * 16]) / 127;
        const bh = val * (h - 32);
        const x = t * slotW + (slotW - barW) * 0.5;
        ctx.fillStyle = '#f4b350';
        ctx.fillRect(x, h - 20 - bh, barW, bh);
        ctx.fillStyle = '#87c6a3';
        ctx.font = '10px "IBM Plex Mono", monospace';
        ctx.textAlign = 'center';
        ctx.fillText(labels[t], t * slotW + slotW * 0.5, h - 5);
      }
      ctx.textAlign = 'left';
    } else {
      ctx.save();
      ctx.strokeStyle = '#f4b350';
      ctx.lineWidth = 2;
      ctx.shadowColor = 'rgba(244, 179, 80, 0.5)';
      ctx.shadowBlur = 6;
      ctx.beginPath();
      for (let i = 0; i < data.length; i++) {
        const x = (i / (data.length - 1)) * w;
        const y = h * 0.78 - (data[i] / 127) * (h * 0.68);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.restore();
    }
  }

  private renderSpectrum(bins: Uint8Array): void {
    const { w, h } = this.resizeCanvas(this.specCanvas);
    const ctx = this.specCtx;
    this.drawGraticule(ctx, w, h);

    const barW = w / bins.length;
    // Shaded 50/60 Hz mains hum band (0..1 kHz)
    ctx.fillStyle = 'rgba(244, 179, 80, 0.10)';
    ctx.fillRect(0, 0, barW * 2, h - 18);

    for (let i = 0; i < bins.length; i++) {
      const mag = bins[i] / 255;
      this.peakHold[i] = Math.max(mag, this.peakHold[i] * 0.96);

      const bh = mag * (h - 22);
      const x = i * barW;
      ctx.fillStyle = i <= 1 ? 'rgba(244, 179, 80, 0.72)' : 'rgba(62, 227, 143, 0.65)';
      ctx.fillRect(x + 1.5, h - 18 - bh, Math.max(2, barW - 3), bh);

      const peakY = h - 18 - this.peakHold[i] * (h - 22);
      ctx.fillStyle = i <= 1 ? '#fde68a' : '#a7f3d0';
      ctx.fillRect(x + 1.5, peakY - 1.5, Math.max(2, barW - 3), 2);
    }

    ctx.fillStyle = 'rgba(135, 198, 163, 0.75)';
    ctx.font = '10px "IBM Plex Mono", monospace';
    for (let khz = 0; khz <= 16; khz += 4) {
      const x = (khz / 16) * (w - 28) + 4;
      ctx.fillText(`${khz} kHz`, x, h - 4);
    }
  }
}
