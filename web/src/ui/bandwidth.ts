import { TEST_MS, speedTestLabel, formatTestSpeed } from '../protocol/bandwidth';
import { SpeedTestState, encodeSpeedTestPacket, type SpeedTestReport } from '../protocol/codec';
import type { ModemTransport } from '../transport/transport';

import { $, icon, log } from './elements';
const button = $<HTMLButtonElement>('run');
const status = $('teststate');
const chatControls = document.querySelectorAll<HTMLInputElement | HTMLButtonElement>(
  '#chat-form input,#chat-form button',
);
const chart = document.querySelector<SVGElement>('#spark')!;

export class BandwidthPanel {
  private linked = false;
  private report?: SpeedTestReport;
  private samples: SpeedTestReport[] = [];

  constructor(private transport: () => ModemTransport | null) {
    button.addEventListener('click', () => {
      const link = this.transport();
      if (!link?.isConnected) return;
      if (this.running) {
        void link.writeTx(encodeSpeedTestPacket(false));
      } else if (this.linked) {
        this.report = { state: SpeedTestState.Running, elapsedMs: 0, bytesAcked: 0, bps: 0 };
        this.samples = [this.report];
        this.render();
        void link.writeTx(encodeSpeedTestPacket(true)).then((ok) => {
          if (!ok && this.running) {
            this.report = { state: SpeedTestState.Stopped, elapsedMs: 0, bytesAcked: 0, bps: 0 };
            this.render();
          }
        });
      }
    });
    this.render();
  }

  get running(): boolean {
    return this.report?.state === SpeedTestState.Running;
  }

  setLink(linked: boolean): void {
    if (linked === this.linked) return;
    this.linked = linked;
    if (!linked && this.running) {
      this.report = { ...this.report!, state: SpeedTestState.LinkLost };
    } else if (!linked) {
      this.report = undefined;
    }
    this.render();
  }

  onReport(report: SpeedTestReport): void {
    if (!this.linked) return;
    const prev = this.samples.at(-1);
    if (!this.running || !prev || report.elapsedMs < prev.elapsedMs) this.samples = [];
    else if (report.elapsedMs === prev.elapsedMs) this.samples.pop();
    this.samples.push(report);
    this.report = report;
    this.render();
  }

  private render(): void {
    const r = this.report;
    const label = speedTestLabel(r?.state ?? SpeedTestState.Idle, this.linked);
    const phaseLabel =
      r?.state === SpeedTestState.Running && r.phase !== undefined ? (r.phase ? ' (RX)' : ' (TX)') : '';
    status.textContent = label + phaseLabel;
    if (r) {
      const totalBytes = r.bytesAcked + (r.rxBytes ?? 0);
      status.append(
        ' · ' + (r.elapsedMs / 1000).toFixed(1) + ' s · ' + (totalBytes / 1000).toFixed(1) + ' kB',
      );
    } else this.samples = [];
    $('throughput').textContent = '—';
    if (r) {
      const unit = document.createElement('small');
      unit.textContent = 'kbps';
      if (r.rxBps !== undefined && (r.phase === 1 || r.rxBps > 0)) {
        $('throughput').replaceChildren(
          `TX ${(r.bps / 1000).toFixed(1)} · RX ${(r.rxBps / 1000).toFixed(1)} `,
          unit,
        );
      } else {
        $('throughput').replaceChildren((r.bps / 1000).toFixed(1) + ' ', unit);
      }
    }
    const sampleBps = (s: SpeedTestReport) => (s.phase === 1 && s.rxBps !== undefined ? s.rxBps : s.bps);
    const peak = Math.max(1, ...this.samples.map(sampleBps));
    const path = this.samples
      .map(
        (sample, i) =>
          (i ? 'L' : 'M') +
          145 * Math.min(1, sample.elapsedMs / TEST_MS) +
          ' ' +
          (51 - (48 * sampleBps(sample)) / peak),
      )
      .join(' ');
    chart.innerHTML = path
      ? `<defs><linearGradient id="shade" x2="0" y2="1"><stop stop-color="#3976ff" stop-opacity=".24"/><stop offset="1" stop-color="#3976ff" stop-opacity=".01"/></linearGradient></defs><path fill="url(#shade)" d="${path} V54H0Z"/><path d="${path}" stroke="#366dff" stroke-width="2" fill="none" stroke-linejoin="round"/>`
      : '';
    button.disabled = !this.linked;
    const action = this.running ? 'Stop test' : r ? 'Retest' : 'Run test';
    if (button.textContent !== action) {
      if (r)
        log(
          this.running ? 'Bandwidth test started' : 'Bandwidth test · ' + label + ' · ' + formatTestSpeed(r),
        );
      button.innerHTML = icon(this.running ? 'stop' : 'play') + action;
    }
    $<HTMLButtonElement>('train').disabled = !this.transport()?.isConnected || this.running;
    chatControls.forEach((control) => (control.disabled = !this.linked || this.running));
  }
}
