import { TEST_MS, formatDialSpeed, nextDialLimit, speedTestLabel } from '../protocol/bandwidth';
import { SpeedTestState, encodeSpeedTestPacket, type SpeedTestReport } from '../protocol/codec';
import type { ModemTransport } from '../transport/transport';

const element = (id: string) => document.getElementById(id)!;
const button = element('btn-test') as HTMLButtonElement;
const status = element('test-status');
const retrainButton = element('btn-retrain') as HTMLButtonElement | null;
const chatControls = document.querySelectorAll<HTMLInputElement | HTMLButtonElement>('#chat-form input, #chat-form button');

// Drives the Pico-to-Pico wire speedtest: browser only sends Start/Stop over BLE
// and renders live wire-only goodput reported by the Pico (zero Bluetooth in data path).
export class BandwidthPanel {
  private linked = false;
  private report?: SpeedTestReport;
  private limit = 25000;

  constructor(private transport: () => ModemTransport | null) {
    button.addEventListener('click', () => {
      const link = this.transport();
      if (!link?.isConnected) return;
      if (this.running) {
        void link.writeTx(encodeSpeedTestPacket(false));
      } else if (this.linked) {
        this.limit = 25000;
        this.report = { state: SpeedTestState.Running, elapsedMs: 0, bytesAcked: 0, bps: 0 };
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
      this.report = { ...(this.report!), state: SpeedTestState.LinkLost };
    } else if (!linked) {
      this.report = undefined;
    }
    this.render();
  }

  onReport(report: SpeedTestReport): void {
    if (report.state === SpeedTestState.Running && report.elapsedMs === 0) {
      this.limit = 25000;
    }
    this.report = report;
    this.render();
  }

  private render(): void {
    const r = this.report;
    const elapsed = r?.elapsedMs ?? 0;
    const bps = r?.bps ?? 0;
    this.limit = nextDialLimit(bps, this.limit);
    const fraction = Math.min(1, bps / this.limit);

    element('test-speed').textContent = formatDialSpeed(r);
    element('test-max').textContent = String(this.limit);
    element('test-fill').style.strokeDashoffset = String(100 * (1 - fraction));
    element('test-needle').style.transform = `rotate(${180 * fraction}deg)`;
    element('test-progress').style.width = `${Math.min(100, (100 * elapsed) / TEST_MS)}%`;
    element('test-bytes').textContent = r ? `${r.bytesAcked} B` : '— B';
    element('test-time').textContent = `${(elapsed / 1000).toFixed(1)} / ${TEST_MS / 1000} s`;

    const label = speedTestLabel(r?.state ?? SpeedTestState.Idle, this.linked);
    if (status.textContent !== label) status.textContent = label;
    button.disabled = !this.linked && !this.running;
    button.textContent = this.running ? 'Stop test' : r ? 'Retest' : 'Start test';
    if (retrainButton) retrainButton.disabled = !this.transport()?.isConnected || this.running;
    chatControls.forEach(control => { control.disabled = this.running; });
  }
}
