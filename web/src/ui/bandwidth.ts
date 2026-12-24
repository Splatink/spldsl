import { BandwidthTest, TEST_MS } from '../protocol/bandwidth';
import type { ModemTransport } from '../transport/transport';

const element = (id: string) => document.getElementById(id)!;
const button = element('btn-test') as HTMLButtonElement;
const status = element('test-status');
const tierButtons = document.querySelectorAll<HTMLButtonElement>('#tier-control button');
const chatControls = document.querySelectorAll<HTMLInputElement | HTMLButtonElement>('#chat-form input, #chat-form button');

export class BandwidthPanel {
  private tier = 0;
  private test?: BandwidthTest;
  private limit = 1000;
  private timer?: number;

  constructor(private transport: () => ModemTransport | null) {
    button.addEventListener('click', () => {
      if (this.running) {
        this.stop('Cancelled');
      } else if (this.tier && this.transport()?.isConnected) {
        this.test = new BandwidthTest(this.tier, performance.now());
        this.timer = window.setInterval(() => this.update(), 100);
        this.update();
      }
    });
  }

  get running(): boolean { return !!this.test?.running; }

  setLink(tier: number): void {
    if (tier === this.tier) return;
    this.tier = tier;
    if (this.running) this.test?.stop(performance.now(), tier ? 'Tier changed' : 'Link lost');
    else this.test = undefined;
    this.update();
  }

  acknowledge(seq: number): number {
    if (!this.test) return 0;
    const bytes = this.test.acknowledge(seq, performance.now());
    this.update();
    return bytes;
  }

  private stop(reason: string): void {
    this.test?.stop(performance.now(), reason);
    this.update();
  }

  private update(): void {
    const test = this.test;
    const now = performance.now();
    const result = test?.snapshot(now);
    const elapsed = result?.elapsed ?? 0;
    const bps = result?.bps ?? 0;
    if (!elapsed) this.limit = this.tier === 1 ? 25 : this.tier === 2 ? 300 : 1000;
    while (bps > this.limit) this.limit *= 2;
    const fraction = bps / this.limit;
    element('test-speed').textContent = result ? bps.toFixed(bps < 100 ? 1 : 0) : '—';
    element('test-max').textContent = String(this.limit);
    element('test-fill').style.strokeDashoffset = String(100 * (1 - fraction));
    element('test-needle').style.transform = `rotate(${180 * fraction}deg)`;
    element('test-progress').style.width = `${100 * elapsed / TEST_MS}%`;
    element('test-bytes').textContent = `${result?.bytes ?? '—'} B`;
    element('test-time').textContent = `${(elapsed / 1000).toFixed(1)} / ${TEST_MS / 1000} s`;
    const settling = this.tier === test?.tier && test.settling(now);
    const label = settling && result?.status === 'Complete' ? 'Finishing'
      : result?.status ?? (this.tier ? 'Ready' : 'Waiting for link');
    if (status.textContent !== label) status.textContent = label;
    button.disabled = !this.tier || settling;
    button.textContent = this.running ? 'Stop test' : test ? 'Retest' : 'Start test';
    tierButtons.forEach(control => { control.disabled = this.running || settling; });
    chatControls.forEach(control => { control.disabled = this.running; });

    if (!test?.running) {
      if (!settling) window.clearInterval(this.timer);
      return;
    }
    const link = this.transport();
    if (!link?.isConnected) return this.stop('Disconnected');
    for (let packet = test.next(now); packet; packet = test.next(now)) {
      link.writeTx(packet).catch(() => false).then(sent => {
        if (!sent && this.test === test && test.running) this.stop('Write failed');
      });
    }
  }
}
