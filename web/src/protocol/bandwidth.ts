import { BleMsgType } from './codec';

export const TEST_MS = 12_000;

// The sender gets its full 16-bit sequence back in the BLE ACK. The far
// modem sees only the low 10 bits. Keep bit 9 clear for ordinary chat.
export const CHAT_MASK = 0x1ff;
const PROBE_BIT = 0x200;
const PROBE_MASK = 0x8000 | PROBE_BIT;

export function isProbeAck(seq: number): boolean {
  return (seq & PROBE_MASK) === PROBE_MASK;
}

export function isProbe(packet: Uint8Array): boolean {
  // 0xff cannot start a UTF-8 chat message. A leading NUL would also be
  // legal in UTF-8, so use this marker even for one-byte survival probes.
  return packet[0] === BleMsgType.Text && !!(packet[2] & 2) && packet[3] === 0xff;
}

let nextId = Math.floor(Math.random() * 0x4000);

export class BandwidthTest {
  private pending = new Set<number>();
  private readonly size: number;
  private bytes = 0;
  private endedAt?: number;
  private outcome = 'Testing';

  constructor(readonly tier: number, private readonly start: number) {
    // One full ARQ fragment per message on each tier.
    this.size = tier === 3 ? 24 : tier === 2 ? 11 : 1;
  }

  get running(): boolean { return this.endedAt === undefined; }

  stop(now: number, reason: string): void {
    if (!this.running) return;
    this.endedAt = now;
    this.outcome = reason;
  }

  // A tier change would fragment queued traffic at the new speed. Give the
  // final two probes time to drain without extending the measured interval.
  settling(now: number): boolean {
    return this.endedAt !== undefined && this.pending.size > 0 && now - this.endedAt < 3000;
  }

  private expire(now: number): void {
    if (now >= this.start + TEST_MS) {
      this.stop(this.start + TEST_MS, this.bytes ? 'Complete' : 'No acknowledgments');
    }
  }

  next(now: number): Uint8Array | null {
    this.expire(now);
    // Keep the modem fed while an ACK travels over BLE, without filling
    // its text queue or leaving a long backlog when the test stops.
    if (!this.running || this.pending.size >= 2) return null;
    const id = nextId++ & 0x3fff;
    const seq = PROBE_MASK | ((id & ~CHAT_MASK) << 1) | (id & CHAT_MASK);
    this.pending.add(seq);
    const packet = new Uint8Array(3 + this.size);
    packet.set([BleMsgType.Text, seq & 255, seq >> 8, 0xff]);
    // Leave the next byte zero to terminate USB serial text diagnostics.
    for (let i = 5; i < packet.length; i++) packet[i] = (seq + i * 73) & 255;
    return packet;
  }

  acknowledge(seq: number, now: number): number {
    this.expire(now);
    if (!this.pending.delete(seq) || !this.running) return 0;
    this.bytes += this.size;
    return this.size;
  }

  snapshot(now: number) {
    this.expire(now);
    const elapsed = Math.max(0, (this.endedAt ?? now) - this.start);
    const bps = elapsed ? this.bytes * 8000 / elapsed : 0;
    return { elapsed, bps, bytes: this.bytes, status: this.outcome };
  }
}
