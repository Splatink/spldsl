import type { ModemTransport } from './transport';

const SLIP_END = 0xc0;
const SLIP_ESC = 0xdb;
const SLIP_ESC_END = 0xdc;
const SLIP_ESC_ESC = 0xdd;

const CHAN_RX = 0x01;
const CHAN_STATS = 0x02;
const CHAN_TX = 0x03;
const CHAN_LOG = 0x04;

export function slipEncode(channel: number, payload: Uint8Array): Uint8Array {
  const out: number[] = [SLIP_END];
  const push = (b: number) => {
    if (b === SLIP_END) out.push(SLIP_ESC, SLIP_ESC_END);
    else if (b === SLIP_ESC) out.push(SLIP_ESC, SLIP_ESC_ESC);
    else out.push(b);
  };
  push(channel);
  for (let i = 0; i < payload.length; i++) push(payload[i]);
  out.push(SLIP_END);
  return new Uint8Array(out);
}

export class WebSerialTransport implements ModemTransport {
  onRxData: ((data: Uint8Array) => void) | null = null;
  onStatsData: ((data: Uint8Array) => void) | null = null;
  onNodeName: ((name: string) => void) | null = null;
  onDisconnect: (() => void) | null = null;

  private port: SerialPort | null = null;
  private reader: ReadableStreamDefaultReader<Uint8Array> | null = null;
  private writer: WritableStreamDefaultWriter<Uint8Array> | null = null;
  private connected = false;
  private name = 'SPLDSL USB';
  private writeChain: Promise<void> = Promise.resolve();

  get isConnected(): boolean {
    return this.connected;
  }

  get deviceName(): string {
    return this.name;
  }

  async connect(): Promise<void> {
    if (!navigator.serial) {
      throw new Error('Web Serial API not available (use Chrome/Edge over HTTPS or localhost)');
    }
    const port = await navigator.serial.requestPort({
      filters: [{ usbVendorId: 0x2e8a }],
    });
    await port.open({ baudRate: 115200 });
    const info = port.getInfo();
    this.name = info.usbProductId === 0x000a ? 'SPLDSL-PICO-A'
      : info.usbProductId === 0x0009 ? 'SPLDSL-PICO-B'
      : 'SPLDSL Pico (USB)';

    this.port = port;
    this.writer = port.writable?.getWriter() ?? null;
    this.reader = port.readable?.getReader() ?? null;
    this.connected = true;
    void this.readLoop();
  }

  async disconnect(): Promise<void> {
    if (!this.connected && !this.port) return;
    this.connected = false;
    try { await this.reader?.cancel(); } catch {}
    try { this.reader?.releaseLock(); } catch {}
    try { this.writer?.releaseLock(); } catch {}
    try { await this.port?.close(); } catch {}
    this.reader = null;
    this.writer = null;
    this.port = null;
  }

  writeTx(data: Uint8Array): Promise<boolean> {
    if (!this.connected || !this.writer) return Promise.resolve(false);
    const frame = slipEncode(CHAN_TX, data);
    return new Promise<boolean>((resolve) => {
      this.writeChain = this.writeChain.then(async () => {
        if (!this.connected || !this.writer) {
          resolve(false);
          return;
        }
        try {
          await this.writer.write(frame);
          resolve(true);
        } catch {
          resolve(false);
        }
      });
    });
  }

  private async readLoop(): Promise<void> {
    const buf: number[] = [];
    let inEsc = false;
    try {
      while (this.connected && this.reader) {
        const { value, done } = await this.reader.read();
        if (done) break;
        if (!value) continue;
        for (let i = 0; i < value.length; i++) {
          const b = value[i];
          if (b === SLIP_END) {
            if (buf.length >= 2) {
              const chan = buf[0];
              const payload = new Uint8Array(buf.slice(1));
              if (chan === CHAN_RX) {
                this.onRxData?.(payload);
              } else if (chan === CHAN_STATS) {
                this.onStatsData?.(payload);
              } else if (chan === CHAN_LOG) {
                const text = new TextDecoder().decode(payload);
                const firstToken = text.split(' ')[0];
                if (firstToken.startsWith('SPLDSL-') && firstToken !== this.name) {
                  this.name = firstToken;
                  this.onNodeName?.(this.name);
                }
              }
            }
            buf.length = 0;
            inEsc = false;
          } else if (inEsc) {
            inEsc = false;
            buf.push(b === SLIP_ESC_END ? SLIP_END : b === SLIP_ESC_ESC ? SLIP_ESC : b);
          } else if (b === SLIP_ESC) {
            inEsc = true;
          } else if (buf.length < 300) {
            buf.push(b);
          }
        }
      }
    } catch {
      // Port closed or unplugged
    } finally {
      const wasConnected = this.connected;
      await this.disconnect();
      if (wasConnected) this.onDisconnect?.();
    }
  }
}
