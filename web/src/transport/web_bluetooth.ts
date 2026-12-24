import {
  BLE_CHAR_RX_UUID,
  BLE_CHAR_STATS_UUID,
  BLE_CHAR_TX_UUID,
  BLE_SERVICE_UUID,
} from '../protocol/codec';
import type { ModemTransport } from './transport';

export class WebBluetoothTransport implements ModemTransport {
  onRxData: ((data: Uint8Array) => void) | null = null;
  onStatsData: ((data: Uint8Array) => void) | null = null;
  onDisconnect: (() => void) | null = null;

  private device: BluetoothDevice | null = null;
  private txChar: BluetoothRemoteGATTCharacteristic | null = null;
  private connected = false;
  private listeners = new AbortController();
  private draining = false;
  private writeQueue: Array<{ data: Uint8Array; resolve: (ok: boolean) => void }> = [];

  get isConnected(): boolean {
    return this.connected;
  }

  get deviceName(): string {
    return this.device?.name || 'SPLDSL Node';
  }

  async connect(): Promise<void> {
    if (!navigator.bluetooth) {
      throw new Error('Web Bluetooth API not available (use Chrome/Edge over HTTPS or localhost)');
    }
    this.listeners = new AbortController();
    const { signal } = this.listeners;
    this.device = await navigator.bluetooth.requestDevice({
      filters: [{ services: [BLE_SERVICE_UUID] }, { namePrefix: 'SPLDSL' }],
      optionalServices: [BLE_SERVICE_UUID],
    });
    this.device.addEventListener('gattserverdisconnected', () => {
      this.connected = false;
      this.flushQueue(false);
      this.listeners.abort();
      this.onDisconnect?.();
    }, { signal });

    const server = await this.device.gatt!.connect();
    const service = await server.getPrimaryService(BLE_SERVICE_UUID);

    this.txChar = await service.getCharacteristic(BLE_CHAR_TX_UUID);
    const rxChar = await service.getCharacteristic(BLE_CHAR_RX_UUID);
    const statsChar = await service.getCharacteristic(BLE_CHAR_STATS_UUID);

    await rxChar.startNotifications();
    rxChar.addEventListener('characteristicvaluechanged', (ev: Event) => {
      const val = (ev.target as BluetoothRemoteGATTCharacteristic).value;
      if (val) this.onRxData?.(new Uint8Array(val.buffer, val.byteOffset, val.byteLength));
    }, { signal });

    await statsChar.startNotifications();
    statsChar.addEventListener('characteristicvaluechanged', (ev: Event) => {
      const val = (ev.target as BluetoothRemoteGATTCharacteristic).value;
      if (val) this.onStatsData?.(new Uint8Array(val.buffer, val.byteOffset, val.byteLength));
    }, { signal });

    if (signal.aborted || !server.connected) throw new Error('Bluetooth disconnected during setup');
    this.connected = true;
  }

  async disconnect(): Promise<void> {
    this.listeners.abort();
    this.txChar = null;
    this.connected = false;
    this.flushQueue(false);
    if (this.device?.gatt?.connected) {
      this.device.gatt.disconnect();
    }
  }

  writeTx(data: Uint8Array): Promise<boolean> {
    if (!this.txChar || !this.connected) return Promise.resolve(false);
    // Keep queue bounded so voice never builds latency, while never dropping Text/Config packets.
    if (this.writeQueue.length >= 12) {
      const voiceIdx = this.writeQueue.findIndex((item) => item.data[0] === 0x03);
      if (voiceIdx >= 0) {
        this.writeQueue[voiceIdx].resolve(false);
        this.writeQueue.splice(voiceIdx, 1);
      } else if (data[0] === 0x03) {
        return Promise.resolve(false);
      }
    }
    return new Promise<boolean>((resolve) => {
      this.writeQueue.push({ data, resolve });
      void this.drainQueue();
    });
  }

  private flushQueue(result: boolean): void {
    while (this.writeQueue.length > 0) {
      this.writeQueue.shift()!.resolve(result);
    }
  }

  private async drainQueue(): Promise<void> {
    if (this.draining) return;
    this.draining = true;
    try {
      while (this.writeQueue.length > 0 && this.txChar && this.connected) {
        const item = this.writeQueue.shift()!;
        try {
          if (this.txChar.properties.writeWithoutResponse) {
            await this.txChar.writeValueWithoutResponse(item.data as BufferSource);
          } else {
            await this.txChar.writeValue(item.data as BufferSource);
          }
          item.resolve(true);
        } catch {
          item.resolve(false);
        }
      }
    } finally {
      this.draining = false;
    }
  }
}
