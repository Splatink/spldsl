// Mirrors core/include/spldsl/ble_protocol.hpp 1:1 (Mini-ADSL DMT telemetry v2).

export const BLE_SERVICE_UUID    = '7e570001-5b1d-4d51-a100-000000000001';
export const BLE_CHAR_TX_UUID    = '7e570002-5b1d-4d51-a100-000000000001';
export const BLE_CHAR_RX_UUID    = '7e570003-5b1d-4d51-a100-000000000001';
export const BLE_CHAR_STATS_UUID = '7e570004-5b1d-4d51-a100-000000000001';

export const STATS_MAGIC_V2 = 0xa6;
export const DMT_NUM_TONES = 32;

export enum BleMsgType {
  Text = 0x01,
  TextAck = 0x02,
  Voice = 0x03,
  Config = 0x04,
  SpeedTest = 0x06,
}

export enum VoiceCodecMode {
  Opus = 0x01,
}

export enum SpeedTestState {
  Idle = 0,
  Running = 1,
  Complete = 2,
  Stopped = 3,
  LinkLost = 4,
  NoAcks = 5,
}

export interface SpeedTestReport {
  state: SpeedTestState;
  elapsedMs: number;
  bytesAcked: number;
  bps: number;
  rxBytes?: number;
  rxBps?: number;
  phase?: number;
}

export interface StatsSnapshot {
  linkState: number;       // 0=Offline, 1=Dialing, 2=Training, 3=Showtime
  activeTones: number;     // 0..26 active data tones
  maxModBits: number;      // 0=off, 1=BPSK, 2=QPSK, 4=16-QAM, 6=64-QAM
  txBitrateBps: number;
  rxBitrateBps: number;
  snrDb: number;
  attenuationDb: number | null;
  preambleNoiseMv: number | null;
  txDurationUs: number | null;
  demodUs: number | null;
  signalVppMv: number;
  dcOffsetMv: number;
  noiseFloorDb: number;
  rcRiseTimeUs: number;
  clockDriftPpm: number;
  fecCorrectedTotal: number;
  crcErrorsTotal: number;
  txFramesTotal: number;
  rxFramesTotal: number;
  rttMs: number;
  scope: Int8Array;        // 64 samples
  snrPerTone: Float32Array; // 32 tones in dB (0..63.75 dB)
  bitsPerTone: Uint8Array; // 32 tones (0, 1, 2, 4, 6)
  spectrum: Uint8Array;    // 32 bins (0..125.0 kHz)
}

export function decodeStats(buf: Uint8Array): StatsSnapshot | null {
  if (buf.length < 54 + 64 + 32 + 32 + 32 || buf[0] !== STATS_MAGIC_V2) return null;
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  let off = 1;
  const linkState = dv.getUint8(off++);
  const activeTones = dv.getUint8(off++);
  const maxModBits = dv.getUint8(off++);
  const txBitrateBps = dv.getUint32(off, true); off += 4;
  const rxBitrateBps = dv.getUint32(off, true); off += 4;
  const snrDb = dv.getFloat32(off, true); off += 4;
  const signalVppMv = dv.getFloat32(off, true); off += 4;
  const dcOffsetMv = dv.getFloat32(off, true); off += 4;
  const noiseFloorDb = dv.getFloat32(off, true); off += 4;
  const rcRiseTimeUs = dv.getFloat32(off, true); off += 4;
  const clockDriftPpm = dv.getFloat32(off, true); off += 4;
  const fecCorrectedTotal = dv.getUint32(off, true); off += 4;
  const crcErrorsTotal = dv.getUint32(off, true); off += 4;
  const txFramesTotal = dv.getUint32(off, true); off += 4;
  const rxFramesTotal = dv.getUint32(off, true); off += 4;
  const rttMs = dv.getUint16(off, true); off += 2;

  const scope = new Int8Array(64);
  for (let i = 0; i < 64; i++) scope[i] = dv.getInt8(off++);
  const snrPerTone = new Float32Array(DMT_NUM_TONES);
  for (let i = 0; i < DMT_NUM_TONES; i++) snrPerTone[i] = dv.getUint8(off++) * 0.25;
  const bitsPerTone = new Uint8Array(DMT_NUM_TONES);
  for (let i = 0; i < DMT_NUM_TONES; i++) bitsPerTone[i] = dv.getUint8(off++);
  const spectrum = new Uint8Array(DMT_NUM_TONES);
  for (let i = 0; i < DMT_NUM_TONES; i++) spectrum[i] = dv.getUint8(off++);

  // Older v2 boards end after the spectrum. Never report missing readings as zero.
  const extended = buf.length >= off + 16;
  const attenuationDb = extended ? dv.getFloat32(off, true) : null;
  const preambleNoiseMv = extended ? dv.getFloat32(off + 4, true) : null;
  const txDurationUs = extended ? dv.getUint32(off + 8, true) : null;
  const demodUs = extended ? dv.getUint32(off + 12, true) : null;
  return {
    attenuationDb, preambleNoiseMv, txDurationUs, demodUs,
    linkState, activeTones, maxModBits, txBitrateBps, rxBitrateBps,
    snrDb, signalVppMv, dcOffsetMv, noiseFloorDb, rcRiseTimeUs,
    clockDriftPpm, fecCorrectedTotal, crcErrorsTotal,
    txFramesTotal, rxFramesTotal, rttMs,
    scope, snrPerTone, bitsPerTone, spectrum,
  };
}

export function decodeSpeedTest(buf: Uint8Array): SpeedTestReport | null {
  if (buf.length < 12 || buf[0] !== BleMsgType.SpeedTest) return null;
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  const report: SpeedTestReport = {
    state: dv.getUint8(1) as SpeedTestState,
    elapsedMs: dv.getUint16(2, true),
    bytesAcked: dv.getUint32(4, true),
    bps: dv.getUint32(8, true),
  };
  if (buf.length >= 21) {
    report.rxBytes = dv.getUint32(12, true);
    report.rxBps = dv.getUint32(16, true);
    report.phase = dv.getUint8(20);
  }
  return report;
}

export function encodeTextPacket(seq: number, text: string): Uint8Array {
  const utf8 = new TextEncoder().encode(text);
  if (utf8.length > 64) throw new RangeError('Message exceeds 64 UTF-8 bytes');
  const out = new Uint8Array(3 + utf8.length);
  out[0] = BleMsgType.Text;
  out[1] = seq & 0xff;
  out[2] = (seq >> 8) & 0xff;
  out.set(utf8, 3);
  return out;
}

export function encodeVoicePacket(codecMode: VoiceCodecMode, seq: number, payload: Uint8Array): Uint8Array {
  const out = new Uint8Array(3 + payload.length);
  out[0] = BleMsgType.Voice;
  out[1] = codecMode;
  out[2] = seq & 0xff;
  out.set(payload, 3);
  return out;
}

export function encodeRetrainPacket(): Uint8Array {
  return new Uint8Array([BleMsgType.Config, 1, 0]);
}

export function encodeSpeedTestPacket(start: boolean): Uint8Array {
  return new Uint8Array([BleMsgType.SpeedTest, start ? 1 : 0]);
}
