// Mirrors core/include/spldsl/ble_protocol.hpp 1:1 (manual PHY selection only).

export const BLE_SERVICE_UUID    = '7e570001-5b1d-4d51-a100-000000000001';
export const BLE_CHAR_TX_UUID    = '7e570002-5b1d-4d51-a100-000000000001';
export const BLE_CHAR_RX_UUID    = '7e570003-5b1d-4d51-a100-000000000001';
export const BLE_CHAR_STATS_UUID = '7e570004-5b1d-4d51-a100-000000000001';

export enum BleMsgType {
  Text = 0x01,
  TextAck = 0x02,
  Voice = 0x03,
  Config = 0x04,
}

export enum VoiceCodecMode {
  Opus = 0x01,
  Lpc2400 = 0x02,
}

export interface StatsSnapshot {
  linkState: number;      // 0=Idle, 1=Dialing, 2=Training, 3=Showtime
  activeTier: number;     // 1=DSSS, 2=4-FSK, 3=Manchester
  txBitrateBps: number;
  rxBitrateBps: number;
  snrDb: number;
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
  scope: Int8Array;       // 64 samples
  eyeOrDiag: Int8Array;   // 64 samples
  spectrum: Uint8Array;   // 32 bins (0..16 kHz)
}

export function decodeStats(buf: Uint8Array): StatsSnapshot | null {
  if (buf.length < 54 + 64 + 64 + 32 || buf[0] !== 0xa5) return null;
  const dv = new DataView(buf.buffer, buf.byteOffset, buf.byteLength);
  let off = 1;
  const linkState = dv.getUint8(off++);
  const activeTier = dv.getUint8(off++);
  off++; // Reserved byte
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
  const eyeOrDiag = new Int8Array(64);
  for (let i = 0; i < 64; i++) eyeOrDiag[i] = dv.getInt8(off++);
  const spectrum = new Uint8Array(32);
  for (let i = 0; i < 32; i++) spectrum[i] = dv.getUint8(off++);

  return {
    linkState, activeTier, txBitrateBps, rxBitrateBps,
    snrDb, signalVppMv, dcOffsetMv, noiseFloorDb, rcRiseTimeUs,
    clockDriftPpm, fecCorrectedTotal, crcErrorsTotal,
    txFramesTotal, rxFramesTotal, rttMs,
    scope, eyeOrDiag, spectrum,
  };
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

export function encodeConfigPacket(activeTier: number, role = 0): Uint8Array {
  return new Uint8Array([BleMsgType.Config, activeTier & 0x03, role & 0x03]);
}
