import assert from 'node:assert/strict';
import { test } from 'node:test';
import { build } from 'vite';

async function loadModule(entry) {
  const bundle = await build({
    configFile: false,
    logLevel: 'silent',
    build: { write: false, minify: false, lib: { entry, formats: ['es'] } },
  });
  const code = bundle[0].output[0].code;
  return import('data:text/javascript;base64,' + Buffer.from(code).toString('base64'));
}

const {
  BleMsgType,
  SpeedTestState,
  STATS_MAGIC_V2,
  decodeSpeedTest,
  decodeStats,
  encodeSpeedTestPacket,
  encodeTextPacket,
} = await loadModule('src/protocol/codec.ts');
const { VoiceEngine, opusPacketDurationUs, selectOpusProfile } = await loadModule('src/audio/voice_engine.ts');
const { formatTestSpeed, speedTestLabel } = await loadModule('src/protocol/bandwidth.ts');

test('text limit counts UTF-8 bytes and preserves the sequence number', () => {
  const text = '😀'.repeat(16);
  const bytes = encodeTextPacket(0xabcd, text);
  assert.equal(bytes.length, 67);
  assert.deepEqual([...bytes.slice(0, 3)], [1, 0xcd, 0xab]);
  assert.equal(new TextDecoder().decode(bytes.slice(3)), text);
  assert.throws(() => encodeTextPacket(1, text + 'a'), RangeError);
});

test('DMT stats v2 decodes per-tone SNR and bit-loading arrays (including 64-QAM)', () => {
  const buf = new Uint8Array(214);
  const dv = new DataView(buf.buffer);
  buf[0] = STATS_MAGIC_V2;
  buf[1] = 3;  // Showtime
  buf[2] = 26; // activeTones
  buf[3] = 6;  // 64-QAM
  dv.setUint32(4, 513157, true);
  dv.setUint32(8, 513157, true);
  dv.setFloat32(12, 30.5, true);
  buf[54 + 64 + 5] = 120; // tone 5 SNR = 30.0 dB
  buf[54 + 64 + 32 + 5] = 6; // tone 5 bits = 6 (64-QAM)
  const stats = decodeStats(buf);
  assert.ok(stats);
  assert.equal(stats.linkState, 3);
  assert.equal(stats.activeTones, 26);
  assert.equal(stats.maxModBits, 6);
  assert.equal(stats.txBitrateBps, 513157);
  assert.equal(stats.snrPerTone[5], 30.0);
  assert.equal(stats.bitsPerTone[5], 6);
  assert.equal(stats.attenuationDb, null);
  const extended = new Uint8Array(230);
  extended.set(buf);
  const tail = new DataView(extended.buffer, 214);
  tail.setFloat32(0, 2.25, true);
  tail.setFloat32(4, 39.5, true);
  tail.setUint32(8, 4150, true);
  tail.setUint32(12, 7311, true);
  const diagnostics = decodeStats(extended);
  assert.equal(diagnostics.attenuationDb, 2.25);
  assert.equal(diagnostics.preambleNoiseMv, 39.5);
  assert.equal(diagnostics.txDurationUs, 4150);
  assert.equal(diagnostics.demodUs, 7311);
  assert.equal(diagnostics.bitsPerTone[5], 6);
});

test('Pico-to-Pico wire speedtest control and progress report codec', () => {
  assert.deepEqual([...encodeSpeedTestPacket(true)], [BleMsgType.SpeedTest, 1]);
  assert.deepEqual([...encodeSpeedTestPacket(false)], [BleMsgType.SpeedTest, 0]);

  const raw = new Uint8Array(12);
  const dv = new DataView(raw.buffer);
  raw[0] = BleMsgType.SpeedTest;
  raw[1] = SpeedTestState.Complete;
  dv.setUint16(2, 12000, true);
  dv.setUint32(4, 31200, true);
  dv.setUint32(8, 20800, true);

  const report = decodeSpeedTest(raw);
  assert.deepEqual(report, {
    state: SpeedTestState.Complete,
    elapsedMs: 12000,
    bytesAcked: 31200,
    bps: 20800,
  });
  assert.equal(speedTestLabel(SpeedTestState.Running, true), 'Testing wire');
  assert.equal(formatTestSpeed(report), '20.8 kbps');

  // Extended 21-byte bidirectional TX + RX speedtest report
  const ext = new Uint8Array(21);
  ext.set(raw);
  const edv = new DataView(ext.buffer);
  edv.setUint32(12, 29400, true);
  edv.setUint32(16, 19600, true);
  ext[20] = 1;
  const extReport = decodeSpeedTest(ext);
  assert.deepEqual(extReport, {
    state: SpeedTestState.Complete,
    elapsedMs: 12000,
    bytesAcked: 31200,
    bps: 20800,
    rxBytes: 29400,
    rxBps: 19600,
    phase: 1,
  });
  assert.equal(formatTestSpeed(extReport), 'TX 20.8 / RX 19.6 kbps');
});

const { slipEncode } = await loadModule('src/transport/web_serial.ts');

test('automatic Opus bitrate selection scales with negotiated DMT link speed', () => {
  const ultra = selectOpusProfile('opus48', 20_000);
  assert.equal(ultra.bitrate, 48000);
  assert.equal(ultra.frameDurationUs, 20000);
  assert.equal(ultra.channels, 2);
  assert.equal(ultra.frameDurationUs * ultra.bitrate / 8e6, 120);
  const high = selectOpusProfile('opus24', 20_000);
  assert.equal(high.bitrate, 24000);
  assert.equal(high.channels, 1);
  assert.equal(high.frameDurationUs * high.bitrate / 8e6, 180);
  assert.equal(selectOpusProfile('auto', 300_000).bitrate, 48000);
  assert.equal(selectOpusProfile('auto', 300_000).channels, 2);
  assert.equal(selectOpusProfile('auto', 299_999).bitrate, 24000);
  assert.equal(selectOpusProfile('auto', 150_000).bitrate, 24000);
  assert.equal(selectOpusProfile('auto', 149_999).bitrate, 12000);
  assert.equal(selectOpusProfile('auto', 81_250).bitrate, 12000);
  assert.equal(selectOpusProfile('auto', 35_000).bitrate, 6000);
  assert.equal(selectOpusProfile('opus6', 162_500).bitrate, 6000);
  assert.equal(selectOpusProfile('opus6', 162_500).channels, 1);
  assert.equal(selectOpusProfile('opus12', 20_000).bitrate, 12000);
  assert.equal(selectOpusProfile('opus12', 20_000).channels, 1);
  // Opus TOC duration parsing: CELT 20 ms single-frame (cfg=31, code=0 -> 0xf8), SILK 60 ms (cfg=3, code=0 -> 0x18).
  assert.equal(opusPacketDurationUs(new Uint8Array([0xf8])), 20000);
  assert.equal(opusPacketDurationUs(new Uint8Array([0x18])), 60000);
});

test('SLIP framing escapes END and ESC bytes cleanly', () => {
  const encoded = slipEncode(0x03, new Uint8Array([0x01, 0xc0, 0xdb, 0x02]));
  assert.deepEqual([...encoded], [0xc0, 0x03, 0x01, 0xdb, 0xdc, 0xdb, 0xdd, 0x02, 0xc0]);
});

test('overlapping talk requests share one microphone and disconnect cancels late permission', async () => {
  globalThis.AudioContext = class {
    async resume() {}
    async close() {}
  };
  let requests = 0, stops = 0, grant;
  const mediaDevices = {
    getUserMedia() {
      requests++;
      return new Promise(resolve => { grant = resolve; });
    },
  };
  Object.defineProperty(globalThis, 'navigator', { configurable: true, value: { mediaDevices } });
  const engine = new VoiceEngine();
  const calls = [engine.setPttHeld(true), engine.setCallOpen(true)];
  await new Promise(resolve => setImmediate(resolve));
  assert.equal(requests, 1);
  await engine.stop();
  grant({ getTracks: () => [{ stop() { stops++; } }] });
  await Promise.all(calls);
  assert.equal(stops, 1);
  assert.equal(engine.isRunning, false);
});

const { TelemetryDisplay } = await loadModule('src/ui/telemetry.ts');

test('telemetry smooths by elapsed time while preserving the newest capture and counters', () => {
  const display = new TelemetryDisplay();
  const raw = new Uint8Array(214);
  raw[0] = STATS_MAGIC_V2;
  const first = decodeStats(raw);
  display.push(first, 0);
  assert.equal(display.take().snrDb, 0);
  const next = {
    ...first, snrDb: 20, snrPerTone: new Float32Array(32).fill(20),
    attenuationDb: 7, scope: Int8Array.of(-12, 45), bitsPerTone: Uint8Array.of(6),
    txFramesTotal: 42,
  };
  for (const ms of [250, 500, 750, 1000]) display.push(next, ms);
  const result = display.take();
  const expected = 20 * (1 - Math.exp(-1));
  assert.ok(Math.abs(result.snrDb - expected) < 1e-6);
  assert.ok(Math.abs(result.snrPerTone[0] - expected) < 1e-5);
  assert.equal(next.snrPerTone[0], 20);
  assert.equal(result.attenuationDb, 7);
  assert.equal(result.scope, next.scope);
  assert.equal(result.bitsPerTone, next.bitsPerTone);
  assert.equal(result.txFramesTotal, 42);
  assert.equal(display.take(), undefined);

  display.push(next, 1250);
  display.reset();
  assert.equal(display.take(), undefined);
  display.push(first, 1500);
  assert.equal(display.take().snrDb, 0);
});
