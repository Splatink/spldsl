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

const { encodeTextPacket } = await loadModule('src/protocol/codec.ts');
const { VoiceEngine } = await loadModule('src/audio/voice_engine.ts');

test('text limit counts UTF-8 bytes and preserves the sequence number', () => {
  const text = '😀'.repeat(16);
  const bytes = encodeTextPacket(0xabcd, text);
  assert.equal(bytes.length, 67);
  assert.deepEqual([...bytes.slice(0, 3)], [1, 0xcd, 0xab]);
  assert.equal(new TextDecoder().decode(bytes.slice(3)), text);
  assert.throws(() => encodeTextPacket(1, text + 'a'), RangeError);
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

const { BandwidthTest, TEST_MS, isProbe, isProbeAck } = await loadModule('src/protocol/bandwidth.ts');
const sequence = packet => packet[1] | (packet[2] << 8);

test('bandwidth uses only unique peer ACKs inside the measurement window', () => {
  for (const [tier, size] of [[3, 24], [2, 11], [1, 1]]) {
    const run = new BandwidthTest(tier, 500);
    const first = run.next(500);
    const second = run.next(500);
    assert.equal(first.length, size + 3);
    assert.equal(run.next(500), null);
    assert.equal(run.snapshot(1000).bps, 0);
    assert.equal(run.acknowledge(1, 1050), 0);
    assert.equal(run.acknowledge(sequence(second), 1200), size);
    assert.equal(run.acknowledge(sequence(second), 1250), 0);
    const late = run.next(1300);
    assert.equal(run.acknowledge(sequence(first), 1500), size);
    assert.equal(run.snapshot(1500).bps, size * 16);
    assert.equal(run.acknowledge(sequence(late), 500 + TEST_MS), 0);
    assert.deepEqual(run.snapshot(50000), {
      elapsed: TEST_MS, bytes: 2 * size, bps: size * 16000 / TEST_MS, status: 'Complete',
    });
    assert.equal(run.next(50000), null);
  }
});

test('probe IDs survive wire truncation without consuming chat or a previous run’s ACK', () => {
  const run = new BandwidthTest(3, 0);
  const old = run.next(1);
  run.stop(100, 'Cancelled');
  assert.equal(run.next(200), null);
  assert.equal(run.acknowledge(sequence(old), 300), 0);
  const restart = new BandwidthTest(3, 500);
  const ids = new Set();
  for (let i = 0; i < 1025; ++i) {
    const packet = restart.next(500 + i);
    const id = sequence(packet);
    assert.ok(isProbeAck(id));
    assert.ok(!ids.has(id));
    ids.add(id);
    packet[2] &= 3;
    assert.ok(isProbe(packet));
    assert.equal(restart.acknowledge(sequence(old), 500 + i), 0);
    assert.equal(restart.acknowledge(id, 500 + i), 24);
  }
  assert.ok(!isProbe(encodeTextPacket(0x3ff, '普通のメッセージ')));
  assert.ok(!isProbeAck(0x1ff));
});

test('no ACKs time out and a stopped test freezes its partial result', () => {
  const run = new BandwidthTest(2, 0);
  run.next(0);
  assert.equal(run.snapshot(TEST_MS + 1).status, 'No acknowledgments');
  const stopped = new BandwidthTest(1, 0);
  stopped.acknowledge(sequence(stopped.next(0)), 500);
  stopped.stop(1000, 'Write failed');
  assert.equal(stopped.snapshot(20000).bps, 8);
  assert.equal(stopped.snapshot(20000).status, 'Write failed');
});

test('let queued probes finish before changing tier without inflating the result', () => {
  const run = new BandwidthTest(3, 0);
  const a = run.next(0);
  const b = run.next(0);
  run.acknowledge(sequence(a), 250);
  const result = run.snapshot(TEST_MS);
  assert.equal(run.settling(TEST_MS), true);
  assert.equal(run.next(TEST_MS), null);
  assert.equal(run.acknowledge(sequence(b), TEST_MS + 250), 0);
  assert.equal(run.settling(TEST_MS + 250), false);
  assert.deepEqual(run.snapshot(TEST_MS + 250), result);
  const lost = new BandwidthTest(3, 0);
  lost.next(0);
  lost.stop(100, 'Cancelled');
  assert.equal(lost.settling(3100), false);
});
