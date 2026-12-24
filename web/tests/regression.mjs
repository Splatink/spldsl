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
