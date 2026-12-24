import './style.css';
import { CHAT_MASK } from './protocol/bandwidth';
import { BandwidthPanel } from './ui/bandwidth';
import {
  BleMsgType,
  VoiceCodecMode,
  decodeSpeedTest,
  decodeStats,
  encodeRetrainPacket,
  encodeTextPacket,
  encodeVoicePacket,
  type StatsSnapshot,
} from './protocol/codec';
import type { ModemTransport } from './transport/transport';
import { WebSerialTransport } from './transport/web_serial';
import { VoiceEngine, type CodecPreference } from './audio/voice_engine';
import { SignalDashboard } from './ui/dashboard';
import { TelemetryDisplay } from './ui/telemetry';
import { ThroughputMeter } from './ui/throughput';

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;

const connDot = $('conn-dot');
const deviceNameEl = $('device-name');
const btnConnect = $<HTMLButtonElement>('btn-connect');
const btnDisconnect = $<HTMLButtonElement>('btn-disconnect');
const btnRetrain = $<HTMLButtonElement>('btn-retrain');

const mLink = $('m-link');
const mDmtProfile = $('m-dmt-profile');
const mLiveRate = $('m-live-rate');
const mRate = $('m-rate');
const mSnr = $('m-snr');
const mVpp = $('m-vpp');
const mDc = $('m-dc');
const mRc = $('m-rc');
const mPpm = $('m-ppm');
const mFec = $('m-fec');
const mRtt = $('m-rtt');

const snrHint = $('snr-hint');
const bitsHint = $('bits-hint');
const specFrames = $('spec-frames');

const chatLog = $('chat-log');
const chatEmpty = $('chat-empty');
const chatForm = $<HTMLFormElement>('chat-form');
const chatText = $<HTMLInputElement>('chat-text');
const chatStatus = $('chat-status');

const btnPtt = $<HTMLButtonElement>('btn-ptt');
const btnOpenMic = $<HTMLButtonElement>('btn-open-mic');
const audioFileInput = $<HTMLInputElement>('audio-file');
const btnPickAudio = $<HTMLButtonElement>('btn-pick-audio');
const btnPlayAudio = $<HTMLButtonElement>('btn-play-audio');
const audioFileName = $('audio-file-name');
const audioFileTime = $('audio-file-time');
const audioFileProgress = $('audio-file-progress');
const micBar = $('mic-bar');
const rxBar = $('rx-bar');
const voiceBadge = $('voice-codec-badge');

const dashboard = new SignalDashboard(
  $<HTMLCanvasElement>('cv-scope'),
  $<HTMLCanvasElement>('cv-snr'),
  $<HTMLCanvasElement>('cv-bits'),
);

const speechEnabled = true;
$('speech-panel').hidden = !speechEnabled;
const voice = new VoiceEngine();
const telemetry = new TelemetryDisplay();
let linkState: number | undefined;
const throughput = new ThroughputMeter(1000);
let transport: ModemTransport | null = null;
const bandwidth = new BandwidthPanel(() => transport);
let textSeq = Math.floor(Math.random() * (CHAT_MASK + 1));
const pendingBytes = new Map<number, number>();
const pendingMsgEls = new Map<number, HTMLElement>();

function formatClock(sec: number): string {
  const s = Math.max(0, Math.floor(sec));
  const m = Math.floor(s / 60);
  const r = s % 60;
  return `${m}:${r.toString().padStart(2, '0')}`;
}

function renderLiveRate(): void {
  const { txKbps, rxKbps, totalKbps } = throughput.snapshot();
  mLiveRate.textContent = `${totalKbps.toFixed(2)} kbps`;
  mLiveRate.title = `TX ${txKbps.toFixed(2)} kbps · RX ${rxKbps.toFixed(2)} kbps`;
}

function formatLinkSpeed(bps: number): string {
  return bps > 0 ? `Raw ${(bps / 1000).toFixed(1)} kbps` : 'Raw — kbps';
}

function modLabel(maxBits: number): string {
  if (maxBits >= 6) return '64-QAM';
  if (maxBits >= 4) return '16-QAM';
  if (maxBits >= 2) return 'QPSK';
  if (maxBits >= 1) return 'BPSK';
  return 'Standby';
}

window.setInterval(() => {
  if (transport?.isConnected) {
    renderLiveRate();
    renderMeasurements();
  }
}, 1000);

function setConnectedUi(connected: boolean, name: string): void {
  connDot.classList.toggle('connected', connected);
  deviceNameEl.textContent = connected ? name : 'Disconnected';
  deviceNameEl.classList.toggle('live', connected);
  btnConnect.disabled = connected;
  chatEmpty.textContent = connected
    ? 'No messages yet.'
    : 'Connect a Pico over USB Serial to inspect the wire and send messages.';
  btnDisconnect.disabled = !connected;
  btnRetrain.disabled = !connected;
  btnOpenMic.disabled = btnPtt.disabled = btnPickAudio.disabled = !connected || !speechEnabled;
  btnPlayAudio.disabled = !connected || !voice.loadedFileName;
  if (!connected) {
    for (const [seq, meta] of pendingMsgEls) meta.textContent = `Unconfirmed #${seq}`;
    pendingMsgEls.clear();
    pendingBytes.clear();
    bandwidth.setLink(false);
    chatStatus.textContent = 'ARQ ready';
    mLink.textContent = 'Offline';
    mLink.className = 'state-chip';
    mDmtProfile.textContent = 'Standby';
    linkState = undefined;
    telemetry.reset();
    throughput.reset();
    renderLiveRate();
    mRate.textContent = 'Raw — kbps';
    clearMeasurements();
    dashboard.clearAll();
  }
}

function appendChat(text: string, mine: boolean, seq?: number): void {
  if (chatEmpty) chatEmpty.style.display = 'none';
  const el = document.createElement('div');
  el.className = `msg ${mine ? 'me' : 'peer'}`;
  const body = document.createElement('div');
  body.textContent = text;
  const meta = document.createElement('div');
  meta.className = 'meta';
  const ts = new Date().toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });
  meta.textContent = mine ? `${ts} — sending #${seq}` : `${ts} — received`;
  el.append(body, meta);
  chatLog.appendChild(el);
  chatLog.scrollTop = chatLog.scrollHeight;
  if (mine && seq !== undefined) pendingMsgEls.set(seq, meta);
}

function clearMeasurements(): void {
  for (const field of document.querySelectorAll<HTMLElement>('.telemetry-table .readout-value')) {
    if (field !== mLiveRate) {
      field.textContent = '—';
      field.className = 'readout-value';
    }
  }
  snrHint.textContent = 'Avg — dB';
  bitsHint.textContent = 'Standby';
  specFrames.textContent = '— sent, — received';
}

function updateStatsUi(s: StatsSnapshot): void {
  const changed = linkState !== s.linkState;
  linkState = s.linkState;
  voice.setLinkBitrate(s.linkState === 3 ? s.txBitrateBps || s.rxBitrateBps : 0);
  if (s.linkState === 3) telemetry.push(s);
  if (!changed) return;

  bandwidth.setLink(s.linkState === 3);
  if (s.linkState === 3) {
    mLink.textContent = 'Showtime';
    mLink.className = 'state-chip linked';
  } else if (s.linkState === 2) {
    mLink.textContent = 'Training';
    mLink.className = 'state-chip searching';
  } else if (s.linkState === 1) {
    mLink.textContent = 'Dialing';
    mLink.className = 'state-chip searching';
  } else {
    mLink.textContent = 'Offline';
    mLink.className = 'state-chip';
  }

  if (s.linkState !== 3) {
    telemetry.reset();
    mDmtProfile.textContent = 'Standby';
    mRate.textContent = formatLinkSpeed(0);
    clearMeasurements();
    dashboard.clearAll();
    return;
  }
  // Show the first linked sample immediately.
  renderMeasurements();
}

function renderMeasurements(): void {
  const s = telemetry.take();
  if (!s) return;
  const profile = s.activeTones > 0 ? `${s.activeTones} tones · ${modLabel(s.maxModBits)}` : 'Standby';
  mDmtProfile.textContent = profile;
  snrHint.textContent = `Avg ${s.snrDb.toFixed(1)} dB`;
  bitsHint.textContent = profile;

  const linkBps = s.txBitrateBps || s.rxBitrateBps;
  mRate.textContent = formatLinkSpeed(linkBps);
  const reading = (value: number | null, digits: number, unit: string) =>
    value !== null && Number.isFinite(value) ? `${value.toFixed(digits)} ${unit}` : '—';
  $('m-loss').textContent = reading(s.attenuationDb, 1, 'dB');
  $('m-preamble').textContent = reading(s.preambleNoiseMv, 1, 'mV RMS');
  $('m-noise').textContent = reading(s.noiseFloorDb, 1, 'dBFS');
  const attempts = s.rxFramesTotal + s.crcErrorsTotal;
  $('m-errors').textContent = reading(attempts ? 100 * s.crcErrorsTotal / attempts : null, 2, '%');
  $('m-raw-tx').textContent = reading(s.txBitrateBps / 1000, 1, 'kbps');
  $('m-raw-rx').textContent = reading(s.rxBitrateBps / 1000, 1, 'kbps');
  $('m-tx-time').textContent = reading(s.txDurationUs === null ? null : s.txDurationUs / 1000, 2, 'ms');
  $('m-demod').textContent = reading(s.demodUs === null ? null : s.demodUs / 1000, 2, 'ms');
  mSnr.textContent = `${s.snrDb.toFixed(1)} dB`;
  mSnr.className = `readout-value ${s.snrDb >= 16 ? 'good' : s.snrDb >= 8 ? 'warn' : 'poor'}`;

  mVpp.textContent = `${s.signalVppMv.toFixed(0)} mV`;
  mDc.textContent = `${s.dcOffsetMv.toFixed(0)} mV`;
  mRc.textContent = `${s.rcRiseTimeUs.toFixed(0)} µs`;
  mPpm.textContent = `${s.clockDriftPpm.toFixed(0)} ppm`;
  mFec.textContent = `${s.fecCorrectedTotal} / ${s.crcErrorsTotal}`;
  mRtt.textContent = `${s.rttMs.toFixed(0)} ms`;
  specFrames.textContent = `${s.txFramesTotal} sent, ${s.rxFramesTotal} received`;

  dashboard.render(s);
}

setConnectedUi(false, '');

btnConnect.addEventListener('click', async () => {
  btnConnect.disabled = true;
  const serial = new WebSerialTransport();
  try {
    serial.onNodeName = (name) => {
      if (transport === serial) deviceNameEl.textContent = name;
    };
    serial.onStatsData = (raw) => {
      const stats = decodeStats(raw);
      if (stats) updateStatsUi(stats);
    };
    serial.onRxData = (raw) => {
      if (raw.length < 2) return;
      const type = raw[0];
      if (type === BleMsgType.SpeedTest) {
        const report = decodeSpeedTest(raw);
        if (report) bandwidth.onReport(report);
        return;
      }
      if (raw.length < 3) return;
      if (type === BleMsgType.Text) {
        const payload = raw.subarray(3);
        throughput.recordRx(payload.length);
        appendChat(new TextDecoder().decode(payload), false);
      } else if (type === BleMsgType.TextAck) {
        const seq = raw[1] | (raw[2] << 8);
        const meta = pendingMsgEls.get(seq);
        if (!meta) return;
        throughput.recordTx(pendingBytes.get(seq) ?? 0);
        pendingBytes.delete(seq);
        meta.textContent = meta.textContent?.replace(`sending #${seq}`, `delivered #${seq}`) ?? `delivered #${seq}`;
        meta.classList.add('acked');
        pendingMsgEls.delete(seq);
        chatStatus.textContent = `Delivered #${seq}`;
      } else if (speechEnabled && type === BleMsgType.Voice) {
        const payload = raw.subarray(3);
        throughput.recordRx(payload.length);
        voice.onRxVoiceFrame(raw[1] as VoiceCodecMode, payload);
      }
    };
    serial.onDisconnect = () => {
      if (transport !== serial) return;
      transport = null;
      resetVoiceUi();
      void voice.stop();
      setConnectedUi(false, '');
    };

    if (speechEnabled) await Promise.all([serial.connect(), voice.preparePlayback().catch(() => undefined)]);
    else await serial.connect();
    if (!serial.isConnected) throw new Error('USB Serial disconnected during setup');
    transport = serial;
    setConnectedUi(true, serial.deviceName);
  } catch (err) {
    await serial.disconnect();
    await voice.stop();
    setConnectedUi(false, '');
    const e = err as Error;
    if (e.name !== 'NotFoundError') {
      alert(e.message);
    }
  }
});

btnDisconnect.addEventListener('click', async () => {
  resetVoiceUi();
  await voice.stop();
  await transport?.disconnect();
  transport = null;
  setConnectedUi(false, '');
});

btnRetrain.addEventListener('click', () => {
  if (!transport?.isConnected || bandwidth.running) return;
  void transport.writeTx(encodeRetrainPacket());
});

// ARQ text messaging
chatForm.addEventListener('submit', (ev) => {
  ev.preventDefault();
  const msg = chatText.value.trim();
  if (!msg || bandwidth.running || !transport?.isConnected) return;
  const seq = textSeq;
  let pkt: Uint8Array;
  try {
    pkt = encodeTextPacket(seq, msg);
  } catch (error) {
    chatStatus.textContent = (error as Error).message;
    return;
  }
  textSeq = (textSeq + 1) & CHAT_MASK;
  pendingBytes.set(seq, pkt.length - 3);
  appendChat(msg, true, seq);
  chatStatus.textContent = `Sending #${seq}`;
  void transport.writeTx(pkt).then((sent) => {
    if (!sent) {
      pendingBytes.delete(seq);
      const meta = pendingMsgEls.get(seq);
      if (meta) {
        meta.textContent = `Send failed #${seq}`;
        chatStatus.textContent = meta.textContent;
        pendingMsgEls.delete(seq);
      }
    }
  });
  chatText.value = '';
});

// Voice & Audio file streaming controls
voice.onTxVoiceFrame = (codecMode, seq, data) => {
  if (!speechEnabled || !transport?.isConnected) return;
  void transport.writeTx(encodeVoicePacket(codecMode, seq, data)).then((sent) => {
    if (sent) throughput.recordTx(data.length);
  });
};

let rxDecayTimer: number | null = null;
voice.onMeterUpdate = (mic, rx, label) => {
  if (mic >= 0) micBar.style.width = `${Math.round(mic * 100)}%`;
  if (rx >= 0) {
    rxBar.style.width = `${Math.round(rx * 100)}%`;
    if (rxDecayTimer !== null) window.clearTimeout(rxDecayTimer);
    if (rx > 0) {
      rxDecayTimer = window.setTimeout(() => {
        rxBar.style.width = '0%';
        rxDecayTimer = null;
      }, 250);
    }
  }
  if (label) voiceBadge.textContent = label;
};

voice.onFileProgress = (playing, currentSec, durationSec, name) => {
  audioFileName.textContent = name || 'No file loaded';
  audioFileTime.textContent = `${formatClock(currentSec)} / ${formatClock(durationSec)}`;
  const pct = durationSec > 0 ? Math.min(100, (currentSec / durationSec) * 100) : 0;
  audioFileProgress.style.width = `${pct.toFixed(1)}%`;
  btnPlayAudio.textContent = playing ? 'Stop' : 'Stream';
  btnPlayAudio.classList.toggle('active-call', playing);
  btnPlayAudio.disabled = !transport?.isConnected || !name;
};

document.querySelectorAll<HTMLButtonElement>('#codec-control .switch-opt').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('#codec-control .switch-opt').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    voice.setCodecPreference(btn.dataset.codec as CodecPreference);
  });
});

btnPickAudio.addEventListener('click', () => audioFileInput.click());
audioFileInput.addEventListener('change', async () => {
  const file = audioFileInput.files?.[0];
  if (!file) return;
  audioFileName.textContent = `Decoding ${file.name}…`;
  try {
    await voice.loadAudioFile(file);
    btnPlayAudio.disabled = !transport?.isConnected;
  } catch (err) {
    audioFileName.textContent = 'Decode failed';
    alert(`Audio decode error: ${(err as Error).message}`);
  }
  audioFileInput.value = '';
});

btnPlayAudio.addEventListener('click', async () => {
  if (!transport?.isConnected) return;
  if (voice.isFileStreaming) {
    voice.stopFileStream();
  } else {
    try {
      await voice.startFileStream();
    } catch (err) {
      alert(`Stream error: ${(err as Error).message}`);
    }
  }
});

let openMicActive = false;
function resetVoiceUi(): void {
  openMicActive = false;
  btnOpenMic.textContent = 'Open mic';
  btnOpenMic.classList.remove('active-call');
  btnPtt.classList.remove('active-ptt');
  micBar.style.width = '0%';
  rxBar.style.width = '0%';
  btnPlayAudio.textContent = 'Stream';
  btnPlayAudio.classList.remove('active-call');
}

btnOpenMic.addEventListener('click', async () => {
  if (!speechEnabled) return;
  openMicActive = !openMicActive;
  try {
    await voice.setCallOpen(openMicActive);
    btnOpenMic.textContent = openMicActive ? 'Mic open' : 'Open mic';
    btnOpenMic.classList.toggle('active-call', openMicActive);
  } catch (err) {
    openMicActive = false;
    btnOpenMic.textContent = 'Open mic';
    btnOpenMic.classList.remove('active-call');
    alert(`Microphone error: ${(err as Error).message}`);
  }
});

const startPtt = async () => {
  if (!speechEnabled) return;
  btnPtt.classList.add('active-ptt');
  try {
    await voice.setPttHeld(true);
  } catch (err) {
    stopPtt();
    alert(`Microphone error: ${(err as Error).message}`);
  }
};
const stopPtt = () => { void voice.setPttHeld(false); btnPtt.classList.remove('active-ptt'); };
btnPtt.addEventListener('pointerdown', startPtt);
btnPtt.addEventListener('pointerup', stopPtt);
btnPtt.addEventListener('pointerleave', stopPtt);
btnPtt.addEventListener('pointercancel', stopPtt);
window.addEventListener('blur', stopPtt);
