import './style.css';
import { CHAT_MASK, isProbe, isProbeAck } from './protocol/bandwidth';
import { BandwidthPanel } from './ui/bandwidth';
import {
  BleMsgType,
  VoiceCodecMode,
  decodeStats,
  encodeConfigPacket,
  encodeTextPacket,
  encodeVoicePacket,
  type StatsSnapshot,
} from './protocol/codec';
import type { ModemTransport } from './transport/transport';
import { WebBluetoothTransport } from './transport/web_bluetooth';
import { VoiceEngine, type CodecPreference } from './audio/voice_engine';
import { SignalDashboard } from './ui/dashboard';
import { ThroughputMeter } from './ui/throughput';

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;

const connDot = $('conn-dot');
const deviceNameEl = $('device-name');
const btnBle = $<HTMLButtonElement>('btn-ble');
const btnDisconnect = $<HTMLButtonElement>('btn-disconnect');

const mLink = $('m-link');
const mTier = $('m-tier');
const mLiveRate = $('m-live-rate');
const mRate = $('m-rate');
const mSnr = $('m-snr');
const mVpp = $('m-vpp');
const mDc = $('m-dc');
const mRc = $('m-rc');
const mPpm = $('m-ppm');
const mFec = $('m-fec');
const mRtt = $('m-rtt');

const eyeTitle = $('eye-title');
const eyeHint = $('eye-hint');
const specFrames = $('spec-frames');

const chatLog = $('chat-log');
const chatEmpty = $('chat-empty');
const chatForm = $<HTMLFormElement>('chat-form');
const chatText = $<HTMLInputElement>('chat-text');
const chatStatus = $('chat-status');

const btnPtt = $<HTMLButtonElement>('btn-ptt');
const btnOpenMic = $<HTMLButtonElement>('btn-open-mic');
const micBar = $('mic-bar');
const rxBar = $('rx-bar');
const voiceBadge = $('voice-codec-badge');

const dashboard = new SignalDashboard(
  $<HTMLCanvasElement>('cv-scope'),
  $<HTMLCanvasElement>('cv-eye'),
  $<HTMLCanvasElement>('cv-spectrum'),
);

// Temporary until the modem can sustain the speech frame rate.
const speechEnabled = false;
$('speech-panel').hidden = !speechEnabled;
const voice = new VoiceEngine();
const throughput = new ThroughputMeter(1000);
let transport: ModemTransport | null = null;
const bandwidth = new BandwidthPanel(() => transport);
let requestedTier = 0;
let tierDeadline = 0;
let textSeq = Math.floor(Math.random() * (CHAT_MASK + 1));
const pendingBytes = new Map<number, number>();
const pendingMsgEls = new Map<number, HTMLElement>();

function renderLiveRate(): void {
  const { txKbps, rxKbps, totalKbps } = throughput.snapshot();
  mLiveRate.textContent = `${totalKbps.toFixed(2)} kbps`;
  mLiveRate.title = `TX ${txKbps.toFixed(2)} kbps · RX ${rxKbps.toFixed(2)} kbps`;
}

function formatLinkSpeed(bps: number): string {
  return bps > 0 ? `Raw ${(bps / 1000).toFixed(1)} kbps` : 'Raw — kbps';
}

window.setInterval(() => {
  if (transport?.isConnected) {
    renderLiveRate();
  }
}, 250);

function setConnectedUi(connected: boolean, name: string): void {
  connDot.classList.toggle('connected', connected);
  deviceNameEl.textContent = connected ? name : 'Disconnected';
  deviceNameEl.classList.toggle('live', connected);
  btnBle.disabled = connected;
  chatEmpty.textContent = connected
    ? 'No messages yet.'
    : 'Connect a Pico over Bluetooth to inspect the wire and send messages.';
  btnDisconnect.disabled = !connected;
  btnOpenMic.disabled = btnPtt.disabled = !connected || !speechEnabled;
  if (!connected) {
    for (const [seq, meta] of pendingMsgEls) meta.textContent = `Unconfirmed #${seq}`;
    pendingMsgEls.clear();
    pendingBytes.clear();
    requestedTier = 0;
    bandwidth.setLink(0);
    chatStatus.textContent = 'ARQ ready';
    mLink.textContent = 'Offline';
    mLink.className = 'state-chip';
    throughput.reset();
    renderLiveRate();
    mRate.textContent = 'Raw — kbps';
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

function tierLabel(t: number): string {
  if (t === 3) return 'Manchester';
  if (t === 2) return '4-FSK';
  return 'DSSS';
}

function syncTierButtons(activeTier: number): void {
  document.querySelectorAll<HTMLButtonElement>('#tier-control .tier-btn').forEach((btn) => {
    btn.classList.toggle('active', Number(btn.dataset.tier) === activeTier);
  });
}

function updateStatsUi(s: StatsSnapshot): void {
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

  const tName = tierLabel(s.activeTier);
  mTier.textContent = tName;
  syncTierButtons(s.activeTier);

  const linkBps = s.rxBitrateBps || s.txBitrateBps;
  mRate.textContent = formatLinkSpeed(linkBps);
  renderLiveRate();
  mSnr.textContent = `${s.snrDb.toFixed(1)} dB`;
  mSnr.className = `readout-value ${s.snrDb >= 10 ? 'good' : s.snrDb >= 3 ? 'warn' : 'poor'}`;

  mVpp.textContent = `${s.signalVppMv.toFixed(0)} mV`;
  mDc.textContent = `${s.dcOffsetMv.toFixed(0)} mV`;
  mRc.textContent = `${s.rcRiseTimeUs.toFixed(0)} µs`;
  mPpm.textContent = `${s.clockDriftPpm.toFixed(0)} ppm`;
  mFec.textContent = `${s.fecCorrectedTotal} / ${s.crcErrorsTotal}`;
  mRtt.textContent = `${s.rttMs} ms`;
  specFrames.textContent = `${s.txFramesTotal} sent, ${s.rxFramesTotal} received`;

  if (s.activeTier === 3) {
    eyeTitle.textContent = 'Eye diagram';
  } else if (s.activeTier === 2) {
    eyeTitle.textContent = '4-FSK tone energy';
  } else {
    eyeTitle.textContent = 'DSSS correlation peak';
  }
  eyeHint.textContent = tName;

  // Ignore a queued Showtime notification from the previous tier.
  if (s.activeTier === requestedTier || performance.now() >= tierDeadline) requestedTier = 0;
  bandwidth.setLink(!requestedTier && s.linkState === 3 ? s.activeTier : 0);
  if (speechEnabled) voice.setActiveTier(s.activeTier);
  dashboard.render(s);
}

setConnectedUi(false, '');

btnBle.addEventListener('click', async () => {
  btnBle.disabled = true;
  const ble = new WebBluetoothTransport();
  try {
    ble.onStatsData = (raw) => {
      const stats = decodeStats(raw);
      if (stats) updateStatsUi(stats);
    };
    ble.onRxData = (raw) => {
      if (raw.length < 3) return;
      const type = raw[0];
      if (type === BleMsgType.Text) {
        const payload = raw.subarray(3);
        throughput.recordRx(payload.length);
        renderLiveRate();
        if (isProbe(raw)) return;
        appendChat(new TextDecoder().decode(payload), false);
      } else if (type === BleMsgType.TextAck) {
        const seq = raw[1] | (raw[2] << 8);
        if (isProbeAck(seq)) {
          throughput.recordTx(bandwidth.acknowledge(seq));
          renderLiveRate();
          return;
        }
        const meta = pendingMsgEls.get(seq);
        if (!meta) return;
        throughput.recordTx(pendingBytes.get(seq) ?? 0);
        pendingBytes.delete(seq);
        renderLiveRate();
        meta.textContent = meta.textContent?.replace(`sending #${seq}`, `delivered #${seq}`) ?? `delivered #${seq}`;
        meta.classList.add('acked');
        pendingMsgEls.delete(seq);
        chatStatus.textContent = `Delivered #${seq}`;
      } else if (speechEnabled && type === BleMsgType.Voice) {
        const payload = raw.subarray(3);
        throughput.recordRx(payload.length);
        renderLiveRate();
        voice.onRxVoiceFrame(raw[1] as VoiceCodecMode, payload);
      }
    };
    ble.onDisconnect = () => {
      if (transport !== ble) return;
      transport = null;
      resetVoiceUi();
      void voice.stop();
      setConnectedUi(false, '');
    };

    if (speechEnabled) await Promise.all([ble.connect(), voice.preparePlayback().catch(() => undefined)]);
    else await ble.connect();
    if (!ble.isConnected) throw new Error('Bluetooth disconnected during setup');
    transport = ble;
    setConnectedUi(true, ble.deviceName);
  } catch (err) {
    await ble.disconnect();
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

// Strictly manual PHY tier selection (no auto-negotiation).
document.querySelectorAll<HTMLButtonElement>('#tier-control .tier-btn').forEach((btn) => {
  btn.addEventListener('click', () => {
    const tier = Number(btn.dataset.tier);
    syncTierButtons(tier);
    mTier.textContent = tierLabel(tier);
    if (!transport?.isConnected) return;
    requestedTier = tier;
    tierDeadline = performance.now() + 4000;
    bandwidth.setLink(0);
    void transport.writeTx(encodeConfigPacket(tier, 0)).then(sent => {
      if (!sent && requestedTier === tier) requestedTier = 0;
    });
  });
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

// Voice controls
voice.onTxVoiceFrame = (codecMode, seq, data) => {
  if (!speechEnabled || !transport?.isConnected) return;
  void transport.writeTx(encodeVoicePacket(codecMode, seq, data)).then((sent) => {
    if (sent) {
      throughput.recordTx(data.length);
      renderLiveRate();
    }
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

document.querySelectorAll<HTMLButtonElement>('#codec-control .switch-opt').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('#codec-control .switch-opt').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    voice.setCodecPreference(btn.dataset.codec as CodecPreference);
  });
});

let openMicActive = false;
function resetVoiceUi(): void {
  openMicActive = false;
  btnOpenMic.textContent = 'Open mic';
  btnOpenMic.classList.remove('active-call');
  btnPtt.classList.remove('active-ptt');
  micBar.style.width = '0%';
  rxBar.style.width = '0%';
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
