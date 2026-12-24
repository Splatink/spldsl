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
import { $, log } from './ui/elements';
import { renderMeasurements } from './ui/measurements';
import { TelemetryDisplay } from './ui/telemetry';
import { ThroughputMeter } from './ui/throughput';

const deviceNameEl = $('name');
const btnConnect = $<HTMLButtonElement>('connect');
const btnDisconnect = $<HTMLButtonElement>('power');
const btnRetrain = $<HTMLButtonElement>('train');
const mLink = $('link');
const mLiveRate = $('livePayload');
const chatLog = $('chats');
let connectedAt = 0;
const chatForm = $<HTMLFormElement>('chat-form');
const chatText = $<HTMLInputElement>('chat-text');
const chatStatus = $('arq');

const btnPtt = $<HTMLButtonElement>('ptt');
const btnOpenMic = $<HTMLButtonElement>('mic');
const audioFileInput = $<HTMLInputElement>('audiofile');
const btnPickAudio = $<HTMLButtonElement>('filePick');
const btnPlayAudio = $<HTMLButtonElement>('stream');
const audioFileName = $('filename');
const audioFileTime = $('filetime');
const audioFileProgress = $<HTMLProgressElement>('progress');
const micBar = $('mic-bar');
const rxBar = $('rx-bar');
const voiceBadge = $('audioStatus');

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

window.setInterval(() => {
  if (transport?.isConnected) {
    renderLiveRate();
    const sec = Math.floor((performance.now() - connectedAt) / 1000);
    $('uptime').textContent = [Math.floor(sec / 3600), Math.floor(sec / 60) % 60, sec % 60]
      .map((n) => String(n).padStart(2, '0'))
      .join(':');
    const sample = telemetry.take();
    if (sample) renderMeasurements(sample);
  }
}, 1000);

function setConnectedUi(connected: boolean, name: string): void {
  if (connected) log('USB connected to ' + name);
  else if (connectedAt) log('USB disconnected');
  connectedAt = connected ? performance.now() : 0;
  $('uptime').textContent = '00:00:00';
  $('device').hidden = !connected;
  deviceNameEl.textContent = name;
  btnConnect.hidden = btnConnect.disabled = connected;
  btnDisconnect.disabled = !connected;
  btnRetrain.disabled = !connected;
  btnOpenMic.disabled = btnPtt.disabled = btnPickAudio.disabled = !connected;
  btnPlayAudio.disabled = !connected || !voice.loadedFileName;
  if (!connected) {
    for (const [seq, meta] of pendingMsgEls) meta.textContent = `Unconfirmed #${seq}`;
    pendingMsgEls.clear();
    pendingBytes.clear();
    bandwidth.setLink(false);
    chatStatus.textContent = 'Offline';
    mLink.textContent = 'Offline';
    mLink.className = 'off';
    linkState = undefined;
    telemetry.reset();
    throughput.reset();
    renderLiveRate();
    renderMeasurements();
  }
}

function appendChat(text: string, mine: boolean, seq?: number) {
  const row = document.createElement('div'),
    dir = document.createElement('span'),
    body = document.createElement('div'),
    meta = document.createElement('time');
  row.className = 'message';
  dir.textContent = mine ? 'TX' : 'RX';
  if (!mine) dir.className = 'in';
  body.textContent = text;
  meta.textContent = new Date().toTimeString().slice(0, 5);
  row.append(dir, body, meta);
  chatLog.append(row);
  chatLog.scrollTop = chatLog.scrollHeight;
  if (mine && seq !== undefined) {
    meta.textContent += '\nsending #' + seq;
    pendingMsgEls.set(seq, meta);
  } else log('Message received');
}

function updateStatsUi(s: StatsSnapshot) {
  const linked = s.linkState === 3;
  voice.setLinkBitrate(linked ? s.txBitrateBps || s.rxBitrateBps : 0);
  if (linked) telemetry.push(s);
  if (linkState === s.linkState) return;
  linkState = s.linkState;
  bandwidth.setLink(linked);
  mLink.textContent = ['Offline', 'Dialing', 'Training', 'Showtime'][linkState] ?? 'Unknown';
  mLink.className = linked ? '' : linkState ? 'wait' : 'off';
  chatStatus.textContent = linked ? 'ARQ ready' : 'Waiting for link';
  log('Link · ' + mLink.textContent);
  if (!linked) telemetry.reset();
  renderMeasurements(telemetry.take());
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
        meta.textContent =
          meta.textContent?.replace(`sending #${seq}`, `delivered #${seq}`) ?? `delivered #${seq}`;
        meta.classList.add('acked');
        pendingMsgEls.delete(seq);
        chatStatus.textContent = `Delivered #${seq}`;
        log('Message acknowledged #' + seq);
      } else if (type === BleMsgType.Voice) {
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

    await Promise.all([serial.connect(), voice.preparePlayback().catch(() => undefined)]);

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
  void transport
    .writeTx(encodeRetrainPacket())
    .then((ok) => log(ok ? 'Retrain requested' : 'Retrain failed'));
});

// ARQ text messaging
chatForm.addEventListener('submit', (ev) => {
  ev.preventDefault();
  const msg = chatText.value.trim();
  if (linkState !== 3 || !msg || bandwidth.running || !transport?.isConnected) return;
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
  if (!transport?.isConnected) return;
  void transport.writeTx(encodeVoicePacket(codecMode, seq, data)).then((sent) => {
    if (sent) throughput.recordTx(data.length);
  });
};

let rxDecayTimer: number | null = null;
voice.onMeterUpdate = (mic, rx, label) => {
  if (mic >= 0) micBar.style.setProperty('--level', `${Math.round(mic * 100)}%`);
  if (rx >= 0) {
    rxBar.style.setProperty('--level', `${Math.round(rx * 100)}%`);
    if (rxDecayTimer !== null) window.clearTimeout(rxDecayTimer);
    if (rx > 0) {
      rxDecayTimer = window.setTimeout(() => {
        rxBar.style.setProperty('--level', '0%');
        rxDecayTimer = null;
      }, 250);
    }
  }
  if (label) voiceBadge.textContent = label;
};

voice.onFileProgress = (playing, currentSec, durationSec, name) => {
  audioFileName.textContent = name || 'No file loaded';
  audioFileTime.textContent = `${formatClock(currentSec)} / ${formatClock(durationSec)}`;
  document.querySelector<HTMLElement>('.filebox')!.hidden = audioFileProgress.hidden = !name;
  audioFileProgress.value = durationSec ? currentSec / durationSec : 0;
  btnPlayAudio.textContent = playing ? 'Stop' : 'Stream';
  btnPlayAudio.classList.toggle('active-call', playing);
  btnPlayAudio.disabled = !transport?.isConnected || !name;
};

const codec = $<HTMLSelectElement>('codec');
codec.onchange = () => voice.setCodecPreference(codec.value as CodecPreference);
$('remove').onclick = () => voice.removeFile();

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
  btnOpenMic.ariaPressed = 'false';
  btnPtt.classList.remove('active');
  micBar.style.setProperty('--level', '0%');
  rxBar.style.setProperty('--level', '0%');
  btnPlayAudio.textContent = 'Stream';
  btnPlayAudio.classList.remove('active-call');
}

btnOpenMic.addEventListener('click', async () => {
  openMicActive = !openMicActive;
  try {
    await voice.setCallOpen(openMicActive);
    btnOpenMic.textContent = openMicActive ? 'Mic open' : 'Open mic';
    btnOpenMic.ariaPressed = String(openMicActive);
  } catch (err) {
    openMicActive = false;
    btnOpenMic.textContent = 'Open mic';
    btnOpenMic.ariaPressed = 'false';
    alert(`Microphone error: ${(err as Error).message}`);
  }
});

const startPtt = async () => {
  if (btnPtt.disabled || !transport?.isConnected) return;
  btnPtt.classList.add('active');
  try {
    await voice.setPttHeld(true);
  } catch (err) {
    stopPtt();
    alert(`Microphone error: ${(err as Error).message}`);
  }
};
const stopPtt = () => {
  void voice.setPttHeld(false);
  btnPtt.classList.remove('active');
};
btnPtt.addEventListener('pointerdown', startPtt);
btnPtt.addEventListener('pointerup', stopPtt);
btnPtt.addEventListener('pointerleave', stopPtt);
btnPtt.addEventListener('pointercancel', stopPtt);
window.addEventListener('blur', stopPtt);

btnPtt.onkeydown = (e) => {
  if ([' ', 'Enter'].includes(e.key)) {
    e.preventDefault();
    if (!e.repeat) void startPtt();
  }
};
btnPtt.onkeyup = (e) => {
  if ([' ', 'Enter'].includes(e.key)) stopPtt();
};
btnPtt.onblur = stopPtt;
