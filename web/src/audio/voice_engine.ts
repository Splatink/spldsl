import { VoiceCodecMode } from '../protocol/codec';

export type CodecPreference = 'auto' | 'opus6' | 'opus12' | 'opus24' | 'opus48';

export interface OpusProfile {
  bitrate: number;
  frameDurationUs: number;
  channels: 1 | 2;
  label: string;
}

const OPUS_PROFILES: Record<Exclude<CodecPreference, 'auto'>, OpusProfile> = {
  opus6:  { bitrate: 6000,  frameDurationUs: 60000, channels: 1, label: 'Opus 6k' },
  opus12: { bitrate: 12000, frameDurationUs: 60000, channels: 1, label: 'Opus 12k' },
  opus24: { bitrate: 24000, frameDurationUs: 60000, channels: 1, label: 'Opus 24k' },
  opus48: { bitrate: 48000, frameDurationUs: 20000, channels: 2, label: 'Opus 48k' },
};

export function selectOpusProfile(pref: CodecPreference, linkBitrateBps: number): OpusProfile {
  if (pref !== 'auto') return OPUS_PROFILES[pref];
  // Reserve TDD turnaround and FEC headroom.
  if (linkBitrateBps >= 300_000) return OPUS_PROFILES.opus48;
  if (linkBitrateBps >= 150_000) return OPUS_PROFILES.opus24;
  if (linkBitrateBps >= 55_000) return OPUS_PROFILES.opus12;
  return OPUS_PROFILES.opus6;
}

export function opusPacketDurationUs(packet: Uint8Array): number {
  if (packet.length === 0) return 60000;
  const toc = packet[0];
  const cfg = toc >> 3;
  let frameUs: number;
  if (cfg < 12) {
    frameUs = [10000, 20000, 40000, 60000][cfg & 3];
  } else if (cfg < 16) {
    frameUs = (cfg & 1) ? 20000 : 10000;
  } else {
    frameUs = [2500, 5000, 10000, 20000][cfg & 3];
  }
  const code = toc & 3;
  const frames = code === 0 ? 1 : code < 3 ? 2 : (packet.length >= 2 ? (packet[1] & 0x3f) : 1);
  return frameUs * Math.max(1, frames);
}

export class VoiceEngine {
  private audioCtx: AudioContext | null = null;
  private micStream: MediaStream | null = null;
  private processor: ScriptProcessorNode | null = null;

  private opusEncoder: AudioEncoder | null = null;
  private opusDecoder: AudioDecoder | null = null;
  private opusSupported = false;
  private configuredBitrate = 0;
  private configuredFrameUs = 0;
  private configuredChannels = 0;

  private active = false;
  private starting: Promise<void> | null = null;
  private pttHeld = false;
  private pttDesired = false;
  private callOpen = false;
  private callOpenDesired = false;
  private pref: CodecPreference = 'auto';
  private linkBitrateBps = 81_250;
  private txSeq = 0;
  private vadHangover = 0;

  private nextPlayTime = 0;
  private rxOpusTimestampUs = 0;
  private txOpusTimestampUs = 0;

  // Audio file streaming state (decoded 48 kHz PCM, 1 or 2 channels).
  private filePcm: Float32Array[] | null = null;
  private fileName = '';
  private fileOffset = 0;
  private fileTimer: number | null = null;
  private fileStartWallMs = 0;
  private fileStartSample = 0;

  onTxVoiceFrame: ((codecMode: VoiceCodecMode, seq: number, data: Uint8Array) => void) | null = null;
  onMeterUpdate: ((micLevel: number, rxLevel: number, activeCodecLabel: string) => void) | null = null;
  onFileProgress: ((playing: boolean, currentSec: number, durationSec: number, name: string) => void) | null = null;

  get isRunning(): boolean {
    return this.active;
  }

  get isFileStreaming(): boolean {
    return this.fileTimer !== null;
  }

  get loadedFileName(): string {
    return this.fileName;
  }

  setCodecPreference(pref: CodecPreference): void {
    this.pref = pref;
    this.applyEncoderProfileIfNeeded();
  }

  setLinkBitrate(bps: number): void {
    if (bps > 0) {
      this.linkBitrateBps = bps;
      if (this.pref === 'auto') this.applyEncoderProfileIfNeeded();
    }
  }

  activeProfile(): OpusProfile {
    return selectOpusProfile(this.pref, this.linkBitrateBps);
  }

  async preparePlayback(): Promise<void> {
    if (!this.audioCtx) {
      this.audioCtx = new AudioContext({ sampleRate: 48000 });
    }
    if (this.audioCtx.state === 'suspended') {
      await this.audioCtx.resume();
    }
    if (this.audioCtx && !this.opusDecoder) {
      await this.initOpusIfSupported();
    }
  }

  private applyEncoderProfileIfNeeded(): void {
    if (!this.opusEncoder || this.opusEncoder.state !== 'configured') return;
    const p = this.activeProfile();
    if (p.bitrate === this.configuredBitrate &&
        p.frameDurationUs === this.configuredFrameUs &&
        p.channels === this.configuredChannels) return;
    try {
      this.opusEncoder.configure({
        codec: 'opus',
        sampleRate: 48000,
        numberOfChannels: p.channels,
        bitrate: p.bitrate,
        bitrateMode: 'constant',
        opus: { frameDuration: p.frameDurationUs },
      } as AudioEncoderConfig);
      this.configuredBitrate = p.bitrate;
      this.configuredFrameUs = p.frameDurationUs;
      this.configuredChannels = p.channels;
    } catch {
      // Keep previous configuration if reconfigure fails
    }
  }

  private async initOpusIfSupported(): Promise<void> {
    if (typeof AudioEncoder === 'undefined' || typeof AudioDecoder === 'undefined') {
      this.opusSupported = false;
      return;
    }
    const context = this.audioCtx;
    const p = this.activeProfile();
    try {
      const config = {
        codec: 'opus',
        sampleRate: 48000,
        numberOfChannels: p.channels,
        bitrate: p.bitrate,
        bitrateMode: 'constant',
        opus: { frameDuration: p.frameDurationUs },
      } as AudioEncoderConfig;
      const support = await AudioEncoder.isConfigSupported(config);
      if (context !== this.audioCtx) return;
      if (!support.supported) {
        this.opusSupported = false;
        return;
      }

      this.opusEncoder = new AudioEncoder({
        output: (chunk) => {
          const data = new Uint8Array(chunk.byteLength);
          chunk.copyTo(data);
          // A 240-byte MAC voice field includes one length byte per packet.
          if (data.length > 0 && data.length <= 239 &&
              (this.callOpen || this.pttHeld || this.fileTimer !== null)) {
            this.onTxVoiceFrame?.(VoiceCodecMode.Opus, this.txSeq++ & 0xff, data);
          }
        },
        error: () => {
          this.opusSupported = false;
        },
      });
      this.opusEncoder.configure(config);
      this.configuredBitrate = p.bitrate;
      this.configuredFrameUs = p.frameDurationUs;
      this.configuredChannels = p.channels;

      this.opusDecoder = new AudioDecoder({
        output: (audioData) => {
          const chs = audioData.numberOfChannels;
          const interleaved = new Float32Array(audioData.numberOfFrames * chs);
          audioData.copyTo(interleaved, { planeIndex: 0, format: 'f32' });
          this.playPcm(interleaved, chs, audioData.sampleRate);
          audioData.close();
        },
        error: () => {},
      });
      // Decode as 2 channels so both stereo (48k) and mono (6k/12k/24k) packets play without reconfiguring.
      this.opusDecoder.configure({
        codec: 'opus',
        sampleRate: 48000,
        numberOfChannels: 2,
      });
      this.opusSupported = true;
    } catch {
      this.opusSupported = false;
    }
  }

  private encodePcm48k(left: Float32Array, right?: Float32Array): void {
    if (!this.opusEncoder || this.opusEncoder.state !== 'configured') return;
    if (this.opusEncoder.encodeQueueSize >= 8) return;
    this.applyEncoderProfileIfNeeded();
    const n = left.length;
    const chs = this.configuredChannels || 1;
    let data: Float32Array<ArrayBuffer>;
    if (chs === 2) {
      data = new Float32Array(n * 2);
      const r = right ?? left;
      for (let i = 0; i < n; i++) {
        data[i * 2] = left[i];
        data[i * 2 + 1] = r[i];
      }
    } else {
      data = new Float32Array(n);
      if (right) {
        for (let i = 0; i < n; i++) data[i] = 0.5 * (left[i] + right[i]);
      } else {
        data.set(left);
      }
    }
    const frame = new AudioData({
      format: 'f32',
      sampleRate: 48000,
      numberOfFrames: n,
      numberOfChannels: chs,
      timestamp: this.txOpusTimestampUs,
      data,
    });
    this.txOpusTimestampUs += Math.round((n / 48000) * 1e6);
    this.opusEncoder.encode(frame);
    frame.close();
  }

  // --- Audio File Streaming ---
  async loadAudioFile(file: File): Promise<number> {
    this.stopFileStream();
    await this.preparePlayback();
    if (!this.audioCtx) throw new Error('AudioContext unavailable');
    const decoded = await this.audioCtx.decodeAudioData(await file.arrayBuffer());
    const len = decoded.length;
    const chs = Math.min(2, Math.max(1, decoded.numberOfChannels));
    const channels: Float32Array[] = [];
    for (let c = 0; c < chs; c++) {
      channels.push(new Float32Array(decoded.getChannelData(c)));
    }
    this.filePcm = channels;
    this.fileName = file.name;
    this.fileOffset = 0;
    const dur = len / 48000;
    this.onFileProgress?.(false, 0, dur, this.fileName);
    return dur;
  }

  async startFileStream(): Promise<void> {
    if (!this.filePcm || this.fileTimer !== null) return;
    await this.preparePlayback();
    if (!this.opusSupported) throw new Error('WebCodecs Opus is not supported in this browser');
    const fileLen = this.filePcm[0].length;
    if (this.fileOffset >= fileLen) this.fileOffset = 0;

    this.fileStartWallMs = performance.now();
    this.fileStartSample = this.fileOffset;
    const dur = fileLen / 48000;

    this.fileTimer = window.setInterval(() => {
      if (!this.filePcm) return this.stopFileStream();
      const totalSamples = this.filePcm[0].length;
      const nowMs = performance.now();
      let targetSample = this.fileStartSample + Math.floor(((nowMs - this.fileStartWallMs) / 1000) * 48000);
      // If the browser tab was backgrounded/throttled, resync rather than flooding BLE with a burst.
      if (targetSample - this.fileOffset > 4800) {
        this.fileStartWallMs = nowMs;
        this.fileStartSample = this.fileOffset;
        targetSample = this.fileOffset + 960;
      }
      const chunkLen = 960; // 20 ms @ 48 kHz
      let lastRms = 0;
      let sentThisTick = 0;
      while (sentThisTick < 2 && this.fileOffset + chunkLen <= targetSample && this.fileOffset < totalSamples) {
        const end = Math.min(this.fileOffset + chunkLen, totalSamples);
        const left = this.filePcm[0].subarray(this.fileOffset, end);
        const right = this.filePcm.length > 1 ? this.filePcm[1].subarray(this.fileOffset, end) : undefined;
        let sumSq = 0;
        for (let i = 0; i < left.length; i++) sumSq += left[i] * left[i];
        if (right) {
          for (let i = 0; i < right.length; i++) sumSq += right[i] * right[i];
          lastRms = Math.sqrt(sumSq / (left.length + right.length));
        } else {
          lastRms = Math.sqrt(sumSq / left.length);
        }
        this.encodePcm48k(left, right);
        this.fileOffset = end;
        sentThisTick++;
      }
      const label = `${this.activeProfile().label} (file)`;
      this.onMeterUpdate?.(Math.min(1, lastRms * 5), -1, label);
      this.onFileProgress?.(true, this.fileOffset / 48000, dur, this.fileName);
      if (this.fileOffset >= totalSamples) {
        // Keep the output callback enabled while the last encoded packet drains.
        const timer = this.fileTimer;
        if (timer !== null) window.clearInterval(timer);
        const finish = () => {
          if (this.fileTimer !== timer) return;
          this.fileOffset = 0;
          this.stopFileStream();
        };
        if (this.opusEncoder?.state === 'configured') void this.opusEncoder.flush().then(finish, finish);
        else finish();
      }
    }, 20);
  }

  removeFile(): void {
    this.filePcm = null;
    this.fileName = '';
    this.fileOffset = 0;
    this.stopFileStream();
  }

  stopFileStream(): void {
    if (this.fileTimer !== null) {
      window.clearInterval(this.fileTimer);
      this.fileTimer = null;
    }
    const dur = this.filePcm ? this.filePcm[0].length / 48000 : 0;
    this.onFileProgress?.(false, this.fileOffset / 48000, dur, this.fileName);
    if (!this.callOpen && !this.pttHeld) {
      this.onMeterUpdate?.(0, -1, 'Standby');
    }
  }

  // --- Microphone Capture ---
  async ensureStarted(): Promise<void> {
    if (this.active) return;
    if (this.starting) return this.starting;
    const pending = this.startMicrophone();
    this.starting = pending;
    try {
      await pending;
    } finally {
      if (this.starting === pending) this.starting = null;
    }
  }

  private async startMicrophone(): Promise<void> {
    const context = this.audioCtx ??= new AudioContext({ sampleRate: 48000 });
    await context.resume();
    if (context !== this.audioCtx) return;
    if (!this.opusEncoder) await this.initOpusIfSupported();
    if (context !== this.audioCtx || (!this.callOpenDesired && !this.pttDesired)) return;
    const stream = await navigator.mediaDevices.getUserMedia({
      audio: { echoCancellation: true, noiseSuppression: true, autoGainControl: true },
    });
    if (context !== this.audioCtx || (!this.callOpenDesired && !this.pttDesired)) {
      stream.getTracks().forEach((track) => track.stop());
      return;
    }
    this.micStream = stream;
    const src = this.audioCtx.createMediaStreamSource(this.micStream);

    // 1024 samples @ 48 kHz = 21.3 ms callback.
    this.processor = this.audioCtx.createScriptProcessor(1024, 2, 1);

    this.processor.onaudioprocess = (ev) => {
      if (this.fileTimer !== null) return; // File stream has priority while active
      const left = ev.inputBuffer.getChannelData(0);
      const right = ev.inputBuffer.numberOfChannels > 1 ? ev.inputBuffer.getChannelData(1) : undefined;
      let sumSq = 0;
      for (let i = 0; i < left.length; i++) sumSq += left[i] * left[i];
      const rms = Math.sqrt(sumSq / left.length);

      const transmitting = this.callOpen || this.pttHeld;
      const label = !transmitting ? 'Standby' : this.activeProfile().label;
      this.onMeterUpdate?.(transmitting ? Math.min(1, rms * 6) : 0, -1, label);

      if (!transmitting) {
        this.vadHangover = 0;
        return;
      }
      if (!this.pttHeld) {
        if (rms >= 0.012) {
          this.vadHangover = 18; // ~384 ms hangover (18 * 21.3 ms)
        } else if (this.vadHangover > 0) {
          this.vadHangover--;
        } else {
          return;
        }
      }

      this.encodePcm48k(left, right);
    };

    src.connect(this.processor);
    const mute = this.audioCtx.createGain();
    mute.gain.value = 0;
    this.processor.connect(mute);
    mute.connect(this.audioCtx.destination);
    this.active = true;
  }

  async setCallOpen(open: boolean): Promise<void> {
    this.callOpenDesired = open;
    if (open) {
      this.stopFileStream();
      try { await this.ensureStarted(); }
      catch (error) { this.callOpenDesired = false; throw error; }
    }
    this.callOpen = this.callOpenDesired;
    if (!this.callOpenDesired && !this.pttDesired) this.releaseMicrophone();
  }

  async setPttHeld(held: boolean): Promise<void> {
    this.pttDesired = held;
    if (held) {
      this.stopFileStream();
      try { await this.ensureStarted(); }
      catch (error) { this.pttDesired = false; throw error; }
    }
    this.pttHeld = this.pttDesired;
    if (!this.callOpenDesired && !this.pttDesired) this.releaseMicrophone();
  }

  private releaseMicrophone(): void {
    this.active = false;
    this.vadHangover = 0;
    if (this.processor) {
      this.processor.onaudioprocess = null;
      this.processor.disconnect();
      this.processor = null;
    }
    this.micStream?.getTracks().forEach((track) => track.stop());
    this.micStream = null;
    this.onMeterUpdate?.(0, -1, 'Standby');
  }

  async stop(): Promise<void> {
    this.stopFileStream();
    this.callOpen = false;
    this.callOpenDesired = false;
    this.pttHeld = false;
    this.pttDesired = false;
    this.releaseMicrophone();
    this.starting = null;
    this.opusSupported = false;
    this.configuredBitrate = 0;
    this.configuredFrameUs = 0;
    this.configuredChannels = 0;
    this.nextPlayTime = 0;
    if (this.opusEncoder?.state !== 'closed') this.opusEncoder?.close();
    if (this.opusDecoder?.state !== 'closed') this.opusDecoder?.close();
    this.opusEncoder = null;
    this.opusDecoder = null;
    const context = this.audioCtx;
    this.audioCtx = null;
    if (context && context.state !== 'closed') await context.close();
    this.onMeterUpdate?.(0, 0, 'Standby');
  }

  onRxVoiceFrame(codecMode: VoiceCodecMode, payload: Uint8Array): void {
    if (codecMode !== VoiceCodecMode.Opus) return;
    if (!this.audioCtx) {
      this.audioCtx = new AudioContext({ sampleRate: 48000 });
    }
    if (this.audioCtx.state === 'suspended') {
      void this.audioCtx.resume();
    }
    if (!this.opusDecoder || this.opusDecoder.state === 'closed') {
      void this.initOpusIfSupported();
      return;
    }
    if (this.opusDecoder.state !== 'configured') return;

    // Unpack 1-byte length-prefixed coalesced Opus frames emitted by MacTdd.
    const frames: Uint8Array[] = [];
    let pos = 0;
    let validFramed = payload.length >= 2;
    while (validFramed && pos < payload.length) {
      const flen = payload[pos++];
      if (flen === 0 || pos + flen > payload.length) {
        validFramed = false;
        break;
      }
      frames.push(payload.subarray(pos, pos + flen));
      pos += flen;
    }
    if (!validFramed) frames.push(payload);

    for (const f of frames) {
      try {
        const chunk = new EncodedAudioChunk({
          type: 'key',
          timestamp: this.rxOpusTimestampUs,
          data: f,
        });
        this.rxOpusTimestampUs += opusPacketDurationUs(f);
        this.opusDecoder.decode(chunk);
      } catch {
        // Ignore malformed Opus packet
      }
    }
  }

  private playPcm(interleaved: Float32Array, channels: number, sampleRate: number): void {
    if (!this.audioCtx || channels < 1) return;
    let sumSq = 0;
    for (let i = 0; i < interleaved.length; i++) sumSq += interleaved[i] * interleaved[i];
    const rms = Math.sqrt(sumSq / interleaved.length);
    this.onMeterUpdate?.(-1, Math.min(1, rms * 6), '');

    const frames = Math.floor(interleaved.length / channels);
    const buf = this.audioCtx.createBuffer(channels, frames, sampleRate);
    if (channels === 1) {
      buf.getChannelData(0).set(interleaved);
    } else {
      for (let c = 0; c < channels; c++) {
        const ch = buf.getChannelData(c);
        for (let i = 0; i < frames; i++) ch[i] = interleaved[i * channels + c];
      }
    }
    const src = this.audioCtx.createBufferSource();
    src.buffer = buf;
    src.connect(this.audioCtx.destination);

    const now = this.audioCtx.currentTime;
    if (this.nextPlayTime < now) {
      this.nextPlayTime = now + 0.14;
    } else if (this.nextPlayTime > now + 0.50) {
      this.nextPlayTime = now + 0.16;
    }
    src.start(this.nextPlayTime);
    this.nextPlayTime += buf.duration;
  }
}
