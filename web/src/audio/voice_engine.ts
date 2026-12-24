import { VoiceCodecMode } from '../protocol/codec';
import { Lpc2400Codec } from './lpc2400';

export type CodecPreference = 'auto' | 'opus' | 'lpc';

export class VoiceEngine {
  private audioCtx: AudioContext | null = null;
  private micStream: MediaStream | null = null;
  private processor: ScriptProcessorNode | null = null;
  private lpc = new Lpc2400Codec();

  private opusEncoder: AudioEncoder | null = null;
  private opusDecoder: AudioDecoder | null = null;
  private opusSupported = false;

  private active = false;
  private starting: Promise<void> | null = null;
  private pttHeld = false;
  private pttDesired = false;
  private callOpen = false;
  private callOpenDesired = false;
  private pref: CodecPreference = 'auto';
  private currentTier = 3;
  private txSeq = 0;
  private vadHangover = 0;

  // Resampling buffer for 8 kHz LPC frames (400 samples = 50 ms).
  private pcm8kBuf: number[] = [];
  private nextPlayTime = 0;

  onTxVoiceFrame: ((codecMode: VoiceCodecMode, seq: number, data: Uint8Array) => void) | null = null;
  onMeterUpdate: ((micLevel: number, rxLevel: number, activeCodecLabel: string) => void) | null = null;

  setCodecPreference(pref: CodecPreference): void {
    this.pref = pref;
  }

  setActiveTier(tier: number): void {
    this.currentTier = tier;
  }

  get isRunning(): boolean {
    return this.active;
  }

  // Call inside a user gesture (e.g. Connect Pico) so incoming voice plays immediately
  // even if the listener never presses Hold to talk or Open mic.
  async preparePlayback(): Promise<void> {
    if (!this.audioCtx) {
      this.audioCtx = new AudioContext({ sampleRate: 16000 });
    }
    if (this.audioCtx.state === 'suspended') {
      await this.audioCtx.resume();
    }
    if (this.audioCtx && !this.opusDecoder) {
      await this.initOpusIfSupported();
    }
  }

  private chosenCodec(): VoiceCodecMode {
    if (this.currentTier === 3 && this.pref === 'opus' && this.opusSupported) return VoiceCodecMode.Opus;
    // Tier 2 has room for only 11 bytes, enough for one LPC frame.
    return VoiceCodecMode.Lpc2400;
  }

  private async initOpusIfSupported(): Promise<void> {
    if (typeof AudioEncoder === 'undefined' || typeof AudioDecoder === 'undefined') {
      this.opusSupported = false;
      return;
    }
    const context = this.audioCtx;
    try {
      const support = await AudioEncoder.isConfigSupported({
        codec: 'opus',
        sampleRate: 16000,
        numberOfChannels: 1,
        bitrate: 6000,
      });
      if (context !== this.audioCtx) return;
      if (!support.supported) {
        this.opusSupported = false;
        return;
      }

      this.opusEncoder = new AudioEncoder({
        output: (chunk) => {
          const data = new Uint8Array(chunk.byteLength);
          chunk.copyTo(data);
          // Cap frame size to fit single copper TDD burst (kMaxVoicePayload = 24 B).
          if (this.chosenCodec() === VoiceCodecMode.Opus && data.length <= 24 && (this.callOpen || this.pttHeld)) {
            this.onTxVoiceFrame?.(VoiceCodecMode.Opus, this.txSeq++ & 0xff, data);
          }
        },
        error: () => {
          this.opusSupported = false;
        },
      });
      this.opusEncoder.configure({
        codec: 'opus',
        sampleRate: 16000,
        numberOfChannels: 1,
        bitrate: 6000,
      });

      this.opusDecoder = new AudioDecoder({
        output: (audioData) => {
          const buf = new Float32Array(audioData.numberOfFrames);
          audioData.copyTo(buf, { planeIndex: 0, format: 'f32' });
          this.playPcm(buf, audioData.sampleRate);
          audioData.close();
        },
        error: () => {},
      });
      this.opusDecoder.configure({
        codec: 'opus',
        sampleRate: 16000,
        numberOfChannels: 1,
      });
      this.opusSupported = true;
    } catch {
      this.opusSupported = false;
    }
  }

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
    const context = this.audioCtx ??= new AudioContext({ sampleRate: 16000 });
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

    // 512 samples @ 16 kHz = 32 ms callback.
    this.processor = this.audioCtx.createScriptProcessor(512, 1, 1);
    let opusTimestampUs = 0;

    this.processor.onaudioprocess = (ev) => {
      const input = ev.inputBuffer.getChannelData(0);
      let sumSq = 0;
      for (let i = 0; i < input.length; i++) sumSq += input[i] * input[i];
      const rms = Math.sqrt(sumSq / input.length);

      const transmitting = this.callOpen || this.pttHeld;
      const mode = this.chosenCodec();
      const label = this.currentTier <= 1
        ? 'PAUSED (TIER 1 SURVIVAL)'
        : !transmitting
          ? 'STANDBY'
          : mode === VoiceCodecMode.Opus
            ? 'OPUS ~6 kbps'
            : 'LPC ~1.3 kbps';

      this.onMeterUpdate?.(transmitting ? Math.min(1, rms * 6) : 0, -1, label);

      // Voice Activity Detection (VAD) with ~380 ms hangover in hands-free mode
      // so brief pauses between syllables/consonants never chop up speech.
      if (!transmitting || this.currentTier <= 1) {
        this.pcm8kBuf.length = 0;
        this.vadHangover = 0;
        return;
      }
      if (!this.pttHeld) {
        if (rms >= 0.012) {
          this.vadHangover = 12; // ~384 ms hangover (12 * 32 ms callbacks)
        } else if (this.vadHangover > 0) {
          this.vadHangover--;
        } else {
          this.pcm8kBuf.length = 0;
          return;
        }
      }

      if (mode === VoiceCodecMode.Opus && this.opusEncoder && this.opusEncoder.state === 'configured') {
        const frame = new AudioData({
          format: 'f32',
          sampleRate: 16000,
          numberOfFrames: input.length,
          numberOfChannels: 1,
          timestamp: opusTimestampUs,
          data: new Float32Array(input),
        });
        opusTimestampUs += (input.length / 16000) * 1e6;
        this.opusEncoder.encode(frame);
        frame.close();
      } else {
        // Downsample 16 kHz -> 8 kHz (2:1) and emit 400-sample (50 ms) LPC frames (8 bytes).
        for (let i = 0; i + 1 < input.length; i += 2) {
          this.pcm8kBuf.push(0.5 * (input[i] + input[i + 1]));
        }
        while (this.pcm8kBuf.length >= Lpc2400Codec.FRAME_SAMPLES) {
          const slice = new Float32Array(this.pcm8kBuf.splice(0, Lpc2400Codec.FRAME_SAMPLES));
          const encoded = this.lpc.encode(slice);
          this.onTxVoiceFrame?.(VoiceCodecMode.Lpc2400, this.txSeq++ & 0xff, encoded);
        }
      }
    };

    src.connect(this.processor);
    // Connect to destination with 0 gain so ScriptProcessor stays alive without local mic echo.
    const mute = this.audioCtx.createGain();
    mute.gain.value = 0;
    this.processor.connect(mute);
    mute.connect(this.audioCtx.destination);
    this.active = true;
  }

  async setCallOpen(open: boolean): Promise<void> {
    this.callOpenDesired = open;
    if (open) {
      try { await this.ensureStarted(); }
      catch (error) { this.callOpenDesired = false; throw error; }
    }
    this.callOpen = this.callOpenDesired;
    if (!this.callOpenDesired && !this.pttDesired) this.releaseMicrophone();
  }

  async setPttHeld(held: boolean): Promise<void> {
    this.pttDesired = held;
    if (held) {
      try { await this.ensureStarted(); }
      catch (error) { this.pttDesired = false; throw error; }
    }
    this.pttHeld = this.pttDesired;
    if (!this.callOpenDesired && !this.pttDesired) this.releaseMicrophone();
  }

  private releaseMicrophone(): void {
    this.active = false;
    this.pcm8kBuf.length = 0;
    this.vadHangover = 0;
    if (this.processor) {
      this.processor.onaudioprocess = null;
      this.processor.disconnect();
      this.processor = null;
    }
    this.micStream?.getTracks().forEach((track) => track.stop());
    this.micStream = null;
    this.onMeterUpdate?.(0, -1, 'STANDBY');
  }

  async stop(): Promise<void> {
    this.callOpen = false;
    this.callOpenDesired = false;
    this.pttHeld = false;
    this.pttDesired = false;
    this.releaseMicrophone();
    this.starting = null;
    this.opusSupported = false;
    this.nextPlayTime = 0;
    this.lpc.reset();
    if (this.opusEncoder?.state !== 'closed') this.opusEncoder?.close();
    if (this.opusDecoder?.state !== 'closed') this.opusDecoder?.close();
    this.opusEncoder = null;
    this.opusDecoder = null;
    const context = this.audioCtx;
    this.audioCtx = null;
    if (context && context.state !== 'closed') await context.close();
    this.onMeterUpdate?.(0, 0, 'STANDBY');
  }

  onRxVoiceFrame(codecMode: VoiceCodecMode, payload: Uint8Array): void {
    if (!this.audioCtx) {
      this.audioCtx = new AudioContext({ sampleRate: 16000 });
    }
    if (this.audioCtx.state === 'suspended') {
      void this.audioCtx.resume();
    }

    if (codecMode === VoiceCodecMode.Opus) {
      if (!this.opusDecoder || this.opusDecoder.state === 'closed') {
        void this.initOpusIfSupported();
        return;
      }
      if (this.opusDecoder.state === 'configured') {
        try {
          const chunk = new EncodedAudioChunk({
            type: 'key',
            timestamp: performance.now() * 1000,
            data: payload,
          });
          this.opusDecoder.decode(chunk);
        } catch {
          // Ignore malformed Opus packet
        }
      }
    } else if (codecMode === VoiceCodecMode.Lpc2400) {
      const frameBytes = Lpc2400Codec.PACKED_BYTES;
      const numFrames = Math.floor(payload.length / frameBytes);
      if (numFrames <= 0) return;
      const totalSamples = numFrames * Lpc2400Codec.FRAME_SAMPLES;
      const combined = new Float32Array(totalSamples);
      for (let f = 0; f < numFrames; f++) {
        const sub = payload.subarray(f * frameBytes, (f + 1) * frameBytes);
        const pcm8k = this.lpc.decode(sub);
        combined.set(pcm8k, f * Lpc2400Codec.FRAME_SAMPLES);
      }
      this.playPcm(combined, Lpc2400Codec.SAMPLE_RATE);
    }
  }

  private playPcm(samples: Float32Array, sampleRate: number): void {
    if (!this.audioCtx) return;
    let sumSq = 0;
    for (let i = 0; i < samples.length; i++) sumSq += samples[i] * samples[i];
    const rms = Math.sqrt(sumSq / samples.length);
    this.onMeterUpdate?.(-1, Math.min(1, rms * 6), '');

    const buf = this.audioCtx.createBuffer(1, samples.length, sampleRate);
    buf.getChannelData(0).set(samples);
    const src = this.audioCtx.createBufferSource();
    src.buffer = buf;
    src.connect(this.audioCtx.destination);

    const now = this.audioCtx.currentTime;
    // Jitter buffer sized for 150 ms TDD burst cadence without overlapping audio.
    if (this.nextPlayTime < now) {
      this.nextPlayTime = now + 0.12;
    } else if (this.nextPlayTime > now + 0.65) {
      this.nextPlayTime = now + 0.15;
    }
    src.start(this.nextPlayTime);
    this.nextPlayTime += buf.duration;
  }
}
