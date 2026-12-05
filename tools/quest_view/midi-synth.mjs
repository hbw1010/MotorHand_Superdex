/**
 * MIDI 电子琴（C3–C6，37 键）按键解析、迟滞触发状态机与 Web Audio 实时钢琴合成器。
 */

const NOTE_SEMITONES = {
  c: 0,
  c_sharp: 1,
  d: 2,
  d_sharp: 3,
  e: 4,
  f: 5,
  f_sharp: 6,
  g: 7,
  g_sharp: 8,
  a: 9,
  a_sharp: 10,
  b: 11,
};

const DISPLAY_PREFIX = {
  c: "C",
  c_sharp: "C#",
  d: "D",
  d_sharp: "D#",
  e: "E",
  f: "F",
  f_sharp: "F#",
  g: "G",
  g_sharp: "G#",
  a: "A",
  a_sharp: "A#",
  b: "B",
};

/**
 * 将规范琴键 ID（如 "c4"、"c_sharp4"）转为 MIDI 音高编号（C3=48 .. C6=84）；无效返回 null。
 */
export function parseMidiKeyName(keyId) {
  if (typeof keyId !== "string" || !keyId) return null;
  const m = keyId.trim().toLowerCase().match(/^(c_sharp|d_sharp|f_sharp|g_sharp|a_sharp|[a-g])([0-8])$/);
  if (!m) return null;
  const semi = NOTE_SEMITONES[m[1]];
  const octave = Number(m[2]);
  if (semi === undefined || !Number.isInteger(octave)) return null;
  return (octave + 1) * 12 + semi;
}

/**
 * 12 平均律标准音高（A4 = 440 Hz）。
 */
export function midiKeyToFrequency(keyId) {
  const midi = parseMidiKeyName(keyId);
  if (midi === null) return null;
  return 440 * Math.pow(2, (midi - 69) / 12);
}

/**
 * 将琴键 ID 格式化为乐谱简写（如 "c_sharp4" -> "C#4"）。
 */
export function midiKeyDisplayLabel(keyId) {
  if (typeof keyId !== "string") return "";
  const m = keyId.trim().toLowerCase().match(/^(c_sharp|d_sharp|f_sharp|g_sharp|a_sharp|[a-g])([0-8])$/);
  if (!m) return keyId;
  return `${DISPLAY_PREFIX[m[1]]}${m[2]}`;
}

/**
 * 带防抖迟滞的 37 键触发状态机：
 * - 下压深度 >= triggerOn（默认 0.24，约 2.3 mm）触发 noteOn；
 * - 回弹深度 <= releaseBelow（默认 0.10）触发 noteOff。
 */
export class MidiKeyTracker {
  constructor({ triggerOn = 0.24, releaseBelow = 0.1 } = {}) {
    this.triggerOn = triggerOn;
    this.releaseBelow = releaseBelow;
    this.pressed = new Set();
    this.prevDepth = new Map();
  }

  update(midiKeys) {
    const map = midiKeys && typeof midiKeys === "object" ? midiKeys : {};
    const noteOns = [];
    const noteOffs = [];

    for (const key of [...this.pressed]) {
      const depth = Number(map[key] || 0);
      if (!Number.isFinite(depth) || depth <= this.releaseBelow) {
        this.pressed.delete(key);
        noteOffs.push(key);
      }
    }

    for (const [key, raw] of Object.entries(map)) {
      const depth = Number(raw);
      if (!Number.isFinite(depth) || depth <= 0) continue;
      if (!this.pressed.has(key) && depth >= this.triggerOn) {
        this.pressed.add(key);
        const prev = this.prevDepth.get(key) || 0;
        const speed = Math.max(0, depth - prev);
        const velocity = Math.min(1, Math.max(0.35, 0.45 + speed * 1.4 + depth * 0.25));
        noteOns.push({ key, depth, velocity });
      }
    }

    this.prevDepth.clear();
    for (const [key, raw] of Object.entries(map)) {
      const depth = Number(raw);
      if (Number.isFinite(depth) && depth > 0) this.prevDepth.set(key, depth);
    }

    const activeKeys = [...this.pressed].sort((a, b) => (parseMidiKeyName(a) ?? 0) - (parseMidiKeyName(b) ?? 0));
    return { noteOns, noteOffs, activeKeys };
  }

  reset() {
    const noteOffs = [...this.pressed];
    this.pressed.clear();
    this.prevDepth.clear();
    return noteOffs;
  }
}

/**
 * 浏览器 / Quest WebXR 零依赖多音 Web Audio 钢琴合成器。
 */
export class MidiPianoSynth {
  constructor({ enabled = true } = {}) {
    this.enabled = Boolean(enabled);
    this.tracker = new MidiKeyTracker();
    this.ctx = null;
    this.master = null;
    this.voices = new Map();
  }

  ensureContext() {
    if (typeof window === "undefined") return null;
    const AudioCtx = window.AudioContext || window.webkitAudioContext;
    if (!AudioCtx) return null;
    if (!this.ctx) {
      this.ctx = new AudioCtx();
      this.master = this.ctx.createGain();
      this.master.gain.value = 0.28;
      this.master.connect(this.ctx.destination);
    }
    if (this.ctx.state === "suspended") {
      this.ctx.resume().catch(() => {});
    }
    return this.ctx;
  }

  unlock() {
    this.ensureContext();
  }

  setEnabled(flag) {
    this.enabled = Boolean(flag);
    if (!this.enabled) {
      this.stopAllVoices();
    } else {
      this.ensureContext();
    }
  }

  startVoice(key, velocity = 0.7) {
    if (!this.enabled) return;
    const freq = midiKeyToFrequency(key);
    if (!freq) return;
    const ctx = this.ensureContext();
    if (!ctx || !this.master) return;

    this.stopVoice(key, 0.02);
    const now = ctx.currentTime;
    const peak = Math.min(0.65, Math.max(0.18, velocity * 0.55));

    const env = ctx.createGain();
    env.gain.setValueAtTime(0.0001, now);
    env.gain.linearRampToValueAtTime(peak, now + 0.008);
    env.gain.exponentialRampToValueAtTime(peak * 0.42, now + 0.28);
    env.gain.exponentialRampToValueAtTime(0.001, now + 3.2);

    const filter = ctx.createBiquadFilter();
    filter.type = "lowpass";
    filter.frequency.setValueAtTime(Math.min(7200, freq * (4.5 + velocity * 3.5)), now);
    filter.frequency.exponentialRampToValueAtTime(Math.max(480, freq * 2.1), now + 0.26);
    filter.Q.value = 0.8;

    const osc1 = ctx.createOscillator();
    osc1.type = "triangle";
    osc1.frequency.setValueAtTime(freq, now);

    const osc2 = ctx.createOscillator();
    osc2.type = "sine";
    osc2.frequency.setValueAtTime(freq * 2, now);
    const g2 = ctx.createGain();
    g2.gain.value = 0.34;

    const osc3 = ctx.createOscillator();
    osc3.type = "sine";
    osc3.frequency.setValueAtTime(freq * 3, now);
    const g3 = ctx.createGain();
    g3.gain.value = 0.12;

    osc1.connect(filter);
    osc2.connect(g2);
    g2.connect(filter);
    osc3.connect(g3);
    g3.connect(filter);
    filter.connect(env);
    env.connect(this.master);

    osc1.start(now);
    osc2.start(now);
    osc3.start(now);

    const voice = { oscs: [osc1, osc2, osc3], env, stopped: false };
    osc1.onended = () => {
      if (this.voices.get(key) === voice) {
        this.voices.delete(key);
      }
      try {
        env.disconnect();
        filter.disconnect();
      } catch {
        // 忽略重复释放
      }
    };
    this.voices.set(key, voice);
  }

  stopVoice(key, releaseSec = 0.095) {
    const voice = this.voices.get(key);
    if (!voice || voice.stopped) return;
    voice.stopped = true;
    this.voices.delete(key);
    const ctx = this.ctx;
    if (!ctx) return;
    const now = ctx.currentTime;
    try {
      voice.env.gain.cancelScheduledValues(now);
      voice.env.gain.setValueAtTime(Math.max(0.0001, voice.env.gain.value), now);
      voice.env.gain.exponentialRampToValueAtTime(0.0001, now + releaseSec);
      const stopAt = now + releaseSec + 0.02;
      for (const osc of voice.oscs) {
        osc.stop(stopAt);
      }
    } catch {
      // 忽略已停止的声部
    }
  }

  stopAllVoices() {
    for (const key of [...this.voices.keys()]) {
      this.stopVoice(key, 0.04);
    }
  }

  update(midiKeys) {
    const res = this.tracker.update(midiKeys);
    for (const key of res.noteOffs) {
      this.stopVoice(key);
    }
    for (const evt of res.noteOns) {
      this.startVoice(evt.key, evt.velocity);
    }
    return res;
  }

  reset() {
    this.tracker.reset();
    this.stopAllVoices();
  }
}
