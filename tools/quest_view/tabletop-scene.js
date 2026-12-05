import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {MidiPianoSynth, midiKeyDisplayLabel} from './midi-synth.mjs';

const KEY_GLOW_LOW = new THREE.Color(0x165e88);
const KEY_GLOW_HIGH = new THREE.Color(0x40d8ff);
const KEY_GLOW_SCRATCH = new THREE.Color();

export class TabletopSceneView {
  constructor(world, invalidate = () => {}, {onMidiState = null} = {}) {
    this.world = world;
    this.invalidate = invalidate;
    this.onMidiState = typeof onMidiState === 'function' ? onMidiState : null;
    this.loader = new GLTFLoader();
    this.models = new Map();
    this.group = new THREE.Group();
    this.world.add(this.group);
    this.revision = -1;
    this.task = null;
    this.keyMaterials = new Map();
    this.lastKeySignature = '';
    this.midiSynth = new MidiPianoSynth({enabled: true});
    this.lastMidiVisible = false;
  }

  unlockAudio() {
    this.midiSynth.unlock();
  }

  setMidiAudioEnabled(enabled) {
    this.midiSynth.setEnabled(enabled);
  }

  isMidiAudioEnabled() {
    return this.midiSynth.enabled;
  }

  _clearMidiState() {
    this.midiSynth.reset();
    if (this.lastMidiVisible && this.onMidiState) {
      this.lastMidiVisible = false;
      this.onMidiState({active: false, labels: []});
    }
  }

  update(payload, visible = true) {
    this.group.visible = Boolean(visible);
    if (!payload || !Array.isArray(payload.parts)) {
      if (this.group.children.length) {
        this.group.clear();
        this.keyMaterials.clear();
        this.invalidate();
      }
      this.revision = -1;
      this.task = null;
      this.lastKeySignature = '';
      this._clearMidiState();
      return;
    }
    if (this.revision !== payload.mesh_revision || this.task !== payload.task
        || this.group.children.length !== payload.parts.length) {
      this.revision = payload.mesh_revision;
      this.task = payload.task;
      this.group.clear();
      this.keyMaterials.clear();
      this.lastKeySignature = '';
      this.midiSynth.reset();
      for (const part of payload.parts) {
        this.group.add(this.loadPart(part));
      }
      this.invalidate();
    }
    for (const [index, part] of payload.parts.entries()) {
      const node = this.group.children[index];
      if (!node || !Array.isArray(part.pose) || part.pose.length < 7) continue;
      node.position.fromArray(part.pose);
      node.quaternion.fromArray(part.pose, 3);
    }

    if (visible && payload.task === 'midi' && payload.midi_keys && typeof payload.midi_keys === 'object') {
      this._updateMidiKeys(payload.midi_keys);
    } else {
      this._clearMidiState();
    }
  }

  _updateMidiKeys(midiKeys) {
    const entries = Object.entries(midiKeys);
    const sig = entries.map(([k, v]) => `${k}:${v}`).join('|');
    if (sig !== this.lastKeySignature) {
      this.lastKeySignature = sig;
      for (const [keyId, mats] of this.keyMaterials.entries()) {
        const depth = Number(midiKeys[keyId] || 0);
        const active = Number.isFinite(depth) && depth > 0.05;
        if (active) {
          const t = Math.min(1, Math.max(0, (depth - 0.05) / 0.85));
          KEY_GLOW_SCRATCH.lerpColors(KEY_GLOW_LOW, KEY_GLOW_HIGH, t);
        }
        for (const {mat, baseEmissive} of mats) {
          if (active) {
            mat.emissive.copy(KEY_GLOW_SCRATCH);
          } else {
            mat.emissive.copy(baseEmissive);
          }
        }
      }
      this.invalidate();
    }
    const {activeKeys} = this.midiSynth.update(midiKeys);
    this.lastMidiVisible = true;
    if (this.onMidiState) {
      this.onMidiState({active: true, labels: activeKeys.map(midiKeyDisplayLabel)});
    }
  }

  loadPart(part) {
    const node = new THREE.Group();
    const basis = new THREE.Group();
    // 官方 .glb 为 glTF Y-up，SuperDex 物理世界为 Z-up；绕 X 轴旋转 +90° 对齐。
    basis.rotation.x = Math.PI / 2;
    const [x, y, z] = part.scale;
    basis.scale.set(x, z, y);
    node.add(basis);
    if (!this.models.has(part.model)) {
      const path = part.model.split('/').map(encodeURIComponent).join('/');
      this.models.set(part.model, this.loader.loadAsync(`/api/v1/grasp-model/${path}`));
    }
    this.models.get(part.model).then(({scene}) => {
      const clone = scene.clone(true);
      if (part.key) {
        const mats = [];
        clone.traverse((child) => {
          if (child.isMesh && child.material) {
            child.material = child.material.clone();
            mats.push({
              mat: child.material,
              baseEmissive: child.material.emissive ? child.material.emissive.clone() : new THREE.Color(0x000000),
            });
          }
        });
        if (mats.length) {
          this.keyMaterials.set(part.key, mats);
        }
      }
      basis.add(clone);
      if (node.parent === this.group) {
        this.invalidate();
      }
    }).catch(() => {
      this.models.delete(part.model);
    });
    return node;
  }
}
