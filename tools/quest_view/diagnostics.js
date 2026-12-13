import * as THREE from 'three';
import {ForceReadout} from './force-readout.mjs';
import {getLang, t, translateBackendText} from './i18n.mjs';

// 顺序与右手 joint_space.json 的独立关节和 G4 电机 ID 一致（并列支持 12-DOF 与 16-DOF）。
const FINGER_AXES_12 = {
  en: [
    ['Thumb', [[1, 'CMC Flex'], [2, 'CMC Abd'], [3, 'MCP'], [4, 'IP']]],
    ['Index', [[5, 'MCP Flex'], [6, 'PIP / DIP']]],
    ['Middle', [[7, 'MCP Flex'], [8, 'PIP / DIP']]],
    ['Ring', [[9, 'MCP Flex'], [10, 'PIP / DIP']]],
    ['Pinky', [[11, 'MCP Flex'], [12, 'PIP / DIP']]],
  ],
  zh: [
    ['拇指', [[1, '腕掌屈伸'], [2, '腕掌外展'], [3, '掌指关节'], [4, '指间关节']]],
    ['食指', [[5, '掌指屈伸'], [6, '近端 / 远端指间联动']]],
    ['中指', [[7, '掌指屈伸'], [8, '近端 / 远端指间联动']]],
    ['无名指', [[9, '掌指屈伸'], [10, '近端 / 远端指间联动']]],
    ['小指', [[11, '掌指屈伸'], [12, '近端 / 远端指间联动']]],
  ],
};
const FINGER_AXES_16 = {
  en: [
    ['Thumb', [[1, 'CMC Flex'], [2, 'CMC Abd'], [3, 'MCP'], [4, 'IP']]],
    ['Index', [[5, 'MCP Flex'], [6, 'PIP/DIP'], [13, 'Abd']]],
    ['Middle', [[7, 'MCP Flex'], [8, 'PIP/DIP'], [14, 'Abd']]],
    ['Ring', [[9, 'MCP Flex'], [10, 'PIP/DIP'], [15, 'Abd']]],
    ['Pinky', [[11, 'MCP Flex'], [12, 'PIP/DIP'], [16, 'Abd']]],
  ],
  zh: [
    ['拇指', [[1, '腕掌屈伸'], [2, '腕掌外展'], [3, '掌指'], [4, '指间']]],
    ['食指', [[5, '掌指屈伸'], [6, '指间联动'], [13, '侧摆']]],
    ['中指', [[7, '掌指屈伸'], [8, '指间联动'], [14, '侧摆']]],
    ['无名指', [[9, '掌指屈伸'], [10, '指间联动'], [15, '侧摆']]],
    ['小指', [[11, '掌指屈伸'], [12, '指间联动'], [16, '侧摆']]],
  ],
};
const GHOST_ORIENTATION = new THREE.Quaternion().setFromRotationMatrix(
  new THREE.Matrix4().set(0,1,0,0, 1,0,0,0, 0,0,-1,0, 0,0,0,1)
);
const COOL = new THREE.Color('#1e9abc');
const HOT = new THREE.Color('#ff6342');
const FONT = 'system-ui, "Noto Sans CJK SC", sans-serif';
// 仅用于显示换算（不改动底层控制逻辑）：Encos G4 MIT 寄存器沿用 ±20 协议标度，
// 微型手指电机实测 ~0.20 A/单位（Kt ≈ 50 mN·m/A），1 MIT 单位 ≈ 0.01 N·m = 10 mN·m。
const NOMINAL_TO_MNM = 10;
const LOAD_BAR_MAX_NM = 10;

function card(width, height, x, y) {
  const canvas = document.createElement('canvas');
  canvas.width = 640;
  canvas.height = Math.round(640 * height / width);
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(width, height),
    new THREE.MeshBasicMaterial({map: texture, transparent:true, depthTest:false, depthWrite:false}));
  mesh.position.set(x, y, 0);
  mesh.renderOrder = 8;
  return {canvas, texture, mesh, ctx:canvas.getContext('2d')};
}

function text(ctx, value, x, y, size = 30, color = '#e6f3f7', weight = '500', maxWidth = undefined) {
  ctx.fillStyle = color;
  ctx.font = `${weight} ${size}px ${FONT}`;
  if (maxWidth !== undefined) ctx.fillText(value, x, y, maxWidth);
  else ctx.fillText(value, x, y);
}

function background({canvas, ctx}, title, subtitle) {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.beginPath();
  ctx.roundRect(6, 6, canvas.width-12, canvas.height-12, 23);
  ctx.fillStyle = 'rgba(8, 19, 32, .92)';
  ctx.fill();
  ctx.strokeStyle = '#41617a';
  ctx.lineWidth = 2;
  ctx.stroke();
  text(ctx, title, 28, 56, 36, '#f4fbff', '700');
  text(ctx, subtitle, 28, 94, 24, '#9fbcd1', '500', canvas.width - 56);
}

function motorReadout(cardObj, frame, {axis, loaded, available}) {
  const lang = getLang();
  const isEn = lang === 'en';
  const valX = isEn ? 236 : 163;
  const valMaxW = cardObj.canvas.width - valX - 24;
  const labelSize = isEn ? 24 : 26;
  const valSize = isEn ? 24 : 26;

  const fb = frame.motor_feedback;
  const tracking = translateBackendText(frame.wrist_detail ?? '等待腕部定位', lang);
  const timing = (frame.time_monotonic_s * 1e9 - frame.motor_received_ns) / 1e6;
  const mode = !fb
    ? t('hud.mode_waiting', null, lang)
    : fb.active
      ? t('hud.mode_active', null, lang)
      : fb.requested
        ? t('hud.mode_requested', null, lang)
        : t('hud.mode_preview', null, lang);
  background(cardObj, 'MotorHand', mode);
  text(cardObj.ctx, t('hud.right_wrist', null, lang), 29, 145, labelSize, '#95b5cc', '700');
  text(cardObj.ctx, tracking, valX, 145, valSize, '#e6f3f7', '500', valMaxW);
  if (frame.scene_kind === 'local_grasp') {
    text(cardObj.ctx, t('hud.contact', null, lang), 29, 197, labelSize, '#95b5cc', '700');
    text(
      cardObj.ctx,
      t(frame.hand_cube_contacts?.grasp_object?.length ? 'hud.contact_hit' : 'hud.contact_free', null, lang),
      valX, 197, valSize, '#e6f3f7', '500', valMaxW,
    );
  } else {
    text(cardObj.ctx, t('hud.left_hand', null, lang), 29, 197, labelSize, '#95b5cc', '700');
    const left = frame.left_hand_tracking?.kind;
    text(
      cardObj.ctx,
      t(left === 'hand' ? 'hud.left_optical' : left === 'controller' ? 'hud.left_ctrl' : 'hud.left_waiting', null, lang),
      valX, 197, valSize, '#e6f3f7', '500', valMaxW,
    );
  }
  text(cardObj.ctx, t('hud.glove_input', null, lang), 29, 249, labelSize, '#95b5cc', '700');
  text(cardObj.ctx, frame.motor_received_ns && Number.isFinite(timing) ? `${Math.max(0, timing).toFixed(0)} ms` : '—', valX, 249, valSize);
  const nominal = fb?.nominal_nm ?? [];
  text(cardObj.ctx, t('hud.loaded_axes', null, lang), 29, 301, labelSize, '#95b5cc', '700');
  const loadLabel = loaded.length ? loaded.map(i => i+1).join(' / ')
    : !available ? t('hud.waiting_contact', null, lang) : axis === null ? t('hud.none', null, lang) : t('hud.light_touch', null, lang);
  text(cardObj.ctx, loadLabel, valX, 301, valSize, '#e6f3f7', '500', valMaxW);
  const torque = nominal[axis];
  const current = fb?.current_a?.[axis];
  text(cardObj.ctx, t('hud.nominal_torque', null, lang), 29, 353, labelSize, '#95b5cc', '700');
  const torqueMnm = Number.isFinite(torque) ? torque * NOMINAL_TO_MNM : torque;
  const torqueText = axis === null ? (available ? '0.0 mN·m' : '—')
    : `J${axis+1}  ·  ${Math.abs(torqueMnm) < .05 ? torqueMnm.toPrecision(2) : torqueMnm.toFixed(1)} mN·m`;
  text(cardObj.ctx, torqueText, valX, 353, valSize, '#e6f3f7', '500', valMaxW);
  text(cardObj.ctx, t('hud.axis_current', null, lang), 29, 405, labelSize, '#95b5cc', '700');
  text(cardObj.ctx, Number.isFinite(current) ? `${current.toFixed(3)} A` : '—', valX, 405, valSize);
  cardObj.texture.needsUpdate = true;
}

function jointLoads(cardObj, frame, readout) {
  const lang = getLang();
  const isEn = lang === 'en';
  const is16 = frame.dof === 16 || (frame.motor_feedback?.nominal_nm?.length ?? 0) === 16;
  const fingerAxes = (is16 ? FINGER_AXES_16 : FINGER_AXES_12)[lang] || FINGER_AXES_16.en;
  background(
    cardObj,
    t('hud.loads_title', null, lang),
    t(is16 ? 'hud.loads_sub_16' : 'hud.loads_sub_12', null, lang),
  );
  const {ctx} = cardObj;
  const nominal = frame.motor_feedback?.nominal_nm ?? [];
  const startX = isEn ? 118 : 108;
  const totalW = isEn ? 500 : 514;
  fingerAxes.forEach(([finger, axes], index) => {
    const y = 130 + index * 66;
    const width = totalW / axes.length;
    if (index) {
      ctx.fillStyle = '#355066';
      ctx.fillRect(26, y - 26, 588, 1);
    }
    text(ctx, finger, 27, y + 12, isEn ? 22 : 24, '#dcecf4', '700', startX - 34);
    axes.forEach(([id, name], column) => {
      const x = startX + column * width;
      const value = nominal[id - 1];
      const loaded = readout.loaded.includes(id - 1);
      text(ctx, `J${id}`, x, y, 24, loaded ? '#ffc38d' : '#a7cbe0', '700');
      const barX = x + 48;
      const barW = Math.min(70, Math.max(46, width - 58));
      const ratio = Number.isFinite(value) ? Math.min(Math.abs(value) / LOAD_BAR_MAX_NM, 1) : 0;
      ctx.fillStyle = '#284056';
      ctx.fillRect(barX, y - 17, barW, 14);
      if (ratio > 0) {
        ctx.fillStyle = loaded ? '#ff9259' : '#67bdd9';
        ctx.fillRect(barX, y - 17, barW * ratio, 14);
      }
      text(ctx, name, x, y + 27, isEn ? 20 : 23, '#a4bfd1', '500', width - 8);
    });
  });
  cardObj.texture.needsUpdate = true;
}

export class ForceDiagnostics {
  constructor(scene, links, {localGrasp = false} = {}) {
    this.readout = new ForceReadout();
    this.anchor = new THREE.Group();
    this.anchor.visible = false;
    scene.add(this.anchor);
    this.leftCard = card(.288, .210, -.263, .010);
    this.rightCard = card(.288, .210, .263, .010);
    this.anchor.add(this.leftCard.mesh, this.rightCard.mesh);
    this.ghost = new THREE.Group();
    this.ghost.quaternion.copy(GHOST_ORIENTATION);
    this.ghost.position.y = localGrasp ? -.073 : -.067;
    this.ghost.scale.setScalar(localGrasp ? .95 : 1.12);
    this.anchor.add(this.ghost);
    this.parts = new Map();

    for (const [name, link] of links) {
      const mesh = link.clone(true);
      const material = new THREE.MeshBasicMaterial({
        color: COOL, transparent:true, opacity:.24, depthWrite:false, side:THREE.DoubleSide,
      });
      mesh.traverse(child => { if (child.isMesh) child.material = material; });
      this.ghost.add(mesh);
      const arrow = new THREE.ArrowHelper(new THREE.Vector3(0,1,0), new THREE.Vector3(), .028, '#ffb974');
      arrow.visible = false;
      this.ghost.add(arrow);
      this.parts.set(name, {mesh, material, arrow});
    }
    this.inverse = new THREE.Quaternion();
    this.wrist = new THREE.Vector3();
    this.vector = new THREE.Vector3();
  }

  place(viewer, desktopAspect = null) {
    const {position, orientation} = viewer.transform;
    this.anchor.quaternion.set(orientation.x, orientation.y, orientation.z, orientation.w);
    const desktop = desktopAspect !== null;
    this.anchor.scale.setScalar(desktop ? Math.min(1, desktopAspect * .62) : 1);
    this.anchor.position.set(0, desktop ? .141 : .188, desktop ? -.46 : -.60).applyQuaternion(this.anchor.quaternion);
    this.anchor.position.x += position.x;
    this.anchor.position.y += position.y;
    this.anchor.position.z += position.z;
  }

  update(frame, fullScale) {
    const base = frame.right_hand?.base_link;
    if (!base) return;
    this.wrist.fromArray(base);
    this.inverse.fromArray(base, 3).invert();
    for (const [name, {mesh, material, arrow}] of this.parts) {
      const pose = frame.right_hand[name];
      if (!pose) continue;
      mesh.position.fromArray(pose).sub(this.wrist).applyQuaternion(this.inverse);
      mesh.quaternion.fromArray(pose, 3).premultiply(this.inverse);
      const force = frame.right_contact_force_n?.[name] ?? [0,0,0];
      this.vector.fromArray(force).applyQuaternion(this.inverse);
      const magnitude = this.vector.length();
      const intensity = Math.min(magnitude / fullScale, 1);
      material.color.copy(COOL).lerp(HOT, Math.sqrt(intensity));
      material.opacity = .24 + .63 * Math.sqrt(intensity);
      arrow.visible = magnitude > .05;
      if (arrow.visible) {
        arrow.position.copy(mesh.position);
        arrow.setDirection(this.vector.normalize());
        arrow.setLength(.008 + .031 * Math.sqrt(intensity), .006, .004);
      }
    }
    const readout = this.readout.update(frame.motor_feedback?.nominal_nm ?? [],
      frame.scene_revision, frame.grasp_object?.contact_revision);
    jointLoads(this.rightCard, frame, readout);
    motorReadout(this.leftCard, frame, readout);
  }
}


export class LeftHandView {
  constructor(world) {
    this.group = new THREE.Group();
    world.add(this.group);
    const material = new THREE.MeshStandardMaterial({color:'#826ec4', roughness:.62});
    const outline = new THREE.MeshBasicMaterial({color:'#d9b8ff', transparent:true, opacity:.38});
    const joint = new THREE.SphereGeometry(1, 12, 8);
    const bone = new THREE.CylinderGeometry(1, 1, 1, 10);
    const add = (shape, appearance) => {
      const mesh = new THREE.Mesh(shape, appearance);
      this.group.add(mesh);
      return mesh;
    };
    this.joints = Array.from({length:16}, () => add(joint, material));
    this.bones = Array.from({length:15}, () => add(bone, material));
    this.probes = Array.from({length:6}, () => add(joint, outline));
    this.direction = new THREE.Vector3();
    this.from = new THREE.Vector3();
    this.to = new THREE.Vector3();
    this.axis = new THREE.Vector3(0,1,0);
  }

  update(tracking, colliders) {
    this.group.visible = Boolean(tracking);
    if (!tracking) return;
    const points = tracking.points;
    this.joints.forEach((joint, i) => {
      joint.visible = i < points.length;
      if (joint.visible) {
        joint.position.fromArray(points[i]);
        joint.scale.setScalar(i === 0 ? (tracking.kind === 'hand' ? .012 : .016) : .006);
      }
    });
    this.bones.forEach((bone, i) => {
      bone.visible = tracking.kind === 'hand';
      if (!bone.visible) return;
      this.from.fromArray(points[i % 3 === 0 ? 0 : i]);
      this.to.fromArray(points[i+1]);
      this.direction.subVectors(this.to, this.from);
      const length = this.direction.length();
      bone.position.copy(this.from).lerp(this.to, .5);
      bone.quaternion.setFromUnitVectors(this.axis, this.direction.normalize());
      bone.scale.set(i % 3 === 0 ? .008 : .005, length, i % 3 === 0 ? .008 : .005);
    });
    this.probes.forEach((marker, i) => {
      const contact = colliders?.[i];
      marker.visible = Boolean(contact);
      if (contact) marker.position.fromArray(contact);
      marker.scale.setScalar(i === 5 ? .020 : .008);
    });
  }
}
