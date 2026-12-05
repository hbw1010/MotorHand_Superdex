import * as THREE from 'three';
import {getLang, t, translateBackendText} from './i18n.mjs';

const FONT = 'system-ui, "Noto Sans CJK SC", sans-serif';
const GREEN = '#3be898';
const CYAN = '#74dded';
const AMBER = '#f7be68';
const RED = '#ff6b57';

function makeHudCard(width, height, canvasW, canvasH) {
  const canvas = document.createElement('canvas');
  canvas.width = canvasW;
  canvas.height = canvasH;
  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  const mesh = new THREE.Mesh(
    new THREE.PlaneGeometry(width, height),
    new THREE.MeshBasicMaterial({map: texture, transparent: true, depthTest: false, depthWrite: false}),
  );
  mesh.renderOrder = 12;
  return {canvas, texture, mesh, ctx: canvas.getContext('2d')};
}

function drawText(ctx, value, x, y, size = 24, color = '#edf6fa', weight = '500', align = 'left', maxWidth = undefined) {
  ctx.fillStyle = color;
  ctx.font = `${weight} ${size}px ${FONT}`;
  ctx.textAlign = align;
  ctx.textBaseline = 'middle';
  if (maxWidth !== undefined) ctx.fillText(value, x, y, maxWidth);
  else ctx.fillText(value, x, y);
}

export class CalibrationGuide {
  constructor(scene, world) {
    this.worldGroup = new THREE.Group();
    this.worldGroup.visible = false;
    world.add(this.worldGroup);

    this.alignRing = new THREE.Mesh(
      new THREE.RingGeometry(0.032, 0.037, 40),
      new THREE.MeshBasicMaterial({color: 0x3be898, transparent: true, opacity: 0.85, side: THREE.DoubleSide, depthWrite: false}),
    );
    this.alignRing.position.set(0.025, 0, 0.032);
    this.fwdArrow = new THREE.ArrowHelper(
      new THREE.Vector3(1, 0, 0), new THREE.Vector3(0.025, 0, 0.032), 0.075, 0x74dded, 0.018, 0.012,
    );
    this.worldGroup.add(this.alignRing, this.fwdArrow);

    this.leverGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
    this.leverLine = new THREE.Line(
      this.leverGeo,
      new THREE.LineBasicMaterial({color: 0xf7be68, transparent: true, opacity: 0.95}),
    );
    this.ctrlDot = new THREE.Mesh(
      new THREE.SphereGeometry(0.009, 14, 10),
      new THREE.MeshBasicMaterial({color: 0xf7be68, transparent: true, opacity: 0.9}),
    );
    this.worldGroup.add(this.leverLine, this.ctrlDot);

    this.hudAnchor = new THREE.Group();
    this.hudAnchor.visible = false;
    scene.add(this.hudAnchor);

    this.overlayCard = makeHudCard(0.50, 0.21, 820, 344);
    this.overlayCard.mesh.position.set(0, 0.175, 0);
    this.overlayCard.mesh.visible = false;

    this.bannerCard = makeHudCard(0.50, 0.068, 820, 112);
    this.bannerCard.mesh.position.set(0, -0.185, 0);
    this.bannerCard.mesh.visible = false;

    this.hudAnchor.add(this.overlayCard.mesh, this.bannerCard.mesh);

    this._basePos = new THREE.Vector3();
    this._baseQuat = new THREE.Quaternion();
    this._vec = new THREE.Vector3();
    this._lastRenderKey = '';
  }

  place(viewer, desktopAspect = null) {
    if (!this.hudAnchor.visible) return;
    const {position, orientation} = viewer.transform;
    this.hudAnchor.quaternion.set(orientation.x, orientation.y, orientation.z, orientation.w);
    const desktop = desktopAspect !== null;
    this.hudAnchor.scale.setScalar(desktop ? Math.min(0.82, desktopAspect * 0.50) : 1.0);
    this.hudAnchor.position.set(0, desktop ? 0.01 : 0.0, desktop ? -0.54 : -0.60)
      .applyQuaternion(this.hudAnchor.quaternion);
    this.hudAnchor.position.x += position.x;
    this.hudAnchor.position.y += position.y;
    this.hudAnchor.position.z += position.z;
  }

  update(frame, inXrSession, ctrlTracked = false, localWarning = '') {
    const cal = frame?.wrist_offset;
    const isFixed = frame?.scene_kind === 'local_grasp' || frame?.scene_kind === 'palm_test';
    if (!cal || isFixed) {
      this.worldGroup.visible = false;
      this.hudAnchor.visible = false;
      return;
    }

    const base = frame.right_hand?.base_link;
    const overlayActive = Boolean(cal.overlay_active);
    const showToast = !overlayActive && Boolean(cal.recent_feedback && cal.message);
    this.worldGroup.visible = Boolean(base && (overlayActive || showToast));

    if (this.worldGroup.visible && base) {
      this._basePos.fromArray(base);
      this._baseQuat.fromArray(base, 3);

      this.alignRing.visible = overlayActive;
      this.fwdArrow.visible = overlayActive;

      const leverVec = cal.offset_m;
      const leverNorm = Array.isArray(leverVec) ? Math.hypot(leverVec[0], leverVec[1], leverVec[2]) : 0;
      const showArrow = !overlayActive && showToast && leverNorm > 0.003;
      this.leverLine.visible = showArrow;
      this.ctrlDot.visible = showArrow;
      if (showArrow) {
        this._vec.fromArray(leverVec).applyQuaternion(this._baseQuat).add(this._basePos);
        const posAttr = this.leverGeo.attributes.position;
        posAttr.setXYZ(0, this._basePos.x, this._basePos.y, this._basePos.z);
        posAttr.setXYZ(1, this._vec.x, this._vec.y, this._vec.z);
        posAttr.needsUpdate = true;
        this.ctrlDot.position.copy(this._vec);
      }
    }

    const needsAlign = !overlayActive && typeof frame.wrist_detail === 'string' && frame.wrist_detail.includes('对齐');
    const showIdleHint = !overlayActive && !needsAlign && !showToast && inXrSession;

    this.overlayCard.mesh.visible = overlayActive;
    this.bannerCard.mesh.visible = !overlayActive && (needsAlign || showToast || showIdleHint);
    this.hudAnchor.visible = this.overlayCard.mesh.visible || this.bannerCard.mesh.visible;
    if (!this.hudAnchor.visible) return;

    const lang = getLang();
    const fb = frame.motor_feedback;
    const fbLabel = t(fb?.active ? 'calhud.fb_on' : fb?.requested ? 'calhud.fb_standby' : 'calhud.fb_off', null, lang);
    const key = overlayActive
      ? `O:${lang}:${ctrlTracked}:${localWarning}:${cal.message}`
      : `B:${lang}:${needsAlign}:${showToast}:${showIdleHint}:${fbLabel}:${cal.calibrated_6dof}:${cal.message}:${JSON.stringify(cal.offset_m)}`;
    if (key === this._lastRenderKey) return;
    this._lastRenderKey = key;

    if (overlayActive) {
      this._drawOverlayCard(ctrlTracked, localWarning || translateBackendText(cal.message, lang), lang);
    } else if (needsAlign) {
      this._drawBanner(
        t('calhud.banner_align', {fb: fbLabel}, lang),
        CYAN, 'rgba(10, 29, 46, 0.92)',
      );
    } else if (showToast) {
      const isOk = cal.message.includes('保存') || cal.message.includes('应用') || cal.message.includes('已开启');
      this._drawBanner(translateBackendText(cal.message, lang), isOk ? GREEN : AMBER, 'rgba(10, 29, 46, 0.94)');
    } else if (showIdleHint) {
      const border = fb?.active ? GREEN : '#c7e2f0';
      this._drawBanner(
        t('calhud.banner_idle', {fb: fbLabel}, lang),
        border, 'rgba(8, 20, 34, 0.84)',
      );
    }
  }

  _drawBanner(label, borderColor, bgColor) {
    const {canvas, ctx, texture} = this.bannerCard;
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.beginPath();
    ctx.roundRect(8, 8, canvas.width - 16, canvas.height - 16, 22);
    ctx.fillStyle = bgColor;
    ctx.fill();
    ctx.strokeStyle = borderColor;
    ctx.lineWidth = 3;
    ctx.stroke();
    drawText(ctx, label, canvas.width / 2, canvas.height / 2, 23, '#f3fbff', '600', 'center', canvas.width - 44);
    texture.needsUpdate = true;
  }

  _drawOverlayCard(ctrlTracked, note, lang) {
    const {canvas, ctx, texture} = this.overlayCard;
    ctx.clearRect(0, 0, canvas.width, canvas.height);

    ctx.beginPath();
    ctx.roundRect(8, 8, canvas.width - 16, canvas.height - 16, 24);
    ctx.fillStyle = 'rgba(8, 20, 34, 0.92)';
    ctx.fill();
    ctx.strokeStyle = ctrlTracked ? GREEN : AMBER;
    ctx.lineWidth = 3.5;
    ctx.stroke();

    drawText(ctx, t('calhud.title', null, lang), 32, 46, 28, '#f4fbff', '700', 'left', canvas.width - 290);
    ctx.beginPath();
    ctx.roundRect(canvas.width - 248, 24, 216, 42, 21);
    ctx.fillStyle = ctrlTracked ? 'rgba(59, 232, 152, 0.22)' : 'rgba(247, 190, 104, 0.22)';
    ctx.fill();
    drawText(
      ctx,
      t(ctrlTracked ? 'calhud.ctrl_tracked' : 'calhud.ctrl_waiting', null, lang),
      canvas.width - 140, 45, 20, ctrlTracked ? GREEN : AMBER, '700', 'center', 200,
    );

    drawText(ctx, t('calhud.step1', null, lang), 34, 106, 22, '#edf7fc', '600', 'left', canvas.width - 68);
    drawText(ctx, t('calhud.step2', null, lang), 34, 146, 22, '#cde3f0', '500', 'left', canvas.width - 68);
    drawText(ctx, t('calhud.step3', null, lang), 34, 186, 22, ctrlTracked ? GREEN : '#cde3f0', '700', 'left', canvas.width - 68);

    if (note) {
      const warn = note.includes('未检测') || note.includes('过大') || note.includes('失败')
        || /failed|no right controller|too large/i.test(note);
      drawText(ctx, note, canvas.width / 2, 232, 19, warn ? RED : '#ffd38a', '600', 'center', canvas.width - 64);
    }

    ctx.beginPath();
    ctx.roundRect(28, 260, canvas.width - 56, 56, 15);
    ctx.fillStyle = ctrlTracked ? 'rgba(59, 232, 152, 0.22)' : 'rgba(32, 56, 75, 0.90)';
    ctx.fill();
    ctx.strokeStyle = ctrlTracked ? GREEN : '#486d88';
    ctx.lineWidth = 2;
    ctx.stroke();
    drawText(
      ctx,
      t('calhud.footer', null, lang),
      canvas.width / 2, 288, 20, '#effcf6', '700', 'center', canvas.width - 80,
    );
    texture.needsUpdate = true;
  }
}
