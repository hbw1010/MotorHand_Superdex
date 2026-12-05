import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {ForceDiagnostics, LeftHandView} from './diagnostics.js';
import {CalibrationGuide} from './calibration-guide.js';
import {LocalGraspView} from './local-grasp.js';
import {TabletopSceneView} from './tabletop-scene.js';
import {setHeadsetBrowserMode} from './vr-connect.js';
import {initLangToggle, onLangChange, t} from './i18n.mjs';
import './web-control.js';

initLangToggle();

const button = document.querySelector('#start');
const status = document.querySelector('#status');
const sourceSelect = document.querySelector('#source');
const preview = document.querySelector('#preview');
const forceScale = document.querySelector('#force-scale');
const showDiagnostics = document.querySelector('#show-diagnostics');
const scaleValue = document.querySelector('#scale-value');
const previewColor = new THREE.Color('#182331');
const scene = new THREE.Scene();
const world = new THREE.Group();
scene.add(world);
const camera = new THREE.PerspectiveCamera(60, 1, .01, 20);
const groups = {right_hand: new Map(), puzzle_cube: new Map(), objects: new Map()};
const xrBasis = new THREE.Matrix4().set(0,-1,0,0, 0,0,1,0, -1,0,0,0, 0,0,0,1);
let renderer, session, space, latest, align = false, sending = false, seq = 0, lastSend = 0;
let previewPlaced = false;
let overlayPlaced = false;
let lastRightCtrlPose = null, overlayLocalWarningKey = '';
let mode = 'controller';
let diagnostics, calibrationGuide, leftView, graspView, tabletopView, controls, shown, lastPoll = 0, polling = false;
let leftXPrev = false, leftYPrev = false, lastCalActionMs = 0;
let headingState = null;
let statusState = {key: 'wrist.loading_model', vars: null, raw: null};
let midiState = {active: false, labels: []};
const _tmpPos = new THREE.Vector3();
const _tmpQuat = new THREE.Quaternion();
let feedbackExpiresAt = Infinity;
let desktopDirty = true;
function invalidateDesktop() {
  desktopDirty = true;
}
showDiagnostics.addEventListener('change', invalidateDesktop);
const wristJoint = 'wrist';
const leftJointNames = [wristJoint, 'thumb-metacarpal', 'thumb-phalanx-distal', 'thumb-tip'];
for (const finger of ['index', 'middle', 'ring', 'pinky']) {
  leftJointNames.push(`${finger}-finger-phalanx-proximal`, `${finger}-finger-phalanx-distal`, `${finger}-finger-tip`);
}

function renderHeading() {
  if (!headingState) return;
  const h1 = document.querySelector('h1');
  if (!h1) return;
  h1.textContent = t(headingState.key, {model: headingState.model});
}

function setStatusKey(key, vars = null) {
  statusState = {key, vars, raw: null};
  if (status) status.textContent = t(key, vars);
}

function setStatusRaw(text) {
  statusState = {key: null, vars: null, raw: String(text)};
  if (status) status.textContent = statusState.raw;
}

function renderMidiUI() {
  const midiToggle = document.querySelector('#midi-audio-toggle');
  const midiNotesEl = document.querySelector('#midi-notes-display');
  if (midiToggle && tabletopView) {
    const enabled = tabletopView.isMidiAudioEnabled();
    midiToggle.setAttribute('aria-pressed', String(enabled));
    midiToggle.textContent = t(enabled ? 'wrist.midi_on' : 'wrist.midi_off');
  }
  if (midiNotesEl) {
    const labels = midiState.labels || [];
    midiNotesEl.textContent = labels.length
      ? t('wrist.midi_playing', {notes: labels.join(' · ')})
      : t('wrist.midi_idle');
    midiNotesEl.classList.toggle('playing', labels.length > 0);
  }
}

onLangChange(() => {
  renderHeading();
  if (statusState.key) status.textContent = t(statusState.key, statusState.vars);
  renderMidiUI();
  shown = null;
  invalidateDesktop();
});

forceScale.addEventListener('input', () => {
  scaleValue.textContent = `${forceScale.value} N`;
  shown = null;
  invalidateDesktop();
});

function isController(s, handedness) {
  return s.handedness === handedness && s.targetRayMode === 'tracked-pointer' && s.gripSpace && !s.hand &&
    !s.profiles.some(profile => profile.includes('hand-select') || profile.startsWith('generic-hand'));
}

function leftInput(frame, ref, sources) {
  const left = sources.find(source => source.handedness === 'left' && source.hand);
  if (left) {
    const points = [];
    for (const joint of leftJointNames) {
      const space = left.hand.get(joint);
      const pose = space && frame.getJointPose(space, ref);
      if (!pose || pose.emulatedPosition) return null;
      const p = pose.transform.position;
      points.push([p.x, p.y, p.z]);
    }
    return {kind:'hand', points};
  }
  const controller = sources.find(source => isController(source, 'left'));
  const pose = controller && frame.getPose(controller.gripSpace, ref);
  if (!pose || pose.emulatedPosition) return null;
  const p = pose.transform.position;
  return {kind:'controller', points:[[p.x, p.y, p.z]]};
}

function applyPose(node, pose) {
  node.position.fromArray(pose);
  node.quaternion.fromArray(pose, 3);
}

function placePreview(viewer) {
  const heading = new THREE.Quaternion();
  const p = viewer.transform.position;
  const q = viewer.transform.orientation;
  const forward = new THREE.Vector3(0, 0, -1).applyQuaternion(heading.set(q.x,q.y,q.z,q.w));
  const yaw = Math.atan2(-forward.x, -forward.z);
  heading.setFromAxisAngle(new THREE.Vector3(0,1,0), yaw);
  world.position.set(0, -.14, -.40).applyQuaternion(heading).add(new THREE.Vector3(p.x,p.y,p.z));
  world.quaternion.copy(heading).multiply(new THREE.Quaternion().setFromRotationMatrix(xrBasis));
}

function pauseWrist() {
  fetch('/api/v1/wrist', {method:'POST', headers:{'Content-Type':'application/json'},
    body:JSON.stringify({space, seq:++seq, pose:null, paused:true}), keepalive:true})
    .catch(() => {}); // 后端按最后一次真实位姿的时间卸力。
}

function postOffsetAction(action, extra = {}) {
  const now = performance.now();
  if (now - lastCalActionMs < 350) return;
  lastCalActionMs = now;
  overlayLocalWarningKey = '';
  fetch('/api/v1/control', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({action, ...extra}),
    signal: AbortSignal.timeout(1000),
  }).then(async response => {
    if (!response.ok) {
      if (action === 'confirm_overlay_cal') overlayLocalWarningKey = 'cal.warn_confirm_failed';
      return;
    }
    const cal = await response.json();
    if (latest && cal && typeof cal === 'object') {
      latest = {...latest, wrist_offset: cal};
      shown = null;
      invalidateDesktop();
    }
  }).catch(() => {});
}

function confirmOverlayOverlap() {
  if (!lastRightCtrlPose) {
    overlayLocalWarningKey = 'cal.warn_no_right_ctrl';
    return;
  }
  const baseNode = groups.right_hand.get('base_link');
  let handPose;
  if (baseNode) {
    world.updateMatrixWorld(true);
    baseNode.getWorldPosition(_tmpPos);
    baseNode.getWorldQuaternion(_tmpQuat);
    handPose = [_tmpPos.x, _tmpPos.y, _tmpPos.z, _tmpQuat.x, _tmpQuat.y, _tmpQuat.z, _tmpQuat.w];
  } else {
    handPose = [world.position.x, world.position.y, world.position.z,
      world.quaternion.x, world.quaternion.y, world.quaternion.z, world.quaternion.w];
  }
  postOffsetAction('confirm_overlay_cal', {
    space, ctrl_pose: lastRightCtrlPose, hand_pose: handPose, auto_save: true,
  });
}

function pollLeftCalibrationButtons(sources) {
  const left = sources.find(s => isController(s, 'left'));
  const buttons = left?.gamepad?.buttons;
  const xDown = Boolean(buttons?.[4]?.pressed);
  const yDown = Boolean(buttons?.[5]?.pressed);
  const overlayActive = Boolean(latest?.wrist_offset?.overlay_active);
  if (xDown && !leftXPrev && overlayActive) {
    confirmOverlayOverlap();
  }
  if (yDown && !leftYPrev) {
    if (overlayActive) postOffsetAction('cancel_overlay_cal');
    else postOffsetAction('toggle_feedback');
  }
  leftXPrev = xDown;
  leftYPrev = yDown;
}

function sendWrist(tNow, frame, ref) {
  if (!sending && tNow - lastSend >= 16 && session.visibilityState !== 'hidden') {
    const sources = Array.from(session.inputSources);
    pollLeftCalibrationButtons(sources);
    let tracked, sourceStatus;
    if (mode === 'controller') {
      const controller = sources.find(source => isController(source, 'right'));
      if (controller) tracked = frame.getPose(controller.gripSpace, ref);
      else if (sources.some(source => source.handedness === 'right' && source.hand)) sourceStatus = 'right_hand_only';
      else if (sources.some(source => source.handedness === 'right')) sourceStatus = 'no_controller_grip';
      else sourceStatus = 'no_right_controller';
    } else {
      const wrist = sources.find(s => s.handedness === 'right' && s.hand)?.hand.get('wrist');
      if (wrist) tracked = frame.getJointPose(wrist, ref);
      else sourceStatus = 'no_right_hand';
    }
    let pose = null;
    if (!sourceStatus) sourceStatus = tracked?.emulatedPosition ? 'emulated_position' : 'pose_unavailable';
    if (tracked && !tracked.emulatedPosition) {
      const {position:p, orientation:q} = tracked.transform;
      pose = [p.x,p.y,p.z,q.x,q.y,q.z,q.w];
      sourceStatus = 'tracked';
      overlayLocalWarningKey = '';
    }
    lastRightCtrlPose = pose;
    const left = leftInput(frame, ref, sources);
    const requestAlign = align && pose !== null;
    const spaceSent = space;
    const sessionSent = session;
    sending = true; lastSend = tNow;
    fetch('/api/v1/wrist', {method:'POST', headers:{'Content-Type':'application/json'},
      body:JSON.stringify({space, seq:++seq, pose, left, source_status:sourceStatus, align:requestAlign}), signal:AbortSignal.timeout(100)})
      .then(response => {
        if (response.ok && requestAlign && session === sessionSent && space === spaceSent) align = false;
      })
      .catch(() => {}).finally(() => { if (session === sessionSent) sending = false; });
  }
}

function pollScene(tNow, interval) {
  if (polling || tNow - lastPoll < interval) return;
  polling = true;
  lastPoll = tNow;
  const sessionSent = session;
  const after = graspView && !session ? latest?.frame : undefined;
  const path = after === undefined ? '/api/v1/scene' : `/api/v1/scene?after=${after}`;
  fetch(path, {signal:AbortSignal.timeout(session ? 150 : 700)})
    .then(async response => {
      if (response.status !== 200) return;
      const receivedAt = performance.now();
      const frame = await response.json();
      if (session === sessionSent && frame?.version === 1) {
        if (latest && frame.frame === latest.frame && frame.time_monotonic_s === latest.time_monotonic_s) return;
        const sameRev = Boolean(
          latest &&
          latest.scene_revision === frame.scene_revision &&
          latest.grasp_object?.contact_revision === frame.grasp_object?.contact_revision
        );
        if (frame.motor_feedback) {
          const remaining = frame.motor_feedback.remaining_ms;
          feedbackExpiresAt = receivedAt + (Number.isFinite(remaining) ? remaining : 100);
        } else if (sameRev && latest.motor_feedback && receivedAt < feedbackExpiresAt) {
          frame.motor_feedback = latest.motor_feedback;
        } else {
          feedbackExpiresAt = Infinity;
        }
        latest = frame;
      }
    })
    .catch(() => {}).finally(() => { polling = false; });
}

function applyFrame() {
  if (latest?.motor_feedback && performance.now() >= feedbackExpiresAt) {
    latest = {...latest, motor_feedback: null};
    feedbackExpiresAt = Infinity;
  }
  if (!latest || shown === latest) return;
  const overlayActive = Boolean(latest.wrist_offset?.overlay_active);
  for (const [group, nodes] of Object.entries(groups)) {
    for (const [name, node] of nodes) {
      const pose = latest[group]?.[name];
      if (pose) applyPose(node, pose);
      if (group === 'objects' || group === 'puzzle_cube') node.visible = !overlayActive;
    }
  }
  diagnostics.update(latest, Number(forceScale.value));
  const localWarn = overlayLocalWarningKey ? t(overlayLocalWarningKey) : '';
  calibrationGuide?.update(latest, Boolean(session), Boolean(lastRightCtrlPose), localWarn);
  leftView?.update(overlayActive ? null : latest.left_hand_tracking, overlayActive ? [] : latest.left_contact_probes);
  if (graspView && latest.grasp_object) {
    graspView.update(latest.grasp_object);
    groups.objects.get('table').visible = latest.grasp_object.layout === 'desk';
  }
  if (tabletopView) {
    tabletopView.update(latest.tabletop_scene, !overlayActive);
  }
  shown = latest;
  world.visible = true;
  invalidateDesktop();
}

function draw(tNow, frame) {
  if (!frame || !session) return;
  const ref = renderer.xr.getReferenceSpace();
  if (!ref) return;
  sendWrist(tNow, frame, ref);
  pollScene(tNow, 25);
  const viewer = frame.getViewerPose(ref);
  if (!viewer) return;
  if (!previewPlaced) { placePreview(viewer); previewPlaced = true; }
  applyFrame();
  const overlayActive = Boolean(latest?.wrist_offset?.overlay_active);
  if (overlayActive) {
    if (!overlayPlaced) { placePreview(viewer); overlayPlaced = true; }
  } else {
    overlayPlaced = false;
    if (latest?.registration?.space === space) applyPose(world, latest.registration.xr_from_world);
  }
  diagnostics.anchor.visible = Boolean(latest && showDiagnostics.checked && !overlayActive);
  if (diagnostics.anchor.visible) diagnostics.place(viewer);
  calibrationGuide?.place(viewer);
  renderer.render(scene, camera);
}

function drawDesktop(tNow) {
  if (session) return;
  pollScene(tNow, graspView ? 0 : 50);
  applyFrame();
  controls.update();
  if (!desktopDirty) return;
  desktopDirty = false;
  const desktopViewer = {transform:{position:camera.position, orientation:camera.quaternion}};
  diagnostics.anchor.visible = Boolean(latest && showDiagnostics.checked);
  if (diagnostics.anchor.visible) diagnostics.place(desktopViewer, camera.aspect);
  calibrationGuide?.place(desktopViewer, camera.aspect);
  renderer.render(scene, camera);
}

function startDesktop() {
  invalidateDesktop();
  scene.background = previewColor;
  world.position.set(0, -.045, .08);
  world.quaternion.setFromRotationMatrix(xrBasis);
  controls.enabled = true;
  renderer.setAnimationLoop(drawDesktop);
}

async function enter() {
  button.disabled = true;
  try {
    mode = sourceSelect.value;
    sourceSelect.disabled = true;
    setStatusKey('wrist.status_entering_xr');
    session = await navigator.xr.requestSession('immersive-ar', mode === 'hand'
      ? {requiredFeatures:['hand-tracking']}
      : {optionalFeatures:['hand-tracking']});
    controls.enabled = false;
    scene.background = null;
    session.addEventListener('visibilitychange', () => {
      if (session?.visibilityState === 'hidden') pauseWrist();
    });
    session.addEventListener('end', () => {
      pauseWrist();
      renderer.setAnimationLoop(null);
      session = null; latest = null; shown = null; button.disabled = false; sourceSelect.disabled = false;
      setTimeout(startDesktop, 0);
      setStatusKey('wrist.status_xr_exited');
    }, {once:true});
    space = crypto.randomUUID(); seq = 0; lastSend = -Infinity; sending = false; latest = null; shown = null;
    align = false; previewPlaced = false; overlayPlaced = false;
    lastRightCtrlPose = null; overlayLocalWarningKey = ''; world.visible = false;
    leftXPrev = false; leftYPrev = false;
    session.addEventListener('select', e => {
      const overlayActive = Boolean(latest?.wrist_offset?.overlay_active);
      if (overlayActive) {
        if (isController(e.inputSource, 'left')) confirmOverlayOverlap();
        return;
      }
      if (mode === 'controller'
        ? (isController(e.inputSource, 'left') || isController(e.inputSource, 'right'))
        : e.inputSource.handedness === 'left') align = true;
    });
    session.addEventListener('squeeze', e => {
      if (!isController(e.inputSource, 'left')) return;
      if (latest?.wrist_offset?.overlay_active) {
        overlayPlaced = false;
      }
    });
    await renderer.xr.setSession(session);
    renderer.xr.getReferenceSpace().addEventListener('reset', () => {
      space = crypto.randomUUID(); align = false; previewPlaced = false;
    });
    renderer.setAnimationLoop(draw);
    setStatusKey('wrist.status_xr_running');
  } catch (err) {
    if (session) await session.end();
    setStatusRaw(err); button.disabled = false; sourceSelect.disabled = false;
  }
}

async function prepare() {
  renderer = new THREE.WebGLRenderer({alpha:true, antialias:true, powerPreference:'high-performance'});
  renderer.setClearColor(0,0);
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.5));
  preview.append(renderer.domElement);
  const resize = () => {
    if (session) return;
    const width = preview.clientWidth, height = preview.clientHeight;
    if (!width || !height) return;
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    invalidateDesktop();
  };
  new ResizeObserver(resize).observe(preview);
  resize();
  camera.position.set(.24, .17, .40);
  controls = new OrbitControls(camera, renderer.domElement);
  controls.addEventListener('change', invalidateDesktop);
  controls.target.set(0, -.01, -.04);
  controls.minDistance = .22;
  controls.maxDistance = 1.15;
  controls.enableDamping = true;
  controls.update();
  renderer.xr.enabled = true;
  renderer.xr.setReferenceSpaceType('local');
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  const env = new RoomEnvironment();
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(env, .04).texture;
  env.dispose(); pmrem.dispose();
  const [model, initialScene] = await Promise.all([
    new GLTFLoader().loadAsync(`/api/v1/model.glb?v=${Date.now()}`),
    fetch('/api/v1/scene', {signal: AbortSignal.timeout(2500)}).then(r => (r.ok ? r.json() : null)).catch(() => null),
  ]);
  world.add(model.scene);
  model.scene.traverse(node => {
    for (const [group, nodes] of Object.entries(groups)) {
      if (!node.isMesh && node.name.startsWith(group + '__')) nodes.set(node.name.slice(group.length + 2), node);
    }
  });
  const sceneKind = initialScene?.scene_kind;
  const tabletop = sceneKind === 'tabletop' || (groups.objects.has('table') && groups.objects.has('test_box'));
  const palmTest = sceneKind === 'palm_test' || groups.objects.has('palm_ball');
  const localGrasp = sceneKind === 'local_grasp' || (groups.objects.has('table') && !tabletop && !groups.puzzle_cube.size);
  const handLinkCount = groups.right_hand.size;
  const is16Dof = handLinkCount === 81;
  if ((handLinkCount !== 73 && handLinkCount !== 81) || (!tabletop && !palmTest && !localGrasp && groups.puzzle_cube.size !== 16)) {
    throw Error(t('wrist.err_incomplete_links'));
  }
  const modelTag = is16Dof ? '16-DOF' : '12-DOF';
  headingState = {
    key: palmTest ? 'wrist.h1_palm_test' : tabletop ? 'wrist.h1_tabletop' : localGrasp ? 'wrist.h1_local_grasp' : 'wrist.h1_cube',
    model: modelTag,
  };
  renderHeading();
  diagnostics = new ForceDiagnostics(scene, groups.right_hand, {localGrasp});
  if (!localGrasp) {
    calibrationGuide = new CalibrationGuide(scene, world);
    leftView = new LeftHandView(world);
  }
  if (tabletop) {
    camera.position.set(.42, .32, .48);
    controls.target.set(0, .04, -.14);
    controls.update();
    const midiBar = document.querySelector('#midi-audio-bar');
    const midiToggle = document.querySelector('#midi-audio-toggle');
    let lastNotesKey = '';
    tabletopView = new TabletopSceneView(world, invalidateDesktop, {
      onMidiState: ({active, labels}) => {
        if (midiBar) midiBar.hidden = !active;
        const notesKey = `${active}:${labels.join('|')}`;
        if (notesKey !== lastNotesKey) {
          lastNotesKey = notesKey;
          midiState = {active, labels};
          renderMidiUI();
        }
      },
    });
    if (midiToggle) {
      midiToggle.addEventListener('click', () => {
        const next = !tabletopView.isMidiAudioEnabled();
        tabletopView.setMidiAudioEnabled(next);
        renderMidiUI();
      });
    }
    window.addEventListener('pointerdown', () => tabletopView?.unlockAudio(), {passive: true});
  }
  if (localGrasp) {
    button.hidden = sourceSelect.closest('label').hidden = document.querySelector('#xr-hint').hidden = true;
    camera.position.set(.43, .22, .24);
    controls.target.set(.014, .098, .055);
    controls.update();
    graspView = new LocalGraspView(world, camera, renderer.domElement, controls, invalidateDesktop);
  }
  if (initialScene?.version === 1) {
    latest = initialScene;
    applyFrame();
  }
  startDesktop();
  if (localGrasp) {
    setHeadsetBrowserMode(false);
    setStatusKey('wrist.status_local_ready');
    return;
  }
  if (!navigator.xr || !await navigator.xr.isSessionSupported('immersive-ar')) {
    button.hidden = true;
    setHeadsetBrowserMode(false);
    setStatusKey('wrist.status_desktop_preview');
    return;
  }
  setHeadsetBrowserMode(true);
  button.hidden = false;
  setStatusKey(palmTest ? 'wrist.status_palm_ready' : tabletop ? 'wrist.status_tabletop_ready' : 'wrist.status_cube_ready');
  button.disabled = false; button.onclick = () => { tabletopView?.unlockAudio(); return enter(); };
}
prepare().catch(err => { setStatusKey('wrist.status_load_failed', {err: String(err)}); });
