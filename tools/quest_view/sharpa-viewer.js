import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { RoomEnvironment } from "three/examples/jsm/environments/RoomEnvironment.js";
import {
  activeFingersForSide,
  forceEmissiveHex,
  formatFingerLabels,
  resolveBodyForceIntensity,
} from "./sharpa-force.mjs";
import { getLang, initLangToggle, onLangChange, t, translateDemoStage } from "./i18n.mjs";

initLangToggle();

const container = document.querySelector("#sharpa-preview");
const leftLabelEl = document.querySelector("#sharpa-3d-left-label");
const statusEl = document.querySelector("#sharpa-3d-status");
const resetBtn = document.querySelector("#sharpa-reset-cam");
const padToggleBtn = document.querySelector("#wuji-pad-toggle");

function robotDisplayName(robot) {
  return robot === "wuji" ? "WujiHand2 (20-DOF)" : "Sharpa WaveSE (22-DOF)";
}

function gloveDisplayName(gloveModel) {
  return gloveModel === "16dof" ? "16-DOF" : "12-DOF (VE40)";
}

function buildStageScene(bgHex, envTex, { addStudioLights = false } = {}) {
  const s = new THREE.Scene();
  s.background = new THREE.Color(bgHex);
  s.environment = envTex;

  const grid = new THREE.GridHelper(0.6, 12, 0x2e4a69, 0x1e3045);
  grid.position.y = 0;
  s.add(grid);

  if (addStudioLights) {
    const keyLight = new THREE.DirectionalLight(0xfffaf0, 1.1);
    keyLight.position.set(1.1, 2.0, 1.6);
    s.add(keyLight);

    const rimLight = new THREE.DirectionalLight(0x8fd6f0, 0.45);
    rimLight.position.set(-0.6, 1.2, -1.6);
    s.add(rimLight);
  }

  const centerGroup = new THREE.Group();
  const worldGroup = new THREE.Group();
  worldGroup.rotation.x = -Math.PI / 2;
  centerGroup.add(worldGroup);
  s.add(centerGroup);

  return { scene: s, centerGroup, worldGroup };
}

if (container) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.02;
  container.append(renderer.domElement);

  const pmrem = new THREE.PMREMGenerator(renderer);
  const envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  pmrem.dispose();

  const leftStage = buildStageScene("#182331", envTex, { addStudioLights: false });
  const rightStage = buildStageScene("#162130", envTex, { addStudioLights: true });
  const graspBall = new THREE.Mesh(
    new THREE.SphereGeometry(1, 40, 28),
    new THREE.MeshStandardMaterial({ color: 0xf3a242, roughness: 0.55 }),
  );

  const camera = new THREE.PerspectiveCamera(38, 1, 0.01, 20);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.minDistance = 0.14;
  controls.maxDistance = 1.4;

  const resetCamera = () => {
    camera.position.set(0.24, 0.22, 0.34);
    controls.target.set(0, 0.13, 0);
    controls.update();
  };
  resetCamera();
  if (resetBtn) {
    resetBtn.addEventListener("click", resetCamera);
  }

  const bodyNodes = new Map();
  const bodyMaterials = new Map();
  const wujiSoftPadObjects = [];
  let loadedKey = null;
  let currentGlove = "16dof";
  let currentRobot = "sharpa";
  let lastSceneData = null;
  let loadPhase = "init";
  let showWujiPads = true;
  try {
    const saved = localStorage.getItem("superdex:wuji-show-pads");
    if (saved === "0") showWujiPads = false;
  } catch {
    // ignore storage errors
  }
  let lastSeq = -1;
  let polling = false;
  let needsCentering = false;
  let needsRender = true;
  let sceneRunning = false;
  let viewWidth = 640;
  let viewHeight = 360;

  const markDirty = () => {
    needsRender = true;
  };
  controls.addEventListener("change", markDirty);
  document.addEventListener("visibilitychange", () => {
    if (document.visibilityState === "visible") needsRender = true;
  });
  if (resetBtn) {
    resetBtn.addEventListener("click", markDirty);
  }

  function syncWujiPadUI() {
    const isWuji = currentRobot === "wuji";
    if (padToggleBtn) {
      padToggleBtn.hidden = !isWuji;
      padToggleBtn.setAttribute("aria-pressed", showWujiPads ? "true" : "false");
      padToggleBtn.textContent = t(showWujiPads ? "sharpa.pads_on" : "sharpa.pads_off");
    }
    for (const obj of wujiSoftPadObjects) {
      obj.visible = showWujiPads;
    }
    needsRender = true;
  }
  syncWujiPadUI();
  if (padToggleBtn) {
    padToggleBtn.addEventListener("click", () => {
      showWujiPads = !showWujiPads;
      try {
        localStorage.setItem("superdex:wuji-show-pads", showWujiPads ? "1" : "0");
      } catch {
        // ignore storage errors
      }
      syncWujiPadUI();
    });
  }

  function renderHudLabels(data) {
    const lang = getLang();
    const gloveLabel = gloveDisplayName(currentGlove);
    const robotLabel = robotDisplayName(currentRobot);
    if (!data) {
      if (loadPhase === "loading") {
        if (leftLabelEl) leftLabelEl.textContent = t("sharpa.viewer_left_loading", { glove: gloveLabel }, lang);
        if (statusEl) statusEl.textContent = t("sharpa.viewer_right_loading", { robot: robotLabel }, lang);
      } else if (loadPhase === "ready") {
        if (leftLabelEl) leftLabelEl.textContent = t("sharpa.viewer_left", { glove: gloveLabel, contact: "" }, lang);
        if (statusEl) statusEl.textContent = t("sharpa.viewer_right_ready", { robot: robotLabel }, lang);
      }
      return;
    }

    const gloveFingers = activeFingersForSide("glove", data);
    const wujiFingers = activeFingersForSide("wuji", data);
    const gloveContactText = gloveFingers.length
      ? t("sharpa.viewer_force_tag", { fingers: formatFingerLabels(gloveFingers, lang) }, lang)
      : "";
    const wujiContactText = wujiFingers.length
      ? t("sharpa.viewer_force_tag", { fingers: formatFingerLabels(wujiFingers, lang) }, lang)
      : "";

    if (leftLabelEl) {
      leftLabelEl.textContent = t("sharpa.viewer_left", { glove: gloveLabel, contact: gloveContactText }, lang);
      leftLabelEl.classList.toggle("force-active", gloveFingers.length > 0);
    }
    if (statusEl) {
      statusEl.classList.toggle("force-active", wujiFingers.length > 0);
      if (data.demo_mode) {
        const demoKind = t(data.simulated ? "sharpa.sim_demo" : "sharpa.real_demo", null, lang);
        const stageText = data.demo_stage ? ` · ${translateDemoStage(data.demo_stage, lang)}` : "";
        if (data.homing_to_stop) {
          statusEl.textContent = t("sharpa.viewer_demo_homing_stop", { robot: robotLabel, kind: demoKind }, lang);
        } else if (data.homing_to_takeover) {
          statusEl.textContent = t("sharpa.viewer_demo_homing_takeover", { robot: robotLabel, kind: demoKind }, lang);
        } else if (data.takeover) {
          statusEl.textContent = t("sharpa.viewer_demo_takeover", {
            robot: robotLabel,
            kind: demoKind,
            contact: wujiContactText,
          }, lang);
        } else if (data.homed_hold) {
          statusEl.textContent = t("sharpa.viewer_homed_hold", { robot: robotLabel }, lang);
        } else if (data.playback_paused) {
          statusEl.textContent = t("sharpa.viewer_demo_paused", {
            robot: robotLabel,
            kind: demoKind,
            stage: stageText,
          }, lang);
        } else {
          statusEl.textContent = t("sharpa.viewer_demo_running", {
            robot: robotLabel,
            kind: demoKind,
            stage: stageText,
          }, lang);
        }
      } else {
        const modeText = data.homing_to_takeover
          ? t("sharpa.viewer_mode_homing", null, lang)
          : data.homed_hold
            ? t("sharpa.viewer_mode_homed_hold", null, lang)
            : data.running
              ? data.simulated
                ? t("sharpa.viewer_mode_sim_sync", null, lang)
                : t("sharpa.viewer_mode_real_sync", null, lang)
              : t("sharpa.viewer_mode_standby", null, lang);
        statusEl.textContent = t("sharpa.viewer_right_status", {
          robot: robotLabel,
          mode: modeText,
          contact: wujiContactText,
        }, lang);
      }
    }
  }

  onLangChange(() => {
    syncWujiPadUI();
    renderHudLabels(lastSceneData);
  });

  const resize = () => {
    viewWidth = Math.max(240, container.clientWidth);
    viewHeight = Math.max(200, container.clientHeight);
    renderer.setSize(viewWidth, viewHeight, false);
    const halfW = Math.max(120, Math.floor(viewWidth / 2));
    camera.aspect = halfW / viewHeight;
    camera.updateProjectionMatrix();
    needsRender = true;
  };
  resize();
  new ResizeObserver(resize).observe(container);

  function centerStageGroup(stage) {
    stage.centerGroup.position.set(0, 0, 0);
    stage.centerGroup.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(stage.worldGroup);
    if (box.isEmpty()) return;
    const c = box.getCenter(new THREE.Vector3());
    stage.centerGroup.position.set(-c.x, 0.02 - box.min.y, -c.z);
  }

  function applySceneFrame(data) {
    if (!data || !data.bodies) return;
    lastSceneData = data;
    const showBall = data.robot === "sharpa" && data.simulated && data.show_object &&
      Array.isArray(data.object_pos) && data.object_pos.length === 3 && data.object_radius > 0;
    if (showBall) {
      if (!graspBall.parent) rightStage.worldGroup.add(graspBall);
      graspBall.scale.setScalar(data.object_radius);
      graspBall.position.fromArray(data.object_pos);
    } else {
      // Box3 也会计算不可见物体的包围盒，切换场景时从组内移除。
      graspBall.removeFromParent();
    }
    for (const [name, pose] of Object.entries(data.bodies)) {
      const node = bodyNodes.get(name);
      if (node) {
        node.position.set(pose[0], pose[1], pose[2]);
        node.quaternion.set(pose[3], pose[4], pose[5], pose[6]);
      }
    }
    if (needsCentering) {
      centerStageGroup(leftStage);
      centerStageGroup(rightStage);
      needsCentering = false;
    }
    needsRender = true;

    for (const [name, mats] of bodyMaterials.entries()) {
      const intensity = resolveBodyForceIntensity(name, data);
      const hex = forceEmissiveHex(intensity);
      for (const { mat, baseEmissive } of mats) {
        if (hex !== null) {
          mat.emissive.setHex(hex);
        } else {
          mat.emissive.copy(baseEmissive);
        }
      }
    }

    renderHudLabels(data);
  }

  async function loadSceneGlb(robot, hand, gloveModel) {
    currentGlove = gloveModel;
    currentRobot = robot;
    loadPhase = "loading";
    lastSceneData = null;
    renderHudLabels(null);

    for (const node of bodyNodes.values()) {
      leftStage.worldGroup.remove(node);
      rightStage.worldGroup.remove(node);
    }
    bodyNodes.clear();
    bodyMaterials.clear();
    wujiSoftPadObjects.length = 0;

    const gltf = await new GLTFLoader().loadAsync(
      `/api/v1/sharpa-model.glb?robot=${encodeURIComponent(robot)}&hand=${encodeURIComponent(hand)}&glove_model=${encodeURIComponent(gloveModel)}&v=${Date.now()}`
    );
    gltf.scene.traverse((obj) => {
      if (obj.name && obj.name.startsWith("body__")) {
        const key = obj.name.slice(6);
        bodyNodes.set(key, obj);
        if (key.startsWith("wuji_") && key.endsWith("_cover")) {
          wujiSoftPadObjects.push(obj);
        }
        const mats = [];
        obj.traverse((child) => {
          if (key.startsWith("wuji_") && child.name && child.name.startsWith("softpad__")) {
            wujiSoftPadObjects.push(child);
          }
          if (child.isMesh && child.material) {
            child.material = child.material.clone();
            mats.push({
              mat: child.material,
              baseEmissive: child.material.emissive.clone(),
            });
          }
        });
        bodyMaterials.set(key, mats);
      }
    });
    for (const [key, node] of bodyNodes.entries()) {
      if (key.startsWith("sharpa_") || key.startsWith("wuji_")) {
        rightStage.worldGroup.add(node);
      } else {
        leftStage.worldGroup.add(node);
      }
    }
    loadedKey = `${robot}:${hand}:${gloveModel}`;
    loadPhase = "ready";
    syncWujiPadUI();
    needsCentering = true;
    needsRender = true;
    if (leftLabelEl) leftLabelEl.classList.remove("force-active");
    if (statusEl) statusEl.classList.remove("force-active");
    renderHudLabels(null);
  }

  function animate() {
    requestAnimationFrame(animate);
    if (document.visibilityState === "hidden") return;
    if (controls.update()) {
      needsRender = true;
    }
    if (!needsRender) return;
    needsRender = false;

    const leftW = Math.floor(viewWidth / 2);
    const rightW = viewWidth - leftW;
    const h = viewHeight;

    renderer.setScissorTest(true);

    camera.aspect = Math.max(1, leftW) / Math.max(1, h);
    camera.updateProjectionMatrix();
    renderer.setViewport(0, 0, leftW, h);
    renderer.setScissor(0, 0, leftW, h);
    renderer.render(leftStage.scene, camera);

    camera.aspect = Math.max(1, rightW) / Math.max(1, h);
    camera.updateProjectionMatrix();
    renderer.setViewport(leftW, 0, rightW, h);
    renderer.setScissor(leftW, 0, rightW, h);
    renderer.render(rightStage.scene, camera);

    renderer.setScissorTest(false);
  }

  async function pollScene() {
    if (polling) return;
    polling = true;
    try {
      const resp = await fetch("/api/v1/sharpa-scene", {
        signal: AbortSignal.timeout(1200),
      });
      if (resp.ok) {
        const data = await resp.json();
        const prevRunning = sceneRunning;
        sceneRunning = Boolean(data.running);
        const robot = data.robot || "sharpa";
        const hand = data.hand || "right";
        const gloveModel = data.glove_model || "16dof";
        const key = `${robot}:${hand}:${gloveModel}`;
        if (key !== loadedKey && data.ready) {
          await loadSceneGlb(robot, hand, gloveModel);
          lastSeq = -1;
        }
        if (data.ready && (data.seq !== lastSeq || sceneRunning !== prevRunning)) {
          lastSeq = data.seq;
          applySceneFrame(data);
        }
      }
    } catch {
      // ignore transient network errors
    } finally {
      polling = false;
      const delay = document.visibilityState === "hidden" ? 600 : (sceneRunning ? 20 : 200);
      setTimeout(pollScene, delay);
    }
  }

  animate();
  pollScene();
}
