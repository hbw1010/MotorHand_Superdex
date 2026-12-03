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

const container = document.querySelector("#sharpa-preview");
const leftLabelEl = document.querySelector("#sharpa-3d-left-label");
const statusEl = document.querySelector("#sharpa-3d-status");
const resetBtn = document.querySelector("#sharpa-reset-cam");
const padToggleBtn = document.querySelector("#wuji-pad-toggle");

function robotDisplayName() {
  return "WujiHand2 (20-DOF)";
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

  // 左视口：MotorHand（背景色与纯 RoomEnvironment IBL 与固定腕部/VR 两栏完全一致）；右视口：WujiHand2
  const leftStage = buildStageScene("#182331", envTex, { addStudioLights: false });
  const rightStage = buildStageScene("#162130", envTex, { addStudioLights: true });

  // 两视口共享同一相机与 OrbitControls：任意一侧旋转、缩放、平移 1:1 实时同步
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
  let currentRobot = "wuji";
  let showWujiPads = true;
  try {
    const saved = localStorage.getItem("superdex:wuji-show-pads");
    if (saved === "0") showWujiPads = false;
  } catch {
    // 忽略本地存储不可用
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
    if (padToggleBtn) {
      padToggleBtn.hidden = false;
      padToggleBtn.setAttribute("aria-pressed", showWujiPads ? "true" : "false");
      padToggleBtn.textContent = showWujiPads ? "软垫：开" : "软垫：关";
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
        // 忽略本地存储不可用
      }
      syncWujiPadUI();
    });
  }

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
    // 水平居中到各自半屏原点，手腕底部对齐在网格上方 2 cm 处
    stage.centerGroup.position.set(-c.x, 0.02 - box.min.y, -c.z);
  }

  function applySceneFrame(data) {
    if (!data || !data.bodies) return;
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

    // 左右双视口同步关节级受力可视化：MotorHand 与 WujiHand2 共用统一的暖橙→炽红橙渐变配色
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

    const gloveFingers = activeFingersForSide("glove", data);
    const wujiFingers = activeFingersForSide("wuji", data);
    const gloveContactText = gloveFingers.length ? ` · 受力: ${formatFingerLabels(gloveFingers)}` : "";
    const wujiContactText = wujiFingers.length ? ` · 受力: ${formatFingerLabels(wujiFingers)}` : "";

    const gloveLabel = gloveDisplayName(currentGlove);
    const robotLabel = robotDisplayName(currentRobot);
    if (leftLabelEl) {
      leftLabelEl.textContent = `左：MotorHand ${gloveLabel}${gloveContactText}`;
      leftLabelEl.classList.toggle("force-active", gloveFingers.length > 0);
    }
    if (statusEl) {
      statusEl.classList.toggle("force-active", wujiFingers.length > 0);
      if (data.demo_mode) {
        const demoKind = data.simulated ? "仿真演示" : "真机演示";
        if (data.homing_to_stop) {
          statusEl.textContent = `右：${robotLabel} · ${demoKind}双端同步回零并关闭中…`;
        } else if (data.homing_to_takeover) {
          statusEl.textContent = `右：${robotLabel} · ${demoKind}双端同步回零待接管中…`;
        } else if (data.takeover) {
          statusEl.textContent = `右：${robotLabel} · ${demoKind}人手接管中${wujiContactText}`;
        } else if (data.homed_hold) {
          statusEl.textContent = `右：${robotLabel} · 双端已回零保位（请点人手接管 / Space）`;
        } else if (data.playback_paused) {
          const stage = data.demo_stage ? ` · ${data.demo_stage}` : "";
          statusEl.textContent = `右：${robotLabel} · ${demoKind}已暂停保位（可回零待接管/接管/关闭）${stage}`;
        } else {
          const stage = data.demo_stage ? ` · ${data.demo_stage}` : "";
          statusEl.textContent = `右：${robotLabel} · ${demoKind}${stage}`;
        }
      } else {
        const modeText = data.homing_to_takeover
          ? "双端同步回零待接管中…"
          : data.homed_hold
            ? "双端已回零保位（请点人手接管 / Space）"
            : data.running
              ? data.simulated
                ? "仿真 Teleop 同步中"
                : "真机实时同步中"
              : "待命预览";
        statusEl.textContent = `右：${robotLabel} · ${modeText}${wujiContactText}`;
      }
    }
  }

  async function loadSceneGlb(robot, hand, gloveModel) {
    const gloveLabel = gloveDisplayName(gloveModel);
    const robotLabel = robotDisplayName(robot);
    if (leftLabelEl) leftLabelEl.textContent = `左：正在加载 MotorHand ${gloveLabel}…`;
    if (statusEl) statusEl.textContent = `右：正在加载 ${robotLabel}…`;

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
      if (key.startsWith("wuji_")) {
        rightStage.worldGroup.add(node);
      } else {
        leftStage.worldGroup.add(node);
      }
    }
    loadedKey = `${robot}:${hand}:${gloveModel}`;
    currentGlove = gloveModel;
    currentRobot = robot;
    syncWujiPadUI();
    needsCentering = true;
    needsRender = true;
    if (leftLabelEl) {
      leftLabelEl.textContent = `左：MotorHand ${gloveLabel}`;
      leftLabelEl.classList.remove("force-active");
    }
    if (statusEl) {
      statusEl.textContent = `右：${robotLabel} · 就绪`;
      statusEl.classList.remove("force-active");
    }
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

    // 渲染左视口：MotorHand
    camera.aspect = Math.max(1, leftW) / Math.max(1, h);
    camera.updateProjectionMatrix();
    renderer.setViewport(0, 0, leftW, h);
    renderer.setScissor(0, 0, leftW, h);
    renderer.render(leftStage.scene, camera);

    // 渲染右视口：WujiHand2（共享同一相机实现 1:1 实时同步缩放/旋转/平移）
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
        const robot = data.robot || "wuji";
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
      // 忽略瞬时网络抖动
    } finally {
      polling = false;
      const delay = document.visibilityState === "hidden" ? 600 : (sceneRunning ? 20 : 200);
      setTimeout(pollScene, delay);
    }
  }

  animate();
  pollScene();
}
