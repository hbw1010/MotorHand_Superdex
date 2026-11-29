import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { GLTFLoader } from "three/examples/jsm/loaders/GLTFLoader.js";
import { RoomEnvironment } from "three/examples/jsm/environments/RoomEnvironment.js";

const container = document.querySelector("#sharpa-preview");
const statusEl = document.querySelector("#sharpa-3d-status");
const resetBtn = document.querySelector("#sharpa-reset-cam");

function robotDisplayName(robot) {
  return robot === "wuji" ? "WujiHand2 (20-DOF)" : "Sharpa WaveSE (22-DOF)";
}

function gloveDisplayName(gloveModel, robot) {
  if (gloveModel === "16dof") {
    return robot === "wuji" ? "16-DOF (全 20 轴自由)" : "16-DOF (全 22 轴自由)";
  }
  return "12-DOF (VE40)";
}

if (container) {
  const scene = new THREE.Scene();
  scene.background = new THREE.Color("#131e2b");

  const world = new THREE.Group();
  world.rotation.x = -Math.PI / 2;
  scene.add(world);

  const grid = new THREE.GridHelper(0.9, 18, 0x2b4564, 0x1c2d42);
  grid.position.y = -0.02;
  scene.add(grid);

  const camera = new THREE.PerspectiveCamera(45, 16 / 8, 0.01, 20);
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.08;
  container.append(renderer.domElement);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.minDistance = 0.2;
  controls.maxDistance = 1.8;

  const resetCamera = () => {
    camera.position.set(0, 0.28, 0.62);
    controls.target.set(0, 0.16, 0);
    controls.update();
  };
  resetCamera();
  if (resetBtn) {
    resetBtn.addEventListener("click", resetCamera);
  }

  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  pmrem.dispose();

  const keyLight = new THREE.DirectionalLight(0xffffff, 1.3);
  keyLight.position.set(1.2, 2.0, 1.5);
  scene.add(keyLight);

  const fillLight = new THREE.DirectionalLight(0x86e0bd, 0.45);
  fillLight.position.set(-1.2, 0.8, -1.0);
  scene.add(fillLight);

  const sphereBaseRadius = 0.035;
  const sphereGeo = new THREE.SphereGeometry(sphereBaseRadius, 32, 24);
  const sphereMat = new THREE.MeshStandardMaterial({
    color: 0xd95f2b,
    roughness: 0.42,
    metalness: 0.1,
    transparent: true,
    opacity: 0.92,
  });
  const sphereMesh = new THREE.Mesh(sphereGeo, sphereMat);
  sphereMesh.visible = false;
  world.add(sphereMesh);

  const bodyNodes = new Map();
  const bodyMaterials = new Map();
  let loadedKey = null;
  let currentGlove = "12dof";
  let currentRobot = "sharpa";
  let lastSeq = -1;
  let polling = false;

  const resize = () => {
    const w = Math.max(200, container.clientWidth);
    const h = Math.max(200, container.clientHeight);
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  };
  resize();
  new ResizeObserver(resize).observe(container);

  function applySceneFrame(data) {
    if (!data || !data.bodies) return;
    for (const [name, pose] of Object.entries(data.bodies)) {
      const node = bodyNodes.get(name);
      if (node) {
        node.position.set(pose[0], pose[1], pose[2]);
        node.quaternion.set(pose[3], pose[4], pose[5], pose[6]);
      }
    }
    if (Array.isArray(data.object_pos) && data.object_pos.length === 3) {
      sphereMesh.position.set(data.object_pos[0], data.object_pos[1], data.object_pos[2]);
    }
    const radius = Number(data.object_radius) || sphereBaseRadius;
    sphereMesh.scale.setScalar(radius / sphereBaseRadius);
    sphereMesh.visible = !!data.show_object;

    const contacts = new Set(Array.isArray(data.contact_fingers) ? data.contact_fingers : []);
    for (const [name, mats] of bodyMaterials.entries()) {
      if (!name.startsWith("sharpa_") && !name.startsWith("wuji_")) continue;
      let hit = false;
      for (const finger of contacts) {
        if (name.includes(finger)) {
          hit = true;
          break;
        }
      }
      for (const { mat, baseEmissive } of mats) {
        if (hit) {
          mat.emissive.setHex(0x883a08);
        } else {
          mat.emissive.copy(baseEmissive);
        }
      }
    }

    if (statusEl) {
      const gloveLabel = gloveDisplayName(currentGlove, currentRobot);
      const robotLabel = robotDisplayName(currentRobot);
      const modeText = data.running
        ? data.simulated
          ? "离线仿真同步中"
          : "真机实时同步中"
        : "待命预览（启动仿真或真机后实时驱动）";
      const contactText = contacts.size ? ` · 接触受力: ${[...contacts].join(", ")}` : "";
      statusEl.textContent = `左：MotorHand ${gloveLabel} ｜ 右：${robotLabel} · ${modeText}${contactText}`;
    }
  }

  async function loadSceneGlb(robot, hand, gloveModel) {
    const gloveLabel = gloveModel === "16dof" ? "16-DOF" : "12-DOF (VE40)";
    const robotLabel = robotDisplayName(robot);
    if (statusEl) {
      statusEl.textContent = `正在加载 MotorHand ${gloveLabel} + ${robotLabel} 3D 模型…`;
    }
    for (const node of bodyNodes.values()) {
      world.remove(node);
    }
    bodyNodes.clear();
    bodyMaterials.clear();

    const gltf = await new GLTFLoader().loadAsync(
      `/api/v1/sharpa-model.glb?robot=${encodeURIComponent(robot)}&hand=${encodeURIComponent(hand)}&glove_model=${encodeURIComponent(gloveModel)}&v=${Date.now()}`
    );
    gltf.scene.traverse((obj) => {
      if (obj.name && obj.name.startsWith("body__")) {
        const key = obj.name.slice(6);
        bodyNodes.set(key, obj);
        const mats = [];
        obj.traverse((child) => {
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
    for (const node of bodyNodes.values()) {
      world.add(node);
    }
    loadedKey = `${robot}:${hand}:${gloveModel}`;
    currentGlove = gloveModel;
    currentRobot = robot;
    if (statusEl) {
      statusEl.textContent = `3D 并排视图就绪 · 左：MotorHand ${gloveLabel} ｜ 右：${robotLabel}`;
    }
  }

  function animate() {
    requestAnimationFrame(animate);
    controls.update();
    renderer.render(scene, camera);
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
        const robot = data.robot || "sharpa";
        const hand = data.hand || "right";
        const gloveModel = data.glove_model || "12dof";
        const key = `${robot}:${hand}:${gloveModel}`;
        if (key !== loadedKey && data.ready) {
          await loadSceneGlb(robot, hand, gloveModel);
          lastSeq = -1;
        }
        if (data.ready && data.seq !== lastSeq) {
          lastSeq = data.seq;
          applySceneFrame(data);
        }
      }
    } catch {
      // 忽略瞬时网络抖动
    } finally {
      polling = false;
      const delay = document.visibilityState === "hidden" ? 500 : 33;
      setTimeout(pollScene, delay);
    }
  }

  animate();
  pollScene();
}
