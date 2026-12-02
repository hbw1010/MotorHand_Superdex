import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {sizePreview} from './size-preview.mjs';

const Q_GLTF_TO_PHYS = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI / 2);

function buildTetSkin(positions, tetNodes, tets) {
  const nTets = (tets.length / 4) | 0;
  const validIndices = [];
  const p0x = [], p0y = [], p0z = [];
  const inv00 = [], inv01 = [], inv02 = [];
  const inv10 = [], inv11 = [], inv12 = [];
  const inv20 = [], inv21 = [], inv22 = [];

  for (let t = 0; t < nTets; t++) {
    const i0 = tets[4 * t], i1 = tets[4 * t + 1], i2 = tets[4 * t + 2], i3 = tets[4 * t + 3];
    const x0 = tetNodes[3 * i0], y0 = tetNodes[3 * i0 + 1], z0 = tetNodes[3 * i0 + 2];
    const a00 = tetNodes[3 * i1] - x0, a10 = tetNodes[3 * i1 + 1] - y0, a20 = tetNodes[3 * i1 + 2] - z0;
    const a01 = tetNodes[3 * i2] - x0, a11 = tetNodes[3 * i2 + 1] - y0, a21 = tetNodes[3 * i2 + 2] - z0;
    const a02 = tetNodes[3 * i3] - x0, a12 = tetNodes[3 * i3 + 1] - y0, a22 = tetNodes[3 * i3 + 2] - z0;

    const c00 = a11 * a22 - a12 * a21;
    const c01 = a12 * a20 - a10 * a22;
    const c02 = a10 * a21 - a11 * a20;
    const det = a00 * c00 + a01 * c01 + a02 * c02;
    if (Math.abs(det) < 1e-13) continue;
    const invDet = 1 / det;

    validIndices.push(i0, i1, i2, i3);
    p0x.push(x0); p0y.push(y0); p0z.push(z0);
    inv00.push(c00 * invDet);
    inv01.push((a02 * a21 - a01 * a22) * invDet);
    inv02.push((a01 * a12 - a02 * a11) * invDet);
    inv10.push(c01 * invDet);
    inv11.push((a00 * a22 - a02 * a20) * invDet);
    inv12.push((a02 * a10 - a00 * a12) * invDet);
    inv20.push(c02 * invDet);
    inv21.push((a01 * a20 - a00 * a21) * invDet);
    inv22.push((a00 * a11 - a01 * a10) * invDet);
  }

  const nVerts = (positions.length / 3) | 0;
  const nValid = p0x.length;
  const indices = new Int32Array(nVerts * 4);
  const weights = new Float32Array(nVerts * 4);

  for (let v = 0; v < nVerts; v++) {
    const vx = positions[3 * v], vy = positions[3 * v + 1], vz = positions[3 * v + 2];
    let bestOut = Infinity;
    let bestT = 0;
    let bw0 = 1, bw1 = 0, bw2 = 0, bw3 = 0;

    for (let t = 0; t < nValid; t++) {
      const dx = vx - p0x[t], dy = vy - p0y[t], dz = vz - p0z[t];
      const w1 = inv00[t] * dx + inv01[t] * dy + inv02[t] * dz;
      const w2 = inv10[t] * dx + inv11[t] * dy + inv12[t] * dz;
      const w3 = inv20[t] * dx + inv21[t] * dy + inv22[t] * dz;
      const w0 = 1 - w1 - w2 - w3;
      const out = Math.max(-w0, -w1, -w2, -w3);
      if (out < bestOut) {
        bestOut = out;
        bestT = t;
        bw0 = w0; bw1 = w1; bw2 = w2; bw3 = w3;
        if (out <= 1e-5) break;
      }
    }

    const base = 4 * v;
    const tBase = 4 * bestT;
    indices[base] = validIndices[tBase];
    indices[base + 1] = validIndices[tBase + 1];
    indices[base + 2] = validIndices[tBase + 2];
    indices[base + 3] = validIndices[tBase + 3];
    weights[base] = bw0;
    weights[base + 1] = bw1;
    weights[base + 2] = bw2;
    weights[base + 3] = bw3;
  }

  return {indices, weights};
}

export class LocalGraspView {
  constructor(world, camera, canvas, controls, invalidate = () => {}) {
    this.world = world;
    this.camera = camera;
    this.canvas = canvas;
    this.controls = controls;
    this.invalidate = invalidate;
    this.ray = new THREE.Raycaster();
    this.plane = new THREE.Plane();
    this.point = new THREE.Vector3();
    this.offset = new THREE.Vector3();
    this.pointer = null;
    this.revision = -1;
    this.material = new THREE.MeshStandardMaterial({roughness: .51});
    this.loader = new GLTFLoader();
    this.models = new Map();
    this.tets = new Map();
    this.skins = new Map();
    this.sizeOutline = null;
    this.sizeCenter = new THREE.Vector3();
    this.sizeBounds = new THREE.Box3();
    this.partBounds = new THREE.Box3();
    this.partTransform = new THREE.Matrix4();
    this.worldInverse = new THREE.Matrix4();
    sizePreview.addEventListener('change', () => {
      this.applySizePreview();
      this.invalidate();
    });
    canvas.addEventListener('pointerdown', event => this.begin(event), true);
    canvas.addEventListener('pointermove', event => this.move(event), true);
    for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      canvas.addEventListener(type, event => this.end(event), true);
    }
  }

  disposeMesh(root) {
    if (!root) return;
    root.geometry?.dispose();
    root.traverse?.(node => {
      if (node.userData?.ownedGeometry) node.geometry?.dispose();
    });
  }

  update(object) {
    this.object = object;
    if (object.kind === 'none' || (!object.parts && !object.vertices && !object.pose)) {
      this.revision = object.mesh_revision;
      if (this.mesh) {
        this.world.remove(this.mesh);
        this.disposeMesh(this.mesh);
        this.mesh = null;
      }
      if (this.sizeOutline) {
        this.world.remove(this.sizeOutline);
        this.sizeOutline.dispose();
        this.sizeOutline = null;
      }
      sizePreview.clear();
      return;
    }
    if (this.revision !== object.mesh_revision || !this.mesh) {
      this.revision = object.mesh_revision;
      if (this.mesh) {
        this.world.remove(this.mesh);
        this.disposeMesh(this.mesh);
      }
      if (object.parts) {
        this.mesh = new THREE.Group();
        for (const part of object.parts) this.mesh.add(this.loadPart(part));
      } else {
        this.mesh = this.createPrimitive(object);
      }
      this.world.add(this.mesh);
    }
    if (object.parts) {
      for (const [index, part] of object.parts.entries()) {
        const node = this.mesh.children[index];
        if (!node) continue;
        node.position.fromArray(part.pose);
        node.quaternion.fromArray(part.pose, 3);
        if (part.soft_nodes) {
          node.userData.latestNodes = part.soft_nodes;
          this.applySoftNodes(node, part.soft_nodes);
        }
      }
    } else if (object.vertices) {
      const geometry = this.mesh.geometry;
      const position = geometry.getAttribute('position');
      position.array.set(object.vertices);
      position.needsUpdate = true;
      geometry.computeVertexNormals();
      geometry.computeBoundingSphere();
      // 变形网格顶点在每个物理帧更新，下一次预览重新计算它的边界。
      geometry.boundingBox = null;
    } else {
      this.mesh.position.fromArray(object.pose);
      this.mesh.quaternion.fromArray(object.pose, 3);
    }
    sizePreview.sceneSnapshot(object);
    this.applySizePreview();
  }

  applySoftNodes(node, nodes) {
    const bindings = node.userData.softBindings;
    if (!bindings?.length || !nodes?.length) return;
    for (const {geometry, indices, weights} of bindings) {
      const posAttr = geometry.getAttribute('position');
      const arr = posAttr.array;
      const nVerts = posAttr.count;
      for (let v = 0; v < nVerts; v++) {
        const b = 4 * v;
        const i0 = 3 * indices[b], i1 = 3 * indices[b + 1], i2 = 3 * indices[b + 2], i3 = 3 * indices[b + 3];
        const w0 = weights[b], w1 = weights[b + 1], w2 = weights[b + 2], w3 = weights[b + 3];
        arr[3 * v] = w0 * nodes[i0] + w1 * nodes[i1] + w2 * nodes[i2] + w3 * nodes[i3];
        arr[3 * v + 1] = w0 * nodes[i0 + 1] + w1 * nodes[i1 + 1] + w2 * nodes[i2 + 1] + w3 * nodes[i3 + 1];
        arr[3 * v + 2] = w0 * nodes[i0 + 2] + w1 * nodes[i1 + 2] + w2 * nodes[i2 + 2] + w3 * nodes[i3 + 2];
      }
      posAttr.needsUpdate = true;
      geometry.computeVertexNormals();
      geometry.computeBoundingSphere();
      geometry.boundingBox = null;
    }
  }

  applySizePreview() {
    if (!this.object || !this.mesh || this.object.kind === 'none') return;
    const ratio = sizePreview.ratio(this.object);
    if (ratio === 1) {
      if (this.sizeOutline) {
        this.world.remove(this.sizeOutline);
        this.sizeOutline.dispose();
        this.sizeOutline = null;
      }
      return;
    }
    // 在仿真坐标中汇总部件边界，避免相机或 XR 姿态改变预览的尺寸。
    this.mesh.updateWorldMatrix(true, true);
    this.worldInverse.copy(this.world.matrixWorld).invert();
    const bounds = this.sizeBounds.makeEmpty();
    this.mesh.traverse(node => {
      if (!node.isMesh) return;
      if (!node.geometry.boundingBox) node.geometry.computeBoundingBox();
      this.partTransform.multiplyMatrices(this.worldInverse, node.matrixWorld);
      bounds.union(this.partBounds.copy(node.geometry.boundingBox).applyMatrix4(this.partTransform));
    });
    if (!this.sizeOutline) {
      this.sizeOutline = new THREE.Box3Helper(bounds, 0x83dcff);
      this.sizeOutline.material.depthTest = false;
      this.sizeOutline.material.depthWrite = false;
      this.sizeOutline.renderOrder = 2;
      this.world.add(this.sizeOutline);
    }
    this.sizeOutline.visible = !bounds.isEmpty();
    if (!this.sizeOutline.visible) return;
    bounds.getCenter(this.sizeCenter);
    bounds.min.sub(this.sizeCenter).multiplyScalar(ratio).add(this.sizeCenter);
    bounds.max.sub(this.sizeCenter).multiplyScalar(ratio).add(this.sizeCenter);
  }

  createPrimitive(object) {
    const size = object.size_mm / 1000;
    let geometry;
    if (object.vertices) {
      geometry = new THREE.BufferGeometry();
      const attr = new THREE.Float32BufferAttribute(object.vertices, 3);
      attr.setUsage(THREE.DynamicDrawUsage);
      geometry.setAttribute('position', attr);
      geometry.setIndex(object.indices);
    } else if (object.kind.startsWith('box')) {
      geometry = new THREE.BoxGeometry(size, size, size);
    } else if (object.kind.startsWith('cylinder')) {
      geometry = new THREE.CylinderGeometry(size / 2, size / 2, size * 1.4, 32);
    } else {
      geometry = new THREE.SphereGeometry(size / 2, 32, 24);
    }
    this.material.color.set(object.hardness < 1 ? '#38b8ca' : '#ef9d43');
    return new THREE.Mesh(geometry, this.material);
  }

  loadModel(model) {
    if (!this.models.has(model)) {
      const path = model.split('/').map(encodeURIComponent).join('/');
      this.models.set(model, this.loader.loadAsync(`/api/v1/grasp-model/${path}`));
    }
    return this.models.get(model);
  }

  loadTet(softKey) {
    if (!this.tets.has(softKey)) {
      const path = softKey.split('/').map(encodeURIComponent).join('/');
      this.tets.set(softKey, fetch(`/api/v1/grasp-tet/${path}`).then(r => {
        if (!r.ok) throw Error(r.status);
        return r.json();
      }));
    }
    return this.tets.get(softKey);
  }

  loadPart(part) {
    const node = new THREE.Group();
    if (part.soft_key && part.soft_nodes) {
      node.userData.latestNodes = part.soft_nodes;
      node.userData.softBindings = [];
      Promise.all([this.loadModel(part.model), this.loadTet(part.soft_key)]).then(([{scene}, tet]) => {
        if (node.parent !== this.mesh) return;
        const cloned = scene.clone(true);
        cloned.updateMatrixWorld(true);
        const qPhys = part.rotation
          ? new THREE.Quaternion(...part.rotation).multiply(Q_GLTF_TO_PHYS)
          : Q_GLTF_TO_PHYS;
        const mPhys = new THREE.Matrix4().makeRotationFromQuaternion(qPhys);
        const mFull = new THREE.Matrix4();
        let meshIdx = 0;
        cloned.traverse(child => {
          if (!child.isMesh) return;
          const idx = meshIdx++;
          const baked = child.geometry.clone();
          mFull.multiplyMatrices(mPhys, child.matrixWorld);
          baked.applyMatrix4(mFull);
          const posAttr = baked.getAttribute('position');
          posAttr.setUsage(THREE.DynamicDrawUsage);
          const cacheKey = `${part.soft_key}|${part.model}|${idx}`;
          let skin = this.skins.get(cacheKey);
          if (!skin) {
            skin = buildTetSkin(posAttr.array, tet.nodes, tet.tets);
            this.skins.set(cacheKey, skin);
          }
          const skinnedMesh = new THREE.Mesh(baked, child.material);
          skinnedMesh.userData.ownedGeometry = true;
          node.add(skinnedMesh);
          node.userData.softBindings.push({geometry: baked, indices: skin.indices, weights: skin.weights});
        });
        if (node.userData.latestNodes) this.applySoftNodes(node, node.userData.latestNodes);
        this.applySizePreview();
        this.invalidate();
      }).catch(() => {
        this.models.delete(part.model);
        this.tets.delete(part.soft_key);
      });
      return node;
    }

    const scaleGroup = new THREE.Group();
    const [x, y, z] = part.scale;
    scaleGroup.scale.set(x, y, z);
    const basis = new THREE.Group();
    if (part.rotation) {
      basis.quaternion.set(...part.rotation).multiply(Q_GLTF_TO_PHYS);
    } else {
      basis.quaternion.copy(Q_GLTF_TO_PHYS);
    }
    scaleGroup.add(basis);
    node.add(scaleGroup);
    this.loadModel(part.model).then(({scene}) => {
      basis.add(scene.clone(true));
      if (node.parent === this.mesh) {
        this.applySizePreview();
        this.invalidate();
      }
    }).catch(() => {
      this.models.delete(part.model);
    });
    return node;
  }

  aim(event) {
    const rect = this.canvas.getBoundingClientRect();
    this.ray.setFromCamera({x: (event.clientX - rect.left) * 2 / rect.width - 1,
      y: 1 - (event.clientY - rect.top) * 2 / rect.height}, this.camera);
  }

  begin(event) {
    if (event.button !== 0 || !this.mesh || this.object?.layout !== 'desk' || this.object?.kind === 'none' || this.pointer !== null) return;
    this.aim(event);
    const collision = this.ray.intersectObject(this.mesh, true)[0];
    if (!collision) return;
    const center = this.world.localToWorld(new THREE.Vector3().fromArray(this.object.pose));
    this.offset.copy(center).sub(collision.point);
    this.plane.setFromNormalAndCoplanarPoint(this.camera.getWorldDirection(this.point), collision.point);
    this.pointer = event.pointerId;
    this.controls.enabled = false;
    this.canvas.setPointerCapture(event.pointerId);
    event.stopImmediatePropagation();
  }

  move(event) {
    if (this.pointer !== event.pointerId) return;
    event.stopImmediatePropagation();
    this.aim(event);
    if (!this.ray.ray.intersectPlane(this.plane, this.point)) return;
    const target = this.world.worldToLocal(this.point.add(this.offset));
    this.send(target.toArray().map(value => Math.max(-.15, Math.min(.45, value))));
  }

  end(event) {
    if (this.pointer !== event.pointerId) return;
    this.pointer = null;
    this.controls.enabled = true;
    this.send(null);
  }

  async send(target) {
    this.queued = target;
    if (this.sending) return;
    this.sending = true;
    try {
      while (this.queued !== undefined) {
        const drag = this.queued;
        this.queued = undefined;
        await fetch('/api/v1/control', {method: 'POST', headers: {'Content-Type': 'application/json'},
          body: JSON.stringify({action: 'configure_grasp', values: {drag}}),
          signal: AbortSignal.timeout(700)}).catch(() => {});
      }
    } finally {
      this.sending = false;
    }
  }
}
