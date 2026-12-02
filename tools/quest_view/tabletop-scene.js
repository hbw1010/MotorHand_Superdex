import * as THREE from 'three';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';

export class TabletopSceneView {
  constructor(world, invalidate = () => {}) {
    this.world = world;
    this.invalidate = invalidate;
    this.loader = new GLTFLoader();
    this.models = new Map();
    this.group = new THREE.Group();
    this.world.add(this.group);
    this.revision = -1;
    this.task = null;
  }

  update(payload, visible = true) {
    this.group.visible = Boolean(visible);
    if (!payload || !Array.isArray(payload.parts)) {
      if (this.group.children.length) {
        this.group.clear();
        this.invalidate();
      }
      this.revision = -1;
      this.task = null;
      return;
    }
    if (this.revision !== payload.mesh_revision || this.task !== payload.task
        || this.group.children.length !== payload.parts.length) {
      this.revision = payload.mesh_revision;
      this.task = payload.task;
      this.group.clear();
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
      basis.add(scene.clone(true));
      if (node.parent === this.group) {
        this.invalidate();
      }
    }).catch(() => {
      this.models.delete(part.model);
    });
    return node;
  }
}
