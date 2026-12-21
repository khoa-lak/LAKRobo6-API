/**
 * 3D Viewport Module using Three.js (LAKRobo6-API v3.5)
 * Standard CAD/3D Controls:
 * - Right-Handed Robotics Z-up Coordinate Mapping:
 *     Three.js +X = Robotics +X (Đỏ)
 *     Three.js -Z = Robotics +Y (Xanh lá)
 *     Three.js +Y = Robotics +Z (Xanh dương - hướng lên)
 * - Perspective / Orthographic camera switcher + Fit/Zoom All
 * - Full standard views: ISO, Top, Bottom, Front, Back, Left, Right
 * - Live Corner Orientation Axis Triad (bottom-right)
 * - CAD Dimension Tool: multi-dimension, vertex snap, ΔX/ΔY/ΔZ dashed guides, 3D midpoint label sprites
 * - Grid & Origin visibility toggles
 */
class Viewport3D {
  constructor(canvasId) {
    this.canvas = document.getElementById(canvasId);
    this.width = this.canvas.clientWidth || 800;
    this.height = this.canvas.clientHeight || 600;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x090d13);

    // Perspective & Orthographic cameras
    this.projectionMode = 'persp';
    this.perspCamera = new THREE.PerspectiveCamera(45, this.width / this.height, 1, 8000);
    this.perspCamera.position.set(600, 520, 580);

    const frustum = 650;
    const aspect = this.width / this.height;
    this.orthoCamera = new THREE.OrthographicCamera(
      (-frustum * aspect) / 2, (frustum * aspect) / 2,
      frustum / 2, -frustum / 2,
      -5000, 8000
    );
    this.orthoCamera.position.copy(this.perspCamera.position);
    this.camera = this.perspCamera;

    this.renderer = new THREE.WebGLRenderer({ canvas: this.canvas, antialias: true, alpha: false });
    this.renderer.setSize(this.width, this.height);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.autoClear = false;

    this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.07;
    this.controls.target.set(0, 140, 0);
    this.controls.maxPolarAngle = Math.PI - 0.05; // Allow Bottom view too

    this.raycaster = new THREE.Raycaster();
    this.pointerDownPos = new THREE.Vector2();
    this.isGizmoDragging = false;
    this.pickableObjects = [];
    this.onPartSelected3D = null;

    // CAD Dimension Tool State (Point / Edge / Face + Live Hover Preview + Individual Delete)
    this.measureMode = false;
    this.measurePickMode = 'auto'; // 'auto' | 'point' | 'edge' | 'face'
    this.measureSnapEnabled = true;
    this.measurePendingEntity = null;
    this.measurePendingGroup = new THREE.Group();
    this.measurePendingGroup.name = "Measure_Pending";
    this.measureHoverGroup = new THREE.Group();
    this.measureHoverGroup.name = "Measure_Hover";
    this.measureGroup = new THREE.Group();
    this.measureGroup.name = "Measure_Overlay";
    this.scene.add(this.measureGroup);
    this.scene.add(this.measurePendingGroup);
    this.scene.add(this.measureHoverGroup);
    this.measures = [];
    this.measureNextId = 1;
    this._edgeCache = new WeakMap();
    this._measureLastHoverKey = '';
    this._lastHoverMoveAt = 0;
    this.onMeasureUpdate = null;
    this.onMeasureHover = null;
    this.onMeasureStateChange = null;

    this.setupLighting();
    this.setupFixedReferenceOrigin();
    this.setupCornerTriad();
    this.setupGizmo();
    this.setupRaycasterEvents();

    window.addEventListener('resize', () => this.onResize());

    this.animate = this.animate.bind(this);
    requestAnimationFrame(this.animate);
  }

  setupLighting() {
    const ambientLight = new THREE.AmbientLight(0xffffff, 0.65);
    this.scene.add(ambientLight);

    const dirLight = new THREE.DirectionalLight(0xffffff, 0.85);
    dirLight.position.set(500, 900, 600);
    dirLight.castShadow = true;
    dirLight.shadow.mapSize.width = 2048;
    dirLight.shadow.mapSize.height = 2048;
    dirLight.shadow.camera.near = 10;
    dirLight.shadow.camera.far = 2500;
    const d = 600;
    dirLight.shadow.camera.left = -d;
    dirLight.shadow.camera.right = d;
    dirLight.shadow.camera.top = d;
    dirLight.shadow.camera.bottom = -d;
    this.scene.add(dirLight);

    const fillLight = new THREE.DirectionalLight(0x38bdf8, 0.35);
    fillLight.position.set(-450, 300, -400);
    this.scene.add(fillLight);
  }

  _makeAxisBadgeSprite(text, bgFill, borderColor, textColor, scaleW = 36, scaleH = 18) {
    const canvas = document.createElement('canvas');
    canvas.width = 160;
    canvas.height = 80;
    const ctx = canvas.getContext('2d');
    ctx.fillStyle = bgFill;
    ctx.strokeStyle = borderColor;
    ctx.lineWidth = 5;
    ctx.beginPath();
    ctx.roundRect(6, 8, 148, 64, 16);
    ctx.fill();
    ctx.stroke();
    ctx.font = 'bold 34px Consolas, monospace';
    ctx.fillStyle = textColor;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, 80, 41);
    const tex = new THREE.CanvasTexture(canvas);
    const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
    sp.scale.set(scaleW, scaleH, 1);
    sp.userData.ignoreMeasure = true;
    sp.renderOrder = 950;
    return sp;
  }

  setupFixedReferenceOrigin() {
    this.gridHelper = new THREE.GridHelper(1200, 24, 0x263449, 0x151e2c);
    this.gridHelper.position.y = 0;
    this.scene.add(this.gridHelper);

    // GỐC TỌA ĐỘ CỨNG CỐ ĐỊNH (0, 0, 0): Tông Trắng-Bạc Kim Loại đồng nhất để phân biệt 100% với trục màu Đỏ/Lục/Lam của Part đang chọn
    this.fixedOriginGroup = new THREE.Group();
    this.fixedOriginGroup.name = "Fixed_Reference_Origin";
    this.fixedOriginGroup.userData.ignoreMeasure = true;

    const axisLen = 160;
    const headLen = 15;
    const headWidth = 6.5;
    const arrowX = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0), axisLen, 0xcbd5e1, headLen, headWidth);
    const arrowY = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0, 0), axisLen, 0xcbd5e1, headLen, headWidth);
    const arrowZ = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 0), axisLen, 0x94a3b8, headLen, headWidth);

    const originCube = new THREE.Mesh(
      new THREE.BoxGeometry(9, 9, 9),
      new THREE.MeshBasicMaterial({ color: 0xf8fafc })
    );
    const originRing = new THREE.Mesh(
      new THREE.RingGeometry(17, 20.5, 32),
      new THREE.MeshBasicMaterial({ color: 0x94a3b8, side: THREE.DoubleSide })
    );
    originRing.rotation.x = -Math.PI / 2;
    originRing.position.y = 0.5;

    const lblBase = this._makeAxisBadgeSprite('0,0,0', 'rgba(15,23,42,0.92)', '#94a3b8', '#f8fafc', 38, 17);
    lblBase.position.set(-22, 11, 22);
    const lblX0 = this._makeAxisBadgeSprite('X₀', 'rgba(15,23,42,0.9)', '#cbd5e1', '#f8fafc', 25, 14);
    lblX0.position.set(axisLen + 14, 4, 0);
    const lblY0 = this._makeAxisBadgeSprite('Y₀', 'rgba(15,23,42,0.9)', '#cbd5e1', '#f8fafc', 25, 14);
    lblY0.position.set(0, 4, -(axisLen + 14));
    const lblZ0 = this._makeAxisBadgeSprite('Z₀', 'rgba(15,23,42,0.9)', '#cbd5e1', '#f8fafc', 25, 14);
    lblZ0.position.set(0, axisLen + 14, 0);

    this.fixedOriginGroup.add(arrowX, arrowY, arrowZ, originCube, originRing, lblBase, lblX0, lblY0, lblZ0);
    this.fixedOriginGroup.traverse(c => { c.userData.ignoreMeasure = true; });
    this.scene.add(this.fixedOriginGroup);
  }

  /* --------- Live Corner Orientation Triad (bottom-right CAD cube style) --------- */
  setupCornerTriad() {
    this.triadScene = new THREE.Scene();
    this.triadCamera = new THREE.PerspectiveCamera(45, 1, 0.1, 100);
    this.triadCamera.position.set(0, 0, 4.2);

    this.triadRoot = new THREE.Group();
    const len = 1.15;
    const mkLabel = (txt, color) => {
      const c = document.createElement('canvas');
      c.width = 64;
      c.height = 64;
      const ctx = c.getContext('2d');
      ctx.font = 'bold 42px sans-serif';
      ctx.fillStyle = color;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(txt, 32, 34);
      const tex = new THREE.CanvasTexture(c);
      const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false }));
      sp.scale.set(0.55, 0.55, 1);
      return sp;
    };

    const aX = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), len, 0xff2e4c, 0.25, 0.14);
    const aY = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(), len, 0x00e676, 0.25, 0.14);
    const aZ = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(), len, 0x00b0ff, 0.25, 0.14);
    const lX = mkLabel('X', '#ff5252'); lX.position.set(len + 0.3, 0, 0);
    const lY = mkLabel('Y', '#4ade80'); lY.position.set(0, 0, -(len + 0.3));
    const lZ = mkLabel('Z', '#38bdf8'); lZ.position.set(0, len + 0.3, 0);
    const center = new THREE.Mesh(new THREE.SphereGeometry(0.11, 12, 12), new THREE.MeshBasicMaterial({ color: 0xe2e8f0 }));

    this.triadRoot.add(aX, aY, aZ, lX, lY, lZ, center);
    this.triadScene.add(this.triadRoot);
  }

  setGridVisible(visible) {
    if (this.gridHelper) this.gridHelper.visible = !!visible;
  }

  setOriginVisible(visible) {
    if (this.fixedOriginGroup) this.fixedOriginGroup.visible = !!visible;
  }

  _applyRoboticsGizmoColors(tc) {
    tc.traverse((obj) => {
      if (!obj.material) return;
      const mats = Array.isArray(obj.material) ? obj.material : [obj.material];
      mats.forEach((mat) => {
        if (!mat || !mat.color) return;
        if (obj.name === 'Y') {
          mat.color.setHex(0x00b0ff);
          if (mat._color) mat._color.setHex(0x00b0ff);
        } else if (obj.name === 'Z') {
          mat.color.setHex(0x00e676);
          if (mat._color) mat._color.setHex(0x00e676);
        } else if (obj.name === 'X') {
          mat.color.setHex(0xff2e4c);
          if (mat._color) mat._color.setHex(0xff2e4c);
        }
      });
    });
  }

  _pruneGizmoHandles(tc, modeKey, removeNames) {
    const gMap = tc?._gizmo?.gizmo?.[modeKey];
    const pMap = tc?._gizmo?.picker?.[modeKey];
    [gMap, pMap].forEach((grp) => {
      if (!grp || !Array.isArray(grp.children)) return;
      for (let i = grp.children.length - 1; i >= 0; i--) {
        if (removeNames.includes(grp.children[i].name)) {
          grp.remove(grp.children[i]);
        }
      }
    });
  }

  setupGizmo() {
    this.gizmoBaseSize = 0.78;
    this.gizmoDisplayMode = 'universal'; // 'universal' (Kéo + Xoay đồng thời) | 'translate' | 'rotate' | 'scale' | 'hide'

    // 1. Register Rotation Rings Gizmo FIRST so clicking an inner rotation arc gets priority cleanly over arrow shafts
    this.rotateGizmo = new THREE.TransformControls(this.camera, this.renderer.domElement);
    this.rotateGizmo.setMode('rotate');
    this.rotateGizmo.setSize(this.gizmoBaseSize * 0.66);
    this.rotateGizmo.setSpace('world');
    this._pruneGizmoHandles(this.rotateGizmo, 'rotate', ['E', 'XYZE']);
    this._applyRoboticsGizmoColors(this.rotateGizmo);

    // 2. Primary Translation / Solo Gizmo
    this.gizmo = new THREE.TransformControls(this.camera, this.renderer.domElement);
    this.gizmo.setMode('translate');
    this.gizmo.setSize(this.gizmoBaseSize);
    this.gizmo.setSpace('world');
    this._pruneGizmoHandles(this.gizmo, 'translate', ['XYZ', 'XY', 'YZ', 'XZ']);
    this._applyRoboticsGizmoColors(this.gizmo);

    // Coordinate dragging between rotateGizmo, gizmo, and OrbitControls
    this.rotateGizmo.addEventListener('dragging-changed', (event) => {
      this.isGizmoDragging = event.value;
      this.controls.enabled = !event.value;
      this.gizmo.enabled = !event.value;
      if (this.onGizmoDragging) this.onGizmoDragging(event.value);
    });

    this.rotateGizmo.addEventListener('change', () => {
      if (this.onGizmoChange && this.rotateGizmo.object && this.isGizmoDragging) {
        this.onGizmoChange(this.rotateGizmo.object);
      }
    });

    this.gizmo.addEventListener('dragging-changed', (event) => {
      this.isGizmoDragging = event.value;
      this.controls.enabled = !event.value;
      this.rotateGizmo.enabled = !event.value && (this.gizmoDisplayMode === 'universal');
      if (this.onGizmoDragging) this.onGizmoDragging(event.value);
    });

    this.gizmo.addEventListener('change', () => {
      if (this.onGizmoChange && this.gizmo.object && this.isGizmoDragging) {
        this.onGizmoChange(this.gizmo.object);
      }
    });

    // Ensure hover highlight never lights up both an arrow and a rotation ring at once
    this.renderer.domElement.addEventListener('pointermove', () => {
      if (!this.isGizmoDragging && this.gizmoDisplayMode === 'universal' && this.rotateGizmo.axis && this.gizmo.axis) {
        this.gizmo.axis = null;
      }
    });

    this.scene.add(this.rotateGizmo);
    this.scene.add(this.gizmo);
  }

  /* --------- Projection Mode (Perspective / Orthographic) --------- */
  setProjectionMode(mode) {
    const targetMode = mode === 'ortho' ? 'ortho' : 'persp';
    if (this.projectionMode === targetMode) return;

    const oldCam = this.camera;
    const tgt = this.controls.target.clone();
    const dist = oldCam.position.distanceTo(tgt);

    this.projectionMode = targetMode;
    if (targetMode === 'ortho') {
      const fovRad = THREE.MathUtils.degToRad(this.perspCamera.fov);
      const viewH = Math.max(120, 2 * dist * Math.tan(fovRad / 2));
      const aspect = this.width / this.height;
      this.orthoCamera.left = (-viewH * aspect) / 2;
      this.orthoCamera.right = (viewH * aspect) / 2;
      this.orthoCamera.top = viewH / 2;
      this.orthoCamera.bottom = -viewH / 2;
      this.orthoCamera.zoom = 1;
      this.orthoCamera.position.copy(oldCam.position);
      this.orthoCamera.quaternion.copy(oldCam.quaternion);
      this.orthoCamera.updateProjectionMatrix();
      this.camera = this.orthoCamera;
    } else {
      const viewH = (this.orthoCamera.top - this.orthoCamera.bottom) / Math.max(0.05, this.orthoCamera.zoom);
      const fovRad = THREE.MathUtils.degToRad(this.perspCamera.fov);
      const newDist = Math.max(80, viewH / (2 * Math.tan(fovRad / 2)));
      const dir = oldCam.position.clone().sub(tgt).normalize();
      this.perspCamera.position.copy(tgt).addScaledVector(dir, newDist);
      this.perspCamera.quaternion.copy(oldCam.quaternion);
      this.perspCamera.updateProjectionMatrix();
      this.camera = this.perspCamera;
    }

    this.controls.object = this.camera;
    this.controls.target.copy(tgt);
    this.controls.update();
    if (this.gizmo) {
      this.gizmo.camera = this.camera;
    }
    if (this.rotateGizmo) {
      this.rotateGizmo.camera = this.camera;
    }
  }

  /* --------- Standard CAD Fit / Zoom to Object --------- */
  fitViewToObject(object) {
    if (!object) return;
    const box = new THREE.Box3().setFromObject(object);
    if (box.isEmpty()) {
      this.setCameraView('iso');
      return;
    }
    const center = box.getCenter(new THREE.Vector3());
    const size = box.getSize(new THREE.Vector3());
    const maxDim = Math.max(size.x, size.y, size.z, 120);
    const dir = this.camera.position.clone().sub(this.controls.target);
    if (dir.lengthSq() < 1e-4) dir.set(1, 0.8, 1);
    dir.normalize();

    if (this.projectionMode === 'ortho') {
      const aspect = this.width / this.height;
      const viewH = maxDim * 1.6;
      this.orthoCamera.left = (-viewH * aspect) / 2;
      this.orthoCamera.right = (viewH * aspect) / 2;
      this.orthoCamera.top = viewH / 2;
      this.orthoCamera.bottom = -viewH / 2;
      this.orthoCamera.zoom = 1;
      this.orthoCamera.updateProjectionMatrix();
      this.camera.position.copy(center).addScaledVector(dir, maxDim * 2.2);
    } else {
      const fovRad = THREE.MathUtils.degToRad(this.perspCamera.fov);
      const dist = (maxDim * 0.85) / Math.tan(fovRad / 2);
      this.camera.position.copy(center).addScaledVector(dir, Math.max(180, dist));
    }
    this.controls.target.copy(center);
    this.controls.update();
  }

  /* --------- CAD-Standard Dimension / Measure Tool (Point, Edge, Face) --------- */
  setMeasureMode(enabled) {
    this.measureMode = !!enabled;
    this.canvas.style.cursor = this.measureMode ? 'crosshair' : 'default';
    if (!this.measureMode) {
      this._clearGroup(this.measureHoverGroup);
      this._measureLastHoverKey = '';
      this._clearPendingMeasure();
      this.onMeasureHover?.(null);
    }
    this._emitMeasureState();
  }

  setMeasurePickMode(mode) {
    if (!['auto', 'point', 'edge', 'face'].includes(mode)) return;
    this.measurePickMode = mode;
    this._clearGroup(this.measureHoverGroup);
    this._measureLastHoverKey = '';
    this.onMeasureHover?.(null);
    this._emitMeasureState();
  }

  setMeasureSnap(enabled) {
    this.measureSnapEnabled = !!enabled;
    this._clearGroup(this.measureHoverGroup);
    this._measureLastHoverKey = '';
  }

  _clearGroup(group) {
    if (!group) return;
    while (group.children.length > 0) {
      const ch = group.children[0];
      ch.traverse?.((n) => {
        if (n.geometry) n.geometry.dispose();
        if (n.material) {
          if (n.material.map) n.material.map.dispose();
          n.material.dispose();
        }
      });
      group.remove(ch);
    }
  }

  cancelPendingMeasure() {
    if (!this.measurePendingEntity) return false;
    this._clearPendingMeasure();
    this._emitMeasureState();
    return true;
  }

  _clearPendingMeasure() {
    this.measurePendingEntity = null;
    this._clearGroup(this.measurePendingGroup);
  }

  deleteMeasure(id) {
    const idx = this.measures.findIndex(m => m.id === id);
    if (idx === -1) return false;
    const rec = this.measures[idx];
    if (rec.group) {
      rec.group.traverse?.((n) => {
        if (n.geometry) n.geometry.dispose();
        if (n.material) {
          if (n.material.map) n.material.map.dispose();
          n.material.dispose();
        }
      });
      this.measureGroup.remove(rec.group);
    }
    this.measures.splice(idx, 1);
    this._emitMeasureState();
    if (this.onMeasureUpdate) {
      this.onMeasureUpdate(this.measures.length ? this.measures[this.measures.length - 1] : null);
    }
    return true;
  }

  clearMeasurePoints() {
    this._clearPendingMeasure();
    this._clearGroup(this.measureHoverGroup);
    this._clearGroup(this.measureGroup);
    this.measures = [];
    this.measureNextId = 1;
    this._measureLastHoverKey = '';
    this._emitMeasureState();
    if (this.onMeasureUpdate) {
      this.onMeasureUpdate(null);
    }
  }

  highlightMeasure(id, active) {
    const rec = this.measures.find(m => m.id === id);
    if (!rec || !rec.group) return;
    rec.group.traverse((n) => {
      if (n.isSprite) {
        if (active) n.scale.set(112, 28, 1);
        else n.scale.set(96, 24, 1);
      } else if (n.material && n.userData?.baseColor !== undefined) {
        n.material.color.setHex(active ? 0x00e5ff : n.userData.baseColor);
      }
    });
  }

  _emitMeasureState() {
    if (!this.onMeasureStateChange) return;
    this.onMeasureStateChange({
      mode: this.measurePickMode,
      pending: this.measurePendingEntity,
      measures: this.measures.map(m => ({
        id: m.id,
        typeLabel: m.typeLabel,
        valueText: m.valueText,
        detailText: m.detailText,
        dx: m.dx,
        dy: m.dy,
        dz: m.dz,
        angleDeg: m.angleDeg
      }))
    });
  }

  _toRob(v) {
    return { x: v.x, y: -v.z, z: v.y };
  }

  _round2(v) {
    return Math.round(v * 100) / 100;
  }

  _createDimensionLabelSprite(text, strokeColor = '#fbbf24', textColor = '#fef08a') {
    const canvas = document.createElement('canvas');
    canvas.width = 280;
    canvas.height = 68;
    const ctx = canvas.getContext('2d');
    ctx.fillStyle = 'rgba(9, 13, 19, 0.92)';
    ctx.strokeStyle = strokeColor;
    ctx.lineWidth = 4;
    ctx.beginPath();
    ctx.roundRect(6, 6, 268, 56, 12);
    ctx.fill();
    ctx.stroke();
    ctx.font = 'bold 25px Consolas, monospace';
    ctx.fillStyle = textColor;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(text, 140, 35);

    const tex = new THREE.CanvasTexture(canvas);
    const mat = new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true });
    const sp = new THREE.Sprite(mat);
    sp.scale.set(96, 24, 1);
    sp.renderOrder = 1004;
    return sp;
  }

  _getMeshFeatureEdges(mesh) {
    const geom = mesh?.geometry;
    if (!geom || !geom.attributes?.position) return null;
    if (this._edgeCache.has(geom)) return this._edgeCache.get(geom);
    try {
      const edgesGeom = new THREE.EdgesGeometry(geom, 22);
      const arr = edgesGeom.attributes.position.array;
      const copy = new Float32Array(arr);
      edgesGeom.dispose();
      this._edgeCache.set(geom, copy);
      return copy;
    } catch (_) {
      return null;
    }
  }

  _closestPointOnSegment(p, a, b, out) {
    const ab = b.clone().sub(a);
    const lenSq = ab.lengthSq();
    if (lenSq < 1e-10) return out.copy(a);
    const t = Math.max(0, Math.min(1, p.clone().sub(a).dot(ab) / lenSq));
    return out.copy(a).addScaledVector(ab, t);
  }

  _closestPointOnLine(p, a, b) {
    const ab = b.clone().sub(a);
    const lenSq = ab.lengthSq();
    if (lenSq < 1e-10) return { foot: a.clone(), t: 0 };
    const t = p.clone().sub(a).dot(ab) / lenSq;
    return { foot: a.clone().addScaledVector(ab, t), t };
  }

  _closestPointsSegments(p1, q1, p2, q2) {
    const d1 = q1.clone().sub(p1);
    const d2 = q2.clone().sub(p2);
    const r = p1.clone().sub(p2);
    const a = d1.dot(d1);
    const e = d2.dot(d2);
    const f = d2.dot(r);
    let s = 0, t = 0;
    const EPS = 1e-8;
    if (a <= EPS && e <= EPS) {
      return { c1: p1.clone(), c2: p2.clone() };
    }
    if (a <= EPS) {
      t = Math.max(0, Math.min(1, f / e));
    } else {
      const c = d1.dot(r);
      if (e <= EPS) {
        s = Math.max(0, Math.min(1, -c / a));
      } else {
        const b = d1.dot(d2);
        const denom = a * e - b * b;
        if (denom !== 0) {
          s = Math.max(0, Math.min(1, (b * f - c * e) / denom));
        }
        t = (b * s + f) / e;
        if (t < 0) {
          t = 0;
          s = Math.max(0, Math.min(1, -c / a));
        } else if (t > 1) {
          t = 1;
          s = Math.max(0, Math.min(1, (b - c) / a));
        }
      }
    }
    return {
      c1: p1.clone().addScaledVector(d1, s),
      c2: p2.clone().addScaledVector(d2, t)
    };
  }

  _extractVertexCandidate(hit, tol) {
    const posAttr = hit.object.geometry?.attributes?.position;
    if (!posAttr || !hit.face) return null;
    hit.object.updateMatrixWorld(true);
    const mW = hit.object.matrixWorld;
    const idxs = [hit.face.a, hit.face.b, hit.face.c];
    let best = null;
    let bestDist = tol;
    const v = new THREE.Vector3();
    for (const idx of idxs) {
      v.fromBufferAttribute(posAttr, idx).applyMatrix4(mW);
      const d = v.distanceTo(hit.point);
      if (d < bestDist) {
        bestDist = d;
        best = v.clone();
      }
    }
    if (!best) return null;
    return {
      kind: 'point',
      snapped: true,
      point: best,
      distToHit: bestDist,
      key: `pt_${hit.object.uuid}_${Math.round(best.x * 10)}_${Math.round(best.y * 10)}_${Math.round(best.z * 10)}`
    };
  }

  _extractEdgeCandidate(hit, tol) {
    const mesh = hit.object;
    const geom = mesh?.geometry;
    if (!geom || !geom.attributes?.position) return null;
    mesh.updateMatrixWorld(true);
    const mW = mesh.matrixWorld;
    const featureEdges = this._getMeshFeatureEdges(mesh);

    let bestA = null, bestB = null, bestDist = tol;
    const a = new THREE.Vector3();
    const b = new THREE.Vector3();
    const cp = new THREE.Vector3();

    if (featureEdges && featureEdges.length >= 6 && featureEdges.length <= 72000) {
      for (let i = 0; i < featureEdges.length; i += 6) {
        a.set(featureEdges[i], featureEdges[i + 1], featureEdges[i + 2]).applyMatrix4(mW);
        b.set(featureEdges[i + 3], featureEdges[i + 4], featureEdges[i + 5]).applyMatrix4(mW);
        // Quick AABB reject
        const minX = Math.min(a.x, b.x) - bestDist;
        const maxX = Math.max(a.x, b.x) + bestDist;
        if (hit.point.x < minX || hit.point.x > maxX) continue;
        const minY = Math.min(a.y, b.y) - bestDist;
        const maxY = Math.max(a.y, b.y) + bestDist;
        if (hit.point.y < minY || hit.point.y > maxY) continue;
        const minZ = Math.min(a.z, b.z) - bestDist;
        const maxZ = Math.max(a.z, b.z) + bestDist;
        if (hit.point.z < minZ || hit.point.z > maxZ) continue;

        this._closestPointOnSegment(hit.point, a, b, cp);
        const d = cp.distanceTo(hit.point);
        if (d < bestDist) {
          bestDist = d;
          bestA = a.clone();
          bestB = b.clone();
        }
      }
    }

    // Fallback to hovered triangle's nearest edge in explicit edge mode
    if (!bestA && this.measurePickMode === 'edge' && hit.face) {
      const posAttr = geom.attributes.position;
      const triPts = [
        new THREE.Vector3().fromBufferAttribute(posAttr, hit.face.a).applyMatrix4(mW),
        new THREE.Vector3().fromBufferAttribute(posAttr, hit.face.b).applyMatrix4(mW),
        new THREE.Vector3().fromBufferAttribute(posAttr, hit.face.c).applyMatrix4(mW)
      ];
      const pairs = [[0, 1], [1, 2], [2, 0]];
      let fallbackD = Infinity;
      for (const [i0, i1] of pairs) {
        this._closestPointOnSegment(hit.point, triPts[i0], triPts[i1], cp);
        const d = cp.distanceTo(hit.point);
        if (d < fallbackD) {
          fallbackD = d;
          bestDist = d;
          bestA = triPts[i0].clone();
          bestB = triPts[i1].clone();
        }
      }
    }

    if (!bestA || !bestB) return null;
    const length = bestA.distanceTo(bestB);
    if (length < 1e-4) return null;
    const dir = bestB.clone().sub(bestA).normalize();
    const mid = bestA.clone().add(bestB).multiplyScalar(0.5);
    return {
      kind: 'edge',
      a: bestA,
      b: bestB,
      mid,
      dir,
      length,
      distToHit: bestDist,
      key: `edge_${mesh.uuid}_${Math.round(mid.x * 10)}_${Math.round(mid.y * 10)}_${Math.round(mid.z * 10)}_${Math.round(length * 10)}`
    };
  }

  _extractFaceCandidate(hit) {
    const mesh = hit.object;
    const geom = mesh?.geometry;
    if (!geom || !geom.attributes?.position || !hit.face) return null;
    mesh.updateMatrixWorld(true);
    const mW = mesh.matrixWorld;
    const pos = geom.attributes.position;
    const index = geom.index;
    const triCount = index ? Math.floor(index.count / 3) : Math.floor(pos.count / 3);
    const getIdx = (t, k) => index ? index.getX(t * 3 + k) : (t * 3 + k);

    const vA = new THREE.Vector3(), vB = new THREE.Vector3(), vC = new THREE.Vector3();
    const e1 = new THREE.Vector3(), e2 = new THREE.Vector3(), nrm = new THREE.Vector3();
    const loadTri = (t) => {
      vA.fromBufferAttribute(pos, getIdx(t, 0)).applyMatrix4(mW);
      vB.fromBufferAttribute(pos, getIdx(t, 1)).applyMatrix4(mW);
      vC.fromBufferAttribute(pos, getIdx(t, 2)).applyMatrix4(mW);
      e1.subVectors(vB, vA);
      e2.subVectors(vC, vA);
      nrm.crossVectors(e1, e2);
      const area = nrm.length() * 0.5;
      if (area > 1e-8) nrm.normalize();
      return area;
    };

    const startTri = hit.faceIndex ?? 0;
    const startArea = loadTri(startTri);
    const refNormal = nrm.clone();
    const refD = refNormal.dot(vA);

    let selectedTris = [startTri];
    let isCurved = false;

    if (triCount <= 20000) {
      // Collect all coplanar triangles sharing normal & plane, then BFS connected patch via quantized vertices
      const coplanar = [];
      const coplanarSet = new Set();
      const vKey = (v) => `${Math.round(v.x * 10)},${Math.round(v.y * 10)},${Math.round(v.z * 10)}`;
      const vertToTris = new Map();

      for (let t = 0; t < triCount; t++) {
        const area = loadTri(t);
        if (area < 1e-6) continue;
        if (nrm.dot(refNormal) > 0.998 && Math.abs(nrm.dot(vA) - refD) < 0.35 && Math.abs(refNormal.dot(vA) - refD) < 0.35) {
          coplanar.push(t);
          coplanarSet.add(t);
          const ks = [vKey(vA), vKey(vB), vKey(vC)];
          for (const k of ks) {
            let list = vertToTris.get(k);
            if (!list) { list = []; vertToTris.set(k, list); }
            list.push(t);
          }
        }
      }

      if (coplanarSet.has(startTri)) {
        const visited = new Set([startTri]);
        const queue = [startTri];
        let qIdx = 0;
        while (qIdx < queue.length && visited.size < 4000) {
          const cur = queue[qIdx++];
          loadTri(cur);
          const ks = [vKey(vA), vKey(vB), vKey(vC)];
          for (const k of ks) {
            const nbrs = vertToTris.get(k);
            if (!nbrs) continue;
            for (const nt of nbrs) {
              if (!visited.has(nt)) {
                visited.add(nt);
                queue.push(nt);
              }
            }
          }
        }
        selectedTris = queue;
      }
      if (selectedTris.length === 1 && startArea < 120 && triCount > 24) {
        isCurved = true;
      }
    }

    const triPositions = new Float32Array(selectedTris.length * 9);
    let totalArea = 0;
    const centroidSum = new THREE.Vector3();
    for (let i = 0; i < selectedTris.length; i++) {
      const t = selectedTris[i];
      const area = loadTri(t);
      const off = i * 9;
      triPositions[off] = vA.x; triPositions[off + 1] = vA.y; triPositions[off + 2] = vA.z;
      triPositions[off + 3] = vB.x; triPositions[off + 4] = vB.y; triPositions[off + 5] = vB.z;
      triPositions[off + 6] = vC.x; triPositions[off + 7] = vC.y; triPositions[off + 8] = vC.z;
      const tc = vA.clone().add(vB).add(vC).divideScalar(3);
      centroidSum.addScaledVector(tc, area);
      totalArea += area;
    }
    const centroid = totalArea > 1e-6 ? centroidSum.divideScalar(totalArea) : hit.point.clone();

    return {
      kind: 'face',
      normal: refNormal,
      point: hit.point.clone(),
      centroid,
      area: totalArea,
      isCurved,
      triPositions,
      triCount: selectedTris.length,
      key: `face_${mesh.uuid}_${Math.round(centroid.x * 2)}_${Math.round(centroid.y * 2)}_${Math.round(centroid.z * 2)}_${selectedTris.length}`
    };
  }

  _isMeasurableMesh(obj) {
    if (!obj || !obj.isMesh || !obj.geometry?.attributes?.position) return false;
    let cur = obj;
    while (cur) {
      if (cur.visible === false) return false;
      if (cur.userData?.ignoreMeasure) return false;
      if (cur.isArrowHelper) return false;
      cur = cur.parent;
    }
    return true;
  }

  _pickMeasureEntity(mouseNDC, allowFloor = false) {
    this.raycaster.setFromCamera(mouseNDC, this.camera);
    const visiblePickables = (this.pickableObjects || []).filter(o => o && o.visible !== false);
    const intersects = visiblePickables.length > 0 ? this.raycaster.intersectObjects(visiblePickables, true) : [];
    const hit = intersects.find(h => h.face && this._isMeasurableMesh(h.object));

    if (!hit) {
      if (allowFloor && (this.measurePickMode === 'auto' || this.measurePickMode === 'point')) {
        const plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
        const target = new THREE.Vector3();
        if (this.raycaster.ray.intersectPlane(plane, target)) {
          return {
            kind: 'point',
            snapped: false,
            point: target,
            key: `floor_${Math.round(target.x)}_${Math.round(target.z)}`
          };
        }
      }
      return null;
    }

    const camDist = this.camera.position.distanceTo(hit.point);
    const ptTol = Math.max(6, camDist * 0.016);
    const edgeTol = Math.max(7, camDist * 0.018);

    if (this.measurePickMode === 'point') {
      if (this.measureSnapEnabled) {
        const v = this._extractVertexCandidate(hit, ptTol * 1.4);
        if (v) return v;
      }
      return {
        kind: 'point',
        snapped: false,
        point: hit.point.clone(),
        key: `surf_${Math.round(hit.point.x)}_${Math.round(hit.point.y)}_${Math.round(hit.point.z)}`
      };
    }

    if (this.measurePickMode === 'edge') {
      return this._extractEdgeCandidate(hit, edgeTol * 2.2);
    }

    if (this.measurePickMode === 'face') {
      return this._extractFaceCandidate(hit);
    }

    // Auto mode: Vertex -> Edge -> Face
    if (this.measureSnapEnabled) {
      const v = this._extractVertexCandidate(hit, ptTol);
      if (v) return v;
    }
    const edge = this._extractEdgeCandidate(hit, edgeTol);
    if (edge) return edge;
    return this._extractFaceCandidate(hit);
  }

  _buildEntityHighlight(entity, colorHex = 0x00e5ff, opacity = 0.34) {
    const g = new THREE.Group();
    if (!entity) return g;

    if (entity.kind === 'point') {
      const s = new THREE.Mesh(
        new THREE.SphereGeometry(entity.snapped ? 4.4 : 3.5, 16, 16),
        new THREE.MeshBasicMaterial({ color: colorHex, depthTest: false })
      );
      s.position.copy(entity.point);
      s.renderOrder = 1003;
      g.add(s);
    } else if (entity.kind === 'edge') {
      const line = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints([entity.a, entity.b]),
        new THREE.LineBasicMaterial({ color: colorHex, depthTest: false })
      );
      line.renderOrder = 1002;
      const dotGeo = new THREE.SphereGeometry(3.0, 12, 12);
      const dotMat = new THREE.MeshBasicMaterial({ color: colorHex, depthTest: false });
      const d1 = new THREE.Mesh(dotGeo, dotMat); d1.position.copy(entity.a); d1.renderOrder = 1003;
      const d2 = new THREE.Mesh(dotGeo, dotMat); d2.position.copy(entity.b); d2.renderOrder = 1003;
      g.add(line, d1, d2);
    } else if (entity.kind === 'face' && entity.triPositions) {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(entity.triPositions, 3));
      geo.computeVertexNormals();
      const mat = new THREE.MeshBasicMaterial({
        color: colorHex,
        transparent: true,
        opacity,
        side: THREE.DoubleSide,
        depthWrite: false,
        polygonOffset: true,
        polygonOffsetFactor: -2,
        polygonOffsetUnits: -2
      });
      const m = new THREE.Mesh(geo, mat);
      m.renderOrder = 995;
      g.add(m);
    }
    return g;
  }

  _mkDot(pos, colorHex = 0xfbbf24, radius = 3.6) {
    const m = new THREE.Mesh(
      new THREE.SphereGeometry(radius, 14, 14),
      new THREE.MeshBasicMaterial({ color: colorHex, depthTest: false })
    );
    m.position.copy(pos);
    m.userData.baseColor = colorHex;
    m.renderOrder = 1001;
    return m;
  }

  _mkLine(a, b, colorHex = 0xfbbf24, dashed = false, opacity = 1.0) {
    const geo = new THREE.BufferGeometry().setFromPoints([a, b]);
    const mat = dashed
      ? new THREE.LineDashedMaterial({ color: colorHex, dashSize: 6, gapSize: 4, depthTest: false, transparent: opacity < 1, opacity })
      : new THREE.LineBasicMaterial({ color: colorHex, depthTest: false, transparent: opacity < 1, opacity });
    const l = new THREE.Line(geo, mat);
    if (dashed) l.computeLineDistances();
    l.userData.baseColor = colorHex;
    l.renderOrder = dashed ? 998 : 1000;
    return l;
  }

  _registerMeasure(rec) {
    rec.id = this.measureNextId++;
    this.measureGroup.add(rec.group);
    this.measures.push(rec);
    this._emitMeasureState();
    this.onMeasureUpdate?.(rec);
    return rec;
  }

  savePendingEntityMeasure() {
    const e = this.measurePendingEntity;
    if (!e) return false;
    this._clearPendingMeasure();

    if (e.kind === 'edge') {
      const g = new THREE.Group();
      const len = e.length;
      const rA = this._toRob(e.a);
      const rB = this._toRob(e.b);
      const dx = this._round2(rB.x - rA.x);
      const dy = this._round2(rB.y - rA.y);
      const dz = this._round2(rB.z - rA.z);
      g.add(
        this._mkDot(e.a, 0x38bdf8, 3.6),
        this._mkDot(e.b, 0x38bdf8, 3.6),
        this._mkLine(e.a, e.b, 0x38bdf8, false)
      );
      const lbl = this._createDimensionLabelSprite(`${len.toFixed(2)} mm`, '#38bdf8', '#e0f2fe');
      lbl.position.copy(e.mid).add(new THREE.Vector3(0, 14, 0));
      g.add(lbl);
      this._registerMeasure({
        group: g,
        typeLabel: 'Cạnh',
        valueText: `${len.toFixed(2)} mm`,
        detailText: `ΔX:${dx} | ΔY:${dy} | ΔZ:${dz}`,
        dx, dy, dz,
        distMm: this._round2(len)
      });
      return true;
    }

    if (e.kind === 'face') {
      const g = new THREE.Group();
      g.add(this._buildEntityHighlight(e, 0xfbbf24, 0.25));
      g.add(this._mkDot(e.centroid, 0xfbbf24, 3.8));
      const areaVal = Math.round(e.area * 10) / 10;
      const lbl = this._createDimensionLabelSprite(`S=${areaVal.toFixed(1)} mm²`, '#fbbf24', '#fef08a');
      lbl.position.copy(e.centroid).addScaledVector(e.normal, 18);
      g.add(lbl);
      const nRob = this._toRob(e.normal);
      this._registerMeasure({
        group: g,
        typeLabel: e.isCurved ? 'Mặt cong' : 'Mặt phẳng',
        valueText: `${areaVal.toFixed(1)} mm²`,
        detailText: `n=(${nRob.x.toFixed(2)}, ${nRob.y.toFixed(2)}, ${nRob.z.toFixed(2)})`,
        dx: 0, dy: 0, dz: 0
      });
      return true;
    }
    return false;
  }

  _commitPairMeasure(e1, e2) {
    const g = new THREE.Group();
    let p1 = null, p2 = null, typeLabel = '', valueText = '', detailText = '', angleDeg = null;
    let stroke = '#fbbf24', textCol = '#fef08a';

    // Helper: sort pair by kind priority (point < edge < face)
    const order = { point: 0, edge: 1, face: 2 };
    if (order[e1.kind] > order[e2.kind]) {
      const tmp = e1; e1 = e2; e2 = tmp;
    }

    if (e1.kind === 'point' && e2.kind === 'point') {
      p1 = e1.point.clone();
      p2 = e2.point.clone();
      typeLabel = 'Điểm-Điểm';
      const dist = p1.distanceTo(p2);
      valueText = `${dist.toFixed(2)} mm`;
      const px = new THREE.Vector3(p2.x, p1.y, p1.z);
      const pxy = new THREE.Vector3(p2.x, p1.y, p2.z);
      g.add(
        this._mkLine(p1, px, 0xff5252, true, 0.72),
        this._mkLine(px, pxy, 0x4ade80, true, 0.72),
        this._mkLine(pxy, p2, 0x38bdf8, true, 0.72)
      );
    } else if (e1.kind === 'point' && e2.kind === 'edge') {
      const { foot, t } = this._closestPointOnLine(e1.point, e2.a, e2.b);
      p1 = e1.point.clone();
      p2 = foot;
      typeLabel = 'Điểm-Cạnh';
      const dist = p1.distanceTo(p2);
      valueText = `${dist.toFixed(2)} mm`;
      g.add(this._buildEntityHighlight(e2, 0x38bdf8, 0.2));
      if (t < 0 || t > 1) {
        const anchor = t < 0 ? e2.a : e2.b;
        g.add(this._mkLine(anchor, foot, 0x38bdf8, true, 0.7));
      }
      stroke = '#38bdf8'; textCol = '#e0f2fe';
    } else if (e1.kind === 'point' && e2.kind === 'face') {
      const signed = e1.point.clone().sub(e2.centroid).dot(e2.normal);
      p1 = e1.point.clone();
      p2 = e1.point.clone().addScaledVector(e2.normal, -signed);
      typeLabel = 'Điểm-Mặt (⊥)';
      const dist = Math.abs(signed);
      valueText = `${dist.toFixed(2)} mm`;
      g.add(this._buildEntityHighlight(e2, 0x34d399, 0.2));
      g.add(this._mkLine(p2, e2.centroid, 0x34d399, true, 0.45));
      stroke = '#34d399'; textCol = '#d1fae5';
    } else if (e1.kind === 'edge' && e2.kind === 'edge') {
      const dot = Math.min(1, Math.abs(e1.dir.dot(e2.dir)));
      angleDeg = this._round2(THREE.MathUtils.radToDeg(Math.acos(dot)));
      g.add(this._buildEntityHighlight(e1, 0x38bdf8, 0.2));
      g.add(this._buildEntityHighlight(e2, 0x38bdf8, 0.2));
      if (angleDeg < 1.5) {
        const { foot } = this._closestPointOnLine(e1.mid, e2.a, e2.b);
        p1 = e1.mid.clone();
        p2 = foot;
        typeLabel = 'Cạnh-Cạnh (∥)';
        valueText = `${p1.distanceTo(p2).toFixed(2)} mm`;
      } else {
        const { c1, c2 } = this._closestPointsSegments(e1.a, e1.b, e2.a, e2.b);
        p1 = c1;
        p2 = c2;
        typeLabel = 'Cạnh-Cạnh';
        valueText = `${p1.distanceTo(p2).toFixed(2)} mm · ${angleDeg.toFixed(1)}°`;
      }
      stroke = '#38bdf8'; textCol = '#e0f2fe';
    } else if (e1.kind === 'edge' && e2.kind === 'face') {
      const sinPhi = Math.min(1, Math.abs(e1.dir.dot(e2.normal)));
      angleDeg = this._round2(THREE.MathUtils.radToDeg(Math.asin(sinPhi)));
      g.add(this._buildEntityHighlight(e1, 0x38bdf8, 0.2));
      g.add(this._buildEntityHighlight(e2, 0x34d399, 0.2));
      const dA = e1.a.clone().sub(e2.centroid).dot(e2.normal);
      const dB = e1.b.clone().sub(e2.centroid).dot(e2.normal);
      const src = Math.abs(dA) <= Math.abs(dB) ? e1.a : e1.b;
      const dUse = Math.abs(dA) <= Math.abs(dB) ? dA : dB;
      p1 = src.clone();
      p2 = src.clone().addScaledVector(e2.normal, -dUse);
      if (angleDeg < 1.5) {
        typeLabel = 'Cạnh-Mặt (∥)';
        valueText = `${Math.abs(dUse).toFixed(2)} mm`;
      } else {
        typeLabel = 'Cạnh-Mặt';
        valueText = `${Math.abs(dUse).toFixed(2)} mm · ${angleDeg.toFixed(1)}°`;
      }
      stroke = '#34d399'; textCol = '#d1fae5';
    } else if (e1.kind === 'face' && e2.kind === 'face') {
      const dot = Math.min(1, Math.abs(e1.normal.dot(e2.normal)));
      angleDeg = this._round2(THREE.MathUtils.radToDeg(Math.acos(dot)));
      g.add(this._buildEntityHighlight(e1, 0x34d399, 0.18));
      g.add(this._buildEntityHighlight(e2, 0xa78bfa, 0.18));
      if (angleDeg < 1.5) {
        const signed = e2.centroid.clone().sub(e1.centroid).dot(e1.normal);
        p1 = e1.centroid.clone();
        p2 = e1.centroid.clone().addScaledVector(e1.normal, signed);
        typeLabel = 'Mặt-Mặt (∥)';
        valueText = `${Math.abs(signed).toFixed(2)} mm`;
        g.add(this._mkLine(p2, e2.centroid, 0xa78bfa, true, 0.55));
      } else {
        p1 = e1.centroid.clone();
        p2 = e2.centroid.clone();
        typeLabel = 'Mặt-Mặt';
        valueText = `${angleDeg.toFixed(1)}° · ${p1.distanceTo(p2).toFixed(1)} mm`;
      }
      stroke = '#a78bfa'; textCol = '#ede9fe';
    }

    const r1 = this._toRob(p1);
    const r2 = this._toRob(p2);
    const dx = this._round2(r2.x - r1.x);
    const dy = this._round2(r2.y - r1.y);
    const dz = this._round2(r2.z - r1.z);
    const distMm = this._round2(p1.distanceTo(p2));

    if (!detailText) {
      detailText = `ΔX:${dx} | ΔY:${dy} | ΔZ:${dz}`;
      if (angleDeg !== null && angleDeg >= 1.5) detailText += ` | ∠${angleDeg.toFixed(1)}°`;
    }

    const colorHex = new THREE.Color(stroke).getHex();
    g.add(this._mkDot(p1, colorHex, 3.6), this._mkDot(p2, colorHex, 3.6), this._mkLine(p1, p2, colorHex, false));

    const mid = p1.clone().add(p2).multiplyScalar(0.5);
    const lbl = this._createDimensionLabelSprite(valueText, stroke, textCol);
    lbl.position.copy(mid).add(new THREE.Vector3(0, 14, 0));
    g.add(lbl);

    this._registerMeasure({ group: g, typeLabel, valueText, detailText, dx, dy, dz, angleDeg, distMm });
  }

  handleMeasureEntityClick(entity) {
    if (!entity) return;
    if (!this.measurePendingEntity) {
      this.measurePendingEntity = entity;
      this._clearGroup(this.measurePendingGroup);
      this.measurePendingGroup.add(this._buildEntityHighlight(entity, 0xfbbf24, 0.36));
      this._emitMeasureState();
      return;
    }

    // If user clicks exact same edge again, save its length immediately
    if (entity.kind === 'edge' && this.measurePendingEntity.kind === 'edge' && entity.key === this.measurePendingEntity.key) {
      this.savePendingEntityMeasure();
      return;
    }
    // If user clicks exact same face again, save its area immediately
    if (entity.kind === 'face' && this.measurePendingEntity.kind === 'face' && entity.key === this.measurePendingEntity.key) {
      this.savePendingEntityMeasure();
      return;
    }

    const first = this.measurePendingEntity;
    this._clearPendingMeasure();
    this._commitPairMeasure(first, entity);
  }

  setupRaycasterEvents() {
    this.canvas.addEventListener('pointerdown', (e) => {
      if (e.button !== 0) return;
      this.pointerDownPos.set(e.clientX, e.clientY);
    });

    this.canvas.addEventListener('pointermove', (e) => {
      if (!this.measureMode || this.isGizmoDragging) return;
      const now = performance.now();
      if (now - this._lastHoverMoveAt < 32) return;
      this._lastHoverMoveAt = now;

      const rect = this.canvas.getBoundingClientRect();
      const mouse = new THREE.Vector2(
        ((e.clientX - rect.left) / rect.width) * 2 - 1,
        -((e.clientY - rect.top) / rect.height) * 2 + 1
      );
      const ent = this._pickMeasureEntity(mouse, false);
      const key = ent ? ent.key : '';
      if (key !== this._measureLastHoverKey) {
        this._measureLastHoverKey = key;
        this._clearGroup(this.measureHoverGroup);
        if (ent) {
          this.measureHoverGroup.add(this._buildEntityHighlight(ent, 0x00e5ff, 0.3));
        }
        this.onMeasureHover?.(ent);
      }
    });

    this.canvas.addEventListener('pointerup', (e) => {
      if (e.button !== 0 || this.isGizmoDragging) return;
      const dx = e.clientX - this.pointerDownPos.x;
      const dy = e.clientY - this.pointerDownPos.y;
      if (Math.hypot(dx, dy) > 5) return;

      const rect = this.canvas.getBoundingClientRect();
      const mouse = new THREE.Vector2(
        ((e.clientX - rect.left) / rect.width) * 2 - 1,
        -((e.clientY - rect.top) / rect.height) * 2 + 1
      );

      if (this.measureMode) {
        const ent = this._pickMeasureEntity(mouse, true);
        if (ent) this.handleMeasureEntityClick(ent);
        return;
      }

      this.raycaster.setFromCamera(mouse, this.camera);
      const visiblePickables = (this.pickableObjects || []).filter(o => o && o.visible !== false);
      const intersects = visiblePickables.length > 0 ? this.raycaster.intersectObjects(visiblePickables, true) : [];

      for (const hit of intersects) {
        if (!hit.object || hit.object.visible === false) continue;
        let cur = hit.object;
        while (cur) {
          if (cur.userData && cur.userData.linkIndex !== undefined) {
            if (this.onPartSelected3D) {
              this.onPartSelected3D({ type: 'robot_link', index: cur.userData.linkIndex });
            }
            return;
          }
          if (cur.userData && cur.userData.workcellIndex !== undefined) {
            if (this.onPartSelected3D) {
              this.onPartSelected3D({ type: 'workcell', index: cur.userData.workcellIndex });
            }
            return;
          }
          cur = cur.parent;
        }
      }

      if (this.onPartSelected3D) {
        this.onPartSelected3D(null);
      }
    });
  }

  setPickableObjects(objectsArray) {
    this.pickableObjects = objectsArray;
  }

  setGizmoSize(size) {
    const s = Math.max(0.25, Math.min(2.0, parseFloat(size) || 0.78));
    this.gizmoBaseSize = s;
    if (this.gizmo) {
      this.gizmo.setSize(s);
    }
    if (this.rotateGizmo) {
      this.rotateGizmo.setSize(s * 0.66);
    }
  }

  _syncGizmoAttachment() {
    if (!this.currentGizmoObject || this.gizmoDisplayMode === 'hide') {
      this.gizmo.detach();
      this.gizmo.enabled = false;
      this.rotateGizmo.detach();
      this.rotateGizmo.enabled = false;
      return;
    }

    if (this.gizmoDisplayMode === 'universal') {
      this.gizmo.setMode('translate');
      this.gizmo.enabled = true;
      this.gizmo.attach(this.currentGizmoObject);

      this.rotateGizmo.setMode('rotate');
      this.rotateGizmo.enabled = true;
      this.rotateGizmo.attach(this.currentGizmoObject);
    } else {
      this.rotateGizmo.detach();
      this.rotateGizmo.enabled = false;

      this.gizmo.setMode(this.gizmoDisplayMode);
      this.gizmo.enabled = true;
      this.gizmo.attach(this.currentGizmoObject);
    }
  }

  setGizmoMode(mode) {
    this.gizmoDisplayMode = mode || 'universal';
    this._syncGizmoAttachment();
    // Show fallback part axes ONLY when Gizmo is hidden ('hide'), avoiding duplicate overlapping arrows!
    if (window.app?.robot) {
      window.app.robot.setPartFallbackAxesVisible?.(this.gizmoDisplayMode === 'hide');
    }
  }

  attachGizmoTo(object) {
    this.currentGizmoObject = object || null;
    if (this.gizmoDisplayMode === 'hide' && object) {
      this.gizmoDisplayMode = 'universal';
    }
    this._syncGizmoAttachment();
  }

  detachGizmo() {
    this.currentGizmoObject = null;
    this.gizmo.detach();
    this.rotateGizmo?.detach();
  }

  setCameraView(view) {
    const tgt = this.controls.target.clone();
    const dist = Math.max(420, this.camera.position.distanceTo(tgt) || 750);
    switch (view) {
      case 'iso':
        this.camera.position.set(tgt.x + dist * 0.62, tgt.y + dist * 0.56, tgt.z + dist * 0.62);
        break;
      case 'top':
        this.camera.position.set(tgt.x, tgt.y + dist, tgt.z + 0.5);
        break;
      case 'bottom':
        this.camera.position.set(tgt.x, tgt.y - dist, tgt.z + 0.5);
        break;
      case 'front':
        this.camera.position.set(tgt.x, tgt.y, tgt.z + dist);
        break;
      case 'back':
        this.camera.position.set(tgt.x, tgt.y, tgt.z - dist);
        break;
      case 'right':
        this.camera.position.set(tgt.x + dist, tgt.y, tgt.z);
        break;
      case 'left':
        this.camera.position.set(tgt.x - dist, tgt.y, tgt.z);
        break;
    }
    this.controls.update();
  }

  onResize() {
    if (!this.canvas.parentElement) return;
    this.width = Math.max(100, this.canvas.parentElement.clientWidth);
    this.height = Math.max(100, this.canvas.parentElement.clientHeight);
    const aspect = this.width / this.height;
    this.perspCamera.aspect = aspect;
    this.perspCamera.updateProjectionMatrix();
    const viewH = this.orthoCamera.top - this.orthoCamera.bottom;
    this.orthoCamera.left = (-viewH * aspect) / 2;
    this.orthoCamera.right = (viewH * aspect) / 2;
    this.orthoCamera.updateProjectionMatrix();
    this.renderer.setSize(this.width, this.height);
  }

  animate() {
    requestAnimationFrame(this.animate);
    this.controls.update();

    // Main viewport pass
    this.renderer.setViewport(0, 0, this.width, this.height);
    this.renderer.setScissorTest(false);
    this.renderer.clear();
    this.renderer.render(this.scene, this.camera);

    // Corner orientation axis triad pass (bottom-right, 108×108 px)
    if (this.triadScene && this.triadCamera) {
      const size = Math.min(108, Math.floor(Math.min(this.width, this.height) * 0.25));
      const pad = 12;
      this.triadRoot.quaternion.copy(this.camera.quaternion).invert();
      this.renderer.clearDepth();
      this.renderer.setScissorTest(true);
      this.renderer.setViewport(this.width - size - pad, pad, size, size);
      this.renderer.setScissor(this.width - size - pad, pad, size, size);
      this.renderer.render(this.triadScene, this.triadCamera);
      this.renderer.setScissorTest(false);
    }
  }
}
