/**
 * LAKRobo6 Robot 3D Model & Dynamic DH Kinematic Hierarchy (LAKRobo6-API)
 * Right-Handed Robotics Z-up Coordinate Mapping:
 *   Three.js +X = Robotics +X (Đỏ)
 *   Three.js -Z = Robotics +Y (Xanh lá)
 *   Three.js +Y = Robotics +Z (Xanh dương - hướng lên)
 *
 * Two-Level Part Transform:
 * 1. Gốc Riêng Của STL (Pivot): pivot_dx, pivot_dy, pivot_dz, pivot_rx, pivot_ry, pivot_rz
 *    -> Dịch/xoay khối STL tương đối so với Gốc 2 (🟡), cho phép chỉnh lại vị trí Gốc 2 trên file STL.
 * 2. Di chuyển STL + Gốc STL theo Gốc Fix (⚪ 0,0,0): dx, dy, dz, rx, ry, rz, scale
 *    -> Di chuyển cả STL + Gốc 2 cùng nhau so với Gốc Cố Định (0,0,0).
 */
class RobotModel {
  constructor(scene) {
    this.scene = scene;
    this.joints = [0, 0, 0, 0, 0, 0];
    this.simHomeOffsets = [0, 0, 0, 0, 0, 0];
    this.homeBackoffOffsets = [0, 0, 0, 0, 0, 0];
    this.hasCustomSimHome = false;
    this.robotType = 'articulated_6dof';
    this.appToHwSign = [-1, 1, -1, 1, -1, 1];
    this.tcpOffset = { x: 0, y: 0, z: 65, roll: 0, pitch: 0, yaw: 0 };
    this.activeToolProfile = null;
    this.gripperOpeningMm = 60.0;
    this.gripperMaxMm = 60.0;
    this.showTcpGripperVisual = true;
    this.defaultToolJawGroups = [];
    this.tcpGripperJaws = [];
    this.mountedJawNeg = null;
    this.mountedJawPos = null;
    this._toolLoadSeq = 0;
    this.selectedLinkIndex = -1;
    this.showDHJointFrames = false;

    this.dhTable = [
      { joint: 1, name: "J1 (Shoulder Base)", a: 0.0,   alpha_deg: 90.0,  d: 118.0, offset_deg: 0.0,  min_deg: 0.0,    max_deg: 300.0, rot_axis: "z" },
      { joint: 2, name: "J2 (Upper Arm)",     a: 145.0, alpha_deg: 0.0,   d: 0.0,   offset_deg: 90.0, min_deg: 0.0,    max_deg: 130.0, rot_axis: "y" },
      { joint: 3, name: "J3 (Elbow)",         a: 0.0,   alpha_deg: 90.0,  d: 0.0,   offset_deg: 0.0,  min_deg: 0.0,    max_deg: 200.0, rot_axis: "y" },
      { joint: 4, name: "J4 (Forearm)",       a: 0.0,   alpha_deg: -90.0, d: 175.0, offset_deg: 0.0,  min_deg: -180.0, max_deg: 180.0, rot_axis: "z" },
      { joint: 5, name: "J5 (Wrist)",         a: 0.0,   alpha_deg: 90.0,  d: 0.0,   offset_deg: 0.0,  min_deg: 0.0,    max_deg: 300.0, rot_axis: "y" },
      { joint: 6, name: "J6 (Flange)",        a: 0.0,   alpha_deg: 0.0,   d: 70.0,  offset_deg: 0.0,  min_deg: -180.0, max_deg: 180.0, rot_axis: "z" }
    ];

    this.linkOffsets = [
      { link: 0, name: "Part 0: Đế Robot (Base)",        dx: 0, dy: 0, dz: 0, rx: 0, ry: 0, rz: 0, pivot_dx: 0, pivot_dy: 0, pivot_dz: 0, pivot_rx: 0, pivot_ry: 0, pivot_rz: 0, scale: 1.0, coord_mode: "dh_joint", align_mode: "cad", stl_up_axis: "z", rot_axis: "z", auto_center: false, deleted: false, stl_file: null },
      { link: 1, name: "Part 1: Cụm Vai (Khâu J1)",      dx: 0, dy: 0, dz: 0, rx: 0, ry: 0, rz: 0, pivot_dx: 0, pivot_dy: 0, pivot_dz: 0, pivot_rx: 0, pivot_ry: 0, pivot_rz: 0, scale: 1.0, coord_mode: "dh_joint", align_mode: "cad", stl_up_axis: "z", rot_axis: "z", auto_center: false, deleted: false, stl_file: null },
      { link: 2, name: "Part 2: Cánh Tay Trên (Khâu J2)", dx: 0, dy: 0, dz: 0, rx: 0, ry: 0, rz: 0, pivot_dx: 0, pivot_dy: 0, pivot_dz: 0, pivot_rx: 0, pivot_ry: 0, pivot_rz: 0, scale: 1.0, coord_mode: "dh_joint", align_mode: "cad", stl_up_axis: "z", rot_axis: "y", auto_center: false, deleted: false, stl_file: null },
      { link: 3, name: "Part 3: Khuỷu Tay (Khâu J3)",    dx: 0, dy: 0, dz: 0, rx: 0, ry: 0, rz: 0, pivot_dx: 0, pivot_dy: 0, pivot_dz: 0, pivot_rx: 0, pivot_ry: 0, pivot_rz: 0, scale: 1.0, coord_mode: "dh_joint", align_mode: "cad", stl_up_axis: "z", rot_axis: "y", auto_center: false, deleted: false, stl_file: null },
      { link: 4, name: "Part 4: Cẳng Tay (Khâu J4)",     dx: 0, dy: 0, dz: 0, rx: 0, ry: 0, rz: 0, pivot_dx: 0, pivot_dy: 0, pivot_dz: 0, pivot_rx: 0, pivot_ry: 0, pivot_rz: 0, scale: 1.0, coord_mode: "dh_joint", align_mode: "cad", stl_up_axis: "z", rot_axis: "z", auto_center: false, deleted: false, stl_file: null },
      { link: 5, name: "Part 5: Cổ Tay (Khâu J5)",       dx: 0, dy: 0, dz: 0, rx: 0, ry: 0, rz: 0, pivot_dx: 0, pivot_dy: 0, pivot_dz: 0, pivot_rx: 0, pivot_ry: 0, pivot_rz: 0, scale: 1.0, coord_mode: "dh_joint", align_mode: "cad", stl_up_axis: "z", rot_axis: "y", auto_center: false, deleted: false, stl_file: null },
      { link: 6, name: "Part 6: Mặt Bích (Khâu J6)",     dx: 0, dy: 0, dz: 0, rx: 0, ry: 0, rz: 0, pivot_dx: 0, pivot_dy: 0, pivot_dz: 0, pivot_rx: 0, pivot_ry: 0, pivot_rz: 0, scale: 1.0, coord_mode: "dh_joint", align_mode: "cad", stl_up_axis: "z", rot_axis: "z", auto_center: false, deleted: false, stl_file: null }
    ];

    this.jointLimits = this.dhTable.map(r => [r.min_deg, r.max_deg]);

    this.linkMaterials = [];
    this.partOpacities = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0];
    this.globalOpacity = 1.0;
    this.renderMode = 'shaded'; // 'shaded' | 'xray' | 'wireframe'
    const palette = [
      0x1e293b, // Part 0: Base dark slate
      0xd8dee9, // Part 1: Turret / Shoulder titanium
      0x0284c7, // Part 2: Upper Arm industrial blue
      0xd8dee9, // Part 3: Elbow housing titanium
      0x0284c7, // Part 4: Forearm industrial blue
      0xd8dee9, // Part 5: Wrist hub titanium
      0x94a3b8  // Part 6: ISO Flange brushed steel
    ];
    for (let i = 0; i <= 6; i++) {
      this.linkMaterials[i] = new THREE.MeshStandardMaterial({
        color: palette[i],
        roughness: i === 6 ? 0.28 : 0.38,
        metalness: i === 6 ? 0.72 : (i === 0 ? 0.45 : 0.32),
        transparent: false,
        opacity: 1.0,
        wireframe: false
      });
    }
    this.matJointDark = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.48, metalness: 0.55 });
    this.matMetalRing = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.26, metalness: 0.78 });
    this.matAccent = new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.3, metalness: 0.35, emissive: 0x0c4a6e });
    this.matTool = new THREE.MeshStandardMaterial({ color: 0x10b981, roughness: 0.32, metalness: 0.48 });

    this.parentNodes = [];
    this.linkMeshes = [];
    this.meshHolders = [];
    this.partOriginFrames = [];
    this.dhJointAxes = [];
    this.rawGeometries = [null, null, null, null, null, null, null];
    this.deletedGeometriesCache = [null, null, null, null, null, null, null];
    this.stlBounds = [null, null, null, null, null, null, null];
    this.hasCustomSTL = [false, false, false, false, false, false, false];

    this.buildHierarchy();
  }

  /**
   * Hệ trục chuẩn Robotics Z-up thống nhất toàn bộ App:
   *   Đỏ = X (+X_three) | Xanh Lá = Y (-Z_three) | Xanh Dương = Z (+Y_three hướng lên)
   */
  createRoboticsAxesHelper(len = 50) {
    const group = new THREE.Group();
    const headLen = len * 0.2;
    const headW = len * 0.08;
    const axX = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0), len, 0xff2e4c, headLen, headW);
    const axY = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0, 0), len, 0x00e676, headLen, headW);
    const axZ = new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 0), len, 0x00b0ff, headLen, headW);
    group.add(axX, axY, axZ);
    return group;
  }

  /**
   * Gốc Tọa Độ Riêng Của Part Đang Chọn (🟡 Tâm Vàng):
   * - Khi Gizmo (Kéo + Xoay) đang hiện: chỉ vẽ Tâm Cầu Vàng + Vòng Hào Quang Vàng (để KHÔNG vẽ trùng mũi tên thứ 2 chồng lên mũi tên của Gizmo!).
   * - Khi người dùng bấm "Ẩn" Gizmo: mới hiện 3 tia trục chuẩn Đỏ (X) / Lục (Y) / Lam (Z) mảnh tại tâm Part.
   */
  createPartOriginFrame() {
    const group = new THREE.Group();

    const centerDot = new THREE.Mesh(
      new THREE.SphereGeometry(5.8, 16, 16),
      new THREE.MeshBasicMaterial({ color: 0xfacc15, depthTest: false, transparent: true })
    );
    centerDot.renderOrder = 992;

    const goldRing = new THREE.Mesh(
      new THREE.RingGeometry(11, 14.5, 28),
      new THREE.MeshBasicMaterial({ color: 0xfbbf24, side: THREE.DoubleSide, depthTest: false, transparent: true })
    );
    goldRing.rotation.x = -Math.PI / 2;
    goldRing.renderOrder = 991;

    // Fallback thin axes (ONLY shown when Gizmo is explicitly set to 'hide', using identical Red/Green/Blue colors)
    const fallbackAxes = this.createRoboticsAxesHelper(85);
    fallbackAxes.name = 'FallbackPartAxes';
    fallbackAxes.visible = false;
    fallbackAxes.traverse((c) => {
      if (c.material) {
        c.material.depthTest = false;
        c.material.transparent = true;
        c.renderOrder = 990;
      }
    });

    group.add(centerDot, goldRing, fallbackAxes);
    group.userData.fallbackAxes = fallbackAxes;
    group.traverse((c) => { c.userData.ignoreMeasure = true; });
    group.visible = false;
    return group;
  }

  setPartFallbackAxesVisible(visible) {
    for (let i = 0; i <= 6; i++) {
      const fb = this.partOriginFrames[i]?.userData?.fallbackAxes;
      if (fb) fb.visible = !!visible;
    }
  }

  buildHierarchy() {
    this.root = new THREE.Group();
    this.root.name = "LAKRobo6_Robot";

    this.baseGroup = new THREE.Group();
    this.root.add(this.baseGroup);

    this.j1Node = new THREE.Group();
    this.baseGroup.add(this.j1Node);

    this.j2Node = new THREE.Group();
    this.j1Node.add(this.j2Node);

    this.j3Node = new THREE.Group();
    this.j2Node.add(this.j3Node);

    this.j4Node = new THREE.Group();
    this.j3Node.add(this.j4Node);

    this.j5Node = new THREE.Group();
    this.j4Node.add(this.j5Node);

    this.j6Node = new THREE.Group();
    this.j5Node.add(this.j6Node);

    this.flangeNode = new THREE.Group();
    this.j6Node.add(this.flangeNode);

    this.parentNodes = [
      this.baseGroup,
      this.j1Node,
      this.j2Node,
      this.j3Node,
      this.j4Node,
      this.j5Node,
      this.j6Node
    ];

    for (let i = 0; i <= 6; i++) {
      const dhAxes = this.createRoboticsAxesHelper(55);
      dhAxes.userData.ignoreMeasure = true;
      dhAxes.visible = false;
      this.parentNodes[i].add(dhAxes);
      this.dhJointAxes[i] = dhAxes;

      const holder = new THREE.Group();
      holder.name = `MeshHolder_Link_${i}`;
      holder.userData = { linkIndex: i };
      this.parentNodes[i].add(holder);
      this.meshHolders[i] = holder;

      const partOrigin = this.createPartOriginFrame();
      partOrigin.userData.ignoreMeasure = true;
      holder.add(partOrigin);
      this.partOriginFrames[i] = partOrigin;

      const defaultMesh = this.createDefaultMeshForLink(i);
      this.tagMeshHierarchy(defaultMesh, i);
      holder.add(defaultMesh);
      this.linkMeshes[i] = defaultMesh;
    }

    this.tcpTarget = new THREE.Group();
    this.tcpTarget.name = "TCP_Target";
    this.flangeNode.add(this.tcpTarget);

    this.tcpAxes = this.createRoboticsAxesHelper(55);
    this.tcpAxes.visible = false; // Only shown in Control tab when no Part is selected
    this.tcpTarget.add(this.tcpAxes);

    this.tcpGripperVisual = this.createTcpGripperVisual();
    this.tcpTarget.add(this.tcpGripperVisual);

    this.mountedToolGroup = new THREE.Group();
    this.mountedToolGroup.name = 'Mounted_Tool_STL_Group';
    this.mountedToolGroup.userData = { targetType: 'mounted_tool' };
    this.flangeNode.add(this.mountedToolGroup);

    this.toolMesh = this.createDefaultToolMesh();
    this.toolMesh.position.y = 12; // Mounted flush on top of J6 flange face (not floating at TCP tip!)
    this.flangeNode.add(this.toolMesh);

    this.scene.add(this.root);
    this.applyDHGeometry();
    this.applyLinkOffsets();
    this.updateTCPTransform();
    this.setGripperOpeningMm(this.gripperOpeningMm, this.gripperMaxMm);
    this.setJointAngles(this.joints);
  }

  tagMeshHierarchy(obj, linkIndex) {
    obj.userData = { ...obj.userData, linkIndex: linkIndex };
    if (obj.children) {
      obj.children.forEach(c => this.tagMeshHierarchy(c, linkIndex));
    }
  }

  selectPart(linkIndex) {
    this.selectedLinkIndex = linkIndex;
    const hasPart = (linkIndex >= 0 && linkIndex <= 6);
    for (let i = 0; i <= 6; i++) {
      const isSelected = (i === linkIndex);
      if (this.linkMaterials[i]) {
        this.linkMaterials[i].emissive.setHex(
          this._collidingLinks?.has(i) ? 0x991b1b : (isSelected ? 0x004d66 : 0x000000)
        );
      }
      // Strict rule: ONLY the selected Part's origin frame is visible!
      if (this.partOriginFrames[i]) {
        this.partOriginFrames[i].visible = isSelected;
      }
      if (this.dhJointAxes[i]) {
        this.dhJointAxes[i].visible = hasPart ? false : !!this.showDHJointFrames;
      }
    }
    // Hide TCP origin frame whenever a Part is selected so ONLY Fixed Origin + Selected Part Origin show
    if (this.tcpAxes) {
      const inControlTab = (typeof window !== 'undefined' && window.app?.activeWorkspace === 'ws-control');
      this.tcpAxes.visible = !hasPart && inControlTab;
    }
  }

  setCollisionHighlight(linkIndices) {
    this._collidingLinks = new Set(Array.isArray(linkIndices) ? linkIndices : []);
    for (let i = 0; i <= 6; i++) {
      if (!this.linkMaterials[i]) continue;
      if (this._collidingLinks.has(i)) {
        this.linkMaterials[i].emissive.setHex(0x991b1b);
      } else if (i === this.selectedLinkIndex) {
        this.linkMaterials[i].emissive.setHex(0x004d66);
      } else {
        this.linkMaterials[i].emissive.setHex(0x000000);
      }
    }
    const toolColliding = this._collidingLinks.has(7);
    if (this.mountedToolGroup) {
      this.mountedToolGroup.traverse((c) => {
        if (c.isMesh && c.material && c.material.emissive) {
          c.material.emissive.setHex(toolColliding ? 0x991b1b : 0x000000);
        }
      });
    }
  }

  clearCollisionHighlight() {
    this.setCollisionHighlight([]);
  }

  /* --------- Display / Transparency / Visibility Controls (Standard 3D) --------- */
  _syncLinkMaterial(i) {
    const mat = this.linkMaterials[i];
    if (!mat) return;
    const partOp = this.partOpacities[i] ?? 1.0;
    let effOp = Math.max(0.05, Math.min(1.0, partOp * this.globalOpacity));
    if (this.renderMode === 'xray') {
      effOp = Math.min(effOp, 0.35);
    }
    const needTransp = effOp < 0.999;
    mat.opacity = effOp;
    mat.transparent = needTransp;
    mat.depthWrite = !needTransp;
    mat.wireframe = (this.renderMode === 'wireframe');
    mat.needsUpdate = true;
  }

  setPartOpacity(linkIndex, opacity) {
    if (linkIndex < 0 || linkIndex > 6) return;
    this.partOpacities[linkIndex] = Math.max(0.05, Math.min(1.0, parseFloat(opacity) || 1.0));
    this._syncLinkMaterial(linkIndex);
  }

  _syncAuxMaterials() {
    const eff = this.renderMode === 'xray' ? Math.min(this.globalOpacity, 0.35) : this.globalOpacity;
    const transp = eff < 0.999;
    const wire = (this.renderMode === 'wireframe');
    [this.matJointDark, this.matMetalRing, this.matAccent, this.matTool].forEach(m => {
      if (!m) return;
      m.opacity = eff;
      m.transparent = transp;
      m.depthWrite = !transp;
      m.wireframe = wire;
      m.needsUpdate = true;
    });
  }

  setGlobalOpacity(opacity) {
    this.globalOpacity = Math.max(0.1, Math.min(1.0, parseFloat(opacity) || 1.0));
    for (let i = 0; i <= 6; i++) this._syncLinkMaterial(i);
    this._syncAuxMaterials();
  }

  setRenderMode(mode) {
    if (!['shaded', 'xray', 'wireframe'].includes(mode)) return;
    this.renderMode = mode;
    for (let i = 0; i <= 6; i++) this._syncLinkMaterial(i);
    this._syncAuxMaterials();
  }

  setPartVisible(linkIndex, visible) {
    const holder = this.meshHolders[linkIndex];
    if (holder) holder.visible = !!visible;
    if (linkIndex === 6 && this.toolMesh) {
      this.toolMesh.visible = !!visible && !this.linkOffsets[6]?.deleted && !this.hasCustomSTL[6];
    }
  }

  isPartVisible(linkIndex) {
    return this.meshHolders[linkIndex] ? this.meshHolders[linkIndex].visible !== false : true;
  }

  /* --------- Option 1: Ref (0,0,0) vs Parent-Joint Reference & Cascade Children --------- */
  getPartParentRefPose(linkIndex) {
    const cur = this.getPartTrueWorldPose(linkIndex);
    if (linkIndex <= 0) {
      return { x: cur.x, y: cur.y, z: cur.z, rx: cur.rx, ry: cur.ry, rz: cur.rz };
    }
    const parent = this.getPartTrueWorldPose(linkIndex - 1);
    const rnd = (v) => Math.round(v * 10) / 10;
    return {
      x: rnd(cur.x - parent.x),
      y: rnd(cur.y - parent.y),
      z: rnd(cur.z - parent.z),
      rx: rnd(cur.rx - parent.rx),
      ry: rnd(cur.ry - parent.ry),
      rz: rnd(cur.rz - parent.rz)
    };
  }

  cascadeChildrenByDelta(parentIndex, dx, dy, dz) {
    if (Math.abs(dx) < 1e-6 && Math.abs(dy) < 1e-6 && Math.abs(dz) < 1e-6) return;
    const rnd = (v) => Math.round(v * 100) / 100;
    for (let j = parentIndex + 1; j <= 6; j++) {
      const off = this.linkOffsets[j];
      if (!off) continue;
      if (off.coord_mode === 'world_abs') {
        off.dx = rnd((off.dx || 0) + dx);
        off.dy = rnd((off.dy || 0) + dy);
        off.dz = rnd((off.dz || 0) + dz);
      } else {
        // Anchor child in world_abs so visual movement matches cascade cleanly
        const p = this.getPartTrueWorldPose(j);
        off.coord_mode = 'world_abs';
        off.dx = rnd(p.x + dx);
        off.dy = rnd(p.y + dy);
        off.dz = rnd(p.z + dz);
        off.rx = p.rx;
        off.ry = p.ry;
        off.rz = p.rz;
      }
    }
    this.applyLinkOffsets();
  }

  setDHJointAxesVisible(visible) {
    this.showDHJointFrames = !!visible;
    this.dhJointAxes.forEach(ax => {
      if (ax) ax.visible = this.showDHJointFrames;
    });
  }

  getParentHomeWorldMatrix(linkIndex) {
    const savedJoints = [...this.joints];
    const jNodes = [this.j1Node, this.j2Node, this.j3Node, this.j4Node, this.j5Node, this.j6Node];
    for (let i = 0; i < 6; i++) {
      this._applyJointNodeRotation(jNodes[i], i, 0, false);
    }
    this.root.updateMatrixWorld(true);

    const homeMat = this.parentNodes[linkIndex].matrixWorld.clone();

    for (let i = 0; i < 6; i++) {
      this._applyJointNodeRotation(jNodes[i], i, savedJoints[i] || 0, true);
    }
    this.root.updateMatrixWorld(true);

    return homeMat;
  }

  /**
   * Trả về TỌA ĐỘ THỰC (X, Y, Z mm) và GÓC QUAY THỰC (Rx, Ry, Rz °) của Gốc Riêng Part i (Gốc 2)
   * tính trực tiếp từ GỐC CỐ ĐỊNH (0, 0, 0) theo hệ trục Robotics bàn tay phải (Y = -Z_three, Z = +Y_three).
   */
  getPartTrueWorldPose(linkIndex) {
    const off = this.linkOffsets[linkIndex];
    if (!off) {
      return { x: 0, y: 0, z: 0, rx: 0, ry: 0, rz: 0, pivot_dx: 0, pivot_dy: 0, pivot_dz: 0, pivot_rx: 0, pivot_ry: 0, pivot_rz: 0, scale: 1.0 };
    }

    const getSxyz = (o) => {
      if (Array.isArray(o.scale_xyz) && o.scale_xyz.length >= 3) {
        return [
          Math.max(0.05, parseFloat(o.scale_xyz[0]) || 1),
          Math.max(0.05, parseFloat(o.scale_xyz[1]) || 1),
          Math.max(0.05, parseFloat(o.scale_xyz[2]) || 1)
        ];
      }
      const s = Math.max(0.05, parseFloat(o.scale) || 1);
      return [s, s, s];
    };
    const sxyz = getSxyz(off);

    if (off.coord_mode === "world_abs") {
      return {
        x: off.dx || 0,
        y: off.dy || 0,
        z: off.dz || 0,
        rx: off.rx || 0,
        ry: off.ry || 0,
        rz: off.rz || 0,
        pivot_dx: off.pivot_dx || 0,
        pivot_dy: off.pivot_dy || 0,
        pivot_dz: off.pivot_dz || 0,
        pivot_rx: off.pivot_rx || 0,
        pivot_ry: off.pivot_ry || 0,
        pivot_rz: off.pivot_rz || 0,
        scale: off.scale || 1.0,
        scale_xyz: sxyz
      };
    }

    const parentHomeMat = this.getParentHomeWorldMatrix(linkIndex);
    const holder = this.meshHolders[linkIndex];
    const localMat = new THREE.Matrix4().compose(holder.position, holder.quaternion, holder.scale);
    const worldMat = parentHomeMat.clone().multiply(localMat);

    const wPos = new THREE.Vector3();
    const wQuat = new THREE.Quaternion();
    const wSc = new THREE.Vector3();
    worldMat.decompose(wPos, wQuat, wSc);
    const wEuler = new THREE.Euler().setFromQuaternion(wQuat, 'XYZ');

    const deg = (rad) => Math.round(THREE.MathUtils.radToDeg(rad) * 10) / 10;
    const rnd = (val) => Math.round(val * 10) / 10;

    return {
      x: rnd(wPos.x),
      y: rnd(-wPos.z),
      z: rnd(wPos.y),
      rx: deg(wEuler.x),
      ry: deg(-wEuler.z),
      rz: deg(wEuler.y),
      pivot_dx: off.pivot_dx || 0,
      pivot_dy: off.pivot_dy || 0,
      pivot_dz: off.pivot_dz || 0,
      pivot_rx: off.pivot_rx || 0,
      pivot_ry: off.pivot_ry || 0,
      pivot_rz: off.pivot_rz || 0,
      scale: rnd(off.scale || 1.0),
      scale_xyz: sxyz
    };
  }

  /**
   * Di chuyển STL + Gốc Riêng Của STL (Gốc 2) theo Gốc Fix (0,0,0)
   */
  setPartTrueWorldPose(linkIndex, { x, y, z, rx, ry, rz, scale, scale_xyz }) {
    const off = this.linkOffsets[linkIndex];
    if (!off) return;
    off.coord_mode = "world_abs";
    off.dx = parseFloat(x) || 0;
    off.dy = parseFloat(y) || 0;
    off.dz = parseFloat(z) || 0;
    off.rx = parseFloat(rx) || 0;
    off.ry = parseFloat(ry) || 0;
    off.rz = parseFloat(rz) || 0;
    if (Array.isArray(scale_xyz) && scale_xyz.length >= 3) {
      const sx = Math.max(0.05, parseFloat(scale_xyz[0]) || 1);
      const sy = Math.max(0.05, parseFloat(scale_xyz[1]) || 1);
      const sz = Math.max(0.05, parseFloat(scale_xyz[2]) || 1);
      off.scale_xyz = [sx, sy, sz];
      off.scale = sx;
    } else if (scale !== undefined) {
      const s = parseFloat(scale) > 0 ? parseFloat(scale) : 1.0;
      off.scale = s;
      off.scale_xyz = [s, s, s];
    }
    this.applyLinkOffsets();
  }

  /**
   * Điều chỉnh Gốc Riêng Của STL (Pivot Offset): dịch/xoay khối STL tương đối so với Gốc 2
   */
  setPartPivotOffset(linkIndex, { pivot_dx, pivot_dy, pivot_dz, pivot_rx, pivot_ry, pivot_rz }) {
    const off = this.linkOffsets[linkIndex];
    if (!off) return;
    off.pivot_dx = parseFloat(pivot_dx) || 0;
    off.pivot_dy = parseFloat(pivot_dy) || 0;
    off.pivot_dz = parseFloat(pivot_dz) || 0;
    off.pivot_rx = parseFloat(pivot_rx) || 0;
    off.pivot_ry = parseFloat(pivot_ry) || 0;
    off.pivot_rz = parseFloat(pivot_rz) || 0;
    this.applyLinkOffsets();
  }

  snapPartToDHJoint(linkIndex) {
    const off = this.linkOffsets[linkIndex];
    if (!off) return;
    off.coord_mode = "dh_joint";
    off.dx = 0;
    off.dy = 0;
    off.dz = 0;
    off.rx = 0;
    off.ry = 0;
    off.rz = 0;
    this.applyLinkOffsets();
  }

  /**
   * Ràng buộc CAD: Đồng tâm Part i với trục quay của Khớp Ji (căn tâm hình học về trục quay, giữ nguyên cao độ dọc trục).
   */
  constrainPartConcentricToJoint(linkIndex) {
    const holder = this.meshHolders[linkIndex];
    const mesh = this.linkMeshes[linkIndex];
    const jointNode = this.parentNodes[linkIndex];
    if (!holder || !mesh || !jointNode) return null;

    this.root.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(mesh);
    if (box.isEmpty()) return null;

    const worldCenter = new THREE.Vector3();
    box.getCenter(worldCenter);
    const localCenter = jointNode.worldToLocal(worldCenter.clone());

    const rotAxis = (this.linkOffsets[linkIndex]?.rot_axis || 'z').toLowerCase();
    // Three.js local coords: X = Rob X, Y = Rob Z, Z = -Rob Y
    if (rotAxis !== 'x') holder.position.x -= localCenter.x;
    if (rotAxis !== 'z') holder.position.y -= localCenter.y; // Three Y = Rob Z
    if (rotAxis !== 'y') holder.position.z -= localCenter.z; // Three Z = -Rob Y
    this.root.updateMatrixWorld(true);
    return this.readBackOffsetFromHolder(linkIndex);
  }

  /**
   * Ràng buộc CAD: Áp sát / Nối tiếp mặt Part i vào mặt Part cha (hoặc mặt sàn Z=0 nếu Part 0).
   */
  constrainPartMateToParent(linkIndex) {
    const holder = this.meshHolders[linkIndex];
    const mesh = this.linkMeshes[linkIndex];
    if (!holder || !mesh) return null;

    this.root.updateMatrixWorld(true);
    const childBox = new THREE.Box3().setFromObject(mesh);
    if (childBox.isEmpty()) return null;

    if (linkIndex === 0) {
      // Mate Base bottom flush to floor (Three.js Y = 0 -> Robotics Z = 0)
      holder.position.y -= childBox.min.y;
      this.root.updateMatrixWorld(true);
      return this.readBackOffsetFromHolder(0);
    }

    const parentMesh = this.linkMeshes[linkIndex - 1];
    const parentNode = this.parentNodes[linkIndex - 1];
    const childNode = this.parentNodes[linkIndex];
    if (!parentMesh || !parentNode || !childNode) return null;

    const parentBox = new THREE.Box3().setFromObject(parentMesh);
    if (parentBox.isEmpty()) return null;

    const pOrg = new THREE.Vector3();
    const cOrg = new THREE.Vector3();
    parentNode.getWorldPosition(pOrg);
    childNode.getWorldPosition(cOrg);
    const dir = cOrg.clone().sub(pOrg);
    if (dir.lengthSq() < 1e-4) {
      const pCenter = new THREE.Vector3();
      const cCenter = new THREE.Vector3();
      parentBox.getCenter(pCenter);
      childBox.getCenter(cCenter);
      dir.copy(cCenter).sub(pCenter);
    }
    if (dir.lengthSq() < 1e-4) dir.set(0, 1, 0);

    // Pick dominant world axis (X, Y=Rob Z, Z=-Rob Y)
    const ax = Math.abs(dir.x), ay = Math.abs(dir.y), az = Math.abs(dir.z);
    const worldShift = new THREE.Vector3(0, 0, 0);
    if (ay >= ax && ay >= az) {
      worldShift.y = (dir.y >= 0) ? (parentBox.max.y - childBox.min.y) : (parentBox.min.y - childBox.max.y);
    } else if (ax >= ay && ax >= az) {
      worldShift.x = (dir.x >= 0) ? (parentBox.max.x - childBox.min.x) : (parentBox.min.x - childBox.max.x);
    } else {
      worldShift.z = (dir.z >= 0) ? (parentBox.max.z - childBox.min.z) : (parentBox.min.z - childBox.max.z);
    }

    const curWorld = new THREE.Vector3();
    holder.getWorldPosition(curWorld);
    const targetWorld = curWorld.add(worldShift);
    const localPos = childNode.worldToLocal(targetWorld);
    holder.position.copy(localPos);
    this.root.updateMatrixWorld(true);
    return this.readBackOffsetFromHolder(linkIndex);
  }

  /**
   * Xoay nhanh Part i theo bước 90° quanh trục Robotics X/Y/Z.
   */
  rotatePartStep90(linkIndex, axis = 'z', dir = 1) {
    const holder = this.meshHolders[linkIndex];
    if (!holder) return null;
    const angle = (Math.PI / 2) * (dir >= 0 ? 1 : -1);
    const threeAxis = axis === 'x'
      ? new THREE.Vector3(1, 0, 0)
      : (axis === 'y' ? new THREE.Vector3(0, 0, -1) : new THREE.Vector3(0, 1, 0));
    const q = new THREE.Quaternion().setFromAxisAngle(threeAxis, angle);
    holder.quaternion.premultiply(q);
    holder.rotation.setFromQuaternion(holder.quaternion, 'XYZ');
    this.root.updateMatrixWorld(true);
    return this.readBackOffsetFromHolder(linkIndex);
  }

  /**
   * Tự động tính Bảng DH & Tâm Khớp Quay J1..J6 dựa trực tiếp trên Gốc Riêng (🟡 Gốc 2) của Part 1..6!
   * Mỗi khớp Ji sẽ đặt tâm quay tại đúng Gốc 2 của Part i.
   */
  autoSetDHFromPartOrigins() {
    const poses = [];
    for (let i = 0; i <= 6; i++) {
      poses.push(this.getPartTrueWorldPose(i));
    }
    const rnd = (v) => Math.round(v * 1000) / 1000;
    const dist = (a, b) => Math.round(Math.hypot(b.x - a.x, b.y - a.y, b.z - a.z) * 100) / 100;

    // P0 = Base origin (if Part 0 is deleted/at 0, use 0,0,0; otherwise Part 0's origin)
    const p0 = this.linkOffsets[0]?.deleted ? { x: 0, y: 0, z: 0 } : poses[0];
    const p1 = poses[1];
    const p2 = poses[2];
    const p3 = poses[3];
    const p4 = poses[4];
    const p5 = poses[5];
    const p6 = poses[6];

    // Vector deltas between consecutive Part origins
    const d01 = { x: p1.x - p0.x, y: p1.y - p0.y, z: p1.z - p0.z };
    const d12 = { x: p2.x - p1.x, y: p2.y - p1.y, z: p2.z - p1.z };
    const d23 = { x: p3.x - p2.x, y: p3.y - p2.y, z: p3.z - p2.z };
    const d34 = { x: p4.x - p3.x, y: p4.y - p3.y, z: p4.z - p3.z };
    const d45 = { x: p5.x - p4.x, y: p5.y - p4.y, z: p5.z - p4.z };
    const d56 = { x: p6.x - p5.x, y: p6.y - p5.y, z: p6.z - p5.z };

    // Populate DH table rows: store readable DH approximations in a, d AND exact 3D joint offsets in jx, jy, jz
    // Note: in applyDHGeometry(), j_iNode.position uses (a_prev + jx, d_prev + jz, -(d_cur + jy))
    // So we put a1 = rnd(d12.x), d2 = rnd(d12.y), jz(1) = rnd(d12.z) and keep extra offsets in jx, jy, jz!
    this.dhTable[0].d = rnd(d01.z);
    this.dhTable[0].a = rnd(d12.x);
    this.dhTable[0].jx = rnd(d01.x);
    this.dhTable[0].jy = rnd(d01.y);
    this.dhTable[0].jz = 0;

    this.dhTable[1].d = rnd(d12.y);
    this.dhTable[1].a = rnd(d23.z);
    this.dhTable[1].jx = 0;
    this.dhTable[1].jy = 0;
    this.dhTable[1].jz = rnd(d12.z);

    this.dhTable[2].a = rnd(d23.x);
    this.dhTable[2].d = rnd(d23.y);
    this.dhTable[2].jx = 0;
    this.dhTable[2].jy = 0;
    this.dhTable[2].jz = 0;

    this.dhTable[3].a = rnd(d34.x);
    this.dhTable[3].d = rnd(dist(p3, p5));
    this.dhTable[3].jx = 0;
    this.dhTable[3].jy = rnd(d34.y);
    this.dhTable[3].jz = rnd(d34.z);

    // Exact J5 relative to J4
    this.dhTable[4].a = rnd(d45.x);
    this.dhTable[4].d = rnd(d45.y);
    this.dhTable[4].jx = 0;
    this.dhTable[4].jy = 0;
    this.dhTable[4].jz = rnd(d45.z - this.dhTable[3].d);

    // Exact J6 relative to J5
    this.dhTable[5].a = rnd(d56.x);
    this.dhTable[5].d = rnd(d56.z);
    this.dhTable[5].jx = 0;
    this.dhTable[5].jy = rnd(d56.y);
    this.dhTable[5].jz = 0;

    // Copy each Part's chosen rotation axis (rot_axis) into the DH table automatically!
    const defaultAxes = ["z", "y", "y", "z", "y", "z"];
    for (let j = 0; j < 6; j++) {
      this.dhTable[j].rot_axis = this.linkOffsets[j + 1]?.rot_axis || this.dhTable[j].rot_axis || defaultAxes[j];
    }

    this.applyDHGeometry();
    return this.dhTable;
  }

  applyDHGeometry() {
    const num = (v, fb = 0) => (v !== undefined && v !== null && !isNaN(parseFloat(v))) ? parseFloat(v) : fb;
    const d1 = num(this.dhTable[0]?.d, 118);
    const a1 = num(this.dhTable[0]?.a, 0);
    const a2 = num(this.dhTable[1]?.a, 145);
    const d2 = num(this.dhTable[1]?.d, 0);
    const a3 = num(this.dhTable[2]?.a, 0);
    const d3 = num(this.dhTable[2]?.d, 0);
    const d4 = num(this.dhTable[3]?.d, 175);
    const a4 = num(this.dhTable[3]?.a, 0);
    const d5 = num(this.dhTable[4]?.d, 0);
    const a5 = num(this.dhTable[4]?.a, 0);
    const d6 = num(this.dhTable[5]?.d, 70);
    const a6 = num(this.dhTable[5]?.a, 0);

    const jx = (idx) => num(this.dhTable[idx]?.jx, 0);
    const jy = (idx) => num(this.dhTable[idx]?.jy, 0);
    const jz = (idx) => num(this.dhTable[idx]?.jz, 0);

    // Three.js +X = Robotics X, +Y = Robotics Z (up), -Z = Robotics Y
    this.j1Node.position.set(jx(0), d1 + jz(0), -jy(0));
    this.j2Node.position.set(a1 + jx(1), jz(1), -(d2 + jy(1)));
    this.j3Node.position.set(a3 + jx(2), a2 + jz(2), -(d3 + jy(2)));
    this.j4Node.position.set(a4 + jx(3), jz(3), -jy(3));
    this.j5Node.position.set(a5 + jx(4), d4 + jz(4), -(d5 + jy(4)));
    this.j6Node.position.set(a6 + jx(5), d6 + jz(5), -jy(5));
    this.flangeNode.position.set(0, 0, 0);

    this.jointLimits = this.dhTable.map(r => [
      parseFloat(r.min_deg ?? -180),
      parseFloat(r.max_deg ?? 180)
    ]);

    for (let i = 0; i <= 6; i++) {
      if (!this.hasCustomSTL[i] && this.meshHolders[i]) {
        if (this.linkMeshes[i]) {
          this.meshHolders[i].remove(this.linkMeshes[i]);
          this.linkMeshes[i] = null;
        }
        if (!this.linkOffsets[i]?.deleted) {
          const newDefault = this.createDefaultMeshForLink(i);
          this.tagMeshHierarchy(newDefault, i);
          this.meshHolders[i].add(newDefault);
          this.linkMeshes[i] = newDefault;
        }
      }
    }

    if (this.toolMesh) {
      const flangeThick = (this.linkOffsets[6]?.block_size?.h && this.linkOffsets[6].block_size.h > 0)
        ? this.linkOffsets[6].block_size.h
        : 12;
      this.toolMesh.position.y = flangeThick;
      this.toolMesh.visible = !this.linkOffsets[6]?.deleted && !this.hasCustomSTL[6];
    }

    this.applyLinkOffsets();
    this.setJointAngles(this.joints);
  }

  updateDHTable(newTable) {
    if (!Array.isArray(newTable) || newTable.length !== 6) return;
    const defaultAxes = ["z", "y", "y", "z", "y", "z"];
    this.dhTable = newTable.map((r, i) => ({
      joint: i + 1,
      name: r.name || `J${i + 1}`,
      a: parseFloat(r.a) || 0,
      alpha_deg: parseFloat(r.alpha_deg) || 0,
      d: parseFloat(r.d) || 0,
      offset_deg: parseFloat(r.offset_deg) || 0,
      min_deg: parseFloat(r.min_deg ?? -180),
      max_deg: parseFloat(r.max_deg ?? 180),
      jx: parseFloat(r.jx) || 0,
      jy: parseFloat(r.jy) || 0,
      jz: parseFloat(r.jz) || 0,
      rot_axis: r.rot_axis || defaultAxes[i]
    }));
    this.applyDHGeometry();
  }

  /**
   * Cập nhật bảng DH và tự động dời các Part (kể cả Part đang ở chế độ world_abs)
   * bám theo vị trí tâm khớp mới, vẫn giữ nguyên góc xoay & pivot riêng của từng Part.
   */
  updateDHTableAndSyncParts(newTable) {
    const oldHomePositions = [];
    for (let i = 0; i <= 6; i++) {
      const mat = this.getParentHomeWorldMatrix(i);
      const p = new THREE.Vector3();
      mat.decompose(p, new THREE.Quaternion(), new THREE.Vector3());
      oldHomePositions.push(p);
    }

    this.updateDHTable(newTable);

    for (let i = 0; i <= 6; i++) {
      const off = this.linkOffsets[i];
      if (!off || off.coord_mode !== "world_abs") continue;
      const matNew = this.getParentHomeWorldMatrix(i);
      const pNew = new THREE.Vector3();
      matNew.decompose(pNew, new THREE.Quaternion(), new THREE.Vector3());
      const d = pNew.clone().sub(oldHomePositions[i]);
      if (d.lengthSq() > 1e-6) {
        // Three.js delta (dx_t, dy_t_up, dz_t) -> Robotics (dx, -dz_t, dy_t_up)
        off.dx = Math.round(((off.dx || 0) + d.x) * 100) / 100;
        off.dy = Math.round(((off.dy || 0) + (-d.z)) * 100) / 100;
        off.dz = Math.round(((off.dz || 0) + d.y) * 100) / 100;
      }
    }
    this.applyLinkOffsets();
    this.setJointAngles(this.joints);
  }

  updateLinkOffsets(newOffsets) {
    if (!Array.isArray(newOffsets) || newOffsets.length !== 7) return;
    const prevAlign = this.linkOffsets.map(o => o.align_mode || 'cad');
    const prevUpAxis = this.linkOffsets.map(o => o.stl_up_axis || 'z');

    this.linkOffsets = newOffsets.map((o, i) => {
      let mode = o.coord_mode || "dh_joint";
      if (mode === "local" || (mode === "world" && !o.dx && !o.dy && !o.dz && !o.rx && !o.ry && !o.rz)) {
        mode = "dh_joint";
      } else if (mode === "world") {
        mode = "world_abs";
      }
      return {
        link: i,
        name: o.name || this.linkOffsets[i]?.name || `Part ${i}`,
        dx: parseFloat(o.dx) || 0,
        dy: parseFloat(o.dy) || 0,
        dz: parseFloat(o.dz) || 0,
        rx: parseFloat(o.rx) || 0,
        ry: parseFloat(o.ry) || 0,
        rz: parseFloat(o.rz) || 0,
        pivot_dx: parseFloat(o.pivot_dx) || 0,
        pivot_dy: parseFloat(o.pivot_dy) || 0,
        pivot_dz: parseFloat(o.pivot_dz) || 0,
        pivot_rx: parseFloat(o.pivot_rx) || 0,
        pivot_ry: parseFloat(o.pivot_ry) || 0,
        pivot_rz: parseFloat(o.pivot_rz) || 0,
        scale: parseFloat(o.scale) || 1.0,
        scale_xyz: (Array.isArray(o.scale_xyz) && o.scale_xyz.length >= 3)
          ? [
              Math.max(0.05, parseFloat(o.scale_xyz[0]) || 1),
              Math.max(0.05, parseFloat(o.scale_xyz[1]) || 1),
              Math.max(0.05, parseFloat(o.scale_xyz[2]) || 1)
            ]
          : null,
        coord_mode: mode,
        align_mode: o.align_mode || this.linkOffsets[i]?.align_mode || "cad",
        stl_up_axis: o.stl_up_axis || this.linkOffsets[i]?.stl_up_axis || "z",
        rot_axis: o.rot_axis || this.linkOffsets[i]?.rot_axis || (["z","z","y","y","z","y","z"][i]),
        auto_center: o.auto_center !== undefined ? !!o.auto_center : false,
        deleted: !!o.deleted,
        stl_file: o.stl_file !== undefined ? o.stl_file : (this.linkOffsets[i]?.stl_file || null),
        block_shape: o.block_shape || this.linkOffsets[i]?.block_shape || "auto",
        block_size: (o.block_size && typeof o.block_size === 'object')
          ? {
              w: Math.max(0, parseFloat(o.block_size.w) || 0),
              d: Math.max(0, parseFloat(o.block_size.d) || 0),
              h: Math.max(0, parseFloat(o.block_size.h) || 0)
            }
          : (this.linkOffsets[i]?.block_size || null)
      };
    });

    for (let i = 0; i <= 6; i++) {
      if (this.linkOffsets[i].deleted) {
        if (this.linkMeshes[i] && this.meshHolders[i]) {
          this.meshHolders[i].remove(this.linkMeshes[i]);
          this.linkMeshes[i] = null;
        }
        this.hasCustomSTL[i] = false;
      } else if (
        this.hasCustomSTL[i] &&
        this.rawGeometries[i] &&
        (prevAlign[i] !== this.linkOffsets[i].align_mode || prevUpAxis[i] !== this.linkOffsets[i].stl_up_axis)
      ) {
        this._applyGeometryToHolder(i, this.rawGeometries[i]);
      } else if (!this.hasCustomSTL[i] && !this.linkMeshes[i] && this.meshHolders[i]) {
        const newDefault = this.createDefaultMeshForLink(i);
        this.tagMeshHierarchy(newDefault, i);
        this.meshHolders[i].add(newDefault);
        this.linkMeshes[i] = newDefault;
      }
    }

    if (this.toolMesh) {
      const flangeThick = (this.linkOffsets[6]?.block_size?.h && this.linkOffsets[6].block_size.h > 0)
        ? this.linkOffsets[6].block_size.h
        : 12;
      this.toolMesh.position.y = flangeThick;
      this.toolMesh.visible = !this.linkOffsets[6]?.deleted && !this.hasCustomSTL[6];
    }

    this.applyLinkOffsets();
  }

  applyLinkOffsets() {
    const r = (deg) => THREE.MathUtils.degToRad(deg || 0);
    for (let i = 0; i <= 6; i++) {
      const holder = this.meshHolders[i];
      const mesh = this.linkMeshes[i];
      const off = this.linkOffsets[i];
      if (!holder || !off) continue;

      const s = off.scale && off.scale > 0 ? off.scale : 1.0;
      const sx = (Array.isArray(off.scale_xyz) && off.scale_xyz.length >= 3) ? Math.max(0.05, parseFloat(off.scale_xyz[0]) || s) : s;
      const sy = (Array.isArray(off.scale_xyz) && off.scale_xyz.length >= 3) ? Math.max(0.05, parseFloat(off.scale_xyz[1]) || s) : s;
      const sz = (Array.isArray(off.scale_xyz) && off.scale_xyz.length >= 3) ? Math.max(0.05, parseFloat(off.scale_xyz[2]) || s) : s;
      // Robotics [Sx, Sy, Sz] -> Three.js [X, Y_up, Z] = [sx, sz, sy]
      const targetScale = new THREE.Vector3(sx, sz, sy);

      // 1. Apply World Transform (STL + Gốc 2 together) relative to Fixed Origin (0,0,0)
      if (off.coord_mode === "world_abs") {
        const targetPos = new THREE.Vector3(off.dx || 0, off.dz || 0, -(off.dy || 0));
        const targetEuler = new THREE.Euler(r(off.rx), r(off.rz), r(-(off.ry || 0)), 'XYZ');
        const targetQuat = new THREE.Quaternion().setFromEuler(targetEuler);

        const worldMat = new THREE.Matrix4().compose(targetPos, targetQuat, targetScale);
        const parentHomeMat = this.getParentHomeWorldMatrix(i);
        const parentHomeInv = parentHomeMat.clone().invert();
        const localMat = parentHomeInv.multiply(worldMat);

        const localPos = new THREE.Vector3();
        const localQuat = new THREE.Quaternion();
        const localSc = new THREE.Vector3();
        localMat.decompose(localPos, localQuat, localSc);

        holder.position.copy(localPos);
        holder.quaternion.copy(localQuat);
        holder.scale.copy(localSc);
      } else {
        holder.position.set(0, 0, 0);
        holder.quaternion.identity();
        holder.scale.copy(targetScale);
      }

      // 2. Apply Pivot Offset (STL mesh relative to Gốc 2 inside meshHolders[i])
      if (mesh) {
        mesh.position.set(off.pivot_dx || 0, off.pivot_dz || 0, -(off.pivot_dy || 0));
        mesh.rotation.set(r(off.pivot_rx), r(off.pivot_rz), r(-(off.pivot_ry || 0)), 'XYZ');
      }

      // Keep Part Origin Frame (Gốc 2) unscaled
      if (this.partOriginFrames[i]) {
        this.partOriginFrames[i].scale.set(1.0 / sx, 1.0 / sz, 1.0 / sy);
      }
    }
    this.root.updateMatrixWorld(true);
  }

  readBackOffsetFromHolder(linkIndex) {
    const holder = this.meshHolders[linkIndex];
    const off = this.linkOffsets[linkIndex];
    if (!holder || !off) return null;

    const deg = (rad) => Math.round(THREE.MathUtils.radToDeg(rad) * 10) / 10;
    const rnd = (val) => Math.round(val * 10) / 10;

    const parentHomeMat = this.getParentHomeWorldMatrix(linkIndex);
    const localMat = new THREE.Matrix4().compose(holder.position, holder.quaternion, holder.scale);
    const worldMatAtHome = parentHomeMat.clone().multiply(localMat);

    const wPos = new THREE.Vector3();
    const wQuat = new THREE.Quaternion();
    const wSc = new THREE.Vector3();
    worldMatAtHome.decompose(wPos, wQuat, wSc);
    const wEuler = new THREE.Euler().setFromQuaternion(wQuat, 'XYZ');

    off.coord_mode = "world_abs";
    off.dx = rnd(wPos.x);
    off.dy = rnd(-wPos.z);
    off.dz = rnd(wPos.y);
    off.rx = deg(wEuler.x);
    off.ry = deg(-wEuler.z);
    off.rz = deg(wEuler.y);
    const sx = Math.round(Math.max(0.05, holder.scale.x) * 100) / 100;
    const sy = Math.round(Math.max(0.05, holder.scale.z) * 100) / 100;
    const sz = Math.round(Math.max(0.05, holder.scale.y) * 100) / 100;
    off.scale = sx;
    off.scale_xyz = [sx, sy, sz];

    return {
      x: off.dx,
      y: off.dy,
      z: off.dz,
      rx: off.rx,
      ry: off.ry,
      rz: off.rz,
      scale: off.scale,
      scale_xyz: off.scale_xyz
    };
  }

  _createLinkConnector(endVec, radius, mat, boxStyle = false) {
    const group = new THREE.Group();
    const len = endVec.length();
    if (len < 1.0) return group;
    const dir = endVec.clone().normalize();
    const up = new THREE.Vector3(0, 1, 0);
    const quat = new THREE.Quaternion().setFromUnitVectors(up, dir);
    const geo = boxStyle
      ? new THREE.BoxGeometry(radius * 1.9, len, radius * 1.6)
      : new THREE.CylinderGeometry(radius * 0.85, radius, len, 20);
    const mesh = new THREE.Mesh(geo, mat);
    mesh.position.copy(endVec).multiplyScalar(0.5);
    mesh.quaternion.copy(quat);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);
    return group;
  }

  _createJointDrum(axis, radius, width, mat) {
    const ax = (axis || 'y').toLowerCase();
    const drum = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, width, 28), mat);
    if (ax === 'x') {
      drum.rotation.z = Math.PI / 2;
    } else if (ax === 'y') {
      // Robotics Y is Three.js -Z
      drum.rotation.x = Math.PI / 2;
    }
    drum.castShadow = true;
    drum.receiveShadow = true;
    return drum;
  }

  _createJointAssembly(axis, radius, width, shellMat, accent = true) {
    const g = new THREE.Group();
    const ax = (axis || 'y').toLowerCase();
    const align = (m) => {
      if (ax === 'x') m.rotation.z = Math.PI / 2;
      else if (ax === 'y') m.rotation.x = Math.PI / 2;
      return m;
    };
    const core = align(new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, width, 32), shellMat));
    core.castShadow = true;
    core.receiveShadow = true;
    g.add(core);

    const ringThick = Math.max(2.2, width * 0.08);
    const capR = radius * 0.86;
    const capThick = Math.max(2.5, width * 0.09);
    const placeAlong = (m, offset) => {
      if (ax === 'x') m.position.x = offset;
      else if (ax === 'y') m.position.z = offset;
      else m.position.y = offset;
      return m;
    };

    for (const sgn of [-1, 1]) {
      const ring = placeAlong(align(new THREE.Mesh(
        new THREE.CylinderGeometry(radius * 1.03, radius * 1.03, ringThick, 32),
        this.matMetalRing
      )), sgn * (width * 0.44));
      ring.castShadow = true;
      g.add(ring);

      const cap = placeAlong(align(new THREE.Mesh(
        new THREE.CylinderGeometry(capR, capR * 0.94, capThick, 24),
        this.matJointDark
      )), sgn * (width * 0.5 + capThick * 0.35));
      cap.castShadow = true;
      g.add(cap);
    }

    if (accent) {
      const led = align(new THREE.Mesh(
        new THREE.CylinderGeometry(radius * 1.02, radius * 1.02, Math.max(2.0, width * 0.06), 32),
        this.matAccent
      ));
      g.add(led);
    }
    return g;
  }

  _createClevisFork(centerVec, axis, radius, innerGap, backVec, mat) {
    const g = new THREE.Group();
    const ax = (axis || 'y').toLowerCase();
    const dirVec = backVec.lengthSq() > 1e-4 ? backVec.clone().normalize() : new THREE.Vector3(0, -1, 0);
    const earLen = Math.max(radius * 1.35, backVec.length());
    const earThick = Math.max(7, radius * 0.34);
    const sideOffset = innerGap / 2 + earThick / 2;
    const perp = ax === 'x' ? new THREE.Vector3(1, 0, 0) : (ax === 'z' ? new THREE.Vector3(0, 1, 0) : new THREE.Vector3(0, 0, 1));

    const up = new THREE.Vector3(0, 1, 0);
    const qArm = new THREE.Quaternion().setFromUnitVectors(up, dirVec);

    for (const sgn of [-1, 1]) {
      const armPos = centerVec.clone().addScaledVector(perp, sgn * sideOffset).addScaledVector(dirVec, earLen * 0.42);
      const earBody = new THREE.Mesh(
        new THREE.BoxGeometry(radius * 1.55, earLen * 0.84, earThick),
        mat
      );
      if (ax === 'x') earBody.geometry = new THREE.BoxGeometry(earThick, earLen * 0.84, radius * 1.55);
      earBody.position.copy(armPos);
      earBody.quaternion.copy(qArm);
      earBody.castShadow = true;
      earBody.receiveShadow = true;
      g.add(earBody);

      const hub = this._createJointDrum(ax, radius * 0.78, earThick + 2, mat);
      hub.position.copy(centerVec).addScaledVector(perp, sgn * sideOffset);
      g.add(hub);
    }
    return g;
  }

  _addBoltCircle(group, count, circleR, boltR, boltLen, yPos, mat) {
    const geo = new THREE.CylinderGeometry(boltR, boltR, boltLen, 10);
    for (let b = 0; b < count; b++) {
      const ang = (b * Math.PI * 2) / count + (count === 4 ? Math.PI / 4 : 0);
      const bolt = new THREE.Mesh(geo, mat);
      bolt.position.set(Math.cos(ang) * circleR, yPos, Math.sin(ang) * circleR);
      group.add(bolt);
    }
  }

  getDefaultBlockSpec(linkIndex) {
    const jNodes = [this.j1Node, this.j2Node, this.j3Node, this.j4Node, this.j5Node, this.j6Node];
    const nextLen = (linkIndex < 6 && jNodes[linkIndex]) ? Math.round(jNodes[linkIndex].position.length()) : 12;
    const defaults = [
      { shape: 'cylinder', w: 136, d: 136, h: nextLen || 120 }, // Part 0 Base
      { shape: 'box',      w: 48,  d: 48,  h: nextLen || 42  }, // Part 1 Shoulder J1
      { shape: 'box',      w: 38,  d: 32,  h: nextLen || 160 }, // Part 2 Upper arm J2
      { shape: 'cylinder', w: 52,  d: 52,  h: nextLen || 52  }, // Part 3 Elbow J3
      { shape: 'cylinder', w: 40,  d: 40,  h: nextLen || 180 }, // Part 4 Forearm J4
      { shape: 'cylinder', w: 42,  d: 42,  h: nextLen || 65  }, // Part 5 Wrist J5
      { shape: 'cylinder', w: 48,  d: 48,  h: 12              }, // Part 6 Flange J6
    ];
    const base = defaults[linkIndex] || defaults[0];
    const off = this.linkOffsets[linkIndex] || {};
    const sz = off.block_size || {};
    return {
      shape: (off.block_shape && off.block_shape !== 'auto') ? off.block_shape : base.shape,
      raw_shape: off.block_shape || 'auto',
      w: (sz.w && sz.w > 0) ? sz.w : base.w,
      d: (sz.d && sz.d > 0) ? sz.d : base.d,
      h: (sz.h && sz.h > 0) ? sz.h : base.h,
      has_custom: !!(off.block_size && (sz.w > 0 || sz.d > 0 || sz.h > 0)) || (off.block_shape && off.block_shape !== 'auto')
    };
  }

  setDefaultBlockSize(linkIndex, { shape, w, d, h }) {
    const off = this.linkOffsets[linkIndex];
    if (!off) return;
    off.block_shape = shape || 'auto';
    if (w === null && d === null && h === null) {
      off.block_size = null;
    } else {
      off.block_size = {
        w: Math.max(0, parseFloat(w) || 0),
        d: Math.max(0, parseFloat(d) || 0),
        h: Math.max(0, parseFloat(h) || 0)
      };
    }
    if (!this.hasCustomSTL[linkIndex] && this.meshHolders[linkIndex]) {
      if (this.linkMeshes[linkIndex]) {
        this.meshHolders[linkIndex].remove(this.linkMeshes[linkIndex]);
        this.linkMeshes[linkIndex] = null;
      }
      if (!off.deleted) {
        const mesh = this.createDefaultMeshForLink(linkIndex);
        this.tagMeshHierarchy(mesh, linkIndex);
        this.meshHolders[linkIndex].add(mesh);
        this.linkMeshes[linkIndex] = mesh;
      }
    }
    if (linkIndex === 6 && this.toolMesh) {
      const flangeThick = (off.block_size?.h && off.block_size.h > 0) ? off.block_size.h : 12;
      this.toolMesh.position.y = flangeThick;
    }
  }

  createDefaultMeshForLink(linkIndex) {
    const mat = this.linkMaterials[linkIndex];
    const matJoint = this.linkMaterials[0];
    const jNodes = [this.j1Node, this.j2Node, this.j3Node, this.j4Node, this.j5Node, this.j6Node];
    const nextVec = (linkIndex < 6 && jNodes[linkIndex])
      ? jNodes[linkIndex].position.clone()
      : new THREE.Vector3(0, 0, 0);
    const defaultAxes = ['z', 'z', 'y', 'y', 'z', 'y', 'z'];
    const jointAxis = (linkIndex > 0 && this.dhTable[linkIndex - 1]?.rot_axis)
      ? this.dhTable[linkIndex - 1].rot_axis
      : defaultAxes[linkIndex];

    const off = this.linkOffsets[linkIndex] || {};
    const sz = off.block_size || {};
    const customShape = (off.block_shape && off.block_shape !== 'auto') ? off.block_shape : null;
    const customW = (sz.w && sz.w > 0) ? sz.w : 0;
    const customD = (sz.d && sz.d > 0) ? sz.d : 0;
    const customH = (sz.h && sz.h > 0) ? sz.h : 0;

    const group = new THREE.Group();

    // Custom explicit box / cylinder override (per-model only, does not touch default template)
    if (customShape === 'box' || customShape === 'cylinder') {
      const wVal = customW || 48;
      const dVal = customD || wVal;
      const autoLen = nextVec.length() >= 1 ? nextVec.length() : (linkIndex === 6 ? 12 : 60);
      const lenVal = customH || autoLen;

      let mesh;
      if (customShape === 'box') {
        mesh = new THREE.Mesh(new THREE.BoxGeometry(wVal, lenVal, dVal), mat);
      } else {
        mesh = new THREE.Mesh(new THREE.CylinderGeometry(wVal / 2, dVal / 2, lenVal, 28), mat);
      }
      mesh.castShadow = true;
      mesh.receiveShadow = true;

      if (nextVec.length() >= 1.0 && !customH) {
        const dir = nextVec.clone().normalize();
        mesh.position.copy(nextVec).multiplyScalar(0.5);
        mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
      } else if (nextVec.length() >= 1.0) {
        const dir = nextVec.clone().normalize();
        mesh.position.copy(dir).multiplyScalar(lenVal / 2);
        mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
      } else {
        mesh.position.y = lenVal / 2;
      }
      group.add(mesh);
      return group;
    }

    switch (linkIndex) {
      case 0: {
        // Industrial Base Pedestal: bolted circular mounting plate + front X+ index + tapered column + slewing collar at J1
        const targetVec = customH ? new THREE.Vector3(0, customH, 0) : (nextVec.length() >= 1 ? nextVec : new THREE.Vector3(0, 120, 0));
        const h = Math.max(24, targetVec.y || targetVec.length());
        const plateR = customW ? customW / 2 : 76;
        const postR = customD ? customD / 2 : Math.min(48, plateR * 0.63);
        const baseH = Math.min(20, h * 0.24);

        // Wide mounting base flange
        const plate = new THREE.Mesh(new THREE.CylinderGeometry(plateR * 0.96, plateR * 1.06, baseH, 36), mat);
        plate.position.y = baseH / 2;
        plate.castShadow = true;
        plate.receiveShadow = true;
        group.add(plate);

        // 8 perimeter anchor bolts
        this._addBoltCircle(group, 8, plateR * 0.86, Math.max(3.2, plateR * 0.055), baseH * 0.45, baseH + 1.5, this.matMetalRing);

        // Front +X direction notch (makes robot facing unmistakable)
        const frontTab = new THREE.Mesh(new THREE.BoxGeometry(Math.max(16, plateR * 0.34), baseH * 0.72, Math.max(16, plateR * 0.34)), this.matAccent);
        frontTab.position.set(plateR * 0.9, baseH * 0.4, 0);
        group.add(frontTab);

        // Tapered pedestal rising to J1
        const collarH = Math.min(14, h * 0.14);
        if (targetVec.length() > baseH + collarH * 0.5) {
          const postStart = new THREE.Vector3(0, baseH, 0);
          const postEnd = targetVec.clone().add(new THREE.Vector3(0, -collarH * 0.7, 0));
          const delta = postEnd.clone().sub(postStart);
          const len = delta.length();
          if (len > 4) {
            const post = new THREE.Mesh(new THREE.CylinderGeometry(postR * 0.92, postR * 1.14, len, 32), mat);
            post.position.copy(postStart).addScaledVector(delta, 0.5);
            post.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), delta.clone().normalize());
            post.castShadow = true;
            post.receiveShadow = true;
            group.add(post);
          }
        }

        // Machined slewing ring interface at J1
        const ring = new THREE.Mesh(new THREE.CylinderGeometry(postR * 1.0, postR * 1.04, collarH, 32), this.matMetalRing);
        ring.position.copy(targetVec).add(new THREE.Vector3(0, -collarH * 0.45, 0));
        ring.castShadow = true;
        group.add(ring);

        const accentRing = new THREE.Mesh(new THREE.CylinderGeometry(postR * 1.02, postR * 1.02, Math.max(2.5, collarH * 0.2), 32), this.matAccent);
        accentRing.position.copy(targetVec).add(new THREE.Vector3(0, -collarH * 0.08, 0));
        group.add(accentRing);
        return group;
      }
      case 1: {
        // Rotating Turret & Shoulder Fork (spans J1 -> J2 cleanly with yoke ears around J2)
        const rHub = customW ? customW / 2 : 44;
        const turretH = customD ? customD * 0.85 : 34;

        // Turret drum seated flush on J1 (y >= 0 so it never clips Part 0 collar)
        const turret = new THREE.Mesh(new THREE.CylinderGeometry(rHub * 0.95, rHub * 1.02, turretH, 32), mat);
        turret.position.y = turretH * 0.5;
        turret.castShadow = true;
        turret.receiveShadow = true;
        group.add(turret);

        // Rear counterweight / motor housing behind J1
        const rearCap = new THREE.Mesh(new THREE.BoxGeometry(rHub * 0.85, turretH * 0.85, rHub * 1.25), this.matJointDark);
        rearCap.position.set(-rHub * 0.55, turretH * 0.5, 0);
        rearCap.castShadow = true;
        group.add(rearCap);

        // Shoulder neck spanning to J2
        const vec = (customH && nextVec.length() >= 1.0)
          ? nextVec.clone().normalize().multiplyScalar(customH)
          : (customH ? new THREE.Vector3(0, customH, 0) : nextVec);
        if (vec.length() >= 1.0) {
          group.add(this._createLinkConnector(vec, Math.max(16, rHub * 0.55), mat, true));
        }

        // Shoulder yoke/clevis ears framing J2 axis (wide enough for Part 2 bearing caps)
        const j2Axis = this.dhTable[1]?.rot_axis || 'y';
        const earBack = vec.length() >= 1.0 ? vec.clone().negate().normalize().multiplyScalar(32) : new THREE.Vector3(0, -28, 0);
        group.add(this._createClevisFork(vec, j2Axis, Math.max(20, rHub * 0.56), 64, earBack, mat));
        return group;
      }
      case 2: {
        // Upper Arm: prominent industrial servo drum at J2 + tapered dual-cheek boom with side rib connecting J2 -> J3
        const rad = customW ? customW / 2 : 22;
        const depth = customD || 52;
        group.add(this._createJointAssembly(jointAxis, Math.max(16, rad * 1.32), depth, this.matJointDark, true));

        const vec = (customH && nextVec.length() >= 1.0)
          ? nextVec.clone().normalize().multiplyScalar(customH)
          : (customH ? new THREE.Vector3(0, customH, 0) : nextVec);
        const len = vec.length();
        if (len >= 1.0) {
          const dir = vec.clone().normalize();
          const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);

          // Main tapered upper arm shell
          const body = new THREE.Mesh(
            new THREE.BoxGeometry(rad * 2.15, len, Math.max(24, depth * 0.68)),
            mat
          );
          body.position.copy(vec).multiplyScalar(0.5);
          body.quaternion.copy(q);
          body.castShadow = true;
          body.receiveShadow = true;
          group.add(body);

          // Side stiffening ribs (dark recessed accent)
          const ribThick = Math.max(3, depth * 0.08);
          for (const sgn of [-1, 1]) {
            const rib = new THREE.Mesh(
              new THREE.BoxGeometry(rad * 1.15, Math.max(12, len * 0.7), ribThick),
              this.matJointDark
            );
            const localOff = new THREE.Vector3(0, len * 0.5, sgn * (depth * 0.34 + ribThick * 0.35));
            localOff.applyQuaternion(q);
            rib.position.copy(localOff);
            rib.quaternion.copy(q);
            group.add(rib);
          }

          // Top rounded transition boss right below J3
          const boss = this._createJointDrum(jointAxis, Math.max(13, rad * 1.08), depth * 0.78, mat);
          boss.position.copy(vec);
          group.add(boss);
        }
        return group;
      }
      case 3: {
        // Elbow Housing (Part 3): strictly stays <= y=26mm so J4 Forearm twists cleanly ABOVE the seam ring!
        const rad = customW ? customW / 2 : 25;
        const depth = customD || 48;
        group.add(this._createJointAssembly(jointAxis, rad, depth, mat, true));

        // Transition saddle cradling J4 twist axis upward (or toward nextVec if non-zero)
        const vec = (customH && nextVec.length() >= 1.0)
          ? nextVec.clone().normalize().multiplyScalar(customH)
          : nextVec;
        if (vec.length() >= 1.0) {
          group.add(this._createLinkConnector(vec, Math.max(12, rad * 0.76), mat, false));
        } else {
          // Stationary elbow cap ends flush at y = 26mm (zero overlap with Part 4)
          const neck = new THREE.Mesh(new THREE.CylinderGeometry(rad * 0.76, rad * 0.9, 22, 28), mat);
          neck.position.y = 11;
          neck.castShadow = true;
          group.add(neck);
          const j4Ring = new THREE.Mesh(new THREE.CylinderGeometry(rad * 0.84, rad * 0.84, 4, 28), this.matMetalRing);
          j4Ring.position.y = 24;
          group.add(j4Ring);
        }
        return group;
      }
      case 4: {
        // Forearm Boom (Part 4): starts STRICTLY ABOVE Part 3's y=26mm seam ring when J4 is coaxial with J3!
        const rad = customW ? customW / 2 : 19;
        const coaxialWithJ3 = this.j4Node.position.length() < 1.0;
        const startY = coaxialWithJ3 ? 26 : 0;

        // J4 axial twist collar (sits cleanly ON TOP of Part 3's aluminum ring at y=26..38mm)
        const collarH = 12;
        const collar = new THREE.Mesh(new THREE.CylinderGeometry(rad * 1.12, rad * 1.14, collarH, 30), this.matJointDark);
        collar.position.y = startY + collarH * 0.5;
        collar.castShadow = true;
        collar.receiveShadow = true;
        group.add(collar);

        const seamLed = new THREE.Mesh(new THREE.CylinderGeometry(rad * 1.16, rad * 1.16, 2.2, 30), this.matAccent);
        seamLed.position.y = startY + 2.0;
        group.add(seamLed);

        const vec = (customH && nextVec.length() >= 1.0)
          ? nextVec.clone().normalize().multiplyScalar(customH)
          : (customH ? new THREE.Vector3(0, customH, 0) : nextVec);
        const len = vec.length();
        if (len >= 1.0) {
          const dir = vec.clone().normalize();
          const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);

          // Main tapered forearm tube (strictly from startY + collarH up to wrist yoke)
          const tubeStart = startY + collarH;
          const tubeEnd = Math.max(tubeStart + 10, len - 22);
          const tubeLen = tubeEnd - tubeStart;
          const tube = new THREE.Mesh(new THREE.CylinderGeometry(rad * 0.86, rad * 1.08, tubeLen, 30), mat);
          tube.position.copy(dir).multiplyScalar(tubeStart + tubeLen * 0.5);
          tube.quaternion.copy(q);
          tube.castShadow = true;
          tube.receiveShadow = true;
          group.add(tube);

          // Rear cable-conduit spine along -X side of forearm (strictly above collar)
          const spineLen = Math.max(10, tubeLen * 0.78);
          const spine = new THREE.Mesh(new THREE.BoxGeometry(Math.max(8, rad * 0.48), spineLen, Math.max(10, rad * 0.62)), this.matJointDark);
          const spineOff = new THREE.Vector3(-rad * 0.92, tubeStart + tubeLen * 0.48, 0).applyQuaternion(q);
          spine.position.copy(spineOff);
          spine.quaternion.copy(q);
          group.add(spine);

          // Mid aluminum reinforcement band
          const band = new THREE.Mesh(new THREE.CylinderGeometry(rad * 1.0, rad * 1.02, 5.5, 30), this.matMetalRing);
          band.position.copy(dir).multiplyScalar(tubeStart + tubeLen * 0.48);
          band.quaternion.copy(q);
          group.add(band);

          // Wrist clevis fork framing J5 (wide enough for Part 5 drum + bearing caps)
          const j5Axis = this.dhTable[4]?.rot_axis || 'y';
          group.add(this._createClevisFork(vec, j5Axis, Math.max(15, rad * 0.88), Math.max(40, rad * 2.15), dir.clone().negate().multiplyScalar(28), mat));
        }
        return group;
      }
      case 5: {
        // Wrist Pitch Hub: compact spherical-wrist drum at J5 + tapered snout rising to J6 flange
        const rad = customW ? customW / 2 : 17;
        const depth = customD || 32;
        group.add(this._createJointAssembly(jointAxis, rad * 1.05, depth, this.matJointDark, true));

        const vec = (customH && nextVec.length() >= 1.0)
          ? nextVec.clone().normalize().multiplyScalar(customH)
          : (customH ? new THREE.Vector3(0, customH, 0) : nextVec);
        const len = vec.length();
        if (len >= 1.0) {
          const dir = vec.clone().normalize();
          const q = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
          const snout = new THREE.Mesh(new THREE.CylinderGeometry(rad * 1.08, rad * 0.96, len, 28), mat);
          snout.position.copy(vec).multiplyScalar(0.5);
          snout.quaternion.copy(q);
          snout.castShadow = true;
          snout.receiveShadow = true;
          group.add(snout);

          const collar = new THREE.Mesh(new THREE.CylinderGeometry(rad * 1.15, rad * 1.15, 5, 28), this.matMetalRing);
          collar.position.copy(dir).multiplyScalar(Math.max(4, len - 3));
          collar.quaternion.copy(q);
          group.add(collar);
        }
        return group;
      }
      case 6:
      default: {
        // Precision ISO Tool Flange: machined disc + recessed face + 6 socket bolts + +X dowel pin
        const rad = customW ? customW / 2 : 24;
        const thickness = customH || 12;
        const flange = new THREE.Mesh(new THREE.CylinderGeometry(rad, rad * 1.03, thickness, 32), mat);
        flange.position.y = thickness / 2;
        flange.castShadow = true;
        flange.receiveShadow = true;
        group.add(flange);

        const faceRing = new THREE.Mesh(new THREE.CylinderGeometry(rad * 0.84, rad * 0.84, 1.8, 32), this.matJointDark);
        faceRing.position.y = thickness + 0.5;
        group.add(faceRing);

        // 6-bolt ISO circle
        this._addBoltCircle(group, 6, rad * 0.62, Math.max(1.8, rad * 0.085), 3.0, thickness + 1.2, this.matMetalRing);

        // Orientation dowel pin / keyway along +X
        const pin = new THREE.Mesh(new THREE.CylinderGeometry(Math.max(2.0, rad * 0.1), Math.max(2.0, rad * 0.1), 5, 12), this.matAccent);
        pin.position.set(rad * 0.82, thickness + 1.5, 0);
        group.add(pin);
        return group;
      }
    }
  }

  createDefaultToolMesh() {
    // Sleek industrial parallel-jaw gripper
    const group = new THREE.Group();
    const mount = new THREE.Mesh(new THREE.CylinderGeometry(20, 22, 8, 28), this.matJointDark);
    mount.position.y = 4;
    mount.castShadow = true;
    group.add(mount);

    const body = new THREE.Mesh(new THREE.BoxGeometry(44, 24, 26), this.matTool);
    body.position.y = 20;
    body.castShadow = true;
    group.add(body);

    const rail = new THREE.Mesh(new THREE.BoxGeometry(46, 5, 14), this.matMetalRing);
    rail.position.y = 33.5;
    group.add(rail);

    const led = new THREE.Mesh(new THREE.BoxGeometry(14, 3, 2.5), this.matAccent);
    led.position.set(0, 22, 13.5);
    group.add(led);

    this.defaultToolJawGroups = [];
    for (const sgn of [-1, 1]) {
      const jawHolder = new THREE.Group();
      const jaw = new THREE.Mesh(new THREE.BoxGeometry(6, 30, 12), this.matMetalRing);
      jaw.position.set(sgn * 4.25, 49, 0);
      jaw.castShadow = true;
      jawHolder.add(jaw);

      const pad = new THREE.Mesh(new THREE.BoxGeometry(2.5, 18, 12.5), this.matJointDark);
      pad.position.set(sgn * 1.25, 55, 0);
      jawHolder.add(pad);

      jawHolder.position.x = sgn * 15;
      group.add(jawHolder);
      this.defaultToolJawGroups.push({ holder: jawHolder, sgn });
    }
    return group;
  }

  createTcpGripperVisual() {
    const group = new THREE.Group();
    group.name = 'TCP_S3003_Gripper_Visual';

    const railMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.4, metalness: 0.55 });
    const jawMat = new THREE.MeshStandardMaterial({ color: 0x10b981, roughness: 0.35, metalness: 0.35 });
    const padMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.7, metalness: 0.1 });

    // Guide rail behind TCP pinch center
    const rail = new THREE.Mesh(new THREE.BoxGeometry(10, 10, 74), railMat);
    rail.position.set(-28, 0, 0);
    group.add(rail);
    this._tcpGripperRail = rail;

    this.tcpGripperJaws = [];
    for (const sgn of [-1, 1]) {
      const fingerGroup = new THREE.Group();
      // Finger bar extending forward from rail (-24..+8 mm) with inner gripping face at local z = 0
      const finger = new THREE.Mesh(new THREE.BoxGeometry(32, 9, 5), jawMat);
      finger.position.set(-8, 0, sgn * 3.5);
      const pad = new THREE.Mesh(new THREE.BoxGeometry(16, 11, 2), padMat);
      pad.position.set(-2, 0, sgn * 1.0);
      fingerGroup.add(finger, pad);
      group.add(fingerGroup);
      this.tcpGripperJaws.push({ holder: fingerGroup, sgn });
    }

    group.traverse((c) => { c.userData.ignoreMeasure = true; });
    return group;
  }

  _syncTcpGripperLayout() {
    if (!this.tcpGripperVisual) return;
    const defaultToolShown = !!(this.toolMesh && this.toolMesh.visible);
    const hasMountedStl = !!(this.mountedToolGroup && this.mountedToolGroup.children.length > 0 && this.mountedToolGroup.visible);
    const isServo = !this.activeToolProfile || this.activeToolProfile.control_type === 'servo_mm';
    this.tcpGripperVisual.visible = this.showTcpGripperVisual && !defaultToolShown && !hasMountedStl && isServo;

    // Align gripper approach axis with dominant TCP offset vector from J6 flange
    const ox = this.tcpOffset?.x || 0;
    const oy = this.tcpOffset?.y || 0;
    const oz = this.tcpOffset?.z || 0;
    if (Math.abs(oz) > Math.abs(ox) && Math.abs(oz) >= Math.abs(oy)) {
      this.tcpGripperVisual.rotation.set(0, 0, Math.PI / 2);
    } else if (Math.abs(oy) > Math.abs(ox)) {
      const s = oy >= 0 ? 1 : -1;
      this.tcpGripperVisual.rotation.set(0, s * (Math.PI / 2), 0);
    } else {
      this.tcpGripperVisual.rotation.set(0, ox >= 0 ? 0 : Math.PI, 0);
    }
  }

  updateMountedToolTransform(mo) {
    if (!this.mountedToolGroup || !mo) return;
    const r = (deg) => THREE.MathUtils.degToRad(deg || 0);
    // Robotics (X, Y, Z) -> Three.js (X, Z, -Y)
    this.mountedToolGroup.position.set(mo.dx || 0, mo.dz || 0, -(mo.dy || 0));
    this.mountedToolGroup.rotation.set(r(mo.rx), r(mo.rz), r(-(mo.ry || 0)), 'XYZ');
    const sc = Math.max(0.05, parseFloat(mo.scale) || 1.0);
    this.mountedToolGroup.scale.set(sc, sc, sc);
    this.root.updateMatrixWorld(true);
  }

  /**
   * Tự động tính vị trí mũi kẹp/công tác (TCP) trong hệ tọa độ mặt bích J6 theo vị trí lắp ráp thực tế của Tool.
   */
  syncTcpToMountedToolTip() {
    if (!this.mountedToolGroup || !this.mountedToolGroup.visible || !this.flangeNode) return null;
    this.root.updateMatrixWorld(true);
    const invFlange = new THREE.Matrix4().copy(this.flangeNode.matrixWorld).invert();
    const box = new THREE.Box3();
    const tmp = new THREE.Vector3();
    let hasJaws = false;

    const addMeshToBox = (rootObj) => {
      if (!rootObj) return;
      rootObj.traverse((obj) => {
        if (!obj.isMesh || !obj.visible || !obj.geometry?.attributes?.position) return;
        const pos = obj.geometry.attributes.position;
        const step = Math.max(1, Math.floor(pos.count / 300));
        const mToFlange = new THREE.Matrix4().multiplyMatrices(invFlange, obj.matrixWorld);
        for (let i = 0; i < pos.count; i += step) {
          tmp.fromBufferAttribute(pos, i).applyMatrix4(mToFlange);
          box.expandByPoint(tmp);
          hasJaws = true;
        }
      });
    };

    if (this.mountedJawNeg || this.mountedJawPos) {
      addMeshToBox(this.mountedJawNeg);
      addMeshToBox(this.mountedJawPos);
    }
    if (!hasJaws) {
      addMeshToBox(this.mountedToolGroup);
    }
    if (!hasJaws || box.isEmpty()) return null;

    // Pick center of jaws (or farthest face from flange origin 0,0,0 along dominant axis)
    const center = new THREE.Vector3();
    box.getCenter(center);
    // In flange Three.js coords: Robotics (X, Y, Z) = Three (X, -Z, Y)
    const tipRob = {
      x: Math.round(center.x * 10) / 10,
      y: Math.round(-center.z * 10) / 10,
      z: Math.round(center.y * 10) / 10,
      roll: this.tcpOffset?.roll ?? 0,
      pitch: this.tcpOffset?.pitch ?? 0,
      yaw: this.tcpOffset?.yaw ?? 0
    };
    this.setTCPOffset(tipRob);
    return tipRob;
  }

  _readMountedToolOffsetFromGroup() {
    if (!this.mountedToolGroup) return null;
    const g = this.mountedToolGroup;
    const deg = (rad) => Math.round(THREE.MathUtils.radToDeg(rad) * 10) / 10;
    const rnd = (v) => Math.round(v * 10) / 10;
    const r2 = (v) => Math.round(v * 100) / 100;
    return {
      dx: rnd(g.position.x),
      dy: rnd(-g.position.z),
      dz: rnd(g.position.y),
      rx: deg(g.rotation.x),
      ry: deg(-g.rotation.z),
      rz: deg(g.rotation.y),
      scale: r2(Math.max(0.1, g.scale.x || 1.0))
    };
  }

  _robAxisToThreeVec(axisStr) {
    const s = String(axisStr || 'z').toLowerCase();
    const sign = s.startsWith('-') ? -1 : 1;
    const a = s.replace(/^[+-]/, '');
    if (a === 'x') return new THREE.Vector3(sign, 0, 0);
    if (a === 'y') return new THREE.Vector3(0, 0, -sign); // Robotics +Y = Three -Z
    return new THREE.Vector3(0, sign, 0);                 // Robotics +Z = Three +Y
  }

  /**
   * Ràng buộc Tool: Đồng tâm mặt bích J6 (dx=0, dy=0, dz=0).
   */
  constrainToolConcentricFlange() {
    const cur = this._readMountedToolOffsetFromGroup() || { rx: 0, ry: 0, rz: 0, scale: 1.0 };
    const mo = { ...cur, dx: 0, dy: 0, dz: 0 };
    if (this.activeToolProfile) this.activeToolProfile.mount_offset = mo;
    this.updateMountedToolTransform(mo);
    return mo;
  }

  /**
   * Ràng buộc Tool: Áp sát mặt đáy/lưng của Tool chạm khít mặt bích J6 (0) dọc theo trục Robotics X/Y/Z.
   */
  constrainToolFlushToFlange(axis = 'z', sign = 1) {
    if (!this.mountedToolGroup || !this.flangeNode) return null;
    this.root.updateMatrixWorld(true);

    const invFlange = new THREE.Matrix4().copy(this.flangeNode.matrixWorld).invert();
    const localBox = new THREE.Box3();
    const tmp = new THREE.Vector3();
    let hasVerts = false;

    this.mountedToolGroup.traverse((obj) => {
      if (!obj.isMesh || !obj.visible || !obj.geometry) return;
      const pos = obj.geometry.attributes?.position;
      if (!pos) return;
      const step = Math.max(1, Math.floor(pos.count / 400));
      const mToFlange = new THREE.Matrix4().multiplyMatrices(invFlange, obj.matrixWorld);
      for (let i = 0; i < pos.count; i += step) {
        tmp.fromBufferAttribute(pos, i).applyMatrix4(mToFlange);
        localBox.expandByPoint(tmp);
        hasVerts = true;
      }
    });
    if (!hasVerts || localBox.isEmpty()) return null;

    // Convert Three localBox to Robotics local min/max: Rob(X, Y, Z) = Three(X, -Z, Y)
    const robMin = { x: localBox.min.x, y: -localBox.max.z, z: localBox.min.y };
    const robMax = { x: localBox.max.x, y: -localBox.min.z, z: localBox.max.y };
    const cur = this._readMountedToolOffsetFromGroup() || { dx: 0, dy: 0, dz: 0, rx: 0, ry: 0, rz: 0, scale: 1.0 };
    const ax = String(axis || 'z').toLowerCase();
    const shift = (sign >= 0) ? -robMin[ax] : -robMax[ax];
    const key = `d${ax}`;
    cur[key] = Math.round(((cur[key] || 0) + shift) * 10) / 10;

    if (this.activeToolProfile) this.activeToolProfile.mount_offset = cur;
    this.updateMountedToolTransform(cur);
    return cur;
  }

  /**
   * Ràng buộc Tool: Căn trục của Tool thẳng hàng (song song/đồng trục) theo trục của Khớp J1..J6 hoặc Mặt bích.
   */
  alignToolAxisToJoint(targetJointIndex = 6, toolAxis = 'z', jointAxis = 'z') {
    if (!this.mountedToolGroup || !this.flangeNode) return null;
    this.root.updateMatrixWorld(true);

    const refNode = (targetJointIndex === 6)
      ? this.flangeNode
      : (this.parentNodes[targetJointIndex] || this.flangeNode);

    const refWorldQuat = new THREE.Quaternion();
    refNode.getWorldQuaternion(refWorldQuat);
    const targetWorldVec = this._robAxisToThreeVec(jointAxis).applyQuaternion(refWorldQuat).normalize();

    const flangeWorldQuat = new THREE.Quaternion();
    this.flangeNode.getWorldQuaternion(flangeWorldQuat);
    const targetInFlange = targetWorldVec.clone().applyQuaternion(flangeWorldQuat.clone().invert()).normalize();

    const toolLocalVec = this._robAxisToThreeVec(toolAxis).normalize();
    const q = new THREE.Quaternion().setFromUnitVectors(toolLocalVec, targetInFlange);
    this.mountedToolGroup.quaternion.copy(q);
    this.mountedToolGroup.rotation.setFromQuaternion(this.mountedToolGroup.quaternion, 'XYZ');
    this.root.updateMatrixWorld(true);

    const mo = this._readMountedToolOffsetFromGroup();
    if (mo && this.activeToolProfile) this.activeToolProfile.mount_offset = mo;
    return mo;
  }

  resolveCadTargetFromObject(threeObj) {
    let cur = threeObj;
    while (cur) {
      if (cur.userData && cur.userData.targetType === 'mounted_tool') {
        return {
          type: 'mounted_tool',
          index: 0,
          key: 'mounted_tool',
          name: this.activeToolProfile?.name || 'Tool (Tay gắp)',
          object: this.mountedToolGroup
        };
      }
      if (cur.userData && cur.userData.linkIndex !== undefined) {
        const idx = cur.userData.linkIndex;
        return {
          type: 'robot_link',
          index: idx,
          key: `link_${idx}`,
          name: this.linkOffsets[idx]?.name || `Part ${idx}`,
          object: this.meshHolders[idx]
        };
      }
      cur = cur.parent;
    }
    return null;
  }

  _quatFromTwoUnitVectors(u, v) {
    const a = u.clone().normalize();
    const b = v.clone().normalize();
    const dot = a.dot(b);
    if (dot > 0.999999) return new THREE.Quaternion();
    if (dot < -0.999999) {
      const ortho = Math.abs(a.x) < 0.9 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 1, 0);
      const axis = new THREE.Vector3().crossVectors(a, ortho).normalize();
      return new THREE.Quaternion().setFromAxisAngle(axis, Math.PI);
    }
    return new THREE.Quaternion().setFromUnitVectors(a, b);
  }

  /**
   * Bộ giải ràng buộc lắp ráp CAD 3D:
   * - mate: 2 mặt phẳng áp vô nhau (pháp tuyến ngược chiều)
   * - flush: 2 mặt phẳng đồng phẳng cùng chiều (pháp tuyến cùng chiều)
   * - concentric: 2 trục / lỗ trụ đồng tâm thẳng hàng
   * - point: trùng điểm / tâm
   */
  applyCadMate(pick1, pick2, mateType = 'mate', options = {}) {
    if (!pick1 || !pick2) return { ok: false, error: 'Thiếu đối tượng chọn.' };
    const t1 = this.resolveCadTargetFromObject(pick1.object);
    const t2 = this.resolveCadTargetFromObject(pick2.object);
    if (!t1 || !t1.object) return { ok: false, error: 'Chi tiết 1 phải là Part của Robot hoặc Tay gắp.' };
    if (!t2 || !t2.object) return { ok: false, error: 'Chi tiết 2 không hợp lệ.' };
    if (t1.key === t2.key) return { ok: false, error: 'Hãy chọn 2 chi tiết khác nhau!' };

    this.root.updateMatrixWorld(true);
    const obj1 = t1.object;
    const parent1 = obj1.parent;
    if (!parent1) return { ok: false, error: 'Không tìm thấy hệ tọa độ cha của chi tiết 1.' };

    const flip = !!options.flip;
    const offsetMm = parseFloat(options.offsetMm) || 0;

    // Anchor point in obj1 local space BEFORE rotating
    const anchor1World = (pick1.centroid || pick1.origin || pick1.point).clone();
    const anchor1Local = obj1.worldToLocal(anchor1World.clone());

    let qDelta = new THREE.Quaternion();
    if (mateType === 'mate' || mateType === 'flush') {
      if (!pick1.normal || !pick2.normal) return { ok: false, error: 'Hãy chọn 2 mặt phẳng hợp lệ.' };
      const wantOpposite = (mateType === 'mate') ? !flip : flip;
      const targetN = wantOpposite ? pick2.normal.clone().negate() : pick2.normal.clone();
      qDelta = this._quatFromTwoUnitVectors(pick1.normal, targetN);
    } else if (mateType === 'concentric') {
      if (!pick1.axis || !pick2.axis) return { ok: false, error: 'Hãy chọn 2 trục / bề mặt trụ hợp lệ.' };
      let targetA = pick2.axis.clone().normalize();
      if (pick1.axis.dot(targetA) < 0) targetA.negate();
      if (flip) targetA.negate();
      qDelta = this._quatFromTwoUnitVectors(pick1.axis, targetA);
    }

    // Apply world rotation to obj1
    const oldWorldQuat = new THREE.Quaternion();
    obj1.getWorldQuaternion(oldWorldQuat);
    const newWorldQuat = qDelta.clone().multiply(oldWorldQuat);
    const parentWorldQuat = new THREE.Quaternion();
    parent1.getWorldQuaternion(parentWorldQuat);
    const newLocalQuat = parentWorldQuat.clone().invert().multiply(newWorldQuat);
    obj1.quaternion.copy(newLocalQuat);
    obj1.rotation.setFromQuaternion(obj1.quaternion, 'XYZ');
    this.root.updateMatrixWorld(true);

    // Where anchor1 landed in world space after rotation
    const anchor1After = anchor1Local.clone().applyMatrix4(obj1.matrixWorld);
    let worldShift = new THREE.Vector3();

    if (mateType === 'mate' || mateType === 'flush') {
      const p2 = (pick2.centroid || pick2.point).clone();
      const n2 = pick2.normal.clone().normalize();
      const signedDist = p2.sub(anchor1After).dot(n2) + offsetMm;
      worldShift = n2.multiplyScalar(signedDist);
    } else if (mateType === 'concentric') {
      const p2 = (pick2.origin || pick2.centroid || pick2.point).clone();
      const a2 = pick2.axis.clone().normalize();
      const delta = p2.sub(anchor1After);
      const axial = a2.clone().multiplyScalar(delta.dot(a2));
      worldShift = delta.sub(axial);
    } else if (mateType === 'point') {
      const p2 = (pick2.point || pick2.centroid || pick2.origin).clone();
      worldShift = p2.sub(anchor1After);
    }

    const curWorldPos = new THREE.Vector3();
    obj1.getWorldPosition(curWorldPos);
    const targetWorldPos = curWorldPos.add(worldShift);
    obj1.position.copy(parent1.worldToLocal(targetWorldPos));
    this.root.updateMatrixWorld(true);

    if (t1.type === 'mounted_tool') {
      const mo = this._readMountedToolOffsetFromGroup();
      if (mo && this.activeToolProfile) this.activeToolProfile.mount_offset = mo;
      return { ok: true, target: t1, mountOffset: mo };
    } else {
      const off = this.readBackOffsetFromHolder(t1.index);
      return { ok: true, target: t1, linkOffset: off };
    }
  }

  /**
   * Xoay nhanh Tool bước 90° quanh trục X/Y/Z của mặt bích J6.
   */
  rotateToolStep90(axis = 'z', dir = 1) {
    if (!this.mountedToolGroup) return null;
    const angle = (Math.PI / 2) * (dir >= 0 ? 1 : -1);
    const v = this._robAxisToThreeVec(axis);
    const q = new THREE.Quaternion().setFromAxisAngle(v, angle);
    this.mountedToolGroup.quaternion.premultiply(q);
    this.mountedToolGroup.rotation.setFromQuaternion(this.mountedToolGroup.quaternion, 'XYZ');
    this.root.updateMatrixWorld(true);

    const mo = this._readMountedToolOffsetFromGroup();
    if (mo && this.activeToolProfile) this.activeToolProfile.mount_offset = mo;
    return mo;
  }

  resolveCadTargetFromObject(threeObj) {
    let cur = threeObj;
    while (cur) {
      if (cur.userData && cur.userData.targetType === 'mounted_tool') {
        return {
          type: 'mounted_tool',
          index: 0,
          key: 'mounted_tool',
          name: this.activeToolProfile?.name || 'Tool (Tay gắp)',
          object: this.mountedToolGroup
        };
      }
      if (cur.userData && cur.userData.linkIndex !== undefined) {
        const idx = cur.userData.linkIndex;
        return {
          type: 'robot_link',
          index: idx,
          key: `link_${idx}`,
          name: this.linkOffsets[idx]?.name || `Part ${idx}`,
          object: this.meshHolders[idx]
        };
      }
      cur = cur.parent;
    }
    return null;
  }

  _quatFromTwoUnitVectors(u, v) {
    const a = u.clone().normalize();
    const b = v.clone().normalize();
    const dot = a.dot(b);
    if (dot > 0.999999) return new THREE.Quaternion();
    if (dot < -0.999999) {
      const ortho = Math.abs(a.x) < 0.9 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 1, 0);
      const axis = new THREE.Vector3().crossVectors(a, ortho).normalize();
      return new THREE.Quaternion().setFromAxisAngle(axis, Math.PI);
    }
    return new THREE.Quaternion().setFromUnitVectors(a, b);
  }

  /**
   * Bộ giải ràng buộc lắp ráp CAD 3D:
   * - mate: 2 mặt phẳng áp vô nhau (pháp tuyến ngược chiều)
   * - flush: 2 mặt phẳng đồng phẳng cùng chiều (pháp tuyến cùng chiều)
   * - concentric: 2 trục / lỗ trụ đồng tâm thẳng hàng
   * - point: trùng điểm / tâm
   */
  applyCadMate(pick1, pick2, mateType = 'mate', options = {}) {
    if (!pick1 || !pick2) return { ok: false, error: 'Thiếu đối tượng chọn.' };
    const t1 = this.resolveCadTargetFromObject(pick1.object);
    const t2 = this.resolveCadTargetFromObject(pick2.object);
    if (!t1 || !t1.object) return { ok: false, error: 'Chi tiết 1 phải là Part của Robot hoặc Tay gắp.' };
    if (!t2 || !t2.object) return { ok: false, error: 'Chi tiết 2 không hợp lệ.' };
    if (t1.key === t2.key) return { ok: false, error: 'Hãy chọn 2 chi tiết khác nhau!' };

    this.root.updateMatrixWorld(true);
    const obj1 = t1.object;
    const parent1 = obj1.parent;
    if (!parent1) return { ok: false, error: 'Không tìm thấy hệ tọa độ cha của chi tiết 1.' };

    const flip = !!options.flip;
    const offsetMm = parseFloat(options.offsetMm) || 0;

    // Anchor point in obj1 local space BEFORE rotating
    const anchor1World = (pick1.centroid || pick1.origin || pick1.point).clone();
    const anchor1Local = obj1.worldToLocal(anchor1World.clone());

    let qDelta = new THREE.Quaternion();
    if (mateType === 'mate' || mateType === 'flush') {
      if (!pick1.normal || !pick2.normal) return { ok: false, error: 'Hãy chọn 2 mặt phẳng hợp lệ.' };
      const wantOpposite = (mateType === 'mate') ? !flip : flip;
      const targetN = wantOpposite ? pick2.normal.clone().negate() : pick2.normal.clone();
      qDelta = this._quatFromTwoUnitVectors(pick1.normal, targetN);
    } else if (mateType === 'concentric') {
      if (!pick1.axis || !pick2.axis) return { ok: false, error: 'Hãy chọn 2 trục / bề mặt trụ hợp lệ.' };
      let targetA = pick2.axis.clone().normalize();
      if (pick1.axis.dot(targetA) < 0) targetA.negate();
      if (flip) targetA.negate();
      qDelta = this._quatFromTwoUnitVectors(pick1.axis, targetA);
    }

    // Apply world rotation to obj1
    const oldWorldQuat = new THREE.Quaternion();
    obj1.getWorldQuaternion(oldWorldQuat);
    const newWorldQuat = qDelta.clone().multiply(oldWorldQuat);
    const parentWorldQuat = new THREE.Quaternion();
    parent1.getWorldQuaternion(parentWorldQuat);
    const newLocalQuat = parentWorldQuat.clone().invert().multiply(newWorldQuat);
    obj1.quaternion.copy(newLocalQuat);
    obj1.rotation.setFromQuaternion(obj1.quaternion, 'XYZ');
    this.root.updateMatrixWorld(true);

    // Where anchor1 landed in world space after rotation
    const anchor1After = anchor1Local.clone().applyMatrix4(obj1.matrixWorld);
    let worldShift = new THREE.Vector3();

    if (mateType === 'mate' || mateType === 'flush') {
      const p2 = (pick2.centroid || pick2.point).clone();
      const n2 = pick2.normal.clone().normalize();
      const signedDist = p2.sub(anchor1After).dot(n2) + offsetMm;
      worldShift = n2.multiplyScalar(signedDist);
    } else if (mateType === 'concentric') {
      const p2 = (pick2.origin || pick2.centroid || pick2.point).clone();
      const a2 = pick2.axis.clone().normalize();
      const delta = p2.sub(anchor1After);
      const axial = a2.clone().multiplyScalar(delta.dot(a2));
      worldShift = delta.sub(axial);
    } else if (mateType === 'point') {
      const p2 = (pick2.point || pick2.centroid || pick2.origin).clone();
      worldShift = p2.sub(anchor1After);
    }

    const curWorldPos = new THREE.Vector3();
    obj1.getWorldPosition(curWorldPos);
    const targetWorldPos = curWorldPos.add(worldShift);
    obj1.position.copy(parent1.worldToLocal(targetWorldPos));
    this.root.updateMatrixWorld(true);

    if (t1.type === 'mounted_tool') {
      const mo = this._readMountedToolOffsetFromGroup();
      if (mo && this.activeToolProfile) this.activeToolProfile.mount_offset = mo;
      return { ok: true, target: t1, mountOffset: mo };
    } else {
      const off = this.readBackOffsetFromHolder(t1.index);
      return { ok: true, target: t1, linkOffset: off };
    }
  }

  async setActiveToolProfile(toolProfile) {
    this.activeToolProfile = toolProfile || null;
    const seq = ++this._toolLoadSeq;

    if (this.mountedToolGroup) {
      while (this.mountedToolGroup.children.length > 0) {
        const ch = this.mountedToolGroup.children[0];
        this.mountedToolGroup.remove(ch);
      }
    }
    this.mountedJawNeg = null;
    this.mountedJawPos = null;

    if (!toolProfile || toolProfile.id === 'none') {
      if (this.mountedToolGroup) this.mountedToolGroup.visible = false;
      this._syncTcpGripperLayout();
      return;
    }

    const mo = toolProfile.mount_offset || {};
    const r = (deg) => THREE.MathUtils.degToRad(deg || 0);
    if (this.mountedToolGroup) {
      this.updateMountedToolTransform(mo);
      this.mountedToolGroup.visible = this.showTcpGripperVisual;
    }

    const loadStlBuffer = async (url) => {
      const res = await fetch(url);
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const buf = await res.arrayBuffer();
      const loader = new THREE.STLLoader();
      const geom = loader.parse(buf);
      // Exported tool STL is in Robotics Z-up (X, Y, Z) -> Three.js (X, Z, -Y) via rotateX(-pi/2)
      geom.rotateX(-Math.PI / 2);
      geom.computeVertexNormals();
      return geom;
    };

    try {
      if (toolProfile.body_stl && toolProfile.jaw_neg_stl && toolProfile.jaw_pos_stl && typeof THREE.STLLoader !== 'undefined') {
        const [gBody, gNeg, gPos] = await Promise.all([
          loadStlBuffer(toolProfile.body_stl),
          loadStlBuffer(toolProfile.jaw_neg_stl),
          loadStlBuffer(toolProfile.jaw_pos_stl),
        ]);
        if (seq !== this._toolLoadSeq) return;
        const bodyMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.42, metalness: 0.45 });
        const jawMat = new THREE.MeshStandardMaterial({ color: 0x10b981, roughness: 0.35, metalness: 0.35 });
        const mBody = new THREE.Mesh(gBody, bodyMat);
        const mNeg = new THREE.Mesh(gNeg, jawMat);
        const mPos = new THREE.Mesh(gPos, jawMat);
        [mBody, mNeg, mPos].forEach(m => {
          m.castShadow = true;
          m.receiveShadow = true;
          m.userData = { targetType: 'mounted_tool' };
        });
        this.mountedJawNeg = mNeg;
        this.mountedJawPos = mPos;
        this.mountedToolGroup.add(mBody, mNeg, mPos);
        this.setGripperOpeningMm(this.gripperOpeningMm, this.gripperMaxMm);
      } else if (toolProfile.stl_file && typeof THREE.STLLoader !== 'undefined') {
        const gFull = await loadStlBuffer(toolProfile.stl_file);
        if (seq !== this._toolLoadSeq) return;
        const toolMat = new THREE.MeshStandardMaterial({ color: 0x0ea5e9, roughness: 0.38, metalness: 0.42 });
        const mTool = new THREE.Mesh(gFull, toolMat);
        mTool.castShadow = true;
        mTool.receiveShadow = true;
        mTool.userData = { targetType: 'mounted_tool' };
        this.mountedToolGroup.add(mTool);
      } else {
        // Procedural tool mesh for pneumatic / drill / welder / pen profiles without custom STL yet
        const proc = this._createProceduralToolByCategory(toolProfile);
        if (proc) this.mountedToolGroup.add(proc);
      }
    } catch (e) {
      console.warn('Failed to load tool STL:', e);
    }
    this._syncTcpGripperLayout();
  }

  _createProceduralToolByCategory(tool) {
    const g = new THREE.Group();
    const cat = tool?.category || 'none';
    const matDark = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.45, metalness: 0.55 });
    const matMetal = new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.28, metalness: 0.78 });
    const len = Math.max(40, tool?.collision?.length_mm || 90);
    if (cat === 'spindle_drill') {
      const body = new THREE.Mesh(new THREE.CylinderGeometry(18, 18, len * 0.58, 24), matDark);
      body.rotation.z = -Math.PI / 2;
      body.position.x = len * 0.29;
      const bit = new THREE.Mesh(new THREE.CylinderGeometry(2.5, 4.5, len * 0.42, 16), matMetal);
      bit.rotation.z = -Math.PI / 2;
      bit.position.x = len * 0.79;
      g.add(body, bit);
    } else if (cat === 'welder') {
      const handle = new THREE.Mesh(new THREE.CylinderGeometry(11, 13, len * 0.65, 20), matDark);
      handle.rotation.z = -Math.PI / 2;
      handle.position.x = len * 0.325;
      const nozzle = new THREE.Mesh(new THREE.CylinderGeometry(4, 9, len * 0.35, 20), new THREE.MeshStandardMaterial({ color: 0xd97706, roughness: 0.3, metalness: 0.8 }));
      nozzle.rotation.z = -Math.PI / 2;
      nozzle.position.x = len * 0.825;
      g.add(handle, nozzle);
    } else if (cat === 'pen_plotter') {
      const holder = new THREE.Mesh(new THREE.CylinderGeometry(9, 9, len * 0.65, 20), matDark);
      holder.rotation.z = -Math.PI / 2;
      holder.position.x = len * 0.325;
      const tip = new THREE.Mesh(new THREE.ConeGeometry(4.5, len * 0.35, 16), new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.4 }));
      tip.rotation.z = -Math.PI / 2;
      tip.position.x = len * 0.825;
      g.add(holder, tip);
    } else {
      // Pneumatic gripper
      const body = new THREE.Mesh(new THREE.BoxGeometry(len * 0.55, 24, 44), matMetal);
      body.position.x = len * 0.275;
      g.add(body);
      for (const sgn of [-1, 1]) {
        const jaw = new THREE.Mesh(new THREE.BoxGeometry(len * 0.45, 12, 6), matDark);
        jaw.position.set(len * 0.775, 0, sgn * 14);
        g.add(jaw);
      }
    }
    g.traverse((c) => { c.userData = { targetType: 'mounted_tool' }; });
    return g;
  }

  setTcpGripperVisualVisible(visible) {
    this.showTcpGripperVisual = !!visible;
    if (this.mountedToolGroup && this.activeToolProfile && this.activeToolProfile.id !== 'none') {
      this.mountedToolGroup.visible = this.showTcpGripperVisual;
    }
    this._syncTcpGripperLayout();
  }

  setGripperOpeningMm(widthMm, maxMm = 60) {
    const cap = Math.max(5, parseFloat(maxMm) || 60);
    const w = Math.max(0, Math.min(cap, parseFloat(widthMm) ?? cap));
    this.gripperMaxMm = cap;
    this.gripperOpeningMm = w;
    const halfGap = w * 0.5;

    // Animate converted MGN7C real STL jaws along Robotics Y (Three.js -Z)!
    if (this.mountedJawNeg) {
      this.mountedJawNeg.position.z = +halfGap; // Robotics -Y
    }
    if (this.mountedJawPos) {
      this.mountedJawPos.position.z = -halfGap; // Robotics +Y
    }

    if (Array.isArray(this.defaultToolJawGroups)) {
      this.defaultToolJawGroups.forEach(({ holder, sgn }) => {
        if (holder) holder.position.x = sgn * halfGap;
      });
    }
    if (Array.isArray(this.tcpGripperJaws)) {
      if (this._tcpGripperRail) {
        this._tcpGripperRail.scale.z = Math.max(0.6, (cap + 16) / 74.0);
      }
      this.tcpGripperJaws.forEach(({ holder, sgn }) => {
        if (holder) holder.position.z = sgn * halfGap;
      });
    }
    this._syncTcpGripperLayout();
  }

  _applyJointNodeRotation(node, jointIdx, angleDeg, includeSimOffset = true) {
    const r = (deg) => THREE.MathUtils.degToRad(deg);
    const defaultAxes = ["z", "y", "y", "z", "y", "z"];

    const row = this.dhTable[jointIdx] || {};
    const axis = (row.rot_axis || defaultAxes[jointIdx]).toLowerCase();
    const offset = includeSimOffset ? (this.simHomeOffsets?.[jointIdx] || 0) : 0;
    const invertSimJoint = (jointIdx === 2 || jointIdx === 3 || jointIdx === 4);
    const directedAngle = invertSimJoint ? -(angleDeg || 0) : (angleDeg || 0);
    const totalDeg = directedAngle + offset;
    const simAngleDeg = (jointIdx === 0) ? -totalDeg : totalDeg;

    // Rotate cleanly around the joint's configured axis by simAngleDeg (Home 0° = exact assembled STL pose)
    if (axis === "x") {
      node.quaternion.setFromAxisAngle(new THREE.Vector3(1, 0, 0), r(simAngleDeg));
    } else if (axis === "y") {
      node.quaternion.setFromAxisAngle(new THREE.Vector3(0, 0, -1), r(simAngleDeg));
    } else {
      node.quaternion.setFromAxisAngle(new THREE.Vector3(0, 1, 0), r(simAngleDeg));
    }
  }

  setSimHomeOffsets(offsets) {
    if (Array.isArray(offsets) && offsets.length >= 6) {
      this.simHomeOffsets = offsets.slice(0, 6).map(v => parseFloat(v) || 0);
      this.setJointAngles(this.joints);
    }
  }

  setHomeBackoffOffsets(offsets) {
    if (Array.isArray(offsets) && offsets.length >= 6) {
      this.homeBackoffOffsets = offsets.slice(0, 6).map(v => parseFloat(v) || 0);
    }
  }

  setJointAngles(anglesDeg) {
    this.joints = [...anglesDeg];
    const jNodes = [this.j1Node, this.j2Node, this.j3Node, this.j4Node, this.j5Node, this.j6Node];
    for (let i = 0; i < 6; i++) {
      this._applyJointNodeRotation(jNodes[i], i, anglesDeg[i] || 0);
    }
    this.root.updateMatrixWorld(true);
  }

  setTCPOffset(offset) {
    this.tcpOffset = { ...this.tcpOffset, ...offset };
    this.updateTCPTransform();
  }

  updateTCPTransform() {
    this.tcpTarget.position.set(this.tcpOffset.x, this.tcpOffset.z, -this.tcpOffset.y);
    // Robotics intrinsic ZYX (Rz(yaw) * Ry(pitch) * Rx(roll)) maps to Three.js 'YZX'
    this.tcpTarget.rotation.set(
      THREE.MathUtils.degToRad(this.tcpOffset.roll),
      THREE.MathUtils.degToRad(this.tcpOffset.yaw),
      THREE.MathUtils.degToRad(-this.tcpOffset.pitch),
      'YZX'
    );
    this._syncTcpGripperLayout();
    this.root.updateMatrixWorld(true);
  }

  getTCPWorldPose() {
    const worldPos = new THREE.Vector3();
    const worldQuat = new THREE.Quaternion();
    this.tcpTarget.getWorldPosition(worldPos);
    this.tcpTarget.getWorldQuaternion(worldQuat);

    // Match backend forward.py intrinsic ZYX (Rz(yaw) * Ry(pitch) * Rx(roll)) convention
    const euler = new THREE.Euler().setFromQuaternion(worldQuat, 'YZX');
    return {
      x: Math.round(worldPos.x * 100) / 100,
      y: Math.round(-worldPos.z * 100) / 100,
      z: Math.round(worldPos.y * 100) / 100,
      roll: Math.round(THREE.MathUtils.radToDeg(euler.x) * 100) / 100,
      pitch: Math.round(-THREE.MathUtils.radToDeg(euler.z) * 100) / 100,
      yaw: Math.round(THREE.MathUtils.radToDeg(euler.y) * 100) / 100
    };
  }

  _buildToolTargetGhostMeshes() {
    if (!this.toolTargetGhost) {
      this.toolTargetGhost = new THREE.Group();
      this.toolTargetGhost.name = 'Tool_Target_Ghost';
      this.toolTargetGhost.userData = { targetType: 'tool_ghost', ignoreMeasure: true };
      this.scene.add(this.toolTargetGhost);
    }
    while (this.toolTargetGhost.children.length > 0) {
      const ch = this.toolTargetGhost.children[0];
      this.toolTargetGhost.remove(ch);
    }

    // Small glowing TCP marker + axes at ghost origin
    const tipDot = new THREE.Mesh(
      new THREE.SphereGeometry(4.2, 16, 16),
      new THREE.MeshBasicMaterial({ color: 0x00e5ff, transparent: true, opacity: 0.85, depthTest: false })
    );
    tipDot.renderOrder = 999;
    this.toolTargetGhost.add(tipDot);
    const axes = this.createRoboticsAxesHelper(42);
    this.toolTargetGhost.add(axes);

    // Compute transform from tcpTarget -> mountedToolGroup in flangeNode local space
    this.root.updateMatrixWorld(true);
    const ghostBody = new THREE.Group();
    if (this.mountedToolGroup && this.mountedToolGroup.visible && this.mountedToolGroup.children.length > 0) {
      this.root.updateMatrixWorld(true);
      const tcpWorldInv = new THREE.Matrix4().copy(this.tcpTarget.matrixWorld).invert();
      const toolWorldInv = new THREE.Matrix4().copy(this.mountedToolGroup.matrixWorld).invert();
      const relMat = new THREE.Matrix4().multiplyMatrices(tcpWorldInv, this.mountedToolGroup.matrixWorld);
      relMat.decompose(ghostBody.position, ghostBody.quaternion, ghostBody.scale);

      const ghostMat = new THREE.MeshStandardMaterial({
        color: 0x22d3ee,
        emissive: 0x0891b2,
        emissiveIntensity: 0.35,
        roughness: 0.35,
        metalness: 0.2,
        transparent: true,
        opacity: 0.48,
        depthWrite: false
      });
      this.mountedToolGroup.traverse((obj) => {
        if (!obj.isMesh || !obj.visible || !obj.geometry) return;
        const m = new THREE.Mesh(obj.geometry, ghostMat);
        // Preserve full nested parent transform inside mountedToolGroup!
        const objRel = new THREE.Matrix4().multiplyMatrices(toolWorldInv, obj.matrixWorld);
        objRel.decompose(m.position, m.quaternion, m.scale);
        m.userData = { targetType: 'tool_ghost', ignoreMeasure: true };
        ghostBody.add(m);
      });
    } else if (this.tcpGripperVisual) {
      const clone = this.tcpGripperVisual.clone();
      clone.visible = true;
      clone.traverse((c) => {
        if (c.isMesh && c.material) {
          c.material = c.material.clone();
          c.material.transparent = true;
          c.material.opacity = 0.5;
          c.material.color.setHex(0x22d3ee);
        }
      });
      ghostBody.add(clone);
    }
    this.toolTargetGhost.add(ghostBody);
  }

  showToolTargetGhost(pose = null) {
    this._buildToolTargetGhostMeshes();
    if (pose) {
      this.setToolTargetGhostPose(pose);
    } else {
      this.setToolTargetGhostPose(this.getTCPWorldPose());
    }
    this.toolTargetGhost.visible = true;
    return this.toolTargetGhost;
  }

  setToolTargetGhostPose(pose) {
    if (!this.toolTargetGhost || !pose) return;
    const r = (deg) => THREE.MathUtils.degToRad(deg || 0);
    this.toolTargetGhost.position.set(pose.x || 0, pose.z || 0, -(pose.y || 0));
    this.toolTargetGhost.rotation.set(r(pose.roll), r(pose.yaw), r(-(pose.pitch || 0)), 'YZX');
    this.toolTargetGhost.updateMatrixWorld(true);
  }

  hideToolTargetGhost() {
    if (this.toolTargetGhost) {
      this.toolTargetGhost.visible = false;
    }
  }

  getToolTargetGhostTCPWorldPose() {
    if (!this.toolTargetGhost) return null;
    this.toolTargetGhost.updateMatrixWorld(true);
    const p = this.toolTargetGhost.position;
    const euler = new THREE.Euler().setFromQuaternion(this.toolTargetGhost.quaternion, 'YZX');
    return {
      x: Math.round(p.x * 100) / 100,
      y: Math.round(-p.z * 100) / 100,
      z: Math.round(p.y * 100) / 100,
      roll: Math.round(THREE.MathUtils.radToDeg(euler.x) * 100) / 100,
      pitch: Math.round(-THREE.MathUtils.radToDeg(euler.z) * 100) / 100,
      yaw: Math.round(THREE.MathUtils.radToDeg(euler.y) * 100) / 100
    };
  }

  /**
   * Khi nạp STL vào Part:
   * - Tự động quy đổi từ hệ CAD Z-up (X, Y, Z_up) sang hệ Robotics bàn tay phải (rotateX(-90°))
   *   mà KHÔNG làm thay đổi tọa độ gốc (0,0,0) bên trong file STL!
   * - align_mode = 'cad' (Mặc định): Giữ nguyên 100% gốc tọa độ của file STL khi xuất từ CAD.
   * - align_mode = 'bottom': Đưa tâm đáy về gốc.
   * - align_mode = 'center': Đưa tâm giữa về gốc.
   */
  _applyGeometryToHolder(linkIndex, rawGeom) {
    const geom = rawGeom.clone();
    const upAxis = this.linkOffsets[linkIndex]?.stl_up_axis || 'z';
    if (upAxis === 'z') {
      // Convert CAD Z-up (x, y, z) -> Three.js Right-Handed Robotics Z-up (x, z, -y)
      geom.rotateX(-Math.PI / 2);
    }
    geom.computeVertexNormals();
    geom.computeBoundingBox();

    const bb = geom.boundingBox;
    const size = new THREE.Vector3();
    const center = new THREE.Vector3();
    bb.getSize(size);
    bb.getCenter(center);

    // Note: in Three.js, size.x = X_robot, size.z = Y_robot, size.y = Z_robot (height)
    this.stlBounds[linkIndex] = {
      width: Math.round(size.x * 10) / 10,
      depth: Math.round(size.z * 10) / 10,
      height: Math.round(size.y * 10) / 10,
      minX: Math.round(bb.min.x * 10) / 10,
      maxX: Math.round(bb.max.x * 10) / 10,
      minY: Math.round(-bb.max.z * 10) / 10,
      maxY: Math.round(-bb.min.z * 10) / 10,
      minZ: Math.round(bb.min.y * 10) / 10,
      maxZ: Math.round(bb.max.y * 10) / 10,
      maxDim: Math.max(size.x, size.y, size.z)
    };

    const alignMode = this.linkOffsets[linkIndex]?.align_mode || 'cad';
    if (alignMode === 'bottom') {
      geom.translate(-center.x, -bb.min.y, -center.z);
    } else if (alignMode === 'center') {
      geom.center();
    }

    const mesh = new THREE.Mesh(geom, this.linkMaterials[linkIndex]);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    this.tagMeshHierarchy(mesh, linkIndex);

    const holder = this.meshHolders[linkIndex];
    if (holder) {
      if (this.linkMeshes[linkIndex]) {
        holder.remove(this.linkMeshes[linkIndex]);
      }
      holder.add(mesh);
      this.linkMeshes[linkIndex] = mesh;
      this.hasCustomSTL[linkIndex] = true;
    }
  }

  replaceLinkMesh(linkIndex, geometry, filename = null) {
    if (this.linkOffsets[linkIndex]) {
      this.linkOffsets[linkIndex].deleted = false;
      if (filename) {
        this.linkOffsets[linkIndex].stl_file = filename;
      }
    }
    this.rawGeometries[linkIndex] = geometry.clone();
    this._applyGeometryToHolder(linkIndex, this.rawGeometries[linkIndex]);

    const bounds = this.stlBounds[linkIndex];
    if (bounds && bounds.maxDim > 0 && bounds.maxDim < 2.0 && this.linkOffsets[linkIndex]?.scale === 1.0) {
      this.linkOffsets[linkIndex].scale = 1000.0;
    }

    if (this.toolMesh) {
      const flangeThick = (this.linkOffsets[6]?.block_size?.h && this.linkOffsets[6].block_size.h > 0)
        ? this.linkOffsets[6].block_size.h
        : 12;
      this.toolMesh.position.y = flangeThick;
      this.toolMesh.visible = !this.linkOffsets[6]?.deleted && !this.hasCustomSTL[6];
    }

    this.applyLinkOffsets();
  }

  setPartAlignMode(linkIndex, alignMode) {
    if (!this.linkOffsets[linkIndex]) return;
    this.linkOffsets[linkIndex].align_mode = alignMode;
    if (this.hasCustomSTL[linkIndex] && this.rawGeometries[linkIndex]) {
      this._applyGeometryToHolder(linkIndex, this.rawGeometries[linkIndex]);
    }
    this.applyLinkOffsets();
  }

  setPartUpAxis(linkIndex, upAxis) {
    if (!this.linkOffsets[linkIndex]) return;
    this.linkOffsets[linkIndex].stl_up_axis = upAxis;
    if (this.hasCustomSTL[linkIndex] && this.rawGeometries[linkIndex]) {
      this._applyGeometryToHolder(linkIndex, this.rawGeometries[linkIndex]);
    }
    this.applyLinkOffsets();
  }

  deleteSingleLinkMesh(linkIndex) {
    if (this.rawGeometries[linkIndex]) {
      this.deletedGeometriesCache[linkIndex] = this.rawGeometries[linkIndex].clone();
    }
    this.hasCustomSTL[linkIndex] = false;
    this.rawGeometries[linkIndex] = null;
    this.stlBounds[linkIndex] = null;
    if (this.meshHolders[linkIndex] && this.linkMeshes[linkIndex]) {
      this.meshHolders[linkIndex].remove(this.linkMeshes[linkIndex]);
      this.linkMeshes[linkIndex] = null;
    }
    if (this.partOriginFrames[linkIndex]) {
      this.partOriginFrames[linkIndex].visible = false;
    }
    if (this.linkOffsets[linkIndex]) {
      this.linkOffsets[linkIndex].stl_file = null;
      this.linkOffsets[linkIndex].deleted = true;
      this.linkOffsets[linkIndex].dx = 0;
      this.linkOffsets[linkIndex].dy = 0;
      this.linkOffsets[linkIndex].dz = 0;
      this.linkOffsets[linkIndex].rx = 0;
      this.linkOffsets[linkIndex].ry = 0;
      this.linkOffsets[linkIndex].rz = 0;
      this.linkOffsets[linkIndex].pivot_dx = 0;
      this.linkOffsets[linkIndex].pivot_dy = 0;
      this.linkOffsets[linkIndex].pivot_dz = 0;
      this.linkOffsets[linkIndex].pivot_rx = 0;
      this.linkOffsets[linkIndex].pivot_ry = 0;
      this.linkOffsets[linkIndex].pivot_rz = 0;
      this.linkOffsets[linkIndex].scale = 1.0;
      this.linkOffsets[linkIndex].scale_xyz = null;
    }
    if (this.toolMesh) {
      const flangeThick = (this.linkOffsets[6]?.block_size?.h && this.linkOffsets[6].block_size.h > 0)
        ? this.linkOffsets[6].block_size.h
        : 12;
      this.toolMesh.position.y = flangeThick;
      this.toolMesh.visible = !this.linkOffsets[6]?.deleted && !this.hasCustomSTL[6];
    }
  }

  clearAllLinkMeshes() {
    for (let i = 0; i <= 6; i++) {
      this.deleteSingleLinkMesh(i);
    }
    if (this.toolMesh) {
      this.toolMesh.visible = false;
    }
  }

  resetSingleLinkToDefault(linkIndex) {
    this.hasCustomSTL[linkIndex] = false;
    this.rawGeometries[linkIndex] = null;
    this.stlBounds[linkIndex] = null;
    if (this.linkOffsets[linkIndex]) {
      this.linkOffsets[linkIndex].stl_file = null;
      this.linkOffsets[linkIndex].deleted = false;
      this.linkOffsets[linkIndex].coord_mode = "dh_joint";
      this.linkOffsets[linkIndex].dx = 0;
      this.linkOffsets[linkIndex].dy = 0;
      this.linkOffsets[linkIndex].dz = 0;
      this.linkOffsets[linkIndex].rx = 0;
      this.linkOffsets[linkIndex].ry = 0;
      this.linkOffsets[linkIndex].rz = 0;
      this.linkOffsets[linkIndex].pivot_dx = 0;
      this.linkOffsets[linkIndex].pivot_dy = 0;
      this.linkOffsets[linkIndex].pivot_dz = 0;
      this.linkOffsets[linkIndex].pivot_rx = 0;
      this.linkOffsets[linkIndex].pivot_ry = 0;
      this.linkOffsets[linkIndex].pivot_rz = 0;
      this.linkOffsets[linkIndex].scale = 1.0;
      this.linkOffsets[linkIndex].scale_xyz = null;
    }
    this.applyDHGeometry();
  }

  resetToDefaultMeshes() {
    const defaultAxes = ["z", "z", "y", "y", "z", "y", "z"];
    for (let i = 0; i <= 6; i++) {
      this.hasCustomSTL[i] = false;
      this.rawGeometries[i] = null;
      this.stlBounds[i] = null;
      if (this.linkOffsets[i]) {
        this.linkOffsets[i].stl_file = null;
        this.linkOffsets[i].deleted = false;
        this.linkOffsets[i].coord_mode = "dh_joint";
        this.linkOffsets[i].dx = 0;
        this.linkOffsets[i].dy = 0;
        this.linkOffsets[i].dz = 0;
        this.linkOffsets[i].rx = 0;
        this.linkOffsets[i].ry = 0;
        this.linkOffsets[i].rz = 0;
        this.linkOffsets[i].pivot_dx = 0;
        this.linkOffsets[i].pivot_dy = 0;
        this.linkOffsets[i].pivot_dz = 0;
        this.linkOffsets[i].pivot_rx = 0;
        this.linkOffsets[i].pivot_ry = 0;
        this.linkOffsets[i].pivot_rz = 0;
        this.linkOffsets[i].scale = 1.0;
        this.linkOffsets[i].scale_xyz = null;
        this.linkOffsets[i].rot_axis = defaultAxes[i];
        this.linkOffsets[i].block_shape = "auto";
        this.linkOffsets[i].block_size = null;
      }
    }
    this.applyDHGeometry();
  }

  /**
   * Khôi phục toàn bộ trạng thái Robot (dùng cho Undo Ctrl+Z / Redo Ctrl+Y)
   */
  restoreSnapshot(snap) {
    if (!snap) return;
    if (snap.dhTable) {
      this.updateDHTable(JSON.parse(JSON.stringify(snap.dhTable)));
    }
    if (snap.linkOffsets) {
      const clonedOffsets = JSON.parse(JSON.stringify(snap.linkOffsets));
      for (let i = 0; i <= 6; i++) {
        const off = clonedOffsets[i];
        if (!off) continue;
        if (!off.deleted && off.stl_file && !this.hasCustomSTL[i]) {
          const cachedGeom = this.rawGeometries[i] || this.deletedGeometriesCache[i];
          if (cachedGeom) {
            this.rawGeometries[i] = cachedGeom.clone();
            this._applyGeometryToHolder(i, this.rawGeometries[i]);
          }
        }
      }
      this.updateLinkOffsets(clonedOffsets);
    }
    if (snap.tcpOffset) {
      this.setTCPOffset(JSON.parse(JSON.stringify(snap.tcpOffset)));
    }
    if (snap.joints) {
      this.setJointAngles([...snap.joints]);
    }
  }
}
