/**
 * Main Controller (LAKRobo6-API)
 * Features:
 * 1. 3 Workspace Environments:
 *    - ws-assembly: Gắn STL & Dựng Model Robot
 *    - ws-dh: Bảng Thông Số Động Học DH & TCP
 *    - ws-control: Điều Khiển FK/IK & Lập Trình Quỹ Đạo OLP
 * 2. 3D Click-to-Select Part Inspector:
 *    - Click any Part in 3D View -> Shows that Part's Own Origin Frame (Gốc 2) + Floating XYZ/Rotation Inspector
 *    - Fixed Reference Origin (Gốc 1) always visible at (0,0,0)
 * 3. Standard Desktop File Menu & Toolbar (New, Open, Save, Save As, Import STL, Export G-code)
 */
class AppController {
  constructor() {
    this.viewport = new Viewport3D('viewport-canvas');
    this.robot = new RobotModel(this.viewport.scene);
    window.app = this;

    this.activeWorkspace = 'ws-assembly';
    this.selectedTargetType = null; // 'robot_link' | 'workcell' | null
    this.selectedPartIndex = -1;
    this.inspFrameMode = 'ref'; // 'ref' (0,0,0) | 'parent' (Theo J trước)
    this._lastPartWorldPos = null;
    this.undoStack = [];
    this.redoStack = [];

    this.stlManager = new STLManager(this.robot, this.viewport.scene, this);
    window.stlManager = this.stlManager;

    this.serialUI = new SerialUI();
    window.serialUI = this.serialUI;

    this.trajectoryManager = new TrajectoryManager(this.robot, this);
    window.trajectoryManager = this.trajectoryManager;

    // 3D Raycaster Click Callback
    this.viewport.onPartSelected3D = (selection) => this.handle3DSelection(selection);
    this.viewport.onGizmoDragging = (isDragging) => {
      if (isDragging) {
        this.pushUndoState();
      } else if (this.selectedTargetType === 'workcell' && this.selectedPartIndex >= 0) {
        this.stlManager.saveWorkcellToServer?.();
      }
    };
    this.viewport.onGizmoChange = (object) => this.onGizmoManipulated(object);
    this.updatePickableObjects();

    this.setupWebSocket();
    this.setupWorkspaceSwitcher();
    this.setupTopMenuAndToolbar();
    this.setupPartInspectorEvents();
    this.setupResizablePanels();
    this.setupCollapsibleCards();
    this.setupFKSliders();
    this.setupIKInputs();
    this.setupDHEditorControls();
    this.setupTCPControls();
    this.setupViewportTools();
    this.setupObstacleQuickButtons();
    this.setupLiveHardwareToggle();

    this.renderPartTreeList();
    this.renderDHEditorTable();
    this.syncFromJoints([0, 0, 0, 0, 0, 0]);

    // Auto-load active Robot Arm Model + motor settings from backend; only apply global sim_home_offset if model has no custom one
    Promise.all([
      Promise.resolve(this.stlManager.loadSavedProfileFromServer()),
      Promise.resolve(this.serialUI?.loadMotorSettingsFromBackend?.())
    ]).then(([, cfg]) => {
      if (this.robot.hasCustomSimHome) {
        this.syncFromJoints(this.robot.joints);
        this.serialUI?.logMessage?.('SYS', `Đã giữ Offset 3D riêng của model: [${this.robot.simHomeOffsets.join(', ')}]`);
        return;
      }
      const offsets = cfg?.sim_home_offset || this.serialUI?.getMotorSettings?.()?.sim_home_offset;
      if (Array.isArray(offsets) && offsets.length >= 6) {
        this.robot.setSimHomeOffsets(offsets);
        this.syncFromJoints(this.robot.joints);
        this.serialUI?.logMessage?.('SYS', `Đã áp dụng Offset 3D: [${offsets.join(', ')}]`);
      }
    });
  }

  updatePickableObjects() {
    const objs = [...this.robot.meshHolders];
    if (this.stlManager && this.stlManager.workcellObjects) {
      this.stlManager.workcellObjects.forEach(w => {
        if (w.mesh) objs.push(w.mesh);
      });
    }
    this.viewport.setPickableObjects(objs);
  }

  /* --------- 1. Workspace Environment Switcher --------- */
  setupWorkspaceSwitcher() {
    const wsTabs = document.querySelectorAll('.ws-tab');
    wsTabs.forEach(tab => {
      tab.onclick = () => {
        const wsId = tab.getAttribute('data-ws');
        this.switchWorkspace(wsId);
      };
    });
  }

  switchWorkspace(wsId) {
    this.activeWorkspace = wsId;
    document.querySelectorAll('.ws-tab').forEach(t => {
      t.classList.toggle('active', t.getAttribute('data-ws') === wsId);
    });

    document.getElementById('ws-pane-assembly').style.display = (wsId === 'ws-assembly') ? 'block' : 'none';
    document.getElementById('ws-pane-dh').style.display = (wsId === 'ws-dh') ? 'block' : 'none';
    document.getElementById('ws-pane-control').style.display = (wsId === 'ws-control') ? 'block' : 'none';
    const settingsPane = document.getElementById('ws-pane-settings');
    if (settingsPane) settingsPane.style.display = (wsId === 'ws-settings') ? 'block' : 'none';

    const leftPanel = document.getElementById('left-panel');
    const rightPanel = document.getElementById('right-panel');
    const resizerRight = document.getElementById('resizer-right');
    const btnToggleRight = document.getElementById('btn-toggle-right');

    if (wsId === 'ws-assembly') {
      leftPanel.style.width = '330px';
      rightPanel.style.display = 'none';
      resizerRight.style.display = 'none';
      if (btnToggleRight) btnToggleRight.style.display = 'none';
      this.robot.setDHJointAxesVisible(false);
      if (this.selectedPartIndex < 0) {
        this.viewport.detachGizmo();
      }
      this.updateHUDStatus('Môi trường Gắn STL: Nhấp vào Part bất kỳ trên 3D để hiện Gốc riêng & chỉnh X,Y,Z', 'normal');
    } else if (wsId === 'ws-dh') {
      leftPanel.style.width = '430px';
      rightPanel.style.display = 'none';
      resizerRight.style.display = 'none';
      if (btnToggleRight) btnToggleRight.style.display = 'none';
      this.deselectPart();
      this.viewport.detachGizmo();
      this.updateHUDStatus('Môi trường Bảng DH & TCP: Chỉnh sửa thông số động học các khâu', 'normal');
    } else if (wsId === 'ws-control') {
      leftPanel.style.width = '320px';
      rightPanel.style.display = 'flex';
      resizerRight.style.display = 'flex';
      if (btnToggleRight) btnToggleRight.style.display = 'flex';
      this.robot.setDHJointAxesVisible(false);
      this.deselectPart();
      this.viewport.attachGizmoTo(this.robot.tcpTarget);
      this.updateHUDStatus('Môi trường Điều Khiển & Lập Trình: Kéo mũi TCP hoặc trượt góc khớp J1-J6', 'normal');
    } else if (wsId === 'ws-settings') {
      leftPanel.style.width = '360px';
      rightPanel.style.display = 'none';
      resizerRight.style.display = 'none';
      if (btnToggleRight) btnToggleRight.style.display = 'none';
      this.robot.setDHJointAxesVisible(false);
      this.deselectPart();
      this.viewport.detachGizmo();
      this.updateHUDStatus('Cài Đặt: Điều chỉnh lề an toàn, bán kính robot và thông số thuật toán né vật cản', 'normal');
    }

    setTimeout(() => this.viewport.onResize(), 20);
  }

  /* --------- 2. Standard Desktop Menu Bar & Quick Toolbar --------- */
  setupTopMenuAndToolbar() {
    // Proper click-to-toggle dropdown menu (click again / click outside / Escape / click item closes it)
    const dropdowns = Array.from(document.querySelectorAll('.menu-dropdown'));
    const closeAllMenus = () => dropdowns.forEach(dd => dd.classList.remove('open'));
    dropdowns.forEach(dd => {
      const trigger = dd.querySelector('.menu-trigger');
      if (trigger) {
        trigger.addEventListener('click', (e) => {
          e.stopPropagation();
          const wasOpen = dd.classList.contains('open');
          closeAllMenus();
          if (!wasOpen) dd.classList.add('open');
        });
      }
      dd.querySelectorAll('.menu-list button').forEach(btn => {
        btn.addEventListener('click', () => closeAllMenus());
      });
    });
    document.addEventListener('click', (e) => {
      if (!e.target.closest('.menu-dropdown')) closeAllMenus();
    });
    this._closeAllMenus = closeAllMenus;

    const inpProfile = document.getElementById('input-import-profile');
    if (inpProfile) {
      inpProfile.onchange = async (e) => {
        const file = e.target.files?.[0];
        if (!file) return;
        await this.stlManager.importModelBundleFile(file);
        inpProfile.value = '';
      };
    }

    const triggerOpenFile = () => this.stlManager.promptOpenModelBundle();
    const triggerSaveCurrent = async () => {
      const nameVal = document.getElementById('assembly-model-name')?.value?.trim() || this.stlManager.activeModelName;
      const ok = await this.stlManager.saveFullRobotModel(nameVal, false);
      if (ok) {
        this.updateHUDStatus(`💾 Đã lưu thành công Model "${this.stlManager.activeModelName}"`, 'normal');
        this.toast?.(`Đã lưu Model "${this.stlManager.activeModelName}"`, 'success');
      }
    };
    const triggerSaveAs = async () => {
      const defaultName = (document.getElementById('assembly-model-name')?.value?.trim() || this.stlManager.activeModelName) + ' (Bản sao)';
      const newName = prompt('Nhập tên cho Model Cánh Tay mới (sau đó chọn thư mục để lưu file .robot.json):', defaultName);
      if (!newName || !newName.trim()) return;
      const cleanName = newName.trim();
      const ok = await this.stlManager.saveFullRobotModel(cleanName, true);
      if (ok) {
        const slug = this.stlManager.activeModelId || 'robot_model';
        await this.stlManager.exportCurrentModelBundle(`${slug}.robot.json`, true);
      }
    };

    // Streamlined File menu items
    document.getElementById('menu-new-model').onclick = () => this.stlManager.createNewRobotModel();
    document.getElementById('menu-open-bundle').onclick = triggerOpenFile;
    document.getElementById('menu-save-model').onclick = triggerSaveCurrent;
    document.getElementById('menu-save-as-model').onclick = triggerSaveAs;
    const btnOpenLib = document.getElementById('menu-open-library-folder');
    if (btnOpenLib) btnOpenLib.onclick = () => this.stlManager.openLibraryFolder();
    document.getElementById('menu-export-gcode').onclick = () => {
      document.getElementById('btn-export-gcode')?.click();
    };

    const triggerClearAll3D = async () => {
      await this.stlManager.clearAllModelParts();
    };
    const triggerRestoreDefaults = async () => {
      await this.stlManager.restoreDefaultModelBlocks();
    };
    const triggerDeleteActiveModel = async () => {
      await this.stlManager.deleteOrResetModel(this.stlManager.activeModelId);
    };

    const btnHeaderDelModel = document.getElementById('btn-header-delete-model');
    if (btnHeaderDelModel) btnHeaderDelModel.onclick = triggerDeleteActiveModel;

    const btnClearAllParts = document.getElementById('btn-clear-all-parts');
    if (btnClearAllParts) btnClearAllParts.onclick = triggerClearAll3D;
    const btnRestoreDefParts = document.getElementById('btn-restore-default-parts');
    if (btnRestoreDefParts) btnRestoreDefParts.onclick = triggerRestoreDefaults;

    const btnQuickUndo = document.getElementById('btn-quick-undo');
    if (btnQuickUndo) btnQuickUndo.onclick = () => this.undo();

    // Assembly sidebar buttons
    const btnAsmSave = document.getElementById('btn-assembly-save');
    if (btnAsmSave) btnAsmSave.onclick = triggerSaveCurrent;
    const btnAsmDel = document.getElementById('btn-assembly-delete');
    if (btnAsmDel) btnAsmDel.onclick = triggerDeleteActiveModel;

    // Keyboard shortcuts: Ctrl+S (Save), Ctrl+Z (Undo), Ctrl+Y (Redo), Escape (Deselect), Delete
    window.addEventListener('keydown', async (e) => {
      const ctrl = e.ctrlKey || e.metaKey;
      if (ctrl && e.key.toLowerCase() === 's') {
        e.preventDefault();
        triggerSaveCurrent();
      } else if (ctrl && e.key.toLowerCase() === 'z' && !e.shiftKey) {
        e.preventDefault();
        this.undo();
      } else if ((ctrl && e.key.toLowerCase() === 'y') || (ctrl && e.shiftKey && e.key.toLowerCase() === 'z')) {
        e.preventDefault();
        this.redo();
      } else if (e.key === 'Escape') {
        if (this.viewport.measureMode && this.viewport.cancelPendingMeasure()) {
          return;
        }
        this._closeAllMenus?.();
        document.querySelectorAll('.vp-popover-wrap.open').forEach(p => p.classList.remove('open'));
        this.deselectPart();
      } else if (e.key === 'Delete' && !['INPUT', 'SELECT', 'TEXTAREA'].includes(document.activeElement?.tagName)) {
        if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
          this.pushUndoState();
          await this.stlManager.deleteSinglePart(this.selectedPartIndex);
        } else if (this.selectedTargetType === 'workcell' && this.selectedPartIndex >= 0) {
          this.stlManager.removeWorkcellObject(this.selectedPartIndex);
        }
      } else if (!ctrl && !e.altKey && !['INPUT', 'SELECT', 'TEXTAREA'].includes(document.activeElement?.tagName)) {
        const k = e.key.toLowerCase();
        if (k === 'w') document.getElementById('btn-gizmo-translate')?.click();
        else if (k === 'e') document.getElementById('btn-gizmo-rotate')?.click();
        else if (k === 'r') document.getElementById('btn-gizmo-scale')?.click();
        else if (k === 'f') document.getElementById('btn-cam-fit')?.click();
        else if (k === 'x') {
          const next = (this.robot.renderMode === 'xray') ? 'shaded' : 'xray';
          this._setViewportRenderMode?.(next);
        } else if (k === '1') this.viewport.setCameraView('front');
        else if (k === '3') this.viewport.setCameraView('right');
        else if (k === '7') this.viewport.setCameraView('top');
        else if (k === '0') this.viewport.setCameraView('iso');
      }
    });
  }

  _captureSnapshot() {
    const wc = (this.stlManager?.workcellObjects || []).map(o => ({
      name: o.name,
      px: o.mesh ? o.mesh.position.x : 0,
      py: o.mesh ? o.mesh.position.y : 0,
      pz: o.mesh ? o.mesh.position.z : 0,
      rx: o.mesh ? o.mesh.rotation.x : 0,
      ry: o.mesh ? o.mesh.rotation.y : 0,
      rz: o.mesh ? o.mesh.rotation.z : 0,
      sx: o.mesh ? o.mesh.scale.x : 1,
      sy: o.mesh ? o.mesh.scale.y : 1,
      sz: o.mesh ? o.mesh.scale.z : 1
    }));
    return {
      linkOffsets: JSON.parse(JSON.stringify(this.robot.linkOffsets)),
      dhTable: JSON.parse(JSON.stringify(this.robot.dhTable)),
      tcpOffset: JSON.parse(JSON.stringify(this.robot.tcpOffset)),
      joints: [...this.robot.joints],
      workcellTransforms: wc
    };
  }

  _applySnapshot(snap) {
    if (!snap) return;
    if (document.activeElement && ['INPUT', 'SELECT'].includes(document.activeElement.tagName)) {
      document.activeElement.blur();
    }
    this.robot.restoreSnapshot(snap);

    // Restore lightweight workcell obstacle transforms if count matches
    const objs = this.stlManager?.workcellObjects || [];
    if (Array.isArray(snap.workcellTransforms) && snap.workcellTransforms.length === objs.length) {
      snap.workcellTransforms.forEach((t, idx) => {
        const m = objs[idx]?.mesh;
        if (!m) return;
        m.position.set(t.px, t.py, t.pz);
        m.rotation.set(t.rx, t.ry, t.rz);
        m.scale.set(t.sx, t.sy, t.sz);
      });
      this.stlManager?.refreshSafetyEnvelope?.();
    }

    this.renderPartTreeList();
    this.renderDHEditorTable();
    this.syncTCPInputsFromModel();
    this.setupFKSliders();
    this.syncFromJoints(this.robot.joints);

    if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
      this.populateInspectorForPart(this.selectedPartIndex);
    } else if (this.selectedTargetType === 'workcell' && this.selectedPartIndex >= 0 && objs[this.selectedPartIndex]) {
      this.selectWorkcellObject(this.selectedPartIndex);
    }

    // Keep Python backend runtime DH/offsets in sync (without overwriting disk until Save)
    fetch('/api/dh_config', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        dh_table: this.robot.dhTable,
        link_offsets: this.robot.linkOffsets,
        tcp_offset: this.robot.tcpOffset,
        save_to_disk: false
      })
    }).catch(() => {});
  }

  pushUndoState() {
    const snap = this._captureSnapshot();
    const snapKey = JSON.stringify(snap);
    if (this.undoStack.length > 0 && this.undoStack[this.undoStack.length - 1]._key === snapKey) {
      return;
    }
    snap._key = snapKey;
    this.undoStack.push(snap);
    if (this.undoStack.length > 50) this.undoStack.shift();
    this.redoStack = [];
  }

  undo() {
    if (this.undoStack.length === 0) {
      this.updateHUDStatus('Không còn thao tác nào để hoàn tác (Undo)', 'normal');
      this.toast?.('Không còn thao tác nào để hoàn tác', 'info');
      return;
    }
    const curKey = JSON.stringify(this._captureSnapshot());
    // Skip top snapshot if identical to current state (e.g. user clicked input without editing)
    let prev = this.undoStack.pop();
    while (prev && prev._key === curKey && this.undoStack.length > 0) {
      prev = this.undoStack.pop();
    }
    if (!prev || prev._key === curKey) {
      this.updateHUDStatus('Không còn thao tác nào để hoàn tác (Undo)', 'normal');
      return;
    }
    const currentSnap = this._captureSnapshot();
    currentSnap._key = curKey;
    this.redoStack.push(currentSnap);

    this._applySnapshot(prev);
    this.updateHUDStatus('↩ Đã hoàn tác (Undo)', 'normal');
    this.toast?.('↩ Đã hoàn tác (Undo)', 'info', 1500);
  }

  redo() {
    if (this.redoStack.length === 0) return;
    const currentSnap = this._captureSnapshot();
    currentSnap._key = JSON.stringify(currentSnap);
    this.undoStack.push(currentSnap);

    const next = this.redoStack.pop();
    this._applySnapshot(next);
    this.updateHUDStatus('↪ Đã làm lại (Redo)', 'normal');
    this.toast?.('↪ Đã làm lại (Redo)', 'info', 1500);
  }

  /* --------- 3. 3D Part Selection, Part Tree & Floating Part Inspector --------- */
  renderPartTreeList() {
    const container = document.getElementById('part-tree-list');
    if (!container) return;
    container.innerHTML = '';

    for (let i = 0; i <= 6; i++) {
      const off = this.robot.linkOffsets[i] || {};
      const stlName = off.stl_file;
      const isDeleted = !!off.deleted;
      const isSelected = (this.selectedTargetType === 'robot_link' && this.selectedPartIndex === i);

      let statusText = '▫ Khối 3D có sẵn (Mặc định)';
      let statusClass = '';
      if (isDeleted) {
        statusText = '⚪ Đã xóa trống (Chưa có hình 3D)';
      } else if (stlName) {
        const axTag = i > 0 ? ` | Quay: ${(off.rot_axis || 'z').toUpperCase()}` : '';
        statusText = `✅ STL: ${stlName}${axTag}`;
        statusClass = 'has-stl';
      }

      const isVis = this.robot.isPartVisible(i);
      const item = document.createElement('div');
      item.className = `part-tree-item ${isSelected ? 'selected' : ''}`;
      item.innerHTML = `
        <div style="display:flex;align-items:center;gap:6px;overflow:hidden;flex:1;">
          <button type="button" class="btn part-eye-btn ${isVis ? '' : 'hidden-part'}" title="${isVis ? 'Ẩn Part này' : 'Hiện Part này'}">${isVis ? '👁' : '🚫'}</button>
          <div class="part-tree-info">
            <span class="part-tree-name" style="${isDeleted ? 'color: var(--text-dim);' : ''}">${off.name || 'Part ' + i}</span>
            <span class="part-tree-stl ${statusClass}">
              ${statusText}
            </span>
          </div>
        </div>
        <div style="display: flex; gap: 4px; align-items: center;">
          <button class="btn btn-part-import" style="padding: 3px 6px; font-size: 10px;" title="Chọn file .stl gắn vào Part này">
            📥 Gắn STL
          </button>
          ${!isDeleted ? `
            <button class="btn btn-danger btn-part-delete" style="padding: 3px 6px; font-size: 10px;" title="Xóa khối 3D / file STL của Part này khỏi màn hình">
              🗑 Xóa
            </button>
          ` : ''}
        </div>
      `;

      item.onclick = (e) => {
        if (e.target.tagName === 'BUTTON') return;
        this.selectRobotPart(i);
      };

      const btnEye = item.querySelector('.part-eye-btn');
      if (btnEye) {
        btnEye.onclick = (e) => {
          e.stopPropagation();
          this.robot.setPartVisible(i, !this.robot.isPartVisible(i));
          this.renderPartTreeList();
        };
      }

      const btnImport = item.querySelector('.btn-part-import');
      if (btnImport) {
        btnImport.onclick = (e) => {
          e.stopPropagation();
          this.selectRobotPart(i);
          this.stlManager.promptImportSTLForPart(i);
        };
      }

      const btnDel = item.querySelector('.btn-part-delete');
      if (btnDel) {
        btnDel.onclick = async (e) => {
          e.stopPropagation();
          await this.stlManager.deleteSinglePart(i);
        };
      }

      container.appendChild(item);
    }
  }

  handle3DSelection(selection) {
    if (!selection) {
      this.deselectPart();
      return;
    }
    if (selection.type === 'robot_link') {
      this.selectRobotPart(selection.index);
    } else if (selection.type === 'workcell') {
      this.selectWorkcellObject(selection.index);
    }
  }

  selectRobotPart(linkIndex) {
    this.selectedTargetType = 'robot_link';
    this.selectedPartIndex = linkIndex;

    // 1. Highlight Part & Show ONLY this Part's Own Origin Frame (Gốc 2)
    this.robot.selectPart(linkIndex);

    // 2. Attach 3D Gizmo directly to this Part's holder so user can drag/rotate it
    const holder = this.robot.meshHolders[linkIndex];
    if (holder) {
      this.viewport.attachGizmoTo(holder);
    }

    // 3. Open & populate Floating Part Inspector
    this.populateInspectorForPart(linkIndex);
    this.renderPartTreeList();
  }

  selectWorkcellObject(wcIndex) {
    const obj = this.stlManager.workcellObjects[wcIndex];
    if (!obj || !obj.mesh) return;

    this.selectedTargetType = 'workcell';
    this.selectedPartIndex = wcIndex;
    this.robot.selectPart(-1);
    this.viewport.attachGizmoTo(obj.mesh);

    const box = document.getElementById('part-inspector-box');
    if (box) box.style.display = 'block';

    document.getElementById('insp-part-badge').innerText = 'VẬT THỂ WORKCELL';
    document.getElementById('insp-part-title').innerText = obj.name;
    document.getElementById('insp-stl-filename').innerText = `📦 File: ${obj.name}`;

    const deg = (r) => Math.round(THREE.MathUtils.radToDeg(r) * 10) / 10;
    const rnd = (v) => Math.round(v * 10) / 10;
    const r2 = (v) => Math.round(v * 100) / 100;

    document.getElementById('insp-pos-x').value = rnd(obj.mesh.position.x);
    document.getElementById('insp-pos-y').value = rnd(-obj.mesh.position.z);
    document.getElementById('insp-pos-z').value = rnd(obj.mesh.position.y);
    document.getElementById('insp-rot-x').value = deg(obj.mesh.rotation.x);
    document.getElementById('insp-rot-y').value = deg(-obj.mesh.rotation.z);
    document.getElementById('insp-rot-z').value = deg(obj.mesh.rotation.y);
    const sxEl = document.getElementById('insp-scale-x');
    const syEl = document.getElementById('insp-scale-y');
    const szEl = document.getElementById('insp-scale-z');
    if (sxEl) sxEl.value = r2(obj.mesh.scale.x);
    if (syEl) syEl.value = r2(obj.mesh.scale.z);
    if (szEl) szEl.value = r2(obj.mesh.scale.y);

    const defSizeSec = document.getElementById('insp-default-size-section');
    if (defSizeSec) defSizeSec.style.display = 'none';
    const frameWrap = document.getElementById('insp-frame-switch-wrap');
    if (frameWrap) frameWrap.style.display = 'none';
    const altReadout = document.getElementById('insp-alt-frame-readout');
    if (altReadout) altReadout.style.display = 'none';
    const posLabel = document.getElementById('insp-pos-label');
    if (posLabel) posLabel.innerText = 'Vị trí theo Gốc Ref (0, 0, 0)';
    const opSlider = document.getElementById('insp-part-opacity');
    const opLbl = document.getElementById('insp-part-opacity-lbl');
    const wcOp = Math.round(((obj.mesh.material?.opacity ?? 1.0)) * 100);
    if (opSlider) opSlider.value = wcOp;
    if (opLbl) opLbl.innerText = `${wcOp}%`;
    const wcScaleRow = document.getElementById('insp-workcell-scale-row');
    if (wcScaleRow) wcScaleRow.style.display = 'block';
    const cadOptRow = document.getElementById('insp-cad-options-row');
    if (cadOptRow) cadOptRow.style.display = 'none';
    const pivotSec = document.getElementById('insp-pivot-section');
    if (pivotSec) pivotSec.style.display = 'none';
    const rotAxisRow = document.getElementById('insp-rot-axis-row');
    if (rotAxisRow) rotAxisRow.style.display = 'none';

    this.renderPartTreeList();
  }

  _updateAltFrameReadout() {
    const el = document.getElementById('insp-alt-frame-readout');
    if (!el) return;
    if (this.selectedTargetType !== 'robot_link' || this.selectedPartIndex < 0) {
      el.style.display = 'none';
      return;
    }
    const i = this.selectedPartIndex;
    const effectiveMode = (i === 0) ? 'ref' : this.inspFrameMode;
    if (effectiveMode === 'ref') {
      if (i === 0) {
        el.innerHTML = '<span>Gốc đế:</span> <span>Part gốc (Base)</span>';
      } else {
        const rel = this.robot.getPartParentRefPose(i);
        el.innerHTML = `<span>Δ so với J${i - 1}:</span> <span>(${rel.x}, ${rel.y}, ${rel.z}) mm</span>`;
      }
    } else {
      const abs = this.robot.getPartTrueWorldPose(i);
      el.innerHTML = `<span>Gốc Ref (0,0,0):</span> <span>(${abs.x}, ${abs.y}, ${abs.z}) mm</span>`;
    }
    el.style.display = 'flex';
  }

  deselectPart() {
    this.selectedTargetType = null;
    this.selectedPartIndex = -1;
    this.robot.selectPart(-1); // Hides all Parts' Own Origin Frames (Gốc 2)

    const box = document.getElementById('part-inspector-box');
    if (box) box.style.display = 'none';

    if (this.activeWorkspace === 'ws-control') {
      this.viewport.attachGizmoTo(this.robot.tcpTarget);
    } else {
      this.viewport.detachGizmo();
    }
    this.renderPartTreeList();
  }

  populateInspectorForPart(linkIndex) {
    const off = this.robot.linkOffsets[linkIndex];
    if (!off) return;

    const box = document.getElementById('part-inspector-box');
    if (box) box.style.display = 'block';

    document.getElementById('insp-part-badge').innerText = '🟡 GỐC RIÊNG CỦA PART (GỐC 2)';
    document.getElementById('insp-part-title').innerText = off.name || `Part ${linkIndex}`;

    const bounds = this.robot.stlBounds[linkIndex];
    const dimStr = bounds ? ` (${bounds.width}×${bounds.depth}×${bounds.height} mm)` : '';
    const fileLabel = document.getElementById('insp-stl-filename');
    const boundsLabel = document.getElementById('insp-stl-bounds');
    if (off.stl_file) {
      fileLabel.innerText = `✅ ${off.stl_file}${dimStr}`;
      fileLabel.style.color = 'var(--success)';
      if (boundsLabel && bounds) {
        boundsLabel.innerText = `Tọa độ trong STL: X[${bounds.minX}..${bounds.maxX}] Y[${bounds.minY}..${bounds.maxY}] Z[${bounds.minZ}..${bounds.maxZ}]`;
      }
    } else {
      fileLabel.innerText = '▫ Đang dùng hình khối 3D mặc định';
      fileLabel.style.color = 'var(--text-dim)';
      if (boundsLabel) boundsLabel.innerText = '';
    }

    // Option 1: hiển thị theo Gốc Ref (0,0,0) hoặc Theo J trước (relative to linkIndex-1)
    const frameWrap = document.getElementById('insp-frame-switch-wrap');
    if (frameWrap) frameWrap.style.display = 'block';
    const cascadeWrap = document.getElementById('insp-cascade-wrap');
    if (cascadeWrap) cascadeWrap.style.display = (linkIndex < 6) ? 'flex' : 'none';
    const btnRef = document.getElementById('btn-insp-frame-ref');
    const btnParent = document.getElementById('btn-insp-frame-parent');
    const effectiveMode = (linkIndex === 0) ? 'ref' : this.inspFrameMode;
    if (btnRef) btnRef.classList.toggle('active', effectiveMode === 'ref');
    if (btnParent) {
      btnParent.classList.toggle('active', effectiveMode === 'parent');
      btnParent.disabled = (linkIndex === 0);
    }
    const posLabel = document.getElementById('insp-pos-label');
    if (posLabel) {
      posLabel.innerText = effectiveMode === 'parent'
        ? `Vị trí tương đối so với Part ${linkIndex - 1} (J trước)`
        : 'Vị trí theo Gốc Ref (0, 0, 0)';
    }

    const truePose = this.robot.getPartTrueWorldPose(linkIndex);
    const displayPose = effectiveMode === 'parent' ? this.robot.getPartParentRefPose(linkIndex) : truePose;
    const r2 = (v) => Math.round((v ?? 1) * 100) / 100;
    document.getElementById('insp-pos-x').value = displayPose.x;
    document.getElementById('insp-pos-y').value = displayPose.y;
    document.getElementById('insp-pos-z').value = displayPose.z;
    document.getElementById('insp-rot-x').value = displayPose.rx;
    document.getElementById('insp-rot-y').value = displayPose.ry;
    document.getElementById('insp-rot-z').value = displayPose.rz;
    const sxyz = truePose.scale_xyz || [truePose.scale || 1, truePose.scale || 1, truePose.scale || 1];
    const sxEl = document.getElementById('insp-scale-x');
    const syEl = document.getElementById('insp-scale-y');
    const szEl = document.getElementById('insp-scale-z');
    if (sxEl) sxEl.value = r2(sxyz[0]);
    if (syEl) syEl.value = r2(sxyz[1]);
    if (szEl) szEl.value = r2(sxyz[2]);
    const opSlider = document.getElementById('insp-part-opacity');
    const opLbl = document.getElementById('insp-part-opacity-lbl');
    const partOpPct = Math.round((this.robot.partOpacities[linkIndex] ?? 1.0) * 100);
    if (opSlider) opSlider.value = partOpPct;
    if (opLbl) opLbl.innerText = `${partOpPct}%`;
    this._updateAltFrameReadout();

    const hasSTL = !!off.stl_file && !off.deleted;
    const wcScaleRow = document.getElementById('insp-workcell-scale-row');
    if (wcScaleRow) wcScaleRow.style.display = 'block';
    const cadOptRow = document.getElementById('insp-cad-options-row');
    if (cadOptRow) cadOptRow.style.display = hasSTL ? 'flex' : 'none';
    const defSizeSec = document.getElementById('insp-default-size-section');
    if (defSizeSec) {
      const showDefaultSize = !hasSTL && !off.deleted;
      defSizeSec.style.display = showDefaultSize ? 'block' : 'none';
      if (showDefaultSize) {
        const spec = this.robot.getDefaultBlockSpec(linkIndex);
        const shapeEl = document.getElementById('insp-block-shape');
        const wEl = document.getElementById('insp-block-w');
        const dEl = document.getElementById('insp-block-d');
        const hEl = document.getElementById('insp-block-h');
        if (shapeEl) shapeEl.value = spec.raw_shape || 'auto';
        if (wEl) wEl.value = off.block_size?.w || 0;
        if (dEl) dEl.value = off.block_size?.d || 0;
        if (hEl) hEl.value = off.block_size?.h || 0;
      }
    }
    const pivotSec = document.getElementById('insp-pivot-section');
    if (pivotSec) {
      pivotSec.style.display = hasSTL ? 'block' : 'none';
      pivotSec.open = false;
    }
    document.getElementById('insp-pivot-x').value = truePose.pivot_dx ?? 0;
    document.getElementById('insp-pivot-y').value = truePose.pivot_dy ?? 0;
    document.getElementById('insp-pivot-z').value = truePose.pivot_dz ?? 0;
    document.getElementById('insp-pivot-rx').value = truePose.pivot_rx ?? 0;
    document.getElementById('insp-pivot-ry').value = truePose.pivot_ry ?? 0;
    document.getElementById('insp-pivot-rz').value = truePose.pivot_rz ?? 0;

    const alignSelect = document.getElementById('insp-align-mode');
    if (alignSelect) {
      alignSelect.value = off.align_mode || 'cad';
    }
    const upAxisSelect = document.getElementById('insp-up-axis');
    if (upAxisSelect) {
      upAxisSelect.value = off.stl_up_axis || 'z';
    }
    const rotAxisRow = document.getElementById('insp-rot-axis-row');
    const rotAxisSelect = document.getElementById('insp-rot-axis');
    if (rotAxisRow && rotAxisSelect) {
      if (linkIndex === 0) {
        rotAxisRow.style.display = 'none';
      } else {
        rotAxisRow.style.display = 'flex';
        const defaultAxes = ["z", "z", "y", "y", "z", "y", "z"];
        rotAxisSelect.value = off.rot_axis || defaultAxes[linkIndex];
      }
    }
  }

  setupPartInspectorEvents() {
    document.getElementById('btn-close-inspector').onclick = () => this.deselectPart();

    const btnFrameRef = document.getElementById('btn-insp-frame-ref');
    const btnFrameParent = document.getElementById('btn-insp-frame-parent');
    if (btnFrameRef) {
      btnFrameRef.onclick = () => {
        this.inspFrameMode = 'ref';
        if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
          this.populateInspectorForPart(this.selectedPartIndex);
        }
      };
    }
    if (btnFrameParent) {
      btnFrameParent.onclick = () => {
        if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex > 0) {
          this.inspFrameMode = 'parent';
          this.populateInspectorForPart(this.selectedPartIndex);
        }
      };
    }

    const opSlider = document.getElementById('insp-part-opacity');
    const opLbl = document.getElementById('insp-part-opacity-lbl');
    if (opSlider) {
      opSlider.addEventListener('input', (e) => {
        const pct = parseFloat(e.target.value) || 100;
        const op = Math.max(0.05, Math.min(1.0, pct / 100));
        if (opLbl) opLbl.innerText = `${Math.round(pct)}%`;
        if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
          this.robot.setPartOpacity(this.selectedPartIndex, op);
        } else if (this.selectedTargetType === 'workcell' && this.selectedPartIndex >= 0) {
          const obj = this.stlManager.workcellObjects[this.selectedPartIndex];
          const mat = obj?.mesh?.material;
          if (mat) {
            mat.opacity = op;
            mat.transparent = op < 0.999;
            mat.depthWrite = op >= 0.999;
            mat.needsUpdate = true;
          }
        }
      });
    }

    document.getElementById('btn-insp-import-stl').onclick = () => {
      if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
        this.stlManager.promptImportSTLForPart(this.selectedPartIndex);
      }
    };

    document.getElementById('btn-insp-reset-part').onclick = async () => {
      if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
        const i = this.selectedPartIndex;
        await this.stlManager.deleteSinglePart(i);
      } else if (this.selectedTargetType === 'workcell' && this.selectedPartIndex >= 0) {
        this.stlManager.removeWorkcellObject(this.selectedPartIndex);
      }
    };

    const applyInspectorInputsLive = () => {
      const px = parseFloat(document.getElementById('insp-pos-x').value) || 0;
      const py = parseFloat(document.getElementById('insp-pos-y').value) || 0;
      const pz = parseFloat(document.getElementById('insp-pos-z').value) || 0;
      const rx = parseFloat(document.getElementById('insp-rot-x').value) || 0;
      const ry = parseFloat(document.getElementById('insp-rot-y').value) || 0;
      const rz = parseFloat(document.getElementById('insp-rot-z').value) || 0;
      const sx = Math.max(0.05, parseFloat(document.getElementById('insp-scale-x')?.value) || 1.0);
      const sy = Math.max(0.05, parseFloat(document.getElementById('insp-scale-y')?.value) || 1.0);
      const sz = Math.max(0.05, parseFloat(document.getElementById('insp-scale-z')?.value) || 1.0);

      if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
        const i = this.selectedPartIndex;
        const prev = this.robot.getPartTrueWorldPose(i);
        let targetX = px, targetY = py, targetZ = pz, targetRx = rx, targetRy = ry, targetRz = rz;
        if (this.inspFrameMode === 'parent' && i > 0) {
          const parent = this.robot.getPartTrueWorldPose(i - 1);
          targetX = parent.x + px;
          targetY = parent.y + py;
          targetZ = parent.z + pz;
          targetRx = parent.rx + rx;
          targetRy = parent.ry + ry;
          targetRz = parent.rz + rz;
        }
        const dx = targetX - prev.x;
        const dy = targetY - prev.y;
        const dz = targetZ - prev.z;
        this.robot.setPartTrueWorldPose(i, {
          x: targetX, y: targetY, z: targetZ,
          rx: targetRx, ry: targetRy, rz: targetRz,
          scale: sx,
          scale_xyz: [sx, sy, sz]
        });
        const cascadeChk = document.getElementById('chk-insp-cascade-children');
        if (cascadeChk?.checked && i < 6) {
          this.robot.cascadeChildrenByDelta(i, dx, dy, dz);
        }
        this.robot.setPartPivotOffset(i, {
          pivot_dx: parseFloat(document.getElementById('insp-pivot-x')?.value) || 0,
          pivot_dy: parseFloat(document.getElementById('insp-pivot-y')?.value) || 0,
          pivot_dz: parseFloat(document.getElementById('insp-pivot-z')?.value) || 0,
          pivot_rx: parseFloat(document.getElementById('insp-pivot-rx')?.value) || 0,
          pivot_ry: parseFloat(document.getElementById('insp-pivot-ry')?.value) || 0,
          pivot_rz: parseFloat(document.getElementById('insp-pivot-rz')?.value) || 0
        });
        this._updateAltFrameReadout();
      } else if (this.selectedTargetType === 'workcell' && this.selectedPartIndex >= 0) {
        const obj = this.stlManager.workcellObjects[this.selectedPartIndex];
        if (obj && obj.mesh) {
          const r = (d) => THREE.MathUtils.degToRad(d);
          obj.mesh.position.set(px, pz, -py);
          obj.mesh.rotation.set(r(rx), r(rz), r(-ry));
          // Robotics [Sx, Sy, Sz] -> Three.js [X, Y_up, Z] = [sx, sz, sy]
          obj.mesh.scale.set(sx, sz, sy);
          this.stlManager.refreshSafetyEnvelope?.();
        }
      }
    };

    [
      'insp-pos-x', 'insp-pos-y', 'insp-pos-z', 'insp-rot-x', 'insp-rot-y', 'insp-rot-z',
      'insp-scale-x', 'insp-scale-y', 'insp-scale-z',
      'insp-pivot-x', 'insp-pivot-y', 'insp-pivot-z', 'insp-pivot-rx', 'insp-pivot-ry', 'insp-pivot-rz'
    ].forEach(id => {
      const el = document.getElementById(id);
      if (el) {
        el.addEventListener('focus', () => this.pushUndoState());
        el.addEventListener('input', applyInspectorInputsLive);
      }
    });

    const applyBlockSizeLive = () => {
      if (this.selectedTargetType !== 'robot_link' || this.selectedPartIndex < 0) return;
      const idx = this.selectedPartIndex;
      if (this.robot.hasCustomSTL[idx]) return;
      const shape = document.getElementById('insp-block-shape')?.value || 'auto';
      const w = parseFloat(document.getElementById('insp-block-w')?.value) || 0;
      const d = parseFloat(document.getElementById('insp-block-d')?.value) || 0;
      const h = parseFloat(document.getElementById('insp-block-h')?.value) || 0;
      this.robot.setDefaultBlockSize(idx, { shape, w, d, h });
    };
    ['insp-block-shape', 'insp-block-w', 'insp-block-d', 'insp-block-h'].forEach(id => {
      const el = document.getElementById(id);
      if (!el) return;
      el.addEventListener('focus', () => this.pushUndoState());
      el.addEventListener(id === 'insp-block-shape' ? 'change' : 'input', applyBlockSizeLive);
    });
    const btnResetBlockSz = document.getElementById('btn-insp-reset-block-size');
    if (btnResetBlockSz) {
      btnResetBlockSz.onclick = () => {
        if (this.selectedTargetType !== 'robot_link' || this.selectedPartIndex < 0) return;
        this.pushUndoState();
        this.robot.setDefaultBlockSize(this.selectedPartIndex, { shape: 'auto', w: null, d: null, h: null });
        this.populateInspectorForPart(this.selectedPartIndex);
        this.toast?.('Đã đưa kích thước khối về tự động theo DH', 'info');
      };
    }

    const alignSelect = document.getElementById('insp-align-mode');
    if (alignSelect) {
      alignSelect.addEventListener('change', (e) => {
        if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
          this.pushUndoState();
          this.robot.setPartAlignMode(this.selectedPartIndex, e.target.value);
        }
      });
    }

    const upAxisSelect = document.getElementById('insp-up-axis');
    if (upAxisSelect) {
      upAxisSelect.addEventListener('change', (e) => {
        if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
          this.pushUndoState();
          this.robot.setPartUpAxis(this.selectedPartIndex, e.target.value);
        }
      });
    }

    const rotAxisSelect = document.getElementById('insp-rot-axis');
    if (rotAxisSelect) {
      rotAxisSelect.addEventListener('change', (e) => {
        if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex > 0) {
          this.pushUndoState();
          const idx = this.selectedPartIndex;
          this.robot.linkOffsets[idx].rot_axis = e.target.value;
          if (this.robot.dhTable[idx - 1]) {
            this.robot.dhTable[idx - 1].rot_axis = e.target.value;
            this.renderDHEditorTable();
          }
          // Re-anchor world_abs parts cleanly and update without scrambling positions
          this.robot.applyLinkOffsets();
          this.robot.setJointAngles(this.robot.joints);
          this.renderPartTreeList();
        }
      });
    }

    document.getElementById('btn-insp-snap-origin').onclick = () => {
      this.pushUndoState();
      document.getElementById('insp-pos-x').value = 0;
      document.getElementById('insp-pos-y').value = 0;
      document.getElementById('insp-pos-z').value = 0;
      document.getElementById('insp-rot-x').value = 0;
      document.getElementById('insp-rot-y').value = 0;
      document.getElementById('insp-rot-z').value = 0;
      applyInspectorInputsLive();
    };

    const btnSnapDh = document.getElementById('btn-insp-snap-dh');
    if (btnSnapDh) {
      btnSnapDh.onclick = () => {
        if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
          this.pushUndoState();
          this.robot.snapPartToDHJoint(this.selectedPartIndex);
          this.populateInspectorForPart(this.selectedPartIndex);
        }
      };
    }

    document.getElementById('btn-insp-save-part').onclick = async () => {
      applyInspectorInputsLive();
      await this.saveOffsetsToServer(true);
    };
  }

  async saveOffsetsToServer(showNotice = true) {
    try {
      const workcellPayload = this.stlManager ? this.stlManager.getWorkcellPayload() : [];
      const res = await fetch('/api/dh_config', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          dh_table: this.robot.dhTable,
          link_offsets: this.robot.linkOffsets,
          tcp_offset: this.robot.tcpOffset,
          workcell_objects: workcellPayload,
          save_to_disk: true
        })
      });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      if (showNotice) {
        const msg = this.selectedTargetType === 'workcell'
          ? '💾 Đã lưu vị trí, góc xoay & Scale của vật cản vào Model!'
          : '💾 Đã lưu vị trí & góc quay của Part vào Model hiện tại';
        this.updateHUDStatus(msg, 'normal');
        this.toast?.(msg, 'success');
      }
    } catch (err) {
      console.error('Failed to save offsets:', err);
      this.toast?.('Lỗi lưu vào server: ' + err.message, 'error');
    }
  }

  /* --------- WebSocket & Kinematics --------- */
  setupWebSocket() {
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const wsUrl = `${protocol}//${window.location.host}/ws`;

    this.ws = new WebSocket(wsUrl);

    this.ws.onopen = () => {
      this.updateHUDStatus("Đã kết nối Python API - Nhấp vào Part bất kỳ trên 3D để chỉnh X,Y,Z", "normal");
    };

    this.ws.onmessage = (event) => {
      try {
        const msg = JSON.parse(event.data);
        if (msg.type === 'ik_result') {
          this.handleIKResult(msg.data);
        } else if (msg.type === 'fk_result') {
          this.handleFKResult(msg.data);
        } else if (msg.type === 'serial_rx') {
          this.serialUI.logMessage('RX', msg.data);
        } else if (msg.type === 'serial_disconnected') {
          this.serialUI.handleUnexpectedDisconnect(msg.port);
        }
      } catch (err) {
        console.error("WS parse error:", err);
      }
    };

    this.ws.onclose = () => {
      setTimeout(() => this.setupWebSocket(), 3000);
    };
  }

  /* --------- Resizable Splitters & Collapsible Panels --------- */
  setupResizablePanels() {
    const leftPanel = document.getElementById('left-panel');
    const rightPanel = document.getElementById('right-panel');
    const resizerLeft = document.getElementById('resizer-left');
    const resizerRight = document.getElementById('resizer-right');
    const btnToggleLeft = document.getElementById('btn-toggle-left');
    const btnToggleRight = document.getElementById('btn-toggle-right');

    const updateToggleIcons = () => {
      if (btnToggleLeft) {
        btnToggleLeft.innerText = leftPanel.classList.contains('collapsed') ? '▶' : '◀';
      }
      if (btnToggleRight) {
        btnToggleRight.innerText = rightPanel.classList.contains('collapsed') ? '◀' : '▶';
      }
      this.viewport.onResize();
    };

    const toggleLeft = () => {
      leftPanel.classList.toggle('collapsed');
      updateToggleIcons();
    };

    const toggleRight = () => {
      rightPanel.classList.toggle('collapsed');
      updateToggleIcons();
    };

    if (btnToggleLeft) btnToggleLeft.onclick = toggleLeft;
    if (btnToggleRight) btnToggleRight.onclick = toggleRight;
    if (resizerLeft) resizerLeft.ondblclick = toggleLeft;
    if (resizerRight) resizerRight.ondblclick = toggleRight;

    if (resizerLeft) {
      resizerLeft.addEventListener('mousedown', (e) => {
        e.preventDefault();
        resizerLeft.classList.add('dragging');
        const onMove = (ev) => {
          const newW = ev.clientX;
          if (newW < 90) {
            leftPanel.classList.add('collapsed');
          } else {
            leftPanel.classList.remove('collapsed');
            const clamped = Math.min(Math.max(newW, 180), 680);
            leftPanel.style.width = `${clamped}px`;
          }
          updateToggleIcons();
        };
        const onUp = () => {
          resizerLeft.classList.remove('dragging');
          window.removeEventListener('mousemove', onMove);
          window.removeEventListener('mouseup', onUp);
          this.viewport.onResize();
        };
        window.addEventListener('mousemove', onMove);
        window.addEventListener('mouseup', onUp);
      });
    }

    if (resizerRight) {
      resizerRight.addEventListener('mousedown', (e) => {
        e.preventDefault();
        resizerRight.classList.add('dragging');
        const onMove = (ev) => {
          const newW = window.innerWidth - ev.clientX;
          if (newW < 90) {
            rightPanel.classList.add('collapsed');
          } else {
            rightPanel.classList.remove('collapsed');
            const clamped = Math.min(Math.max(newW, 200), 680);
            rightPanel.style.width = `${clamped}px`;
          }
          updateToggleIcons();
        };
        const onUp = () => {
          resizerRight.classList.remove('dragging');
          window.removeEventListener('mousemove', onMove);
          window.removeEventListener('mouseup', onUp);
          this.viewport.onResize();
        };
        window.addEventListener('mousemove', onMove);
        window.addEventListener('mouseup', onUp);
      });
    }
  }

  setupCollapsibleCards() {
    document.querySelectorAll('.collapsible-header').forEach(header => {
      header.addEventListener('click', (e) => {
        if (e.target.tagName === 'BUTTON' || e.target.tagName === 'INPUT' || e.target.tagName === 'LABEL') return;
        const card = header.closest('.section-card');
        if (!card) return;
        card.classList.toggle('card-collapsed');
        const span = header.querySelector('span:first-child');
        if (span) {
          const txt = span.innerText.replace(/^[▼▶]\s*/, '');
          span.innerText = `${card.classList.contains('card-collapsed') ? '▶' : '▼'} ${txt}`;
        }
      });
    });
  }

  /* --------- Workspace 2: DH Table & TCP Editor --------- */
  renderDHEditorTable() {
    const tbody = document.getElementById('dh-table-body');
    if (!tbody) return;
    tbody.innerHTML = '';

    const defaultAxes = ["z", "y", "y", "z", "y", "z"];
    this.robot.dhTable.forEach((row, i) => {
      const axis = (row.rot_axis || defaultAxes[i]).toLowerCase();
      const tr = document.createElement('tr');
      tr.innerHTML = `
        <td style="font-weight: 700; color: #38bdf8;">J${i + 1}</td>
        <td>
          <select class="dh-input" id="dh-axis-${i}" style="width: 40px; text-align: center; font-weight: 700; color: #ffd740;">
            <option value="x" ${axis === 'x' ? 'selected' : ''}>X</option>
            <option value="y" ${axis === 'y' ? 'selected' : ''}>Y</option>
            <option value="z" ${axis === 'z' ? 'selected' : ''}>Z</option>
          </select>
        </td>
        <td><input type="number" class="dh-input" id="dh-a-${i}" value="${row.a}" step="0.5"></td>
        <td><input type="number" class="dh-input" id="dh-alpha-${i}" value="${row.alpha_deg}" step="1"></td>
        <td><input type="number" class="dh-input" id="dh-d-${i}" value="${row.d}" step="0.5"></td>
        <td><input type="number" class="dh-input" id="dh-off-${i}" value="${row.offset_deg}" step="1"></td>
        <td><input type="number" class="dh-input" id="dh-min-${i}" value="${row.min_deg}" step="5"></td>
        <td><input type="number" class="dh-input" id="dh-max-${i}" value="${row.max_deg}" step="5"></td>
      `;
      tbody.appendChild(tr);

      tr.querySelectorAll('input, select').forEach(inp => {
        inp.addEventListener('focus', () => this.pushUndoState());
        inp.addEventListener('input', () => {
          if (inp.tagName !== 'SELECT') {
            this.robot.dhTable[i].jx = 0;
            this.robot.dhTable[i].jy = 0;
            this.robot.dhTable[i].jz = 0;
          }
          this.applyDHFromTableUI(false);
        });
      });
    });
    this.updateDHReachSummary();
  }

  updateDHReachSummary() {
    const el = document.getElementById('dh-reach-text');
    if (!el) return;
    const t = this.robot.dhTable || [];
    const num = (v) => Math.abs(parseFloat(v) || 0);
    const d1 = num(t[0]?.d);
    const a1 = num(t[0]?.a);
    const a2 = num(t[1]?.a);
    const d4 = num(t[3]?.d);
    const d6 = num(t[5]?.d);
    const tcpLen = Math.hypot(
      parseFloat(this.robot.tcpOffset?.x) || 0,
      parseFloat(this.robot.tcpOffset?.y) || 0,
      parseFloat(this.robot.tcpOffset?.z) || 0
    );
    const reach = Math.round(a1 + a2 + d4 + d6 + tcpLen);
    const maxH = Math.round(d1 + a2 + d4 + d6 + tcpLen);
    el.textContent = `Reach ≈ ${reach}mm · Cao max ≈ ${maxH}mm`;
  }

  collectDHFromTableUI() {
    const defaultAxes = ["z", "y", "y", "z", "y", "z"];
    return this.robot.dhTable.map((row, i) => ({
      ...row,
      rot_axis: document.getElementById(`dh-axis-${i}`)?.value || row.rot_axis || defaultAxes[i],
      a: parseFloat(document.getElementById(`dh-a-${i}`)?.value) || 0,
      alpha_deg: parseFloat(document.getElementById(`dh-alpha-${i}`)?.value) || 0,
      d: parseFloat(document.getElementById(`dh-d-${i}`)?.value) || 0,
      offset_deg: parseFloat(document.getElementById(`dh-off-${i}`)?.value) || 0,
      min_deg: parseFloat(document.getElementById(`dh-min-${i}`)?.value ?? row.min_deg),
      max_deg: parseFloat(document.getElementById(`dh-max-${i}`)?.value ?? row.max_deg),
      jx: parseFloat(row.jx) || 0,
      jy: parseFloat(row.jy) || 0,
      jz: parseFloat(row.jz) || 0
    }));
  }

  async applyDHFromTableUI(saveToDisk = true) {
    const newDh = this.collectDHFromTableUI();
    this.robot.updateDHTableAndSyncParts(newDh);
    this.updateDHReachSummary();
    this.setupFKSliders();
    this.syncFromJoints(this.robot.joints);

    try {
      await fetch('/api/dh_config', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          dh_table: this.robot.dhTable,
          link_offsets: this.robot.linkOffsets,
          tcp_offset: this.robot.tcpOffset,
          save_to_disk: saveToDisk
        })
      });
      if (saveToDisk) {
        this.updateHUDStatus('💾 Đã lưu Bảng thông số DH', 'normal');
      }
    } catch (err) {
      console.error('Failed to update DH config:', err);
    }
  }

  setupDHEditorControls() {
    const chkDhAxes = document.getElementById('chk-show-dh-axes');
    if (chkDhAxes) {
      chkDhAxes.onchange = (e) => {
        this.robot.setDHJointAxesVisible(e.target.checked);
      };
    }

    const btnAutoDh = document.getElementById('btn-auto-dh-from-parts');
    if (btnAutoDh) {
      btnAutoDh.onclick = async () => {
        this.pushUndoState();
        this.robot.autoSetDHFromPartOrigins();
        this.renderDHEditorTable();
        this.setupFKSliders();
        this.syncFromJoints(this.robot.joints);
        await fetch('/api/dh_config', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            dh_table: this.robot.dhTable,
            link_offsets: this.robot.linkOffsets,
            tcp_offset: this.robot.tcpOffset,
            save_to_disk: true
          })
        });
        this.robot.setDHJointAxesVisible(true);
        const chkDhAxes = document.getElementById('chk-show-dh-axes');
        if (chkDhAxes) chkDhAxes.checked = true;
        this.updateHUDStatus('✅ Đã Auto Set Bảng DH & Tâm Khớp theo Gốc Riêng của từng Part!', 'normal');
      };
    }

    const btnSaveDh = document.getElementById('btn-save-dh');
    if (btnSaveDh) {
      btnSaveDh.onclick = async () => {
        await this.applyDHFromTableUI(true);
        alert('✅ Đã lưu Bảng thông số DH vào Model hiện tại!');
      };
    }

    const btnResetDh = document.getElementById('btn-reset-dh');
    if (btnResetDh) {
      btnResetDh.onclick = async () => {
        if (!confirm('Khôi phục bảng DH về thông số chuẩn của LAKRobo6?')) return;
        this.pushUndoState();
        const res = await fetch('/api/dh_reset', { method: 'POST' });
        const data = await res.json();
        if (data.success) {
          this.robot.updateDHTableAndSyncParts(data.dh_table);
          this.renderDHEditorTable();
          this.setupFKSliders();
          this.syncFromJoints(this.robot.joints);
          this.updateHUDStatus('Đã khôi phục DH mặc định', 'normal');
        }
      };
    }
  }

  /* --------- Workspace 3: FK / IK / TCP Controls --------- */
  setupFKSliders() {
    const container = document.getElementById('fk-sliders-container');
    if (!container) return;
    container.innerHTML = '';

    this.fkStepSize = this.fkStepSize || 1;
    const stepBtns = document.querySelectorAll('.fk-step-btn');
    const applyStepToInputs = (stepVal) => {
      this.fkStepSize = stepVal;
      stepBtns.forEach(b => {
        const active = parseFloat(b.dataset.step) === stepVal;
        b.classList.toggle('btn-primary', active);
      });
      for (let idx = 0; idx < 6; idx++) {
        const s = document.getElementById(`slider-j${idx}`);
        const n = document.getElementById(`num-j${idx}`);
        if (s) s.step = String(stepVal);
        if (n) n.step = String(stepVal);
      }
    };
    stepBtns.forEach(btn => {
      btn.onclick = () => applyStepToInputs(parseFloat(btn.dataset.step) || 1);
    });

    for (let i = 0; i < 6; i++) {
      const limits = this.robot.jointLimits[i] || [-180, 180];
      const curVal = Number((this.robot.joints[i] || 0).toFixed(2));
      const row = document.createElement('div');
      row.className = 'joint-row';
      row.innerHTML = `
        <div class="joint-header">
          <span>Khớp J${i + 1}</span>
          <span style="color: var(--text-dim); font-size: 11px;">[${limits[0]}° .. ${limits[1]}°]</span>
        </div>
        <div class="slider-container" style="gap: 4px;">
          <input type="range" id="slider-j${i}" min="${limits[0]}" max="${limits[1]}" step="${this.fkStepSize}" value="${curVal}">
          <button type="button" id="btn-jdec-${i}" class="btn" style="padding: 1px 6px; font-size: 11px; min-width: 22px; justify-content: center;" title="Giảm theo bước">−</button>
          <input type="number" id="num-j${i}" class="num-input" style="width: 64px;" min="${limits[0]}" max="${limits[1]}" step="${this.fkStepSize}" value="${curVal}">
          <button type="button" id="btn-jinc-${i}" class="btn" style="padding: 1px 6px; font-size: 11px; min-width: 22px; justify-content: center;" title="Tăng theo bước">+</button>
          <span style="font-size: 11px; color: var(--text-dim);">°</span>
        </div>
      `;
      container.appendChild(row);

      const slider = row.querySelector(`#slider-j${i}`);
      const num = row.querySelector(`#num-j${i}`);
      const btnDec = row.querySelector(`#btn-jdec-${i}`);
      const btnInc = row.querySelector(`#btn-jinc-${i}`);

      const updateJoint = (val, throttled = true) => {
        const parsed = parseFloat(val);
        if (Number.isNaN(parsed)) return;
        const clamped = Math.max(limits[0], Math.min(limits[1], parsed));
        const cleanVal = Number(clamped.toFixed(4));
        slider.value = cleanVal;
        num.value = cleanVal;
        const newJoints = [...this.robot.joints];
        newJoints[i] = cleanVal;
        this.syncFromJoints(newJoints);
        const chkSyncHw = document.getElementById('chk-sync-hw-jog');
        if (window.serialUI && chkSyncHw && chkSyncHw.checked) {
          window.serialUI.sendJointJog(newJoints, throttled);
        }
      };

      slider.addEventListener('pointerdown', () => this.pushUndoState());
      slider.addEventListener('input', (e) => updateJoint(e.target.value, true));
      slider.addEventListener('change', (e) => updateJoint(e.target.value, false));
      num.addEventListener('focus', () => this.pushUndoState());
      num.addEventListener('change', (e) => updateJoint(e.target.value, false));
      num.addEventListener('keydown', (e) => {
        if (e.key === 'Enter') {
          e.preventDefault();
          updateJoint(num.value, false);
        }
      });
      if (btnDec) {
        btnDec.onclick = () => {
          this.pushUndoState();
          updateJoint((this.robot.joints[i] || 0) - this.fkStepSize, false);
        };
      }
      if (btnInc) {
        btnInc.onclick = () => {
          this.pushUndoState();
          updateJoint((this.robot.joints[i] || 0) + this.fkStepSize, false);
        };
      }
    }

    applyStepToInputs(this.fkStepSize);

    // Do NOT overwrite per-model simHomeOffsets here — applyLoadedProfileToScene manages it.

    document.getElementById('btn-home-robot').onclick = () => {
      const chkSyncHw = document.getElementById('chk-sync-hw-jog');
      if (window.serialUI && window.serialUI.isConnected && chkSyncHw && chkSyncHw.checked) {
        if (window.serialUI.estopActive) {
          alert('⛔ E-STOP đang kích hoạt! Hãy tắt E-STOP (M999) trước khi về Home.');
          return;
        }
        this.pushUndoState();
        this.setJointsFromExternal([0, 0, 0, 0, 0, 0]);
        window.serialUI.homeRobot();
      } else {
        this.pushUndoState();
        this.setJointsFromExternal([0, 0, 0, 0, 0, 0]);
      }
    };
  }

  setupIKInputs() {
    document.getElementById('btn-solve-ik').onclick = () => {
      this.pushUndoState();
      const x = parseFloat(document.getElementById('ik-x').value) || 0;
      const y = parseFloat(document.getElementById('ik-y').value) || 0;
      const z = parseFloat(document.getElementById('ik-z').value) || 0;
      const roll = parseFloat(document.getElementById('ik-roll').value) || 0;
      const pitch = parseFloat(document.getElementById('ik-pitch').value) || 0;
      const yaw = parseFloat(document.getElementById('ik-yaw').value) || 0;

      this.requestIK({ x, y, z, roll, pitch, yaw });
    };
  }

  syncTCPInputsFromModel() {
    const t = this.robot.tcpOffset;
    if (!t) return;
    document.getElementById('tcp-off-x').value = t.x ?? 0;
    document.getElementById('tcp-off-y').value = t.y ?? 0;
    document.getElementById('tcp-off-z').value = t.z ?? 65;
    document.getElementById('tcp-off-roll').value = t.roll ?? 0;
    document.getElementById('tcp-off-pitch').value = t.pitch ?? 0;
    document.getElementById('tcp-off-yaw').value = t.yaw ?? 0;
  }

  setupTCPControls() {
    document.getElementById('btn-apply-tcp').onclick = async () => {
      this.pushUndoState();
      const offset = {
        x: parseFloat(document.getElementById('tcp-off-x').value) || 0,
        y: parseFloat(document.getElementById('tcp-off-y').value) || 0,
        z: parseFloat(document.getElementById('tcp-off-z').value) || 0,
        roll: parseFloat(document.getElementById('tcp-off-roll').value) || 0,
        pitch: parseFloat(document.getElementById('tcp-off-pitch').value) || 0,
        yaw: parseFloat(document.getElementById('tcp-off-yaw').value) || 0
      };
      this.robot.setTCPOffset(offset);
      this.syncFromJoints(this.robot.joints);
      await this.applyDHFromTableUI(true);
      alert('✅ Đã lưu cấu hình TCP Offset!');
    };
  }

  setupViewportTools() {
    const btnTrans = document.getElementById('btn-gizmo-translate');
    const btnRot = document.getElementById('btn-gizmo-rotate');
    const btnScale = document.getElementById('btn-gizmo-scale');
    const btnHide = document.getElementById('btn-gizmo-hide');
    const setActiveBtn = (activeBtn) => {
      [btnTrans, btnRot, btnScale, btnHide].forEach(b => b && b.classList.toggle('active', b === activeBtn));
    };

    btnTrans.onclick = () => {
      this.viewport.setGizmoMode('translate');
      setActiveBtn(btnTrans);
    };

    btnRot.onclick = () => {
      this.viewport.setGizmoMode('rotate');
      setActiveBtn(btnRot);
    };

    if (btnScale) {
      btnScale.onclick = () => {
        this.viewport.setGizmoMode('scale');
        setActiveBtn(btnScale);
      };
    }

    btnHide.onclick = () => {
      this.viewport.setGizmoMode('hide');
      setActiveBtn(btnHide);
    };

    document.getElementById('btn-cam-iso').onclick = () => this.viewport.setCameraView('iso');
    document.getElementById('btn-cam-top').onclick = () => this.viewport.setCameraView('top');
    document.getElementById('btn-cam-front').onclick = () => this.viewport.setCameraView('front');
    const btnRight = document.getElementById('btn-cam-right');
    if (btnRight) btnRight.onclick = () => this.viewport.setCameraView('right');
    const btnBack = document.getElementById('btn-cam-back');
    if (btnBack) btnBack.onclick = () => this.viewport.setCameraView('back');
    const btnLeft = document.getElementById('btn-cam-left');
    if (btnLeft) btnLeft.onclick = () => this.viewport.setCameraView('left');
    const btnBottom = document.getElementById('btn-cam-bottom');
    if (btnBottom) btnBottom.onclick = () => this.viewport.setCameraView('bottom');

    // Viewport popovers (More views & Display/Transparency)
    const popWraps = Array.from(document.querySelectorAll('.vp-popover-wrap'));
    const closeVpPopovers = () => popWraps.forEach(p => p.classList.remove('open'));
    const wireVpPopover = (wrapId, triggerId) => {
      const wrap = document.getElementById(wrapId);
      const trigger = document.getElementById(triggerId);
      if (!wrap || !trigger) return;
      trigger.addEventListener('click', (e) => {
        e.stopPropagation();
        const wasOpen = wrap.classList.contains('open');
        closeVpPopovers();
        if (!wasOpen) wrap.classList.add('open');
      });
    };
    wireVpPopover('vp-views-popover', 'btn-views-more');
    wireVpPopover('vp-display-popover', 'btn-display-menu');
    document.addEventListener('click', (e) => {
      if (!e.target.closest('.vp-popover-wrap')) closeVpPopovers();
    });
    ['btn-cam-back', 'btn-cam-left', 'btn-cam-bottom'].forEach(id => {
      document.getElementById(id)?.addEventListener('click', closeVpPopovers);
    });

    // Fit View (F)
    const btnFit = document.getElementById('btn-cam-fit');
    if (btnFit) {
      btnFit.onclick = () => {
        let targetObj = this.robot.root;
        if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
          targetObj = this.robot.meshHolders[this.selectedPartIndex] || this.robot.root;
        } else if (this.selectedTargetType === 'workcell' && this.selectedPartIndex >= 0) {
          targetObj = this.stlManager.workcellObjects[this.selectedPartIndex]?.mesh || this.robot.root;
        }
        this.viewport.fitViewToObject(targetObj);
      };
    }

    // Perspective / Orthographic toggle
    const btnProj = document.getElementById('btn-cam-proj');
    if (btnProj) {
      btnProj.onclick = () => {
        const nextMode = (this.viewport.projectionMode === 'persp') ? 'ortho' : 'persp';
        this.viewport.setProjectionMode(nextMode);
        btnProj.innerText = nextMode === 'ortho' ? 'Ortho' : 'Persp';
        btnProj.classList.toggle('active', nextMode === 'ortho');
      };
    }

    // Render Mode & Transparency controls
    const btnShaded = document.getElementById('btn-render-shaded');
    const btnXray = document.getElementById('btn-render-xray');
    const btnWire = document.getElementById('btn-render-wire');
    const setViewportRenderMode = (mode) => {
      this.robot.setRenderMode(mode);
      btnShaded?.classList.toggle('active', mode === 'shaded');
      btnXray?.classList.toggle('active', mode === 'xray');
      btnWire?.classList.toggle('active', mode === 'wireframe');
    };
    this._setViewportRenderMode = setViewportRenderMode;
    if (btnShaded) btnShaded.onclick = () => setViewportRenderMode('shaded');
    if (btnXray) btnXray.onclick = () => setViewportRenderMode('xray');
    if (btnWire) btnWire.onclick = () => setViewportRenderMode('wireframe');

    const sliderGlobalOp = document.getElementById('slider-global-opacity');
    const lblGlobalOp = document.getElementById('lbl-global-opacity');
    if (sliderGlobalOp) {
      sliderGlobalOp.addEventListener('input', (e) => {
        const pct = parseFloat(e.target.value) || 100;
        if (lblGlobalOp) lblGlobalOp.innerText = `${Math.round(pct)}%`;
        this.robot.setGlobalOpacity(pct / 100);
      });
    }
    const chkGrid = document.getElementById('chk-show-grid');
    if (chkGrid) chkGrid.onchange = (e) => this.viewport.setGridVisible(e.target.checked);
    const chkOrigin = document.getElementById('chk-show-origin');
    if (chkOrigin) chkOrigin.onchange = (e) => this.viewport.setOriginVisible(e.target.checked);

    // CAD Measure Tool UI (Auto / Point / Edge / Face + Per-Item Delete List)
    const btnMeasure = document.getElementById('btn-measure-tool');
    const measureBox = document.getElementById('measure-readout');
    const measureText = document.getElementById('measure-result-text');
    const btnMeasureClear = document.getElementById('btn-measure-clear');
    const btnMeasureClose = document.getElementById('btn-measure-close');
    const chkMeasureSnap = document.getElementById('chk-measure-snap');
    const hoverInfo = document.getElementById('measure-hover-info');
    const pendingBox = document.getElementById('measure-pending-box');
    const pendingText = document.getElementById('measure-pending-text');
    const btnSaveSingle = document.getElementById('btn-measure-save-single');
    const btnCancelPending = document.getElementById('btn-measure-cancel-pending');
    const measureList = document.getElementById('measure-list');
    const measureCountLbl = document.getElementById('measure-count-lbl');

    const modeBtns = {
      auto: document.getElementById('btn-meas-mode-auto'),
      point: document.getElementById('btn-meas-mode-point'),
      edge: document.getElementById('btn-meas-mode-edge'),
      face: document.getElementById('btn-meas-mode-face')
    };

    Object.entries(modeBtns).forEach(([mode, btn]) => {
      if (!btn) return;
      btn.onclick = () => {
        this.viewport.setMeasurePickMode(mode);
        Object.entries(modeBtns).forEach(([k, b]) => b && b.classList.toggle('active', k === mode));
      };
    });

    if (chkMeasureSnap) {
      chkMeasureSnap.onchange = (e) => this.viewport.setMeasureSnap(e.target.checked);
    }

    const closeMeasurePanel = () => {
      this.viewport.setMeasureMode(false);
      btnMeasure?.classList.remove('active');
      if (measureBox) measureBox.style.display = 'none';
    };

    if (btnMeasure && measureBox) {
      btnMeasure.onclick = () => {
        const nextState = !this.viewport.measureMode;
        this.viewport.setMeasureMode(nextState);
        btnMeasure.classList.toggle('active', nextState);
        measureBox.style.display = nextState ? 'block' : 'none';
        if (nextState && measureText) {
          measureText.innerHTML = 'Chọn Điểm, Cạnh hoặc Mặt đầu tiên...';
        }
      };
    }

    if (btnMeasureClose) btnMeasureClose.onclick = closeMeasurePanel;

    if (btnMeasureClear) {
      btnMeasureClear.onclick = () => {
        this.viewport.clearMeasurePoints();
        if (measureText) measureText.innerHTML = 'Đã xóa hết. Chọn đối tượng đầu tiên để đo mới...';
      };
    }

    if (btnSaveSingle) {
      btnSaveSingle.onclick = () => this.viewport.savePendingEntityMeasure();
    }

    if (btnCancelPending) {
      btnCancelPending.onclick = () => this.viewport.cancelPendingMeasure();
    }

    const describeEntity = (ent) => {
      if (!ent) return 'Rê chuột lên mô hình...';
      if (ent.kind === 'point') {
        return ent.snapped ? 'Đỉnh (Snap)' : 'Điểm bề mặt';
      }
      if (ent.kind === 'edge') {
        return `Cạnh: ${ent.length.toFixed(1)} mm`;
      }
      if (ent.kind === 'face') {
        return `${ent.isCurved ? 'Mặt cong' : 'Mặt phẳng'}: ${ent.area.toFixed(1)} mm²`;
      }
      return '';
    };

    this.viewport.onMeasureHover = (ent) => {
      if (!hoverInfo) return;
      hoverInfo.textContent = describeEntity(ent);
    };

    const renderMeasureState = (state) => {
      if (!state) return;
      if (measureCountLbl) measureCountLbl.textContent = String(state.measures.length);

      // Pending entity box (1st selection)
      if (pendingBox && pendingText) {
        const p = state.pending;
        if (!p) {
          pendingBox.style.display = 'none';
          if (btnSaveSingle) btnSaveSingle.style.display = 'none';
        } else {
          pendingBox.style.display = 'block';
          if (p.kind === 'point') {
            pendingText.innerHTML = `Đã chọn <b>${p.snapped ? 'Đỉnh (Snap)' : 'Điểm'}</b> — chọn tiếp Điểm, Cạnh hoặc Mặt thứ 2.`;
            if (btnSaveSingle) btnSaveSingle.style.display = 'none';
          } else if (p.kind === 'edge') {
            pendingText.innerHTML = `Đã chọn <b>Cạnh</b> (dài <b style="color:#38bdf8;">${p.length.toFixed(2)} mm</b>) — chọn đối tượng 2 để đo khoảng cách/góc, hoặc lưu chiều dài cạnh.`;
            if (btnSaveSingle) {
              btnSaveSingle.textContent = '+ Lưu dài cạnh';
              btnSaveSingle.style.display = 'inline-flex';
            }
          } else if (p.kind === 'face') {
            pendingText.innerHTML = `Đã chọn <b>${p.isCurved ? 'Mặt cong' : 'Mặt phẳng'}</b> (S=<b style="color:#4ade80;">${p.area.toFixed(1)} mm²</b>) — chọn đối tượng 2 để đo ⊥/góc, hoặc lưu diện tích.`;
            if (btnSaveSingle) {
              btnSaveSingle.textContent = '+ Lưu diện tích';
              btnSaveSingle.style.display = 'inline-flex';
            }
          }
        }
      }

      // Saved measurements list with individual Delete buttons
      if (measureList) {
        if (state.measures.length === 0) {
          measureList.innerHTML = '<div class="measure-empty">Chưa có số đo nào.</div>';
        } else {
          measureList.innerHTML = '';
          state.measures.slice().reverse().forEach((m) => {
            const row = document.createElement('div');
            row.className = 'measure-item';
            row.innerHTML = `
              <div class="measure-item-meta">
                <div class="measure-item-top">
                  <span style="font-size:10px;color:var(--text-dim);font-family:var(--font-mono);">#${m.id}</span>
                  <span class="measure-badge">${m.typeLabel}</span>
                  <span class="measure-value">${m.valueText}</span>
                </div>
                <div class="measure-detail">${m.detailText || ''}</div>
              </div>
              <button type="button" class="measure-del-btn" title="Xóa số đo #${m.id}">✕</button>
            `;
            row.addEventListener('mouseenter', () => this.viewport.highlightMeasure(m.id, true));
            row.addEventListener('mouseleave', () => this.viewport.highlightMeasure(m.id, false));
            const delBtn = row.querySelector('.measure-del-btn');
            if (delBtn) {
              delBtn.onclick = (e) => {
                e.stopPropagation();
                this.viewport.deleteMeasure(m.id);
              };
            }
            measureList.appendChild(row);
          });
        }
      }
    };

    this.viewport.onMeasureStateChange = renderMeasureState;

    this.viewport.onMeasureUpdate = (info) => {
      if (!measureText) return;
      if (!info) {
        measureText.innerHTML = 'Chọn Điểm, Cạnh hoặc Mặt đầu tiên...';
      } else {
        measureText.innerHTML = `Vừa đo: <b style="color:#4ade80;">${info.valueText}</b> <span style="color:var(--text-dim);">(${info.typeLabel})</span>`;
      }
    };
  }

  syncFromJoints(newJoints) {
    this.robot.setJointAngles(newJoints);

    for (let i = 0; i < 6; i++) {
      const slider = document.getElementById(`slider-j${i}`);
      const num = document.getElementById(`num-j${i}`);
      if (slider) slider.value = newJoints[i];
      if (num) num.value = newJoints[i];
    }

    const pose = this.robot.getTCPWorldPose();
    document.getElementById('ik-x').value = pose.x;
    document.getElementById('ik-y').value = pose.y;
    document.getElementById('ik-z').value = pose.z;
    document.getElementById('ik-roll').value = pose.roll;
    document.getElementById('ik-pitch').value = pose.pitch;
    document.getElementById('ik-yaw').value = pose.yaw;

    document.getElementById('hud-tcp-coords').innerText = `TCP: X: ${pose.x} Y: ${pose.y} Z: ${pose.z}`;
  }

  setJointsFromExternal(joints) {
    this.syncFromJoints(joints);
  }

  onGizmoManipulated(targetObject) {
    // If a Robot Part is selected and dragged with the 3D Gizmo, update its X,Y,Z,Rx,Ry,Rz & Sx,Sy,Sz inputs live!
    if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
      const i = this.selectedPartIndex;
      const prev = this.robot.getPartTrueWorldPose(i);
      const updated = this.robot.readBackOffsetFromHolder(i);
      if (updated) {
        const cascadeChk = document.getElementById('chk-insp-cascade-children');
        if (cascadeChk?.checked && i < 6) {
          this.robot.cascadeChildrenByDelta(i, (updated.x ?? 0) - prev.x, (updated.y ?? 0) - prev.y, (updated.z ?? 0) - prev.z);
        }
        const effectiveMode = (i === 0) ? 'ref' : this.inspFrameMode;
        const shown = (effectiveMode === 'parent') ? this.robot.getPartParentRefPose(i) : updated;
        document.getElementById('insp-pos-x').value = shown.x ?? shown.dx;
        document.getElementById('insp-pos-y').value = shown.y ?? shown.dy;
        document.getElementById('insp-pos-z').value = shown.z ?? shown.dz;
        document.getElementById('insp-rot-x').value = shown.rx;
        document.getElementById('insp-rot-y').value = shown.ry;
        document.getElementById('insp-rot-z').value = shown.rz;
        if (Array.isArray(updated.scale_xyz)) {
          const sxEl = document.getElementById('insp-scale-x');
          const syEl = document.getElementById('insp-scale-y');
          const szEl = document.getElementById('insp-scale-z');
          if (sxEl) sxEl.value = updated.scale_xyz[0];
          if (syEl) syEl.value = updated.scale_xyz[1];
          if (szEl) szEl.value = updated.scale_xyz[2];
        }
        this._updateAltFrameReadout();
      }
      return;
    }

    // If a Workcell Object is selected and dragged with the 3D Gizmo, update its inputs live!
    if (this.selectedTargetType === 'workcell' && this.selectedPartIndex >= 0) {
      const obj = this.stlManager.workcellObjects[this.selectedPartIndex];
      if (obj && obj.mesh) {
        const deg = (r) => Math.round(THREE.MathUtils.radToDeg(r) * 10) / 10;
        const rnd = (v) => Math.round(v * 10) / 10;
        const r2 = (v) => Math.round(v * 100) / 100;
        document.getElementById('insp-pos-x').value = rnd(obj.mesh.position.x);
        document.getElementById('insp-pos-y').value = rnd(-obj.mesh.position.z);
        document.getElementById('insp-pos-z').value = rnd(obj.mesh.position.y);
        document.getElementById('insp-rot-x').value = deg(obj.mesh.rotation.x);
        document.getElementById('insp-rot-y').value = deg(-obj.mesh.rotation.z);
        document.getElementById('insp-rot-z').value = deg(obj.mesh.rotation.y);
        const sxEl = document.getElementById('insp-scale-x');
        const syEl = document.getElementById('insp-scale-y');
        const szEl = document.getElementById('insp-scale-z');
        if (sxEl) sxEl.value = r2(obj.mesh.scale.x);
        if (syEl) syEl.value = r2(obj.mesh.scale.z);
        if (szEl) szEl.value = r2(obj.mesh.scale.y);
        this.stlManager.refreshSafetyEnvelope?.();
      }
      return;
    }

    // Otherwise, TCP IK manipulation
    const pose = this.robot.getTCPWorldPose();
    this.requestIK(pose);
  }

  requestIK(pose) {
    if (this.ws && this.ws.readyState === WebSocket.OPEN) {
      const tcpOff = [
        this.robot.tcpOffset.x, this.robot.tcpOffset.y, this.robot.tcpOffset.z,
        this.robot.tcpOffset.roll, this.robot.tcpOffset.pitch, this.robot.tcpOffset.yaw
      ];
      this.ws.send(JSON.stringify({
        type: 'ik',
        pose: pose,
        current_joints: this.robot.joints,
        tcp_offset: tcpOff,
        sim_home_offsets: this.robot.simHomeOffsets || [0, 0, 0, 0, 0, 0]
      }));
    } else {
      this.updateHUDStatus("⚠️ Mất kết nối WebSocket tới Backend Python!", "danger");
      const alertEl = document.getElementById('singularity-alert');
      if (alertEl) {
        alertEl.style.color = "var(--danger)";
        alertEl.innerText = "⚠️ Chưa kết nối được Python backend (WebSocket)!";
      }
    }
  }

  handleIKResult(result) {
    const alertEl = document.getElementById('singularity-alert');
    if (result.success) {
      this.syncFromJoints(result.joint_angles);
      if (result.singularities && result.singularities.has_singularity) {
        let msg = "⚠️ Cảnh báo kỳ dị: ";
        if (result.singularities.wrist_singularity) msg += "Cổ tay (J5 ≈ 0°) ";
        if (result.singularities.shoulder_singularity) msg += "Trục vai ";
        if (result.singularities.elbow_singularity) msg += "Khuỷu tay ";
        alertEl.style.color = "var(--warning)";
        alertEl.innerText = msg;
        this.updateHUDStatus(msg, "warning");
      } else {
        const errInfo = (result.pos_error_mm !== undefined) ? ` (sai số ${result.pos_error_mm} mm)` : '';
        alertEl.style.color = "var(--success)";
        alertEl.innerText = `✅ Trạng thái động học bình thường${errInfo}`;
        this.updateHUDStatus("LAKRobo6 Sẵn Sàng", "normal");
      }
    } else {
      const detail = result.error || (result.violations && result.violations.join('; ')) || "Vượt tầm với hoặc vi phạm giới hạn khớp!";
      alertEl.style.color = "var(--danger)";
      alertEl.innerText = `⛔ ${detail}`;
      this.updateHUDStatus(detail, "danger");
    }
  }

  handleFKResult(result) {}

  setupObstacleQuickButtons() {
    const btnBox = document.getElementById('btn-add-prim-box');
    if (btnBox) btnBox.onclick = () => this.stlManager.addPrimitiveBox();
    const btnCyl = document.getElementById('btn-add-prim-cyl');
    if (btnCyl) btnCyl.onclick = () => this.stlManager.addPrimitiveCylinder();
    const chkEnv = document.getElementById('chk-show-safety-env');
    if (chkEnv) chkEnv.onchange = (e) => this.stlManager.setSafetyEnvelopeVisible(e.target.checked);
  }

  setupLiveHardwareToggle() {
    const chk = document.getElementById('chk-sync-hw-jog');
    const sub = document.getElementById('hw-safety-sub');
    const pill = document.getElementById('hud-mode-pill');
    if (!chk) return;
    const syncUI = () => {
      const live = !!chk.checked;
      if (sub) {
        sub.textContent = live
          ? 'ĐANG BẬT — mọi chuyển động sẽ gửi xuống cánh tay thật!'
          : 'Tắt — kéo mô phỏng không làm robot thật chạy';
      }
      if (pill) {
        pill.textContent = live ? 'LIVE HW' : 'SIM ONLY';
        pill.classList.toggle('live', live);
      }
    };
    chk.addEventListener('change', () => {
      if (chk.checked && !this.serialUI?.isConnected) {
        this.toast('Chưa kết nối cổng USB STM32 — chỉ đang ở chế độ chờ Live Jog', 'warning');
      } else if (chk.checked) {
        this.toast('Đã BẬT gửi lệnh thực tế (Live Jog) — cẩn thận va chạm!', 'warning');
      } else {
        this.toast('Đã chuyển về chế độ Chỉ Mô Phỏng (an toàn)', 'success');
      }
      syncUI();
    });
    syncUI();
  }

  toast(message, type = 'info', durationMs = 2800) {
    const container = document.getElementById('toast-container');
    if (!container) return;
    const el = document.createElement('div');
    el.className = `toast ${type}`;
    el.textContent = String(message);
    container.appendChild(el);
    setTimeout(() => {
      el.style.opacity = '0';
      el.style.transition = 'opacity 0.25s ease';
      setTimeout(() => el.remove(), 260);
    }, durationMs);
  }

  updateHUDStatus(text, statusType) {
    const el = document.getElementById('hud-status-text');
    if (el) el.innerText = text;
    const dot = document.getElementById('hud-status-dot');
    if (!dot) return;
    dot.className = 'status-dot';
    if (statusType === 'danger') dot.classList.add('danger');
    else if (statusType === 'warning') dot.classList.add('warning');
  }
}

window.addEventListener('DOMContentLoaded', () => {
  window.app = new AppController();
});
