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
    this.operationMode = 'sim'; // 'sim' (safe default) | 'live' (hardware unlocked)
    this.rightPanelPinned = false;
    this.zenMode = false;
    this.cartStepMm = 10;
    this.cartStepDeg = 5;
    this.currentGripperMm = 60.0;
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
    const toolReadyPromise = this.setupToolLibraryAndControls();
    this.setupGripperControls();
    this.setupIKInputs();
    this.setupDHEditorControls();
    this.setupTCPControls();
    this.setupViewportTools();
    this.setupObstacleQuickButtons();
    this.setupLiveHardwareToggle();
    this.setupRobotArchitectureBar();
    this.setupCartesianJogControls();
    this.setupStudioLayoutAndFloatingTools();

    this.renderPartTreeList();
    this.renderDHEditorTable();
    this.syncFromJoints([0, 0, 0, 0, 0, 0]);

    // Auto-load active Robot Arm Model + motor settings AFTER Tool Library finishes loading
    toolReadyPromise.then(() => Promise.all([
      Promise.resolve(this.stlManager.loadSavedProfileFromServer()),
      Promise.resolve(this.serialUI?.loadMotorSettingsFromBackend?.())
    ])).then(([, cfg]) => {
      const homeBackoffs = cfg?.home_backoff_deg_axes || this.serialUI?.getMotorSettings?.()?.home_backoff_deg_axes;
      if (Array.isArray(homeBackoffs) && homeBackoffs.length >= 6) {
        this.robot.setHomeBackoffOffsets(homeBackoffs);
        if (this.robot.joints.every(v => Math.abs(v) < 0.01)) {
          this.syncFromJoints([...this.robot.homeBackoffOffsets]);
        }
      }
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
    if (this.robot?.mountedToolGroup) {
      objs.push(this.robot.mountedToolGroup);
    }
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

  setDHPanelVisible(visible) {
    const panel = document.getElementById('dh-floating-panel');
    const btnToggle = document.getElementById('btn-toggle-dh-panel');
    const chkDhAxes = document.getElementById('chk-show-dh-axes');
    if (!panel) return;
    const show = !!visible;
    panel.style.display = show ? 'block' : 'none';
    if (btnToggle) {
      btnToggle.classList.toggle('active', show);
      btnToggle.innerHTML = show ? '📐 Ẩn Bảng DH' : '📐 Bảng DH &amp; TCP';
    }
    if (!show) {
      this.robot.setDHJointAxesVisible(false);
      if (chkDhAxes) chkDhAxes.checked = false;
    }
  }

  switchWorkspace(wsId) {
    let targetWs = wsId;
    let openDh = false;
    if (wsId === 'ws-dh') {
      targetWs = 'ws-assembly';
      openDh = true;
    }

    this.activeWorkspace = targetWs;
    document.querySelectorAll('.ws-tab').forEach(t => {
      t.classList.toggle('active', t.getAttribute('data-ws') === targetWs);
    });

    document.getElementById('ws-pane-assembly').style.display = (targetWs === 'ws-assembly') ? 'block' : 'none';
    document.getElementById('ws-pane-control').style.display = (targetWs === 'ws-control') ? 'block' : 'none';
    const settingsPane = document.getElementById('ws-pane-settings');
    if (settingsPane) settingsPane.style.display = (targetWs === 'ws-settings') ? 'block' : 'none';

    const leftPanel = document.getElementById('left-panel');
    const rightPanel = document.getElementById('right-panel');
    const resizerRight = document.getElementById('resizer-right');
    const btnToggleRight = document.getElementById('btn-toggle-right');

    const applyRightVisibility = (vis) => {
      rightPanel.style.display = vis ? 'flex' : 'none';
      resizerRight.style.display = vis ? 'flex' : 'none';
      if (btnToggleRight) btnToggleRight.style.display = vis ? 'flex' : 'none';
    };

    // Only show 3D OLP trajectory preview in Tab 2 (Control & OLP) — keep Model & DH viewport clean for assembly/measurement!
    if (this.trajectoryManager?.previewGroup) {
      this.trajectoryManager.previewGroup.visible = (targetWs === 'ws-control');
    }

    if (targetWs === 'ws-assembly') {
      leftPanel.style.width = '325px';
      applyRightVisibility(false);
      if (openDh) this.setDHPanelVisible(true);
      if (this.robot.tcpAxes) this.robot.tcpAxes.visible = false;
      if (this.selectedPartIndex < 0) {
        this.viewport.detachGizmo();
      }
      this.updateHUDStatus('Mô hình & DH: Nhấp Part để Kéo + Xoay trực tiếp, hoặc bấm "Bảng DH & TCP" khi cần chỉnh thông số', 'normal');
    } else if (targetWs === 'ws-control') {
      leftPanel.style.width = '335px';
      rightPanel.classList.remove('collapsed');
      applyRightVisibility(true);
      if (btnToggleRight) btnToggleRight.innerText = '▶';
      this.setDHPanelVisible(false);
      this.deselectPart();
      if (this.robot.tcpAxes) this.robot.tcpAxes.visible = true;
      this.viewport.attachGizmoTo(this.robot.tcpTarget);
      this.updateHUDStatus('Điều Khiển & Lập Trình: Kéo/Xoay mũi TCP, Jog Hệ Đế/Tool hoặc dạy điểm OLP', 'normal');
    } else if (targetWs === 'ws-settings') {
      leftPanel.style.width = '355px';
      applyRightVisibility(false);
      this.setDHPanelVisible(false);
      this.deselectPart();
      if (this.robot.tcpAxes) this.robot.tcpAxes.visible = false;
      this.viewport.detachGizmo();
      this.updateHUDStatus('Cài Đặt: Điều chỉnh lề an toàn, bán kính robot và thông số động cơ STM32', 'normal');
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
      await this.saveActiveToolMountOffset(false);
      const nameVal = document.getElementById('assembly-model-name')?.value?.trim() || this.stlManager.activeModelName;
      await this.stlManager.saveModelWithFolderLogic(nameVal, false);
    };
    const triggerChooseSaveFolder = async () => {
      const nameVal = document.getElementById('assembly-model-name')?.value?.trim() || this.stlManager.activeModelName;
      await this.stlManager.saveModelWithFolderLogic(nameVal, true);
    };
    const triggerSaveAs = async () => {
      const defaultName = (document.getElementById('assembly-model-name')?.value?.trim() || this.stlManager.activeModelName) + ' (Bản sao)';
      const newName = prompt('Nhập tên cho Model Cánh Tay mới (sau đó chọn thư mục để lưu file .robot.json):', defaultName);
      if (!newName || !newName.trim()) return;
      const cleanName = newName.trim();
      const ok = await this.stlManager.saveFullRobotModel(cleanName, true);
      if (ok) {
        this.stlManager.setModelExternalPath(this.stlManager.activeModelId, null);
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
    const triggerUnlistActiveModel = async () => {
      await this.stlManager.unlistModelFromDropdown(this.stlManager.activeModelId);
    };
    const triggerDeleteActiveModelFile = async () => {
      await this.stlManager.deleteModelFilePermanently(this.stlManager.activeModelId);
    };

    const btnHeaderUnlist = document.getElementById('btn-header-unlist-model');
    if (btnHeaderUnlist) btnHeaderUnlist.onclick = triggerUnlistActiveModel;
    const btnHeaderDelFile = document.getElementById('btn-header-delete-file');
    if (btnHeaderDelFile) btnHeaderDelFile.onclick = triggerDeleteActiveModelFile;

    const menuUnlist = document.getElementById('menu-unlist-model');
    if (menuUnlist) menuUnlist.onclick = triggerUnlistActiveModel;
    const menuDelFile = document.getElementById('menu-delete-model-file');
    if (menuDelFile) menuDelFile.onclick = triggerDeleteActiveModelFile;

    const btnClearAllParts = document.getElementById('btn-clear-all-parts');
    if (btnClearAllParts) btnClearAllParts.onclick = triggerClearAll3D;
    const btnRestoreDefParts = document.getElementById('btn-restore-default-parts');
    if (btnRestoreDefParts) btnRestoreDefParts.onclick = triggerRestoreDefaults;

    const btnQuickUndo = document.getElementById('btn-quick-undo');
    if (btnQuickUndo) btnQuickUndo.onclick = () => this.undo();
    const btnQuickRedo = document.getElementById('btn-quick-redo');
    if (btnQuickRedo) btnQuickRedo.onclick = () => this.redo();

    // Assembly sidebar buttons
    const btnAsmSave = document.getElementById('btn-assembly-save');
    if (btnAsmSave) btnAsmSave.onclick = triggerSaveCurrent;
    const btnAsmChooseFolder = document.getElementById('btn-assembly-choose-folder');
    if (btnAsmChooseFolder) btnAsmChooseFolder.onclick = triggerChooseSaveFolder;
    const btnAsmUnlist = document.getElementById('btn-assembly-unlist');
    if (btnAsmUnlist) btnAsmUnlist.onclick = triggerUnlistActiveModel;
    const btnAsmDelFile = document.getElementById('btn-assembly-delete-file');
    if (btnAsmDelFile) btnAsmDelFile.onclick = triggerDeleteActiveModelFile;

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
        if (this.viewport.cadMateMode) {
          this._closeCadMatePanel?.();
          return;
        }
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
        if (k === 'q') document.getElementById('btn-gizmo-universal')?.click();
        else if (k === 'w') document.getElementById('btn-gizmo-translate')?.click();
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
      workcellTransforms: wc,
      toolMountOffset: this.robot?.activeToolProfile?.mount_offset
        ? JSON.parse(JSON.stringify(this.robot.activeToolProfile.mount_offset))
        : null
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

    if (snap.toolMountOffset && this.robot?.activeToolProfile) {
      const mo = JSON.parse(JSON.stringify(snap.toolMountOffset));
      this.robot.activeToolProfile.mount_offset = mo;
      this.robot.updateMountedToolTransform?.(mo);
      ['dx', 'dy', 'dz', 'rx', 'ry', 'rz', 'scale'].forEach(k => {
        const el = document.getElementById(`tool-mo-${k}`);
        if (el && mo[k] !== undefined) el.value = mo[k];
      });
    }

    if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex >= 0) {
      this.populateInspectorForPart(this.selectedPartIndex);
    } else if (this.selectedTargetType === 'mounted_tool') {
      this.populateInspectorForMountedTool();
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
    }).catch(() => { });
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
    } else if (selection.type === 'mounted_tool') {
      this.selectMountedTool();
    } else if (selection.type === 'workcell') {
      this.selectWorkcellObject(selection.index);
    }
  }

  selectMountedTool() {
    if (!this.robot?.mountedToolGroup || !this.robot.mountedToolGroup.visible) return;
    this.selectedTargetType = 'mounted_tool';
    this.selectedPartIndex = 7;
    this.robot.selectPart(-1);
    this.viewport.attachGizmoTo(this.robot.mountedToolGroup);

    this.populateInspectorForMountedTool();
    const moDetails = document.getElementById('tool-mount-details');
    if (moDetails) moDetails.open = true;
    const lockEl = document.getElementById('insp-gizmo-axis-lock') || document.getElementById('tool-gizmo-axis-lock');
    if (lockEl) this.viewport?.setGizmoAxisConstraint?.(lockEl.value || 'free');
    this.toast(`🔧 Đã chọn Tool "${this.robot?.activeToolProfile?.name || 'Tool'}" — kéo mũi tên / vòng xoay để dời vị trí trên mặt bích J6!`, 'info', 2500);
  }

  populateInspectorForMountedTool() {
    const box = document.getElementById('part-inspector-box');
    if (!box) return;
    box.style.display = 'block';

    const tool = this.robot?.activeToolProfile || {};
    const mo = this.robot?._readMountedToolOffsetFromGroup?.() || tool.mount_offset || { dx: 0, dy: 0, dz: 0, rx: 0, ry: 0, rz: 0, scale: 1 };

    document.getElementById('insp-part-badge').innerText = '🔧 TOOL TRÊN MẶT BÍCH J6';
    document.getElementById('insp-part-title').innerText = tool.name || 'Tay gắp / Tool';
    document.getElementById('insp-stl-filename').innerText = tool.body_stl ? `✅ ${tool.body_stl}` : '▫ Mô hình Tool 3D';
    document.getElementById('insp-stl-filename').style.color = 'var(--success)';
    const boundsLabel = document.getElementById('insp-stl-bounds');
    if (boundsLabel) boundsLabel.innerText = 'Hệ tọa độ tương đối theo Mặt Bích J6';

    const setDisp = (id, v) => { const el = document.getElementById(id); if (el) el.style.display = v; };
    setDisp('insp-frame-switch-wrap', 'none');
    setDisp('insp-alt-frame-readout', 'none');
    setDisp('insp-default-size-section', 'none');
    setDisp('insp-cad-options-row', 'none');
    setDisp('insp-pivot-section', 'none');
    setDisp('insp-rot-axis-row', 'none');
    setDisp('insp-assembly-constraints', 'block');
    setDisp('btn-insp-snap-dh', 'none');

    const posLabel = document.getElementById('insp-pos-label');
    if (posLabel) posLabel.innerText = 'Vị trí Tool trên Mặt Bích J6 (mm / °)';

    document.getElementById('insp-pos-x').value = mo.dx ?? 0;
    document.getElementById('insp-pos-y').value = mo.dy ?? 0;
    document.getElementById('insp-pos-z').value = mo.dz ?? 0;
    document.getElementById('insp-rot-x').value = mo.rx ?? 0;
    document.getElementById('insp-rot-y').value = mo.ry ?? 0;
    document.getElementById('insp-rot-z').value = mo.rz ?? 0;
    const sc = Math.round((mo.scale ?? 1.0) * 100) / 100;
    const sxEl = document.getElementById('insp-scale-x');
    const syEl = document.getElementById('insp-scale-y');
    const szEl = document.getElementById('insp-scale-z');
    if (sxEl) sxEl.value = sc;
    if (syEl) syEl.value = sc;
    if (szEl) szEl.value = sc;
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
    const lockEl = document.getElementById('insp-gizmo-axis-lock');
    if (lockEl) this.viewport?.setGizmoAxisConstraint?.(lockEl.value || 'free');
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
    const asmWrap = document.getElementById('insp-assembly-constraints');
    if (asmWrap) asmWrap.style.display = 'none';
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
    const asmWrap = document.getElementById('insp-assembly-constraints');
    if (asmWrap) asmWrap.style.display = 'block';
    const btnSnapDhEl = document.getElementById('btn-insp-snap-dh');
    if (btnSnapDhEl) btnSnapDhEl.style.display = '';
    const rotRowEl = document.getElementById('insp-rot-axis-row');
    if (rotRowEl) rotRowEl.style.display = 'flex';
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
      } else if (this.selectedTargetType === 'mounted_tool') {
        const mo = { dx: px, dy: py, dz: pz, rx, ry, rz, scale: sx };
        if (this.robot?.activeToolProfile) {
          this.robot.activeToolProfile.mount_offset = mo;
        }
        this.robot?.updateMountedToolTransform?.(mo);
        ['dx', 'dy', 'dz', 'rx', 'ry', 'rz', 'scale'].forEach(k => {
          const el = document.getElementById(`tool-mo-${k}`);
          if (el) el.value = mo[k];
        });
      } else if (this.selectedTargetType === 'workcell' && this.selectedPartIndex >= 0) {
        const obj = this.stlManager.workcellObjects[this.selectedPartIndex];
        if (obj && obj.mesh) {
          const r = (d) => THREE.MathUtils.degToRad(d);
          obj.mesh.position.set(px, pz, -py);
          obj.mesh.rotation.set(r(rx), r(rz), r(-ry));
          // Robotics [Sx, Sy, Sz] -> Three.js [X, Y_up, Z] = [sx, sz, sy]
          obj.mesh.scale.set(sx, sz, sy);
          if (obj.is_workpiece) {
            obj.homePos = obj.mesh.position.clone();
            obj.homeQuat = obj.mesh.quaternion.clone();
          }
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
        el.addEventListener('change', () => {
          applyInspectorInputsLive();
          if (this.selectedTargetType === 'workcell' && this.selectedPartIndex >= 0) {
            this.stlManager?.saveWorkcellToServer?.();
          }
        });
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

    const inspLock = document.getElementById('insp-gizmo-axis-lock');
    if (inspLock) {
      inspLock.addEventListener('change', (e) => {
        this.viewport?.setGizmoAxisConstraint?.(e.target.value);
      });
    }
    const btnMateConc = document.getElementById('btn-insp-mate-concentric');
    if (btnMateConc) {
      btnMateConc.onclick = () => {
        if (this.selectedTargetType === 'mounted_tool') {
          this.pushUndoState();
          const mo = this.robot?.constrainToolConcentricFlange?.();
          this.populateInspectorForMountedTool();
          if (mo) ['dx', 'dy', 'dz', 'rx', 'ry', 'rz', 'scale'].forEach(k => {
            const el = document.getElementById(`tool-mo-${k}`);
            if (el) el.value = mo[k];
          });
          this.toast?.('🎯 Đã đưa gốc Tool về đồng tâm mặt bích J6', 'success', 1800);
          return;
        }
        if (this.selectedTargetType !== 'robot_link' || this.selectedPartIndex < 0) return;
        this.pushUndoState();
        this.robot.constrainPartConcentricToJoint(this.selectedPartIndex);
        this.populateInspectorForPart(this.selectedPartIndex);
        this.toast?.(`🎯 Đã căn đồng tâm Part ${this.selectedPartIndex} theo trục khớp J${this.selectedPartIndex}`, 'success', 1800);
      };
    }
    const btnMateParent = document.getElementById('btn-insp-mate-parent');
    if (btnMateParent) {
      btnMateParent.onclick = () => {
        if (this.selectedTargetType === 'mounted_tool') {
          this.pushUndoState();
          const mo = this.robot?.constrainToolFlushToFlange?.('z', 1);
          this.populateInspectorForMountedTool();
          if (mo) ['dx', 'dy', 'dz', 'rx', 'ry', 'rz', 'scale'].forEach(k => {
            const el = document.getElementById(`tool-mo-${k}`);
            if (el) el.value = mo[k];
          });
          this.toast?.('📐 Đã áp sát Tool khít mặt bích J6', 'success', 1800);
          return;
        }
        if (this.selectedTargetType !== 'robot_link' || this.selectedPartIndex < 0) return;
        this.pushUndoState();
        this.robot.constrainPartMateToParent(this.selectedPartIndex);
        this.populateInspectorForPart(this.selectedPartIndex);
        this.toast?.(
          this.selectedPartIndex === 0
            ? '🧲 Đã áp đáy Part 0 (Đế) sát mặt sàn Z = 0'
            : `🧲 Đã nối tiếp mặt Part ${this.selectedPartIndex} sát Part ${this.selectedPartIndex - 1}`,
          'success', 1800
        );
      };
    }
    ['x', 'y', 'z'].forEach(ax => {
      const btnRot = document.getElementById(`btn-insp-rot90-${ax}`);
      if (btnRot) {
        btnRot.onclick = () => {
          if (this.selectedTargetType === 'mounted_tool') {
            this.pushUndoState();
            const mo = this.robot?.rotateToolStep90?.(ax, 1);
            this.populateInspectorForMountedTool();
            if (mo) ['dx', 'dy', 'dz', 'rx', 'ry', 'rz', 'scale'].forEach(k => {
              const el = document.getElementById(`tool-mo-${k}`);
              if (el) el.value = mo[k];
            });
            return;
          }
          if (this.selectedTargetType !== 'robot_link' || this.selectedPartIndex < 0) return;
          this.pushUndoState();
          this.robot.rotatePartStep90(this.selectedPartIndex, ax, 1);
          this.populateInspectorForPart(this.selectedPartIndex);
        };
      }
    });

    document.getElementById('btn-insp-save-part').onclick = async () => {
      applyInspectorInputsLive();
      if (this.selectedTargetType === 'mounted_tool') {
        document.getElementById('btn-save-tool-mount')?.click();
        return;
      }
      await this.saveOffsetsToServer(true);
    };
  }

  async saveActiveToolMountOffset(showNotice = false, { syncTcpFromTip = false } = {}) {
    const tool = this.robot?.activeToolProfile;
    if (!tool || tool.id === 'none') return;
    const mo = this.robot?._readMountedToolOffsetFromGroup?.() || tool.mount_offset;
    if (!mo) return;
    tool.mount_offset = mo;
    const syncedTcp = syncTcpFromTip ? this.robot?.syncTcpToMountedToolTip?.() : null;
    if (syncedTcp) {
      tool.tcp_offset = syncedTcp;
      this.syncTCPInputsFromModel?.();
      this.syncFromJoints?.(this.robot.joints);
      this.trajectoryManager?.renderTrajectoryPreview3D?.();
    }
    const curTcp = this.robot?.tcpOffset ? JSON.parse(JSON.stringify(this.robot.tcpOffset)) : (tool.tcp_offset || null);
    if (curTcp) tool.tcp_offset = curTcp;
    const libItem = Array.isArray(this.toolLibrary) ? this.toolLibrary.find(t => t.id === tool.id) : null;
    if (libItem) {
      libItem.mount_offset = JSON.parse(JSON.stringify(mo));
      if (curTcp) libItem.tcp_offset = JSON.parse(JSON.stringify(curTcp));
    }
    try {
      const res = await fetch('/api/tools/update_mount', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ tool_id: tool.id, mount_offset: mo, tcp_offset: curTcp })
      });
      const data = await res.json();
      if (showNotice && data?.success) {
        this.toast(`💾 Đã lưu vị trí gắn Tool "${tool.name}"!`, 'success', 2400);
      }
    } catch (e) {
      if (showNotice) this.toast('Lỗi lưu vị trí Tool: ' + e.message, 'error');
    }
  }

  async saveOffsetsToServer(showNotice = true) {
    try {
      await this.saveActiveToolMountOffset(false);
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
        } else if (msg.type === 'stream_progress') {
          this.trajectoryManager?.handleStreamProgress?.(msg);
        } else if (msg.type === 'stream_done') {
          this.trajectoryManager?.handleStreamDone?.(msg);
        } else if (msg.type === 'hw_live_pose') {
          this.handleHardwareLivePose(msg);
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
    const summaryText = `Reach ≈ ${reach}mm · Cao max ≈ ${maxH}mm`;
    el.textContent = summaryText;
    const sidebarReach = document.getElementById('dh-sidebar-reach');
    if (sidebarReach) sidebarReach.textContent = summaryText;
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
    const btnToggleDh = document.getElementById('btn-toggle-dh-panel');
    const dhPanel = document.getElementById('dh-floating-panel');
    const btnCloseDh = document.getElementById('btn-close-dh-panel');
    const btnMinDh = document.getElementById('btn-min-dh-panel');
    const dhBody = document.getElementById('dh-floating-body');
    const btnSubTable = document.getElementById('btn-dhsub-table');
    const btnSubTcp = document.getElementById('btn-dhsub-tcp');
    const paneTable = document.getElementById('dh-subpane-table');
    const paneTcp = document.getElementById('dh-subpane-tcp');

    if (btnToggleDh && dhPanel) {
      btnToggleDh.onclick = () => {
        const isHidden = dhPanel.style.display === 'none';
        this.setDHPanelVisible(isHidden);
      };
    }
    if (btnCloseDh) {
      btnCloseDh.onclick = () => this.setDHPanelVisible(false);
    }
    if (btnMinDh && dhBody) {
      btnMinDh.onclick = () => {
        const hidden = dhBody.style.display === 'none';
        dhBody.style.display = hidden ? 'block' : 'none';
        btnMinDh.textContent = hidden ? '−' : '+';
      };
    }
    if (btnSubTable && btnSubTcp && paneTable && paneTcp) {
      btnSubTable.onclick = () => {
        btnSubTable.classList.add('active');
        btnSubTcp.classList.remove('active');
        paneTable.style.display = 'block';
        paneTcp.style.display = 'none';
      };
      btnSubTcp.onclick = () => {
        btnSubTcp.classList.add('active');
        btnSubTable.classList.remove('active');
        paneTcp.style.display = 'block';
        paneTable.style.display = 'none';
      };
    }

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
        this.updateHUDStatus('✅ Đã cập nhật Bảng DH theo Gốc Riêng của từng Part!', 'normal');
      };
    }

    const btnSaveDh = document.getElementById('btn-save-dh');
    if (btnSaveDh) {
      btnSaveDh.onclick = async () => {
        await this.applyDHFromTableUI(true);
        this.toast?.('💾 Đã lưu Bảng DH vào Model!', 'success', 2400);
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
        if (!this._touchedFkAxes) this._touchedFkAxes = new Set();
        this._touchedFkAxes.add(i);
        const chkSyncHw = document.getElementById('chk-sync-hw-jog');
        if (window.serialUI && chkSyncHw && chkSyncHw.checked) {
          // Send ONLY joint J(i+1) via `G0 Jk=...` so untouched joints never move or hit limit switches!
          window.serialUI.sendSingleJointJog(i, cleanVal, throttled);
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

    document.getElementById('btn-home-robot').onclick = async () => {
      const homeTarget = (Array.isArray(this.robot?.homeBackoffOffsets) && this.robot.homeBackoffOffsets.length >= 6)
        ? [...this.robot.homeBackoffOffsets]
        : [0, 0, 0, 0, 0, 0];
      const colCheck = await this.checkCurrentAndHomeCollisions(homeTarget);
      if (colCheck?.home?.colliding) {
        const msg = (colCheck.home.colliding_obstacles || []).join(', ');
        const proceed = confirm(
          `⚠️ CẢNH BÁO VA CHẠM KHI VỀ HOME [0°,0°,0°,0°,0°,0°]:\n` +
          `${msg} (khoảng hở ${colCheck.home.min_clearance_mm} mm).\n\n` +
          `Gợi ý: Đặt góc "Bù Home (°)" trong Tab 3 cho J2/J3/J5 để tay gắp tránh va chạm khi Home.\n` +
          `Bạn vẫn muốn đưa robot về [0..0] chứ?`
        );
        if (!proceed) return;
      }
      const chkSyncHw = document.getElementById('chk-sync-hw-jog');
      if (window.serialUI && window.serialUI.isConnected && chkSyncHw && chkSyncHw.checked) {
        if (window.serialUI.estopActive) {
          this.toast?.('⛔ E-STOP đang bật — bấm Tắt E-STOP (M999) trước khi về Home.', 'error', 4000);
          return;
        }
        this.pushUndoState();
        window.serialUI.homeRobot();
      } else {
        this.pushUndoState();
        this.setJointsFromExternal(homeTarget);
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
      const activeTool = this.robot?.activeToolProfile;
      if (activeTool) {
        activeTool.tcp_offset = JSON.parse(JSON.stringify(offset));
        const libItem = Array.isArray(this.toolLibrary) ? this.toolLibrary.find(t => t.id === activeTool.id) : null;
        if (libItem) libItem.tcp_offset = JSON.parse(JSON.stringify(offset));
        try {
          await fetch('/api/tools/update_mount', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({
              tool_id: activeTool.id,
              mount_offset: activeTool.mount_offset || { dx: 0, dy: 0, dz: 0, rx: 0, ry: 0, rz: 0, scale: 1 },
              tcp_offset: offset
            })
          });
        } catch (_) { }
      }
      this.trajectoryManager?.renderTrajectoryPreview3D?.();
      this.toast?.('✅ Đã lưu cấu hình TCP Offset!', 'success', 2200);
    };
  }

  setupViewportTools() {
    const btnUniv = document.getElementById('btn-gizmo-universal');
    const btnTrans = document.getElementById('btn-gizmo-translate');
    const btnRot = document.getElementById('btn-gizmo-rotate');
    const btnScale = document.getElementById('btn-gizmo-scale');
    const btnHide = document.getElementById('btn-gizmo-hide');
    const setActiveBtn = (activeBtn) => {
      [btnUniv, btnTrans, btnRot, btnScale, btnHide].forEach(b => b && b.classList.toggle('active', b === activeBtn));
    };

    if (btnUniv) {
      btnUniv.onclick = () => {
        this.viewport.setGizmoMode('universal');
        setActiveBtn(btnUniv);
      };
    }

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
        if (nextState && this.viewport.cadMateMode) {
          this._closeCadMatePanel?.();
        }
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

    // 3D CAD Assembly Mate Tool (Face Mate, Flush, Concentric Axis, Point)
    const btnCadMate = document.getElementById('btn-cad-mate-tool');
    const cadMatePanel = document.getElementById('cad-mate-panel');
    const cadMateHover = document.getElementById('cad-mate-hover-info');
    const cadMatePick1Lbl = document.getElementById('cad-mate-pick1-lbl');
    const cadMatePick2Lbl = document.getElementById('cad-mate-pick2-lbl');
    const cadMateStatus = document.getElementById('cad-mate-status-msg');
    const cadMateOffset = document.getElementById('cad-mate-offset');
    const btnCadMateFlip = document.getElementById('btn-cad-mate-flip');
    const btnCadMateReset = document.getElementById('btn-cad-mate-reset-picks');
    const btnCadMateClose = document.getElementById('btn-cad-mate-close');

    let cadMateType = 'mate';
    let cadMatePick1 = null;
    let lastCadMateOp = null;

    const resetCadMatePicks = () => {
      cadMatePick1 = null;
      this.viewport.setCadMatePendingHighlight(null);
      if (cadMatePick1Lbl) cadMatePick1Lbl.innerHTML = '1️⃣ Chi tiết di chuyển: <i>Chưa chọn (click trên 3D)</i>';
      if (cadMatePick2Lbl) cadMatePick2Lbl.innerHTML = '2️⃣ Chi tiết làm chuẩn: <i>Chờ chọn bước 1...</i>';
    };

    const closeCadMatePanel = () => {
      this.viewport.setCadMateMode(false);
      btnCadMate?.classList.remove('active');
      if (cadMatePanel) cadMatePanel.style.display = 'none';
      resetCadMatePicks();
    };
    this._closeCadMatePanel = closeCadMatePanel;

    const describeCadEnt = (ent) => {
      if (!ent) return '';
      const tgt = this.robot.resolveCadTargetFromObject(ent.object);
      const tName = tgt ? tgt.name : 'Đối tượng';
      const kName = ent.kind === 'axis' ? 'Trục/Lỗ' : (ent.kind === 'point' ? 'Điểm' : 'Mặt phẳng');
      return `${tName} · ${kName}`;
    };

    const syncAfterCadMate = (res) => {
      if (!res?.ok) return;
      if (res.target?.type === 'mounted_tool' && res.mountOffset) {
        const mo = res.mountOffset;
        ['dx', 'dy', 'dz', 'rx', 'ry', 'rz', 'scale'].forEach(k => {
          const el = document.getElementById(`tool-mo-${k}`);
          if (el && mo[k] !== undefined) el.value = mo[k];
        });
        const syncedTcp = this.robot?.syncTcpToMountedToolTip?.();
        if (syncedTcp && this.robot?.activeToolProfile) {
          this.robot.activeToolProfile.tcp_offset = syncedTcp;
          this.syncTCPInputsFromModel?.();
          this.syncFromJoints?.(this.robot.joints);
        }
        this.trajectoryManager?.renderTrajectoryPreview3D?.();
      } else if (res.target?.type === 'robot_link') {
        if (this.selectedTargetType === 'robot_link' && this.selectedPartIndex === res.target.index) {
          this.populateInspectorForPart(res.target.index);
        }
      }
    };

    document.querySelectorAll('#cad-mate-type-row .measure-mode-btn').forEach(btn => {
      btn.onclick = () => {
        cadMateType = btn.getAttribute('data-mate') || 'mate';
        document.querySelectorAll('#cad-mate-type-row .measure-mode-btn').forEach(b => b.classList.toggle('active', b === btn));
        this.viewport.setCadMateMode(this.viewport.cadMateMode, cadMateType);
        resetCadMatePicks();
      };
    });

    if (btnCadMate && cadMatePanel) {
      btnCadMate.onclick = () => {
        const nextState = !this.viewport.cadMateMode;
        if (nextState) {
          closeMeasurePanel();
          this.viewport.setCadMateMode(true, cadMateType);
          cadMatePanel.style.display = 'block';
          resetCadMatePicks();
        } else {
          closeCadMatePanel();
        }
        btnCadMate.classList.toggle('active', nextState);
      };
    }
    if (btnCadMateClose) btnCadMateClose.onclick = closeCadMatePanel;
    if (btnCadMateReset) btnCadMateReset.onclick = resetCadMatePicks;

    this.viewport.onCadMateHover = (ent) => {
      if (!cadMateHover) return;
      cadMateHover.textContent = ent ? `🔍 ${describeCadEnt(ent)}` : 'Rê chuột lên mặt phẳng hoặc lỗ/trục trên 3D...';
    };

    this.viewport.onCadMatePick = (ent) => {
      if (!ent) return;
      if (!cadMatePick1) {
        const t1 = this.robot.resolveCadTargetFromObject(ent.object);
        if (!t1) {
          this.toast?.('⚠️ Chi tiết 1 phải là Tay gắp hoặc Part của Robot!', 'warning', 2000);
          return;
        }
        cadMatePick1 = ent;
        this.viewport.setCadMatePendingHighlight(ent);
        if (cadMatePick1Lbl) cadMatePick1Lbl.innerHTML = `1️⃣ Di chuyển: <b style="color:#4ade80;">${describeCadEnt(ent)}</b>`;
        if (cadMatePick2Lbl) cadMatePick2Lbl.innerHTML = '2️⃣ Chi tiết làm chuẩn: <b style="color:#38bdf8;">Hãy click chọn mặt/trục chuẩn...</b>';
        return;
      }

      const pick1 = cadMatePick1;
      const pick2 = ent;
      const offsetMm = parseFloat(cadMateOffset?.value || '0') || 0;
      this.pushUndoState();
      const res = this.robot.applyCadMate(pick1, pick2, cadMateType, { flip: false, offsetMm });
      if (!res.ok) {
        this.toast?.(`⚠️ ${res.error}`, 'warning', 2400);
        resetCadMatePicks();
        return;
      }

      lastCadMateOp = { pick1, pick2, mateType: cadMateType, flip: false, offsetMm };
      syncAfterCadMate(res);
      if (cadMatePick2Lbl) cadMatePick2Lbl.innerHTML = `2️⃣ Làm chuẩn: <b style="color:#38bdf8;">${describeCadEnt(pick2)}</b>`;
      if (cadMateStatus) {
        cadMateStatus.innerHTML = `✅ Đã lắp <b>${res.target.name}</b>! Có thể bấm <b>🔄 Đảo chiều</b>, <b>Ctrl+Z</b>, hoặc chọn cặp tiếp theo.`;
      }
      this.toast?.(`🔗 Đã lắp ráp CAD: ${res.target.name}`, 'success', 2000);
      cadMatePick1 = null;
      this.viewport.setCadMatePendingHighlight(null);
    };

    if (btnCadMateFlip) {
      btnCadMateFlip.onclick = () => {
        if (!lastCadMateOp) {
          this.toast?.('Chưa có thao tác lắp gần nhất để đảo chiều.', 'info', 1600);
          return;
        }
        // Undo previous mate then re-apply with flip toggled
        this.undo();
        lastCadMateOp.flip = !lastCadMateOp.flip;
        lastCadMateOp.offsetMm = parseFloat(cadMateOffset?.value || '0') || 0;
        this.pushUndoState();
        const res = this.robot.applyCadMate(lastCadMateOp.pick1, lastCadMateOp.pick2, lastCadMateOp.mateType, {
          flip: lastCadMateOp.flip,
          offsetMm: lastCadMateOp.offsetMm
        });
        syncAfterCadMate(res);
        this.toast?.('🔄 Đã đảo chiều ràng buộc!', 'info', 1600);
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

    if (this.selectedTargetType === 'mounted_tool' && this.robot?.mountedToolGroup) {
      const grp = this.robot.mountedToolGroup;
      const deg = (r) => Math.round(THREE.MathUtils.radToDeg(r) * 10) / 10;
      const rnd = (v) => Math.round(v * 10) / 10;
      const r2 = (v) => Math.round(v * 100) / 100;
      const mo = {
        dx: rnd(grp.position.x),
        dy: rnd(-grp.position.z),
        dz: rnd(grp.position.y),
        rx: deg(grp.rotation.x),
        ry: deg(-grp.rotation.z),
        rz: deg(grp.rotation.y),
        scale: r2(Math.max(0.1, grp.scale.x || 1.0))
      };
      if (this.robot.activeToolProfile) {
        this.robot.activeToolProfile.mount_offset = mo;
      }
      ['dx', 'dy', 'dz', 'rx', 'ry', 'rz', 'scale'].forEach(k => {
        const el = document.getElementById(`tool-mo-${k}`);
        if (el) el.value = mo[k];
      });
      const setInsp = (id, v) => { const el = document.getElementById(id); if (el) el.value = v; };
      setInsp('insp-pos-x', mo.dx);
      setInsp('insp-pos-y', mo.dy);
      setInsp('insp-pos-z', mo.dz);
      setInsp('insp-rot-x', mo.rx);
      setInsp('insp-rot-y', mo.ry);
      setInsp('insp-rot-z', mo.rz);
      setInsp('insp-scale-x', mo.scale);
      setInsp('insp-scale-y', mo.scale);
      setInsp('insp-scale-z', mo.scale);
      const syncedTcp = this.robot?.syncTcpToMountedToolTip?.();
      if (syncedTcp && this.robot?.activeToolProfile) {
        this.robot.activeToolProfile.tcp_offset = syncedTcp;
        this.syncTCPInputsFromModel?.();
        this.syncFromJoints?.(this.robot.joints);
      }
      this.trajectoryManager?.renderTrajectoryPreview3D?.();
      return;
    }

    if (this.selectedTargetType === 'tool_ghost') {
      const gp = this.robot?.getToolTargetGhostTCPWorldPose?.();
      if (gp) {
        const setWp = (id, v) => { const el = document.getElementById(id); if (el) el.value = v; };
        setWp('wp-ghost-x', gp.x);
        setWp('wp-ghost-y', gp.y);
        setWp('wp-ghost-z', gp.z);
        setWp('wp-ghost-r', gp.roll);
        setWp('wp-ghost-p', gp.pitch);
        setWp('wp-ghost-yaw', gp.yaw);
      }
      return;
    }

    // If a Workcell Object is selected and dragged with the 3D Gizmo, update its inputs live!
    if (this.selectedTargetType === 'workcell' && this.selectedPartIndex >= 0) {
      const obj = this.stlManager.workcellObjects[this.selectedPartIndex];
      if (obj && obj.mesh) {
        if (obj.is_workpiece) {
          obj.homePos = obj.mesh.position.clone();
          obj.homeQuat = obj.mesh.quaternion.clone();
        }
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
      this._touchedFkAxes = null; // Multi-axis IK move
      this.syncFromJoints(result.joint_angles);
      if (this.isLiveModeActive() && document.getElementById('chk-sync-hw-jog')?.checked) {
        this.serialUI?.sendJointJog?.(result.joint_angles, true);
      }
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

  handleFKResult(result) { }

  async setupToolLibraryAndControls() {
    this.toolLibrary = [];
    try {
      const res = await fetch('/api/tools');
      const data = await res.json();
      if (data?.success && Array.isArray(data.tools)) {
        this.toolLibrary = data.tools;
      }
    } catch (_) {
      this.toolLibrary = [];
    }

    const sel = document.getElementById('tool-library-select');
    if (sel && this.toolLibrary.length > 0) {
      sel.innerHTML = '';
      this.toolLibrary.forEach(t => {
        const opt = document.createElement('option');
        opt.value = t.id;
        opt.textContent = `${t.icon || '🔧'} ${t.name}`;
        sel.appendChild(opt);
      });
      sel.onchange = async () => {
        await this.applyActiveToolFromProfile(sel.value, true);
      };
    }

    const btnScan = document.getElementById('btn-check-home-tool-col');
    if (btnScan) {
      btnScan.onclick = async () => {
        const res = await this.checkCurrentAndHomeCollisions();
        if (!res?.current?.colliding && !res?.home?.colliding) {
          this.toast(`✅ Toàn thân, Tool & Sàn đều an toàn (Hở min hiện tại: ${res?.current?.min_clearance_mm ?? '--'} mm, Home: ${res?.home?.min_clearance_mm ?? '--'} mm)`, 'success', 3400);
        } else {
          this.toast('⛔ Phát hiện va chạm thân máy / Tool / Sàn (đã tô đỏ trên 3D)!', 'error', 4000);
        }
      };
    }

    const defaultId = this.robot?.activeToolProfile?.id || 'gripper_s3003_mgn7c';
    this.setupToolMountOffsetControls();
    if (this.toolLibrary.length > 0) {
      await this.applyActiveToolFromProfile(defaultId, false);
    }
  }

  setupToolMountOffsetControls() {
    const readMountFromInputs = () => ({
      dx: parseFloat(document.getElementById('tool-mo-dx')?.value ?? 0) || 0,
      dy: parseFloat(document.getElementById('tool-mo-dy')?.value ?? 0) || 0,
      dz: parseFloat(document.getElementById('tool-mo-dz')?.value ?? 0) || 0,
      rx: parseFloat(document.getElementById('tool-mo-rx')?.value ?? 0) || 0,
      ry: parseFloat(document.getElementById('tool-mo-ry')?.value ?? 0) || 0,
      rz: parseFloat(document.getElementById('tool-mo-rz')?.value ?? 0) || 0,
      scale: Math.max(0.1, parseFloat(document.getElementById('tool-mo-scale')?.value ?? 1.0) || 1.0),
    });

    ['dx', 'dy', 'dz', 'rx', 'ry', 'rz', 'scale'].forEach(k => {
      const el = document.getElementById(`tool-mo-${k}`);
      if (el) {
        el.addEventListener('focus', () => this.pushUndoState());
        el.addEventListener('input', () => {
          const mo = readMountFromInputs();
          if (this.robot?.activeToolProfile) {
            this.robot.activeToolProfile.mount_offset = mo;
          }
          this.robot?.updateMountedToolTransform?.(mo);
        });
      }
    });

    const syncToolMountInputs = (mo) => {
      if (!mo) return;
      ['dx', 'dy', 'dz', 'rx', 'ry', 'rz', 'scale'].forEach(k => {
        const el = document.getElementById(`tool-mo-${k}`);
        if (el && mo[k] !== undefined) el.value = mo[k];
      });
    };

    const toolLock = document.getElementById('tool-gizmo-axis-lock');
    if (toolLock) {
      toolLock.addEventListener('change', (e) => {
        if (this.selectedTargetType !== 'mounted_tool') this.selectMountedTool();
        this.viewport?.setGizmoAxisConstraint?.(e.target.value);
      });
    }

    const btnToolConc = document.getElementById('btn-tool-mate-concentric');
    if (btnToolConc) {
      btnToolConc.onclick = () => {
        this.pushUndoState();
        const mo = this.robot?.constrainToolConcentricFlange?.();
        syncToolMountInputs(mo);
        this.toast?.('🎯 Đã đưa gốc Tool về đồng tâm mặt bích J6 (0, 0, 0)', 'success', 1800);
      };
    }

    const btnToolFlush = document.getElementById('btn-tool-mate-flush');
    if (btnToolFlush) {
      btnToolFlush.onclick = () => {
        this.pushUndoState();
        const srcAxis = (document.getElementById('tool-align-src-axis')?.value || 'z').replace(/^[+-]/, '');
        const mo = this.robot?.constrainToolFlushToFlange?.(srcAxis, 1);
        syncToolMountInputs(mo);
        this.toast?.('📐 Đã áp sát mặt đáy Tool khít mặt bích J6', 'success', 1800);
      };
    }

    const btnToolAlign = document.getElementById('btn-tool-align-axis');
    if (btnToolAlign) {
      btnToolAlign.onclick = () => {
        this.pushUndoState();
        const srcAxis = document.getElementById('tool-align-src-axis')?.value || 'z';
        const tgtJoint = parseInt(document.getElementById('tool-align-target-joint')?.value ?? '6', 10);
        const tgtAxis = document.getElementById('tool-align-target-axis')?.value || 'z';
        const mo = this.robot?.alignToolAxisToJoint?.(tgtJoint, srcAxis, tgtAxis);
        syncToolMountInputs(mo);
        this.toast?.(`🧲 Đã căn trục Tool (${srcAxis.toUpperCase()}) thẳng hàng theo Khớp J${tgtJoint} (${tgtAxis.toUpperCase()})`, 'success', 2000);
      };
    }

    ['x', 'y', 'z'].forEach(ax => {
      const btnRot = document.getElementById(`btn-tool-rot90-${ax}`);
      if (btnRot) {
        btnRot.onclick = () => {
          this.pushUndoState();
          const mo = this.robot?.rotateToolStep90?.(ax, 1);
          syncToolMountInputs(mo);
        };
      }
    });

    const btnSave = document.getElementById('btn-save-tool-mount');
    if (btnSave) {
      btnSave.onclick = async () => {
        const tool = this.robot?.activeToolProfile;
        if (!tool) return;
        const mo = readMountFromInputs();
        tool.mount_offset = mo;
        this.robot?.updateMountedToolTransform?.(mo);
        await this.saveActiveToolMountOffset(true, { syncTcpFromTip: true });
      };
    }
  }

  async applyActiveToolFromProfile(toolId, persistToServer = false, { preserveTcp = false } = {}) {
    if (!Array.isArray(this.toolLibrary) || this.toolLibrary.length === 0) return;
    const tool = this.toolLibrary.find(t => t.id === toolId) || this.toolLibrary[0];
    if (!tool) return;

    const sel = document.getElementById('tool-library-select');
    if (sel) sel.value = tool.id;

    const titleEl = document.getElementById('tool-card-title');
    if (titleEl) titleEl.textContent = `▼ ${tool.icon || '🔧'} ${tool.name}`;
    const descEl = document.getElementById('tool-profile-desc');
    if (descEl) descEl.textContent = tool.description || '';

    const badge = document.getElementById('gripper-mm-badge');
    const servoPane = document.getElementById('tool-panel-servo-mm');
    const ioPane = document.getElementById('tool-panel-io');
    const passivePane = document.getElementById('tool-panel-passive');
    const cType = tool.control_type || 'none';

    if (servoPane) servoPane.style.display = (cType === 'servo_mm') ? 'block' : 'none';
    if (ioPane) ioPane.style.display = (cType === 'digital_io' || cType === 'spindle_io') ? 'block' : 'none';
    if (passivePane) passivePane.style.display = (cType === 'passive' || cType === 'none') ? 'block' : 'none';
    if (badge) {
      badge.style.display = (cType === 'servo_mm') ? 'inline' : 'none';
    }

    if (cType === 'digital_io' || cType === 'spindle_io') {
      const btnOn = document.getElementById('btn-tool-io-on');
      const btnOff = document.getElementById('btn-tool-io-off');
      const onLbl = tool.actions?.on_label || '⚡ Bật Tool';
      const offLbl = tool.actions?.off_label || '⏹ Tắt Tool';
      const pin = tool.pin ?? 1;
      if (btnOn) {
        btnOn.textContent = onLbl;
        btnOn.onclick = () => this.serialUI?.sendToolIO?.(pin, 1, onLbl);
      }
      if (btnOff) {
        btnOff.textContent = offLbl;
        btnOff.onclick = () => this.serialUI?.sendToolIO?.(pin, 0, offLbl);
      }
    }

    // Dynamically adapt OLP Waypoint action buttons to match the active tool's profile!
    const btnOlpOpen = document.getElementById('btn-add-gripper-open');
    const btnOlpClose = document.getElementById('btn-add-gripper-close');
    const btnOlpCustom = document.getElementById('btn-add-gripper-custom');
    const tm = this.trajectoryManager;
    if (tm && btnOlpOpen && btnOlpClose && btnOlpCustom) {
      if (cType === 'servo_mm') {
        btnOlpOpen.style.display = '';
        btnOlpClose.style.display = '';
        btnOlpCustom.style.display = '';
        btnOlpOpen.textContent = '🔓 Mở kẹp';
        btnOlpClose.textContent = '🔒 Đóng kẹp';
        btnOlpOpen.onclick = () => tm.addGripperWaypoint('OPEN');
        btnOlpClose.onclick = () => tm.addGripperWaypoint('CLOSE');
        btnOlpCustom.onclick = () => tm.addGripperWaypoint('CUSTOM', -1, this.currentGripperMm ?? 30);
      } else if (cType === 'digital_io' || cType === 'spindle_io') {
        const onLbl = tool.actions?.on_label || '⚡ Bật Tool';
        const offLbl = tool.actions?.off_label || '⏹ Tắt Tool';
        const pin = tool.pin ?? 1;
        const dw = tool.actions?.dwell_ms ?? 300;
        btnOlpOpen.style.display = '';
        btnOlpClose.style.display = '';
        btnOlpCustom.style.display = 'none';
        btnOlpOpen.textContent = onLbl;
        btnOlpClose.textContent = offLbl;
        btnOlpOpen.onclick = () => tm.addToolIOWaypoint(1, onLbl, pin, dw);
        btnOlpClose.onclick = () => tm.addToolIOWaypoint(0, offLbl, pin, dw);
      } else {
        btnOlpOpen.style.display = 'none';
        btnOlpClose.style.display = 'none';
        btnOlpCustom.style.display = 'none';
      }
    }

    await this.robot?.setActiveToolProfile?.(tool);
    this.updatePickableObjects();
    const mo = tool.mount_offset || {};
    const moDetails = document.getElementById('tool-mount-details');
    if (moDetails) moDetails.style.display = (tool.id === 'none') ? 'none' : 'block';
    ['dx', 'dy', 'dz', 'rx', 'ry', 'rz'].forEach(k => {
      const el = document.getElementById(`tool-mo-${k}`);
      if (el) el.value = mo[k] ?? 0;
    });
    const elScale = document.getElementById('tool-mo-scale');
    if (elScale) elScale.value = mo.scale ?? 1.0;

    if (tool.tcp_offset && !preserveTcp) {
      this.robot?.setTCPOffset?.(tool.tcp_offset);
      this.syncFromJoints?.(this.robot.joints);
      this.syncTCPInputsFromModel?.();
    } else if (preserveTcp) {
      this.syncTCPInputsFromModel?.();
    }
    this._refreshWorkpieceToolActionOptions?.();
    if (this.robot?.toolTargetGhost?.visible) {
      const curPose = this.robot.getToolTargetGhostTCPWorldPose();
      this.robot.showToolTargetGhost(curPose);
    }

    if (persistToServer) {
      await fetch('/api/tools/select', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ tool_id: tool.id })
      }).catch(() => {});
    }

    await this.checkCurrentAndHomeCollisions();
  }

  async checkCurrentAndHomeCollisions(customPose = null) {
    if (!this.robot) return null;
    const obstacles = window.stlManager ? window.stlManager.getWorkcellObstaclesAABB() : [];
    const avoidCfg = this.trajectoryManager?.getAvoidanceSettings?.() || { safety_margin_mm: 15, floor_z_mm: 5 };
    const linkRadii = this.trajectoryManager?.getEstimatedLinkRadii?.() || [36, 36, 32, 30, 28, 26, 24, 34];
    const t = this.robot.tcpOffset || { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 };
    const tcpArr = [t.x || 0, t.y || 0, t.z || 0, t.roll || 0, t.pitch || 0, t.yaw || 0];

    const checkPose = async (q) => {
      const r = await fetch('/api/check_collision', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          joints: q,
          obstacles,
          dh_table: this.robot.dhTable,
          tcp_offset: tcpArr,
          sim_home_offsets: this.robot.simHomeOffsets || [0, 0, 0, 0, 0, 0],
          safety_margin_mm: avoidCfg.safety_margin_mm,
          link_radii: linkRadii,
          floor_z_mm: avoidCfg.floor_z_mm
        })
      });
      return r.ok ? r.json() : null;
    };

    try {
      const [curRes, homeRes] = await Promise.all([
        checkPose(customPose || this.robot.joints),
        checkPose([0, 0, 0, 0, 0, 0])
      ]);
      const banner = document.getElementById('tool-collision-banner');
      const curBad = !!curRes?.colliding;
      const homeBad = !!homeRes?.colliding;

      if (curBad) {
        this.robot.setCollisionHighlight?.(curRes.colliding_links || []);
      } else {
        this.robot.clearCollisionHighlight?.();
      }

      if (banner) {
        if (curBad || homeBad) {
          const lines = [];
          if (curBad) lines.push(`⛔ <b>Vị trí hiện tại:</b> ${(curRes.colliding_obstacles || []).join(', ')} (${curRes.min_clearance_mm} mm)`);
          if (homeBad) lines.push(`⚠️ <b>Điểm Home [0..0]:</b> ${(homeRes.colliding_obstacles || []).join(', ')} (${homeRes.min_clearance_mm} mm) — nên đặt <b>Bù Home (°)</b> ở Tab 3 để tránh va chạm!`);
          banner.innerHTML = lines.join('<br>');
          banner.style.display = 'block';
        } else {
          banner.style.display = 'none';
        }
      }
      return { current: curRes, home: homeRes };
    } catch (_) {
      return null;
    }
  }

  syncGripperMaxRange(maxMm) {
    const cap = Math.max(5, parseFloat(maxMm) || 60);
    const sl = document.getElementById('slider-gripper-mm');
    const inp = document.getElementById('input-gripper-mm');
    const btnOpen = document.getElementById('btn-grip-open-now');
    if (sl) sl.max = String(cap);
    if (inp) inp.max = String(cap);
    if (btnOpen) btnOpen.innerText = `🔓 Mở ${Math.round(cap)}`;
    if (this.currentGripperMm > cap) {
      this.setGripperMm(cap, false);
    } else {
      this.robot?.setGripperOpeningMm?.(this.currentGripperMm, cap);
    }
  }

  setGripperMm(mm, sendToHw = false, throttled = true) {
    const maxMm = this.serialUI?.getMotorSettings?.().gripper_max_mm ?? 60;
    const clamped = Math.max(0, Math.min(maxMm, Number((parseFloat(mm) || 0).toFixed(1))));
    this.currentGripperMm = clamped;
    this.robot?.setGripperOpeningMm?.(clamped, maxMm);

    const sl = document.getElementById('slider-gripper-mm');
    const inp = document.getElementById('input-gripper-mm');
    const badge = document.getElementById('gripper-mm-badge');
    if (sl) sl.value = String(clamped);
    if (inp) inp.value = String(clamped);
    if (badge) {
      const stateLbl = clamped <= 0.1 ? 'Đóng' : (clamped >= maxMm - 0.1 ? 'Mở' : 'Kẹp cữ');
      badge.textContent = `${clamped.toFixed(1)} mm · ${stateLbl}`;
      badge.style.color = clamped <= 0.1 ? '#f87171' : (clamped >= maxMm - 0.1 ? '#34d399' : '#fbbf24');
    }

    if (sendToHw) {
      if (this.isLiveModeActive()) {
        this.serialUI?.sendGripperMm?.(clamped, throttled, 0);
      } else if (!throttled && this.serialUI?.isConnected) {
        this.toast('🔒 Đang ở chế độ Mô Phỏng — bấm nút "🤖 Thực Tế" góc trên trái (hoặc mở 🎯 Dò mốc 4 khâu) để quay Servo S3003 thật!', 'warning', 3000);
      }
    }
  }

  refreshGripperCalSummary() {
    const sum = document.getElementById('grip-cal-summary');
    if (!sum || !this.serialUI) return;
    const cfg = this.serialUI.getMotorSettings();
    const maxMm = cfg.gripper_max_mm ?? 60;
    sum.textContent = `0mm: ${cfg.gripper_close_us ?? 550}µs · ${maxMm}mm: ${cfg.gripper_open_us ?? 1550}µs (tự sinh 0–${maxMm}mm)`;
  }

  setupGripperControls() {
    const sl = document.getElementById('slider-gripper-mm');
    const inp = document.getElementById('input-gripper-mm');
    const btnDec = document.getElementById('btn-grip-dec');
    const btnInc = document.getElementById('btn-grip-inc');
    const btnClose = document.getElementById('btn-grip-close-now');
    const btn20 = document.getElementById('btn-grip-20');
    const btn40 = document.getElementById('btn-grip-40');
    const btnOpen = document.getElementById('btn-grip-open-now');
    const btnRel = document.getElementById('btn-grip-release');
    const chk3d = document.getElementById('chk-show-3d-gripper');

    const maxMm = () => (this.serialUI?.getMotorSettings?.().gripper_max_mm ?? 60);
    this.syncGripperMaxRange(maxMm());
    this.setGripperMm(maxMm(), false);

    if (sl) {
      sl.addEventListener('input', (e) => this.setGripperMm(e.target.value, true, true));
      sl.addEventListener('change', (e) => this.setGripperMm(e.target.value, true, false));
    }
    if (inp) {
      inp.addEventListener('change', (e) => this.setGripperMm(e.target.value, true, false));
      inp.addEventListener('keydown', (e) => {
        if (e.key === 'Enter') {
          e.preventDefault();
          this.setGripperMm(inp.value, true, false);
        }
      });
    }
    if (btnDec) btnDec.onclick = () => this.setGripperMm(this.currentGripperMm - 2, true, false);
    if (btnInc) btnInc.onclick = () => this.setGripperMm(this.currentGripperMm + 2, true, false);
    if (btnClose) btnClose.onclick = () => this.setGripperMm(0, true, false);
    if (btn20) btn20.onclick = () => this.setGripperMm(Math.min(20, maxMm()), true, false);
    if (btn40) btn40.onclick = () => this.setGripperMm(Math.min(40, maxMm()), true, false);
    if (btnOpen) btnOpen.onclick = () => this.setGripperMm(maxMm(), true, false);
    if (btnRel) btnRel.onclick = () => this.serialUI?.releaseGripper?.();
    if (chk3d) {
      chk3d.addEventListener('change', () => {
        this.robot?.setTcpGripperVisualVisible?.(chk3d.checked);
      });
    }

    // Live 0-180 deg (500-2500 us) Servo S3003 Angle Finder & 3-Point 4-Bar Linkage Calibration
    const btnToggleCal = document.getElementById('btn-toggle-grip-cal');
    const calDrawer = document.getElementById('grip-cal-drawer');
    const slProbe = document.getElementById('slider-grip-probe-us');
    const lblProbe = document.getElementById('grip-probe-readout');
    const btnPDec = document.getElementById('btn-probe-dec');
    const btnPInc = document.getElementById('btn-probe-inc');
    const btnSet0 = document.getElementById('btn-set-grip-0');
    const btnSet60 = document.getElementById('btn-set-grip-60');

    const setProbeUs = (rawUs, sendLive = true, throttled = true) => {
      const us = Math.max(400, Math.min(2600, Math.round(parseFloat(rawUs) || 1500)));
      const deg = Math.max(0, Math.min(180, Math.round(((us - 500) / 2000) * 180)));
      if (slProbe) slProbe.value = String(us);
      if (lblProbe) lblProbe.textContent = `~${deg}° · ${us} µs`;
      if (sendLive) {
        this.serialUI?.sendGripperPulseUs?.(us, throttled);
      }
      return us;
    };

    if (btnToggleCal && calDrawer) {
      btnToggleCal.onclick = () => {
        const show = calDrawer.style.display === 'none';
        calDrawer.style.display = show ? 'block' : 'none';
        this.refreshGripperCalSummary();
      };
    }
    if (slProbe) {
      slProbe.addEventListener('input', (e) => setProbeUs(e.target.value, true, true));
      slProbe.addEventListener('change', (e) => setProbeUs(e.target.value, true, false));
    }
    if (btnPDec) btnPDec.onclick = () => setProbeUs((parseInt(slProbe?.value || '1500', 10) || 1500) - 25, true, false);
    if (btnPInc) btnPInc.onclick = () => setProbeUs((parseInt(slProbe?.value || '1500', 10) || 1500) + 25, true, false);

    const commitCalibrationPoint = async (which) => {
      const us = parseInt(slProbe?.value || '1500', 10) || 1500;
      const elClose = document.getElementById('cfg-grip-close-us');
      const elMid = document.getElementById('cfg-grip-mid-us');
      const elOpen = document.getElementById('cfg-grip-open-us');
      const elMode = document.getElementById('cfg-grip-mode');
      const mMax = maxMm();

      if (which === 'close') {
        if (elClose) elClose.value = String(us);
        const openVal = parseInt(elOpen?.value || '1550', 10) || 1550;
        if (elMid) elMid.value = String(Math.round((us + openVal) * 0.5));
        if (elMode) elMode.value = '3';
        this.setGripperMm(0, false);
      } else if (which === 'open') {
        if (elOpen) elOpen.value = String(us);
        const closeVal = parseInt(elClose?.value || '550', 10) || 550;
        if (elMid) elMid.value = String(Math.round((closeVal + us) * 0.5));
        if (elMode) elMode.value = '3';
        this.setGripperMm(mMax, false);
      }

      if (this.serialUI?._readMotorSettingsFromUI) {
        const next = this.serialUI._readMotorSettingsFromUI();
        if (this.serialUI._saveMotorSettingsToBackend) {
          await this.serialUI._saveMotorSettingsToBackend(next);
        }
        if (this.serialUI.isConnected) {
          await this.serialUI.pushSettingsToSTM32(next, true, true);
        }
      }
      this.refreshGripperCalSummary();
      const labelMap = { close: 'Đóng kín (0 mm)', open: `Mở hết (${mMax} mm)` };
      this.toast(`✅ Đã chốt mốc ${labelMap[which]} = ${us} µs & tự sinh dải 0–${mMax} mm!`, 'success', 2800);
    };

    if (btnSet0) btnSet0.onclick = () => commitCalibrationPoint('close');
    if (btnSet60) btnSet60.onclick = () => commitCalibrationPoint('open');
    this.refreshGripperCalSummary();
  }

  handleHardwareLivePose(msg) {
    const hwQ = msg?.hw_joints;
    if (!Array.isArray(hwQ) || hwQ.length < 6) return;
    const signs = this.robot?.appToHwSign || [-1, 1, -1, 1, -1, 1];
    const appQ = hwQ.slice(0, 6).map((v, i) => Number((v * (signs[i] || 1)).toFixed(2)));

    if (this.serialUI) {
      this.serialUI.lastHwJoints = hwQ.slice(0, 6);
      this.serialUI.lastAppJoints = appQ;
    }
    const ro = document.getElementById('hw-joints-readout');
    if (ro) {
      ro.textContent = appQ.map((v, i) => `J${i + 1}:${v.toFixed(1)}°`).join(' ');
    }
    if (msg.state) {
      const badge = document.getElementById('hw-state-badge');
      if (badge && !badge.textContent.includes('FAULT')) {
        badge.textContent = msg.state;
        badge.style.color = (msg.state === 'MOVING' || msg.state === 'HOMING') ? '#fbbf24' : '#4ade80';
      }
    }
    if (typeof msg.gripper_mm === 'number' && this.trajectoryManager?.isHardwareStreaming) {
      this.setGripperMm(msg.gripper_mm, false);
    }

    // Smoothly animate the 3D robot arm at 60 FPS during real hardware trajectory streaming (or homing)!
    const isStreaming = !!this.trajectoryManager?.isHardwareStreaming;
    const isHoming = msg.state === 'HOMING';
    const recentManualDrag = (Date.now() - (this.serialUI?._lastJogSentAt || 0)) < 450;
    const followLiveMove = this.isLiveModeActive() && (isStreaming || isHoming || (msg.state === 'MOVING' && !recentManualDrag));

    if (followLiveMove) {
      this._hwTargetJoints = appQ;
      this.trajectoryManager?.updateActiveWaypointFromLiveJoints?.(appQ);
      this._ensureHwFollowerLoop();
    } else if (isStreaming && msg.state === 'IDLE') {
      this._hwTargetJoints = appQ;
      this._ensureHwFollowerLoop();
    }
  }

  _ensureHwFollowerLoop() {
    if (this._hwFollowerRaf) return;
    this._hwFollowerLastTs = performance.now();
    const tick = (now) => {
      const tgt = this._hwTargetJoints;
      if (!Array.isArray(tgt) || tgt.length < 6) {
        this._hwFollowerRaf = null;
        return;
      }
      const dt = Math.min(0.1, Math.max(0.001, (now - (this._hwFollowerLastTs || now)) / 1000));
      this._hwFollowerLastTs = now;
      // Exponential smoothing (~22 rad/s bandwidth) interpolates 18 Hz STM32 telemetry into silky 60 FPS 3D motion
      const alpha = 1.0 - Math.exp(-22.0 * dt);
      const cur = this.robot.joints;
      let maxRemaining = 0;
      const next = new Array(6);
      for (let i = 0; i < 6; i++) {
        const diff = tgt[i] - cur[i];
        const absDiff = Math.abs(diff);
        if (absDiff > maxRemaining) maxRemaining = absDiff;
        next[i] = absDiff < 0.03 ? tgt[i] : (cur[i] + diff * alpha);
      }
      this.syncFromJoints(next);

      if (maxRemaining > 0.03 || this.trajectoryManager?.isHardwareStreaming) {
        this._hwFollowerRaf = requestAnimationFrame(tick);
      } else {
        this._hwFollowerRaf = null;
      }
    };
    this._hwFollowerRaf = requestAnimationFrame(tick);
  }

  setupObstacleQuickButtons() {
    const btnBox = document.getElementById('btn-add-prim-box');
    if (btnBox) btnBox.onclick = () => this.stlManager.addPrimitiveBox(false);
    const btnCyl = document.getElementById('btn-add-prim-cyl');
    if (btnCyl) btnCyl.onclick = () => this.stlManager.addPrimitiveCylinder(false);
    const chkEnv = document.getElementById('chk-show-safety-env');
    if (chkEnv) chkEnv.onchange = (e) => this.stlManager.setSafetyEnvelopeVisible(e.target.checked);

    // Workpiece (Phôi / Vật thao tác) + Ghost Tool Interaction Controls
    const btnWpBox = document.getElementById('btn-add-wp-box');
    if (btnWpBox) btnWpBox.onclick = () => this.stlManager.addPrimitiveBox(true);
    const btnWpCyl = document.getElementById('btn-add-wp-cyl');
    if (btnWpCyl) btnWpCyl.onclick = () => this.stlManager.addPrimitiveCylinder(true);
    const btnWpStl = document.getElementById('btn-add-wp-stl');
    const inpWpStl = document.getElementById('inp-workpiece-stl');
    if (btnWpStl && inpWpStl) {
      btnWpStl.onclick = () => inpWpStl.click();
      inpWpStl.onchange = () => {
        if (inpWpStl.files?.[0]) {
          this.stlManager.importWorkpieceSTL(inpWpStl.files[0]);
          inpWpStl.value = '';
        }
      };
    }

    const readGhostInputs = () => ({
      x: parseFloat(document.getElementById('wp-ghost-x')?.value ?? 0) || 0,
      y: parseFloat(document.getElementById('wp-ghost-y')?.value ?? 0) || 0,
      z: parseFloat(document.getElementById('wp-ghost-z')?.value ?? 0) || 0,
      roll: parseFloat(document.getElementById('wp-ghost-r')?.value ?? 180) || 0,
      pitch: parseFloat(document.getElementById('wp-ghost-p')?.value ?? 0) || 0,
      yaw: parseFloat(document.getElementById('wp-ghost-yaw')?.value ?? 0) || 0
    });

    const writeGhostInputs = (p) => {
      const setWp = (id, v) => { const el = document.getElementById(id); if (el) el.value = Math.round((v ?? 0) * 10) / 10; };
      setWp('wp-ghost-x', p.x);
      setWp('wp-ghost-y', p.y);
      setWp('wp-ghost-z', p.z);
      setWp('wp-ghost-r', p.roll);
      setWp('wp-ghost-p', p.pitch);
      setWp('wp-ghost-yaw', p.yaw);
    };

    ['wp-ghost-x', 'wp-ghost-y', 'wp-ghost-z', 'wp-ghost-r', 'wp-ghost-p', 'wp-ghost-yaw'].forEach(id => {
      const el = document.getElementById(id);
      if (el) {
        el.addEventListener('input', () => {
          this.robot?.setToolTargetGhostPose?.(readGhostInputs());
        });
      }
    });

    document.querySelectorAll('.wp-orient-btn').forEach(btn => {
      btn.onclick = () => {
        const parts = (btn.getAttribute('data-rpy') || '180,0,0').split(',').map(Number);
        const cur = readGhostInputs();
        cur.roll = parts[0] || 0;
        cur.pitch = parts[1] || 0;
        cur.yaw = parts[2] || 0;
        writeGhostInputs(cur);
        this.robot?.setToolTargetGhostPose?.(cur);
      };
    });

    const btnGhostHide = document.getElementById('btn-wp-ghost-hide');
    if (btnGhostHide) {
      btnGhostHide.onclick = () => {
        this.robot?.hideToolTargetGhost?.();
        const box = document.getElementById('workpiece-tool-interact-box');
        if (box) box.style.display = 'none';
        if (this.selectedTargetType === 'tool_ghost') this.deselectPart();
      };
    }

    const moveRobotToGhostIK = async () => {
      const pose = readGhostInputs();
      const tcpOff = [
        this.robot.tcpOffset.x, this.robot.tcpOffset.y, this.robot.tcpOffset.z,
        this.robot.tcpOffset.roll, this.robot.tcpOffset.pitch, this.robot.tcpOffset.yaw
      ];
      try {
        const res = await fetch('/api/ik', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            pose,
            current_joints: this.robot.joints,
            tcp_offset: tcpOff,
            sim_home_offsets: this.robot.simHomeOffsets || [0, 0, 0, 0, 0, 0]
          })
        });
        const data = await res.json();
        if (!data?.success || !Array.isArray(data.joint_angles)) {
          this.toast?.(`⚠️ Vị trí/hướng Tool này nằm ngoài tầm với hoặc chạm giới hạn khớp!`, 'warning', 3200);
          return false;
        }
        this.pushUndoState();
        this.syncFromJoints(data.joint_angles);
        return true;
      } catch (e) {
        this.toast?.('Lỗi giải IK: ' + e.message, 'error');
        return false;
      }
    };

    const btnMoveIK = document.getElementById('btn-wp-move-robot-ik');
    if (btnMoveIK) btnMoveIK.onclick = () => moveRobotToGhostIK();

    const solveGhostIKAtPose = async (pose, seedQ) => {
      const tcpOff = [
        this.robot.tcpOffset.x, this.robot.tcpOffset.y, this.robot.tcpOffset.z,
        this.robot.tcpOffset.roll, this.robot.tcpOffset.pitch, this.robot.tcpOffset.yaw
      ];
      try {
        const res = await fetch('/api/ik', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            pose,
            current_joints: seedQ,
            tcp_offset: tcpOff,
            sim_home_offsets: this.robot.simHomeOffsets || [0, 0, 0, 0, 0, 0]
          })
        });
        const data = await res.json();
        return (data?.success && Array.isArray(data.joint_angles)) ? data.joint_angles : null;
      } catch (_) {
        return null;
      }
    };

    const teachFromGhost = async (moveType) => {
      const targetPose = readGhostInputs();
      const act = document.getElementById('wp-interact-tool-action')?.value || 'none';
      const autoApproach = !!document.getElementById('chk-wp-auto-approach')?.checked && act !== 'none';

      // Solve target IK first so we know the exact target posture to seed the overhead approach
      const targetQ = await solveGhostIKAtPose(targetPose, this.robot.joints);
      if (!targetQ) {
        this.toast?.('⚠️ Vị trí/hướng Tool này nằm ngoài tầm với hoặc chạm giới hạn khớp!', 'warning', 3200);
        return;
      }

      // If auto-approach is enabled for a Pick/Place action, solve an overhead waypoint (+65/+45/+30 mm)
      let aboveQ = null;
      let usedLift = 0;
      if (autoApproach) {
        for (const dz of [65, 45, 30]) {
          const candPose = { ...targetPose, z: Math.round((targetPose.z + dz) * 10) / 10 };
          const q = await solveGhostIKAtPose(candPose, targetQ);
          if (q) {
            aboveQ = q;
            usedLift = dz;
            break;
          }
        }
      }

      this.pushUndoState();
      if (aboveQ) {
        // 1. Pre-Approach above the object (MoveJ) so the arm NEVER sweeps sideways into the object!
        this.syncFromJoints(aboveQ);
        this.trajectoryManager?.addWaypoint?.('MoveJ');
        const preWp = this.trajectoryManager?.waypoints?.[this.trajectoryManager.waypoints.length - 1];
        if (preWp) {
          preWp.auto_approach = true;
          preWp.note = `Chờ trên cao (+${usedLift}mm)`;
          preWp.comment = preWp.note;
        }
      }

      // 2. Descend cleanly from above (MoveL when Pre-Approach was added, otherwise chosen moveType)
      this.syncFromJoints(targetQ);
      this.trajectoryManager?.addWaypoint?.(aboveQ ? 'MoveL' : moveType);
      const wps = this.trajectoryManager?.waypoints;
      const lastWp = (Array.isArray(wps) && wps.length > 0) ? wps[wps.length - 1] : null;
      const wpObj = (this.selectedTargetType === 'tool_ghost' && this.selectedPartIndex >= 0)
        ? this.stlManager?.workcellObjects?.[this.selectedPartIndex]
        : null;
      if (lastWp && wpObj && wpObj.mesh) {
        wpObj.mesh.updateMatrixWorld(true);
        lastWp.workpiece_name = wpObj.name;
        lastWp.workpiece_pose = {
          px: Math.round(wpObj.mesh.position.x * 100) / 100,
          py: Math.round(wpObj.mesh.position.y * 100) / 100,
          pz: Math.round(wpObj.mesh.position.z * 100) / 100,
          qx: wpObj.mesh.quaternion.x,
          qy: wpObj.mesh.quaternion.y,
          qz: wpObj.mesh.quaternion.z,
          qw: wpObj.mesh.quaternion.w
        };
      }

      // 3. Tool Action (Gripper / IO)
      const tool = this.robot?.activeToolProfile || {};
      if (act === 'close') {
        this.trajectoryManager?.addGripperWaypoint?.('CLOSE');
      } else if (act === 'open') {
        this.trajectoryManager?.addGripperWaypoint?.('OPEN');
      } else if (act === 'io_on') {
        this.trajectoryManager?.addToolIOWaypoint?.(1, tool.actions?.on_label || '⚡ Bật Tool', tool.pin ?? 1, tool.actions?.dwell_ms ?? 300);
      } else if (act === 'io_off') {
        this.trajectoryManager?.addToolIOWaypoint?.(0, tool.actions?.off_label || '⏹ Tắt Tool', tool.pin ?? 1, tool.actions?.dwell_ms ?? 300);
      }

      // 4. Retract straight UP after grasping/releasing so the arm doesn't drag/swipe sideways!
      if (aboveQ) {
        this.syncFromJoints(aboveQ);
        this.trajectoryManager?.addWaypoint?.('MoveL');
        const retWp = this.trajectoryManager?.waypoints?.[this.trajectoryManager.waypoints.length - 1];
        if (retWp) {
          retWp.auto_approach = true;
          retWp.note = `Nhấc thẳng (+${usedLift}mm)`;
          retWp.comment = retWp.note;
        }
        this.syncFromJoints(targetQ);
      }
      this.trajectoryManager?.persistWaypoints?.();
      this.trajectoryManager?.updateListUI?.();

      this.toast?.(
        aboveQ
          ? `✅ Đã thêm chuỗi tiếp cận từ trên xuống (+${usedLift}mm) + ${act !== 'none' ? 'tác vụ Tool' : moveType}!`
          : `✅ Đã thêm ${moveType} tới Phôi` + (act !== 'none' ? ' + tác vụ Tool!' : '!'),
        'success',
        2400
      );
    };

    const btnTeachJ = document.getElementById('btn-wp-teach-movej');
    const btnTeachL = document.getElementById('btn-wp-teach-movel');
    const btnTeachC = document.getElementById('btn-wp-teach-movec');
    if (btnTeachJ) btnTeachJ.onclick = () => teachFromGhost('MoveJ');
    if (btnTeachL) btnTeachL.onclick = () => teachFromGhost('MoveL');
    if (btnTeachC) btnTeachC.onclick = () => teachFromGhost('MoveC');

    this._refreshWorkpieceToolActionOptions = () => {
      const sel = document.getElementById('wp-interact-tool-action');
      if (!sel) return;
      const tool = this.robot?.activeToolProfile || {};
      const cType = tool.control_type || 'none';
      if (cType === 'servo_mm') {
        sel.innerHTML = `
          <option value="close">🔒 Đóng kẹp (Gắp vật)</option>
          <option value="open">🔓 Mở kẹp (Thả vật)</option>
          <option value="none">Không kèm tác vụ</option>
        `;
      } else if (cType === 'digital_io' || cType === 'spindle_io') {
        const onLbl = tool.actions?.on_label || '⚡ Bật Tool';
        const offLbl = tool.actions?.off_label || '⏹ Tắt Tool';
        sel.innerHTML = `
          <option value="io_on">${onLbl}</option>
          <option value="io_off">${offLbl}</option>
          <option value="none">Không kèm tác vụ</option>
        `;
      } else {
        sel.innerHTML = '<option value="none">Không kèm tác vụ</option>';
      }
    };

    this.selectWorkpieceForInteraction = (wcIndex) => {
      const obj = this.stlManager?.workcellObjects?.[wcIndex];
      if (!obj || !obj.mesh) return;
      this._refreshWorkpieceToolActionOptions();
      obj.mesh.updateMatrixWorld(true);
      const bb = new THREE.Box3().setFromObject(obj.mesh);
      const topCenter = new THREE.Vector3(
        (bb.min.x + bb.max.x) * 0.5,
        bb.max.y,
        (bb.min.z + bb.max.z) * 0.5
      );
      const pose = {
        x: Math.round(topCenter.x * 10) / 10,
        y: Math.round(-topCenter.z * 10) / 10,
        z: Math.round(topCenter.y * 10) / 10,
        roll: 180,
        pitch: 0,
        yaw: 0
      };
      const ghost = this.robot?.showToolTargetGhost?.(pose);
      if (ghost) {
        this.selectedTargetType = 'tool_ghost';
        this.selectedPartIndex = wcIndex;
        this.robot.selectPart(-1);
        const insp = document.getElementById('part-inspector-box');
        if (insp) insp.style.display = 'none';
        this.viewport.attachGizmoTo(ghost);
      }
      writeGhostInputs(pose);
      const titleEl = document.getElementById('wp-interact-title');
      if (titleEl) titleEl.textContent = `🎯 Tool tại: ${obj.name}`;
      const box = document.getElementById('workpiece-tool-interact-box');
      if (box) box.style.display = 'block';
      this.toast?.(`🎯 Đã hiện Tool ảo tại "${obj.name}" — kéo/xoay hướng Tool rồi bấm Giải IK & +MoveJ/L/C!`, 'info', 2800);
    };
  }

  /* --------- Operation Mode Safety Interlock (Mô Phỏng vs Thực Tế) --------- */
  isLiveModeActive() {
    return this.operationMode === 'live';
  }

  setOperationMode(mode, silent = false) {
    const target = mode === 'live' ? 'live' : 'sim';
    const chk = document.getElementById('chk-sync-hw-jog');
    const btnSim = document.getElementById('btn-opmode-sim');
    const btnLive = document.getElementById('btn-opmode-live');
    const interlockCard = document.getElementById('mode-interlock-card');
    const subControls = document.getElementById('live-jog-subcontrols');
    const btnPlayReal = document.getElementById('btn-play-real');
    const btnStreamUsb = document.getElementById('btn-stream-usb');

    if (target === 'live') {
      this._touchedFkAxes = new Set();
      if (!silent) {
        if (!this.serialUI?.isConnected) {
          this.toast('⚠️ Chưa kết nối USB STM32 — đã mở Chế độ Thực Tế (Chờ kết nối cổng COM)', 'warning', 3200);
        } else {
          this.toast('🤖 Đã chuyển sang CHẾ ĐỘ THỰC TẾ — Jog từng khớp chỉ phát xung đúng khớp bạn kéo!', 'warning', 3200);
        }
      }
      this.operationMode = 'live';
      if (chk) chk.checked = false;
    } else {
      this.operationMode = 'sim';
      if (chk) chk.checked = false;
      if (!silent) {
        this.toast('🖥 Đã khóa an toàn về Chế độ Mô Phỏng — kéo Jog không làm quay cánh tay thật', 'success', 2400);
      }
    }

    const isLive = this.operationMode === 'live';
    btnSim?.classList.toggle('active-sim', !isLive);
    btnLive?.classList.toggle('active-live', isLive);
    interlockCard?.classList.toggle('live-active', isLive);
    if (subControls) subControls.style.display = isLive ? 'block' : 'none';

    if (btnPlayReal && !this.trajectoryManager?.isPlaying) {
      btnPlayReal.disabled = !isLive;
      btnPlayReal.innerHTML = isLive ? '🤖 Chạy Thực Tế' : '🔒 Chạy Thực Tế';
    }
    if (btnStreamUsb && !this.trajectoryManager?.isPlaying) {
      btnStreamUsb.disabled = !isLive;
      btnStreamUsb.innerHTML = isLive ? '⚡ Gửi G-code' : '🔒 Gửi G-code';
    }

    this._syncLiveSubText();
  }

  _syncLiveSubText() {
    const chk = document.getElementById('chk-sync-hw-jog');
    const sub = document.getElementById('hw-safety-sub');
    const isLive = this.isLiveModeActive();
    const dragOn = isLive && !!chk?.checked;
    if (sub) {
      if (!isLive) {
        sub.textContent = 'Khóa an toàn — kéo Jog chỉ quay mô hình 3D';
      } else if (dragOn) {
        sub.textContent = '⚡ LIVE JOG BẬT — kéo thanh trượt / IK sẽ quay tay máy thật ngay lập tức!';
      } else {
        sub.textContent = 'An toàn bước 1 — kéo 3D chọn tư thế rồi bấm "Gửi góc tới Mạch" hoặc "Chạy Thực Tế"';
      }
    }
  }

  setupLiveHardwareToggle() {
    const btnSim = document.getElementById('btn-opmode-sim');
    const btnLive = document.getElementById('btn-opmode-live');
    const chk = document.getElementById('chk-sync-hw-jog');
    const btnSendOnce = document.getElementById('btn-send-pose-once');
    const btnSyncFromHw = document.getElementById('btn-sync-3d-from-hw');

    if (btnSim) btnSim.onclick = () => this.setOperationMode('sim');
    if (btnLive) btnLive.onclick = () => this.setOperationMode('live');

    if (chk) {
      chk.addEventListener('change', () => {
        if (!this.isLiveModeActive()) {
          chk.checked = false;
          return;
        }
        if (chk.checked) {
          this.toast('⚡ Đã BẬT truyền Jog trực tiếp khi kéo — hãy thao tác chậm & cẩn thận!', 'warning', 3000);
        } else {
          this.toast('Đã tắt truyền Jog liên tục khi kéo', 'info', 2000);
        }
        this._syncLiveSubText();
      });
    }

    if (btnSendOnce) {
      btnSendOnce.onclick = () => {
        if (!this.isLiveModeActive()) return;
        if (!this.serialUI?.isConnected) {
          this.toast('⚠️ Chưa kết nối cổng USB STM32!', 'error');
          return;
        }
        if (this.serialUI.estopActive) {
          this.toast('⛔ Mạch đang khóa E-STOP / FAULT (kiểm tra đèn LIM màu ĐỎ trên thanh trên cùng)! Hãy bấm nút cam "🔓 Tắt E-STOP" (M999) trước.', 'error', 4500);
          return;
        }
        const touched = (this._touchedFkAxes instanceof Set && this._touchedFkAxes.size > 0)
          ? Array.from(this._touchedFkAxes).sort((a, b) => a - b)
          : null;
        if (touched) {
          this.serialUI.sendSubsetJointsJog(this.robot.joints, touched, false, true);
          const names = touched.map(idx => `J${idx + 1}`).join(', ');
          this.toast(`📤 Đã gửi riêng góc khớp [${names}] xuống mạch STM32F103VET6`, 'success');
        } else {
          this.serialUI.sendJointJog(this.robot.joints, false, true);
          this.toast('📤 Đã gửi góc 6 khớp 3D hiện tại xuống mạch STM32F103VET6', 'success');
        }
        this._touchedFkAxes = new Set();
      };
    }

    if (btnSyncFromHw) {
      btnSyncFromHw.onclick = async () => {
        if (this.serialUI?.isConnected) {
          await this.serialUI.pollSensorsOnce(false);
          await new Promise(r => setTimeout(r, 180));
        }
        const hwAppQ = this.serialUI?.lastAppJoints;
        if (Array.isArray(hwAppQ) && hwAppQ.length === 6) {
          this.pushUndoState();
          this.syncFromJoints(hwAppQ);
          this._touchedFkAxes = new Set();
          this.toast(`📥 Đã đồng bộ mô hình 3D theo vị trí mạch: [${hwAppQ.join('°, ')}°]`, 'success', 3200);
        } else {
          this.toast('Chưa nhận được phản hồi POS từ mạch (hãy kết nối COM và bấm đọc M114)', 'warning');
        }
      };
    }

    this.setOperationMode('sim', true);
  }

  /* --------- Multi-Robot Architecture Bar (6-DOF Active + Open Templates) --------- */
  setupRobotArchitectureBar() {
    const defaultCatalog = [
      { id: 'articulated_6dof', name: 'Cánh Tay 6 Trục (6R Articulated)', dof: 6, joint_types: ['R', 'R', 'R', 'R', 'R', 'R'], status: 'active' },
      {
        id: 'scara_4dof', name: 'SCARA 4 Trục (RRPR)', dof: 4, joint_types: ['R', 'R', 'P', 'R'], status: 'template',
        description: 'Robot gắp-đặt tốc độ cao mặt phẳng ngang: J1 & J2 quay song song trục Z, J3 tịnh tiến lên/xuống trục Z, J4 xoay mũi kẹp.',
        default_params: { 'Khâu L1': '225 mm', 'Khâu L2': '175 mm', 'Hành trình Z (J3)': '150 mm', 'Xoay cổ tay J4': '±360°' }
      },
      {
        id: 'palletizing_4dof', name: 'Palletizing 4-5 Trục (Cơ cấu bình hành)', dof: 4, joint_types: ['R', 'R', 'R', 'R'], status: 'template',
        description: 'Robot bốc xếp bao/thùng hàng nặng lên Pallet: cơ cấu tứ giác bình hành tự giữ mặt bích luôn song song với mặt sàn.',
        default_params: { 'Đế D1': '350 mm', 'Cánh tay trên A2': '450 mm', 'Cẳng tay A3': '500 mm', 'Tải trọng mẫu': '15 kg' }
      },
      {
        id: 'delta_3dof', name: 'Delta Song Song (3-4 Trục)', dof: 4, joint_types: ['R', 'R', 'R', 'R'], status: 'template',
        description: 'Robot chuỗi đóng song song 3 nhánh siêu tốc chuyên gắp phân loại sản phẩm chạy trên băng tải với gia tốc lớn.',
        default_params: { 'Bán kính đế R_b': '160 mm', 'Bán kính bích R_e': '55 mm', 'Tay đòn trên': '200 mm', 'Thanh truyền song song': '420 mm' }
      },
      {
        id: 'cobot_7dof', name: 'Cobot 7 Trục / 6R + Rail Tuyến Tính', dof: 7, joint_types: ['P', 'R', 'R', 'R', 'R', 'R', 'R'], status: 'template',
        description: 'Hệ cánh tay 6 bậc tự do gắn trên ray trượt tuyến tính thứ 7 (Linear Track) hoặc cánh tay 7 khớp xoay dư dẫn động né vật cản hẹp.',
        default_params: { 'Hành trình Rail J0': '1200 mm', 'Cấu trúc tay': '6R Spherical Wrist', 'Tối ưu Null-space': 'Manipulability Max', 'Chuẩn gói': '.robot.json v1' }
      }
    ];

    this.robotArchCatalog = defaultCatalog;
    const tabs = document.querySelectorAll('.arch-tab');
    const overlay = document.getElementById('arch-template-overlay');
    const btnBack = document.getElementById('btn-arch-back-6dof');

    const selectArch = (archId) => {
      tabs.forEach(t => t.classList.toggle('active', t.dataset.arch === archId));
      if (archId === 'articulated_6dof') {
        if (overlay) overlay.style.display = 'none';
        return;
      }
      const item = this.robotArchCatalog.find(a => a.id === archId) || defaultCatalog.find(a => a.id === archId);
      if (!item || !overlay) return;

      document.getElementById('arch-tpl-title').textContent = item.name;
      document.getElementById('arch-tpl-desc').textContent = item.description || '';

      const jointsBox = document.getElementById('arch-tpl-joints');
      if (jointsBox) {
        jointsBox.innerHTML = (item.joint_types || []).map((jt, idx) => {
          const isP = jt === 'P';
          return `<span class="arch-joint-node ${isP ? 'prismatic' : ''}">J${idx + 1}: ${isP ? 'Tịnh tiến (P)' : 'Khớp xoay (R)'}</span>` +
            (idx < item.joint_types.length - 1 ? '<span style="color:var(--text-dim);">→</span>' : '');
        }).join('');
      }

      const paramsBox = document.getElementById('arch-tpl-params');
      if (paramsBox) {
        const entries = Object.entries(item.default_params || {});
        paramsBox.innerHTML = entries.map(([k, v]) => `
          <div class="arch-param-box">
            <span style="color:var(--text-dim);">${k}</span>
            <strong style="color:var(--accent);font-family:var(--font-mono);">${v}</strong>
          </div>
        `).join('');
      }
      overlay.style.display = 'flex';
    };

    tabs.forEach(tab => {
      tab.onclick = () => selectArch(tab.dataset.arch);
    });
    if (btnBack) {
      btnBack.onclick = () => selectArch('articulated_6dof');
    }
  }

  /* --------- Standard Robot Coordinate Jogging (Base / Tool TCP / User Frame) --------- */
  setupCartesianJogControls() {
    const frameSel = document.getElementById('jog-frame-select');
    const ufBox = document.getElementById('user-frame-config-box');
    if (frameSel && ufBox) {
      frameSel.onchange = () => {
        ufBox.style.display = frameSel.value === 'user' ? 'block' : 'none';
      };
    }

    const stepBtns = document.querySelectorAll('.cart-step-btn');
    stepBtns.forEach(btn => {
      btn.onclick = () => {
        this.cartStepMm = parseFloat(btn.dataset.mm) || 10;
        this.cartStepDeg = parseFloat(btn.dataset.deg) || 5;
        stepBtns.forEach(b => b.classList.toggle('btn-primary', b === btn));
      };
    });

    document.querySelectorAll('.cart-jog-btn').forEach(btn => {
      btn.onclick = () => {
        const axis = btn.dataset.axis;
        const dir = parseFloat(btn.dataset.dir) || 1;
        this.performCartesianJog(axis, dir);
      };
    });
  }

  performCartesianJog(axis, dir) {
    this.pushUndoState();
    const frame = document.getElementById('jog-frame-select')?.value || 'base';
    const curPose = this.robot.getTCPWorldPose();
    const stepMm = this.cartStepMm * dir;
    const stepDeg = this.cartStepDeg * dir;

    // Build current TCP world matrix in Robotics Z-up coordinates
    const deg2rad = (d) => (d * Math.PI) / 180.0;
    const rad2deg = (r) => (r * 180.0) / Math.PI;

    // Using Three.js Euler('ZYX') directly in Robotics Z-up space: R = Rz(yaw) * Ry(pitch) * Rx(roll)
    const qCur = new THREE.Quaternion().setFromEuler(
      new THREE.Euler(deg2rad(curPose.roll), deg2rad(curPose.pitch), deg2rad(curPose.yaw), 'ZYX')
    );
    const pCur = new THREE.Vector3(curPose.x, curPose.y, curPose.z);

    const isRot = axis.startsWith('r');
    if (!isRot) {
      const localDelta = new THREE.Vector3(
        axis === 'x' ? stepMm : 0,
        axis === 'y' ? stepMm : 0,
        axis === 'z' ? stepMm : 0
      );
      if (frame === 'tool') {
        localDelta.applyQuaternion(qCur);
      } else if (frame === 'user') {
        const ufRz = parseFloat(document.getElementById('uf-rz')?.value) || 0;
        localDelta.applyAxisAngle(new THREE.Vector3(0, 0, 1), deg2rad(ufRz));
      }
      pCur.add(localDelta);
    } else {
      const rotAxisVec = new THREE.Vector3(
        axis === 'rx' ? 1 : 0,
        axis === 'ry' ? 1 : 0,
        axis === 'rz' ? 1 : 0
      );
      const qDelta = new THREE.Quaternion().setFromAxisAngle(rotAxisVec, deg2rad(stepDeg));
      if (frame === 'tool') {
        qCur.multiply(qDelta); // Intrinsic Tool-frame rotation
      } else if (frame === 'user') {
        const ufRz = parseFloat(document.getElementById('uf-rz')?.value) || 0;
        const qUf = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), deg2rad(ufRz));
        const qWorldDelta = qUf.clone().multiply(qDelta).multiply(qUf.clone().invert());
        qCur.premultiply(qWorldDelta);
      } else {
        qCur.premultiply(qDelta); // Extrinsic Base-frame rotation
      }
    }

    const eNew = new THREE.Euler().setFromQuaternion(qCur, 'ZYX');
    const r2 = (v) => Math.round(v * 100) / 100;
    this.requestIK({
      x: r2(pCur.x),
      y: r2(pCur.y),
      z: r2(pCur.z),
      roll: r2(rad2deg(eNew.x)),
      pitch: r2(rad2deg(eNew.y)),
      yaw: r2(rad2deg(eNew.z))
    });
  }

  /* --------- Studio View Layout, UI Zoom, Gizmo Size, Vertical Splitters & Draggable Tools --------- */
  setupStudioLayoutAndFloatingTools() {
    const leftPanel = document.getElementById('left-panel');
    const rightPanel = document.getElementById('right-panel');
    const resizerRight = document.getElementById('resizer-right');
    const btnLayoutLeft = document.getElementById('btn-layout-left');
    const btnLayoutZen = document.getElementById('btn-layout-zen');

    if (btnLayoutLeft) {
      btnLayoutLeft.onclick = () => {
        leftPanel.classList.toggle('collapsed');
        const vis = !leftPanel.classList.contains('collapsed');
        btnLayoutLeft.classList.toggle('active', vis);
        const toggleL = document.getElementById('btn-toggle-left');
        if (toggleL) toggleL.innerText = vis ? '◀' : '▶';
        this.viewport.onResize();
      };
    }

    if (btnLayoutZen) {
      btnLayoutZen.onclick = () => {
        this.zenMode = !this.zenMode;
        btnLayoutZen.classList.toggle('active', this.zenMode);
        if (this.zenMode) {
          leftPanel.classList.add('collapsed');
          rightPanel.classList.add('collapsed');
          btnLayoutLeft?.classList.remove('active');
          this.toast('⛶ Chế độ Toàn màn hình 3D (Bấm lại ⛶ để hiện các cột công cụ)', 'info', 2200);
        } else {
          leftPanel.classList.remove('collapsed');
          btnLayoutLeft?.classList.add('active');
          if (this.activeWorkspace === 'ws-control') {
            rightPanel.classList.remove('collapsed');
            rightPanel.style.display = 'flex';
            resizerRight.style.display = 'flex';
          }
        }
        setTimeout(() => this.viewport.onResize(), 25);
      };
    }

    // UI Zoom / Scale selector
    const uiScaleSel = document.getElementById('ui-scale-select');
    if (uiScaleSel) {
      const savedScale = localStorage.getItem('lakrobo6_ui_scale');
      if (savedScale) {
        uiScaleSel.value = savedScale;
        document.body.style.zoom = savedScale;
      }
      uiScaleSel.onchange = () => {
        const val = uiScaleSel.value || '1';
        document.body.style.zoom = val;
        try { localStorage.setItem('lakrobo6_ui_scale', val); } catch (_) { }
        setTimeout(() => this.viewport.onResize(), 30);
      };
    }

    // Gizmo 3D Handle Size Slider
    const sliderGizmo = document.getElementById('slider-gizmo-size');
    const lblGizmo = document.getElementById('lbl-gizmo-size');
    if (sliderGizmo) {
      sliderGizmo.addEventListener('input', (e) => {
        const val = parseFloat(e.target.value) || 0.75;
        if (lblGizmo) lblGizmo.textContent = `${val.toFixed(2)}x`;
        this.viewport.setGizmoSize(val);
      });
    }

    // Minimize / Expand button on Floating Part Inspector
    const btnMinInsp = document.getElementById('btn-min-inspector');
    const inspBody = document.getElementById('inspector-body-wrap');
    if (btnMinInsp && inspBody) {
      btnMinInsp.onclick = () => {
        const hidden = inspBody.style.display === 'none';
        inspBody.style.display = hidden ? 'block' : 'none';
        btnMinInsp.textContent = hidden ? '−' : '+';
      };
    }

    // Vertical Resizers for Waypoint List & Serial Terminal
    const makeVerticalResizer = (resizerId, targetId, minH, maxH) => {
      const resizer = document.getElementById(resizerId);
      const target = document.getElementById(targetId);
      if (!resizer || !target) return;
      resizer.addEventListener('mousedown', (e) => {
        e.preventDefault();
        const startY = e.clientY;
        const startH = target.getBoundingClientRect().height;
        resizer.classList.add('dragging');
        const onMove = (ev) => {
          const nextH = Math.min(maxH, Math.max(minH, startH + (ev.clientY - startY)));
          target.style.height = `${Math.round(nextH)}px`;
          target.style.maxHeight = `${Math.round(nextH)}px`;
        };
        const onUp = () => {
          resizer.classList.remove('dragging');
          window.removeEventListener('mousemove', onMove);
          window.removeEventListener('mouseup', onUp);
        };
        window.addEventListener('mousemove', onMove);
        window.addEventListener('mouseup', onUp);
      });
    };
    makeVerticalResizer('resizer-waypoints', 'waypoint-list', 100, 560);
    makeVerticalResizer('resizer-terminal', 'serial-terminal', 80, 480);

    // Draggable Floating Panels inside 3D Viewport (#part-inspector-box & #measure-readout)
    const makeFloatingDraggable = (panelId) => {
      const panel = document.getElementById(panelId);
      const handle = panel?.querySelector('.floating-drag-handle');
      const parent = document.getElementById('viewport-wrapper');
      if (!panel || !handle || !parent) return;

      handle.addEventListener('mousedown', (e) => {
        if (e.target.closest('button, input, select')) return;
        e.preventDefault();
        const parentRect = parent.getBoundingClientRect();
        const panelRect = panel.getBoundingClientRect();
        const offsetX = e.clientX - panelRect.left;
        const offsetY = e.clientY - panelRect.top;

        panel.style.right = 'auto';
        panel.style.bottom = 'auto';
        panel.style.left = `${panelRect.left - parentRect.left}px`;
        panel.style.top = `${panelRect.top - parentRect.top}px`;

        const onMove = (ev) => {
          const pRect = parent.getBoundingClientRect();
          const maxLeft = Math.max(0, pRect.width - panel.offsetWidth - 6);
          const maxTop = Math.max(0, pRect.height - 46);
          const nextLeft = Math.min(maxLeft, Math.max(6, ev.clientX - pRect.left - offsetX));
          const nextTop = Math.min(maxTop, Math.max(6, ev.clientY - pRect.top - offsetY));
          panel.style.left = `${Math.round(nextLeft)}px`;
          panel.style.top = `${Math.round(nextTop)}px`;
        };
        const onUp = () => {
          window.removeEventListener('mousemove', onMove);
          window.removeEventListener('mouseup', onUp);
        };
        window.addEventListener('mousemove', onMove);
        window.addEventListener('mouseup', onUp);
      });
    };
    makeFloatingDraggable('part-inspector-box');
    makeFloatingDraggable('measure-readout');
    makeFloatingDraggable('dh-floating-panel');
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
