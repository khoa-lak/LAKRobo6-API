/**
 * STL Importer, Multi-Model Robot Arm Library & Workcell CAD Manager (LAKRobo6-API)
 */
class STLManager {
  constructor(robot, scene, appController) {
    this.robot = robot;
    this.scene = scene;
    this.app = appController;
    this.loader = new THREE.STLLoader();
    this.workcellObjects = [];
    this.savedStlInfo = {};
    this.safetyEnvGroup = null;
    this.showSafetyEnv = false;
    this.activeModelId = "lakrobo6_default";
    this.activeModelName = "LAKRobo6 Mặc Định (Chuẩn)";
    this.pendingFiles = [null, null, null, null, null, null, null];
    this.targetLinkForFilePicker = 0;

    this.setupListeners();
  }

  _loadExternalPathMap() {
    try {
      const raw = localStorage.getItem('lakrobo6_model_ext_paths');
      return raw ? JSON.parse(raw) : {};
    } catch (_) {
      return {};
    }
  }

  getModelExternalPath(modelId = null) {
    const id = modelId || this.activeModelId;
    const map = this._loadExternalPathMap();
    return map[id] || null;
  }

  setModelExternalPath(modelId, filePath) {
    const id = modelId || this.activeModelId;
    const map = this._loadExternalPathMap();
    if (filePath) {
      map[id] = filePath;
      const lastSlash = Math.max(String(filePath).lastIndexOf('\\'), String(filePath).lastIndexOf('/'));
      if (lastSlash > 0) {
        try { localStorage.setItem('lakrobo6_last_save_dir', String(filePath).slice(0, lastSlash)); } catch (_) {}
      }
    } else {
      delete map[id];
    }
    try {
      localStorage.setItem('lakrobo6_model_ext_paths', JSON.stringify(map));
    } catch (_) {}
    this.refreshSavePathHint();
  }

  refreshSavePathHint() {
    const hint = document.getElementById('model-save-path-hint');
    if (!hint) return;
    const p = this.getModelExternalPath(this.activeModelId);
    if (p) {
      hint.style.color = 'var(--success)';
      hint.textContent = `📁 Đã lưu tại: ${p}`;
    } else {
      hint.style.color = 'var(--text-dim)';
      hint.textContent = '📁 Chưa chọn thư mục lưu — Bấm "Lưu" để chọn thư mục';
    }
  }

  async saveModelWithFolderLogic(modelName, forceChooseFolder = false) {
    const cleanName = (modelName && modelName.trim()) ? modelName.trim() : this.activeModelName;
    const existingPath = this.getModelExternalPath(this.activeModelId);

    // First-time save of a new/unsaved model OR explicit "Chọn nơi lưu..." -> open folder/file dialog FIRST, then persist!
    if (forceChooseFolder || !existingPath) {
      const ok = await this.saveFullRobotModel(cleanName, false);
      if (!ok) return false;
      const slug = this.activeModelId || 'robot_model';
      return await this.exportCurrentModelBundle(`${slug}.robot.json`, false);
    }

    const ok = await this.saveFullRobotModel(cleanName, false);
    if (!ok) return false;

    // Already has a chosen file path on disk -> update it directly
    try {
      const saveRes = await fetch(`/api/models/${encodeURIComponent(this.activeModelId)}/export_to_path`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ path: existingPath })
      });
      const saveData = await saveRes.json();
      if (saveRes.ok && saveData.success) {
        this.setModelExternalPath(this.activeModelId, saveData.path);
        this.app?.updateHUDStatus(`💾 Đã cập nhật: ${saveData.path}`, 'normal');
        this.app?.toast?.(`💾 Đã lưu cập nhật vào: ${saveData.path}`, 'success', 3200);
        return true;
      }
    } catch (_) {}

    // Fallback if previous path is no longer writable: prompt user to pick folder again
    const slug = this.activeModelId || 'robot_model';
    return await this.exportCurrentModelBundle(`${slug}.robot.json`, false);
  }

  setupListeners() {
    // Single Part STL File Picker (triggered from Part Tree or 3D Part Inspector or File Menu)
    const singleStlInput = document.getElementById('input-single-part-stl');
    if (singleStlInput) {
      singleStlInput.onchange = async (e) => {
        const file = e.target.files?.[0];
        if (!file) return;
        const linkIdx = this.targetLinkForFilePicker;
        await this.importSTLForSinglePart(linkIdx, file);
        singleStlInput.value = '';
      };
    }

    // Header Robot Model Select Dropdown
    const modelSelect = document.getElementById('robot-model-select');
    if (modelSelect) {
      modelSelect.onchange = async (e) => {
        const selectedId = e.target.value;
        if (selectedId) {
          await this.activateRobotModel(selectedId);
        }
      };
    }

    // Workcell CAD Modal
    const modalCAD = document.getElementById('modal-workcell-cad');
    const btnOpenCad = document.getElementById('btn-open-cad-modal');
    if (btnOpenCad) {
      btnOpenCad.onclick = () => { modalCAD.style.display = 'flex'; };
    }
    const btnCloseCad = document.getElementById('btn-close-cad-modal');
    if (btnCloseCad) {
      btnCloseCad.onclick = () => { modalCAD.style.display = 'none'; };
    }
    const btnAddCadConfirm = document.getElementById('btn-add-cad-confirm');
    if (btnAddCadConfirm) {
      btnAddCadConfirm.onclick = () => {
        this.loadWorkcellCADFromInput();
        modalCAD.style.display = 'none';
      };
    }
  }

  promptImportSTLForPart(linkIndex) {
    this.targetLinkForFilePicker = linkIndex;
    const inp = document.getElementById('input-single-part-stl');
    if (inp) inp.click();
  }

  async importSTLForSinglePart(linkIndex, file) {
    try {
      const buf = await file.arrayBuffer();
      const geom = this.loader.parse(buf);
      this.pendingFiles[linkIndex] = file;

      // Giữ nguyên 100% gốc tọa độ của file STL khi xuất từ CAD (align_mode = 'cad')
      if (this.robot.linkOffsets[linkIndex]) {
        this.robot.linkOffsets[linkIndex].coord_mode = "world_abs";
        this.robot.linkOffsets[linkIndex].align_mode = "cad";
        this.robot.linkOffsets[linkIndex].dx = 0;
        this.robot.linkOffsets[linkIndex].dy = 0;
        this.robot.linkOffsets[linkIndex].dz = 0;
        this.robot.linkOffsets[linkIndex].rx = 0;
        this.robot.linkOffsets[linkIndex].ry = 0;
        this.robot.linkOffsets[linkIndex].rz = 0;
        this.robot.linkOffsets[linkIndex].pivot_dx = 0;
        this.robot.linkOffsets[linkIndex].pivot_dy = 0;
        this.robot.linkOffsets[linkIndex].pivot_dz = 0;
        this.robot.linkOffsets[linkIndex].pivot_rx = 0;
        this.robot.linkOffsets[linkIndex].pivot_ry = 0;
        this.robot.linkOffsets[linkIndex].pivot_rz = 0;
        this.robot.linkOffsets[linkIndex].scale = 1.0;
        this.robot.linkOffsets[linkIndex].scale_xyz = null;
      }
      this.robot.replaceLinkMesh(linkIndex, geom, file.name);

      // Immediately upload & save to active model on backend so it's persisted
      const upRes = await fetch(
        `/api/models/${encodeURIComponent(this.activeModelId)}/stl/${linkIndex}?filename=${encodeURIComponent(file.name)}`,
        {
          method: 'POST',
          headers: { 'Content-Type': 'application/octet-stream' },
          body: buf
        }
      );
      const upData = await upRes.json();
      if (upData.success) {
        this.savedStlInfo[String(linkIndex)] = { filename: upData.filename, url: upData.url };
        this.robot.linkOffsets[linkIndex].stl_file = upData.filename;
        this.pendingFiles[linkIndex] = null;
      } else {
        alert(`⚠️ Không thể lưu file STL "${file.name}" lên server: ${upData.error || 'Lỗi không xác định'}`);
      }

      await this.refreshModelListDropdown();
      if (this.app) {
        this.app.selectRobotPart(linkIndex);
        this.app.renderPartTreeList();
        this.app.updateHUDStatus(`Đã gắn STL "${file.name}" vào Part ${linkIndex}`, 'normal');
      }
    } catch (err) {
      alert(`Lỗi khi nạp file STL (${file.name}): ` + err.message);
    }
  }

  async createNewRobotModel() {
    const newName = prompt('Nhập tên cho Model Cánh Tay Robot mới:', 'Robot 6-DOF Mới');
    if (!newName || !newName.trim()) return;

    // Standard upright 6-DOF industrial arm dimensions for physical prototyping (mm & deg)
    const freshDH = [
      { joint: 1, name: "J1 (Đế xoay)",       a: 25.0,  alpha_deg: 90.0,  d: 120.0, offset_deg: 0.0,  min_deg: -170.0, max_deg: 170.0, jx: 0.0, jy: 0.0, jz: 0.0, rot_axis: "z" },
      { joint: 2, name: "J2 (Cánh tay trên)", a: 160.0, alpha_deg: 0.0,   d: 0.0,   offset_deg: 90.0, min_deg: -110.0, max_deg: 110.0, jx: 0.0, jy: 0.0, jz: 0.0, rot_axis: "y" },
      { joint: 3, name: "J3 (Khuỷu tay)",     a: 0.0,   alpha_deg: 90.0,  d: 0.0,   offset_deg: 0.0,  min_deg: -150.0, max_deg: 150.0, jx: 0.0, jy: 0.0, jz: 0.0, rot_axis: "y" },
      { joint: 4, name: "J4 (Cẳng tay)",      a: 0.0,   alpha_deg: -90.0, d: 180.0, offset_deg: 0.0,  min_deg: -180.0, max_deg: 180.0, jx: 0.0, jy: 0.0, jz: 0.0, rot_axis: "z" },
      { joint: 5, name: "J5 (Cổ tay)",        a: 0.0,   alpha_deg: 90.0,  d: 0.0,   offset_deg: 0.0,  min_deg: -120.0, max_deg: 120.0, jx: 0.0, jy: 0.0, jz: 0.0, rot_axis: "y" },
      { joint: 6, name: "J6 (Mặt bích)",      a: 0.0,   alpha_deg: 0.0,   d: 65.0,  offset_deg: 0.0,  min_deg: -360.0, max_deg: 360.0, jx: 0.0, jy: 0.0, jz: 0.0, rot_axis: "z" }
    ];
    const freshTCP = { x: 0, y: 0, z: 65, roll: 0, pitch: 0, yaw: 0 };
    const zeroSimHome = [0, 0, 0, 0, 0, 0];

    // Reset simHomeOffsets to ZERO for this new prototype so the arm stands straight & clean!
    this.robot.hasCustomSimHome = true;
    this.robot.setSimHomeOffsets(zeroSimHome);
    this.robot.updateDHTable(freshDH);
    this.robot.setTCPOffset(freshTCP);
    this.robot.resetToDefaultMeshes();
    this.robot.selectPart(-1);
    this.robot.setDHJointAxesVisible(false);
    const chkDhAxes = document.getElementById('chk-show-dh-axes');
    if (chkDhAxes) chkDhAxes.checked = false;
    this.robot.setJointAngles([0, 0, 0, 0, 0, 0]);
    this.savedStlInfo = {};
    this.pendingFiles = [null, null, null, null, null, null, null];

    const res = await fetch('/api/models/save', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        model_id: null,
        model_name: newName.trim(),
        dh_table: this.robot.dhTable,
        link_offsets: this.robot.linkOffsets,
        tcp_offset: freshTCP,
        sim_home_offsets: zeroSimHome,
        copy_stls_from_active: false,
        workcell_objects: [],
        waypoints: [],
        saved_trajectories: []
      })
    });
    const data = await res.json();
    if (data.success) {
      // Clear any previous path so pressing Save on this new model always opens Choose Folder dialog!
      this.setModelExternalPath(data.model_id, null);
      await this.applyLoadedProfileToScene(data);
      await this.refreshModelListDropdown();
      if (this.app) {
        // Keep all part/joint axes clean; stay on Tab 1 and open the floating DH & TCP window!
        this.robot.selectPart(-1);
        this.robot.setDHJointAxesVisible(false);
        const chkDhAxes = document.getElementById('chk-show-dh-axes');
        if (chkDhAxes) chkDhAxes.checked = false;
        this.app.switchWorkspace('ws-assembly');
        this.app.setDHPanelVisible?.(true);
        this.app.updateHUDStatus(`Đã tạo Model mẫu "${data.model_name}" — chỉnh độ dài a/d & góc ngay trên cửa sổ Bảng DH nổi`, 'normal');
        this.app.toast?.(`Đã tạo "${data.model_name}" — đã mở sẵn cửa sổ Bảng DH & TCP`, 'success', 3600);
      }
    }
  }

  async saveFullRobotModel(modelName, asNewModel = false) {
    try {
      const targetName = (modelName && modelName.trim()) ? modelName.trim() : this.activeModelName;
      const saveRes = await fetch('/api/models/save', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          model_id: asNewModel ? null : this.activeModelId,
          model_name: targetName,
          robot_type: this.robot.robotType || 'articulated_6dof',
          app_to_hw_sign: this.robot.appToHwSign || [-1, 1, -1, 1, -1, 1],
          dh_table: this.robot.dhTable,
          link_offsets: this.robot.linkOffsets,
          tcp_offset: this.robot.tcpOffset,
          copy_stls_from_active: true,
          workcell_objects: this.getWorkcellPayload(),
          waypoints: window.trajectoryManager ? window.trajectoryManager.waypoints : [],
          saved_trajectories: window.trajectoryManager ? window.trajectoryManager.savedTrajectories : []
        })
      });
      const saveData = await saveRes.json();
      if (!saveData.success) throw new Error('Không thể lưu Model');

      const targetModelId = saveData.model_id;
      this.activeModelId = targetModelId;
      this.activeModelName = saveData.model_name;

      // Upload any pending STL files
      for (let i = 0; i <= 6; i++) {
        const file = this.pendingFiles[i];
        if (file) {
          const buf = await file.arrayBuffer();
          const upRes = await fetch(
            `/api/models/${encodeURIComponent(targetModelId)}/stl/${i}?filename=${encodeURIComponent(file.name)}`,
            {
              method: 'POST',
              headers: { 'Content-Type': 'application/octet-stream' },
              body: buf
            }
          );
          const upData = await upRes.json();
          if (upData.success) {
            this.savedStlInfo[String(i)] = { filename: upData.filename, url: upData.url };
            this.robot.linkOffsets[i].stl_file = upData.filename;
          }
          this.pendingFiles[i] = null;
        }
      }

      await this.refreshModelListDropdown();
      if (this.app) {
        this.app.renderPartTreeList();
        this.app.updateHUDStatus(`Đã lưu Model: ${this.activeModelName}`, 'normal');
      }
      return true;
    } catch (err) {
      alert('Lỗi khi lưu Model: ' + err.message);
      return false;
    }
  }

  async refreshModelListDropdown() {
    try {
      const res = await fetch('/api/models');
      if (!res.ok) return;
      const data = await res.json();
      this.activeModelId = data.active_model_id || 'lakrobo6_default';

      const sel = document.getElementById('robot-model-select');
      if (sel && Array.isArray(data.models)) {
        const esc = (s) => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
        sel.innerHTML = data.models.map(m => `
          <option value="${esc(m.id)}" ${m.id === this.activeModelId ? 'selected' : ''}>
            ${esc(m.name)} (${m.stl_count} STL)
          </option>
        `).join('');
        const activeObj = data.models.find(m => m.id === this.activeModelId);
        if (activeObj) {
          this.activeModelName = activeObj.name;
          const nameInput = document.getElementById('assembly-model-name');
          if (nameInput) nameInput.value = activeObj.name;
        }
      }
    } catch (err) {
      console.warn('Failed to refresh model list:', err);
    }
  }

  async activateRobotModel(modelId) {
    try {
      const res = await fetch(`/api/models/${encodeURIComponent(modelId)}`);
      if (!res.ok) return;
      const profile = await res.json();
      await this.applyLoadedProfileToScene(profile);
      await this.refreshModelListDropdown();
      if (this.app) {
        this.app.updateHUDStatus(`Đã nạp Model: ${profile.model_name}`, 'normal');
      }
    } catch (err) {
      alert('Lỗi khi nạp Model Cánh Tay: ' + err.message);
    }
  }

  async applyLoadedProfileToScene(profile) {
    this.activeModelId = profile.model_id || 'lakrobo6_default';
    this.activeModelName = profile.model_name || 'LAKRobo6 Mặc Định';
    this.pendingFiles = [null, null, null, null, null, null, null];

    this.robot.resetToDefaultMeshes();
    this.robot.selectPart(-1);
    this.robot.setDHJointAxesVisible(false);
    const chkDhAxes = document.getElementById('chk-show-dh-axes');
    if (chkDhAxes) chkDhAxes.checked = false;
    this.robot.robotType = profile.robot_type || 'articulated_6dof';
    if (Array.isArray(profile.app_to_hw_sign) && profile.app_to_hw_sign.length >= 6) {
      this.robot.appToHwSign = profile.app_to_hw_sign.slice(0, 6).map(v => (parseFloat(v) < 0 ? -1 : 1));
    } else {
      this.robot.appToHwSign = [-1, 1, -1, 1, -1, 1];
    }

    if (profile.has_custom_sim_home && Array.isArray(profile.sim_home_offsets)) {
      this.robot.hasCustomSimHome = true;
      this.robot.setSimHomeOffsets(profile.sim_home_offsets);
    } else if (Array.isArray(window.serialUI?.getMotorSettings?.()?.sim_home_offset)) {
      this.robot.hasCustomSimHome = false;
      this.robot.setSimHomeOffsets(window.serialUI.getMotorSettings().sim_home_offset);
    }
    if (profile.dh_table && profile.dh_table.length === 6) {
      this.robot.updateDHTable(profile.dh_table);
    }
    if (profile.link_offsets && profile.link_offsets.length === 7) {
      this.robot.updateLinkOffsets(profile.link_offsets);
    }
    if (profile.tcp_offset) {
      this.robot.setTCPOffset(profile.tcp_offset);
    }
    if (this.app && typeof this.app.applyActiveToolFromProfile === 'function') {
      await this.app.applyActiveToolFromProfile(profile.active_tool_id || 'gripper_s3003_mgn7c', false, {
        preserveTcp: !!profile.tcp_offset
      });
    }

    this.savedStlInfo = profile.saved_stls || {};
    const indices = Object.keys(this.savedStlInfo);
    for (const idxStr of indices) {
      const i = parseInt(idxStr, 10);
      const info = this.savedStlInfo[idxStr];
      if (info && info.url) {
        try {
          const stlRes = await fetch(info.url);
          if (stlRes.ok) {
            const buf = await stlRes.arrayBuffer();
            const geometry = this.loader.parse(buf);
            this.robot.replaceLinkMesh(i, geometry, info.filename);
          }
        } catch (e) {
          console.warn(`Failed to load STL for link ${i}:`, e);
        }
      }
    }

    if (profile.link_offsets && profile.link_offsets.length === 7) {
      this.robot.updateLinkOffsets(profile.link_offsets);
    }

    if (Array.isArray(profile.workcell_objects)) {
      await this.restoreWorkcellObjects(profile.workcell_objects);
    } else {
      await this.restoreWorkcellObjects([]);
    }

    if (window.trajectoryManager) {
      window.trajectoryManager.restoreWaypoints(profile.waypoints, this.activeModelId, profile.saved_trajectories);
    }

    const nameInput = document.getElementById('assembly-model-name');
    if (nameInput) nameInput.value = this.activeModelName;
    if (profile.external_path) {
      this.setModelExternalPath(this.activeModelId, profile.external_path);
    } else {
      this.refreshSavePathHint();
    }

    if (this.app) {
      this.app.renderPartTreeList();
      this.app.renderDHEditorTable();
      this.app.syncTCPInputsFromModel();
      this.app.setupFKSliders();
      this.app.syncFromJoints(this.robot.joints);
      this.app.updatePickableObjects();
      if (this.app.selectedPartIndex >= 0) {
        this.app.populateInspectorForPart(this.app.selectedPartIndex);
      }
    }
  }

  async loadSavedProfileFromServer() {
    try {
      await this.refreshModelListDropdown();
      const res = await fetch('/api/robot_profile');
      if (!res.ok) return;
      const profile = await res.json();
      await this.applyLoadedProfileToScene(profile);
    } catch (err) {
      console.warn('Could not load saved profile:', err);
    }
  }

  async deleteSinglePart(linkIndex) {
    try {
      this.robot.deleteSingleLinkMesh(linkIndex);
      delete this.savedStlInfo[String(linkIndex)];
      this.pendingFiles[linkIndex] = null;

      await fetch(`/api/models/${encodeURIComponent(this.activeModelId)}/stl/${linkIndex}`, {
        method: 'DELETE'
      });

      await this.refreshModelListDropdown();
      if (this.app) {
        if (this.app.selectedTargetType === 'robot_link' && this.app.selectedPartIndex === linkIndex) {
          this.app.deselectPart();
        }
        this.app.renderPartTreeList();
        this.app.updatePickableObjects();
        this.app.updateHUDStatus(`🗑 Đã xóa Part ${linkIndex} khỏi màn hình 3D`, 'normal');
      }
    } catch (err) {
      alert('Lỗi khi xóa Part: ' + err.message);
    }
  }

  async clearAllModelParts() {
    try {
      // Remove all workcell objects too
      this.workcellObjects.forEach(o => {
        if (o.mesh) this.scene.remove(o.mesh);
      });
      this.workcellObjects = [];
      this.updateWorkcellUI();

      // Remove all robot 3D meshes
      this.robot.clearAllLinkMeshes();
      this.savedStlInfo = {};
      this.pendingFiles = [null, null, null, null, null, null, null];

      await fetch(`/api/models/${encodeURIComponent(this.activeModelId)}/clear_all`, {
        method: 'POST'
      });

      await this.refreshModelListDropdown();
      if (this.app) {
        this.app.deselectPart();
        this.app.renderPartTreeList();
        this.app.updatePickableObjects();
        this.app.updateHUDStatus('🧹 Đã xóa trắng toàn bộ các khối có sẵn & STL trên màn hình 3D', 'normal');
      }
    } catch (err) {
      alert('Lỗi khi xóa trắng 3D: ' + err.message);
    }
  }

  async restoreDefaultModelBlocks() {
    try {
      const res = await fetch(`/api/models/${encodeURIComponent(this.activeModelId)}/restore_defaults`, {
        method: 'POST'
      });
      const profile = await res.json();
      if (profile.success) {
        await this.applyLoadedProfileToScene(profile);
        await this.refreshModelListDropdown();
        if (this.app) {
          this.app.updateHUDStatus('🔄 Đã hiện lại 7 khối 3D mẫu LAKRobo6', 'normal');
        }
      }
    } catch (err) {
      alert('Lỗi khi khôi phục khối mẫu: ' + err.message);
    }
  }

  async unlistModelFromDropdown(modelId = null) {
    const targetId = modelId || this.activeModelId;
    const removedName = this.activeModelName || targetId;
    try {
      const res = await fetch(`/api/models/${encodeURIComponent(targetId)}/unlist`, { method: 'POST' });
      const profile = await res.json();
      if (!res.ok || !profile.success) {
        const msg = profile.error || profile.detail || 'Không thể xóa Model khỏi danh sách';
        this.app?.toast?.(msg, profile.is_last_default ? 'info' : 'warning', 3200);
        return false;
      }
      await this.applyLoadedProfileToScene(profile);
      await this.refreshModelListDropdown();
      if (this.app) {
        this.app.deselectPart();
        this.app.updateHUDStatus(`📋 Đã xóa "${removedName}" khỏi danh sách (File .json vẫn giữ nguyên)`, 'normal');
        this.app.toast?.(`📋 Đã xóa "${removedName}" khỏi danh sách — file .json trên ổ đĩa vẫn giữ nguyên!`, 'success', 3800);
      }
      return true;
    } catch (err) {
      this.app?.toast?.('Lỗi khi xóa khỏi danh sách: ' + err.message, 'error');
      return false;
    }
  }

  async deleteModelFilePermanently(modelId = null) {
    const targetId = modelId || this.activeModelId;
    const targetName = this.activeModelName || targetId;
    const extPath = this.getModelExternalPath(targetId);

    let confirmMsg = '';
    if (targetId === 'lakrobo6_default') {
      confirmMsg = extPath
        ? `⚠️ DELETE FILE (XÓA HẲN FILE)?\n\n• Xóa vĩnh viễn file đã lưu:\n  ${extPath}\n• Đưa "LAKRobo6 Mặc Định" về cấu hình gốc ban đầu.\n\nBạn có chắc chắn muốn xóa file này khỏi ổ đĩa?`
        : `⚠️ "LAKRobo6 Mặc Định" là model gốc hệ thống (chưa có file .robot.json riêng).\n\nBạn có muốn Reset cấu hình & STL của Model Mặc Định về ban đầu không?`;
    } else {
      const fileLines = extPath
        ? `• File .robot.json:\n  ${extPath}\n• Dữ liệu thư viện: robot_models/${targetId}/model.json`
        : `• File dữ liệu: robot_models/${targetId}/model.json (cùng các STL đã gắn)`;
      confirmMsg = `⚠️ DELETE FILE — XÓA HẲN FILE VĨNH VIỄN?\n\nModel: "${targetName}"\n${fileLines}\n\nThao tác này sẽ xóa hẳn file trên ổ đĩa và KHÔNG THỂ hoàn tác.\n(Nếu chỉ muốn ẩn khỏi danh sách chọn mà giữ lại file .json, hãy bấm "✕ Xóa").`;
    }

    if (!confirm(confirmMsg)) return false;

    try {
      const res = await fetch(`/api/models/${encodeURIComponent(targetId)}/delete_file`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ external_path: extPath || null })
      });
      const profile = await res.json();
      if (!res.ok || !profile.success) {
        throw new Error(profile.error || profile.detail || `HTTP ${res.status}`);
      }
      this.setModelExternalPath(targetId, null);
      await this.applyLoadedProfileToScene(profile);
      await this.refreshModelListDropdown();
      if (this.app) {
        this.app.deselectPart();
        const delCount = Array.isArray(profile.deleted_files) ? profile.deleted_files.length : 0;
        const msg = targetId === 'lakrobo6_default' && !extPath
          ? '🔄 Đã khôi phục Model Mặc Định về ban đầu'
          : `🗑 Đã xóa vĩnh viễn file của "${targetName}" khỏi ổ đĩa${delCount ? ` (${delCount} file)` : ''}`;
        this.app.updateHUDStatus(msg, 'normal');
        this.app.toast?.(msg, 'success', 4000);
      }
      return true;
    } catch (err) {
      this.app?.toast?.('Lỗi khi xóa hẳn file model: ' + err.message, 'error');
      return false;
    }
  }

  async deleteOrResetModel(modelId) {
    return await this.unlistModelFromDropdown(modelId);
  }

  async getLibraryPaths() {
    try {
      const res = await fetch('/api/paths');
      if (res.ok) return await res.json();
    } catch (_) {}
    return null;
  }

  async openLibraryFolder() {
    try {
      if (window.pywebview?.api?.open_library_folder) {
        const p = await window.pywebview.api.open_library_folder();
        if (p) {
          this.app?.toast?.(`Đã mở thư mục: ${p}`, 'info');
          return;
        }
      }
      const res = await fetch('/api/open_folder', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ target: 'models' })
      });
      const data = await res.json();
      if (data.success) {
        this.app?.toast?.(`Đã mở thư mục: ${data.path}`, 'info');
      } else {
        this.app?.toast?.(`Không thể mở thư mục: ${data.error || ''}`, 'error');
      }
    } catch (err) {
      this.app?.toast?.('Lỗi mở thư mục thư viện: ' + err.message, 'error');
    }
  }

  async promptOpenModelBundle() {
    // In PyWebView (.exe), open native Windows dialog starting RIGHT inside user_data/robot_models/
    if (window.pywebview?.api?.open_file_dialog) {
      const paths = await this.getLibraryPaths();
      const chosenPath = await window.pywebview.api.open_file_dialog(paths?.models_dir || '');
      if (!chosenPath) return;
      try {
        const res = await fetch('/api/models/import_from_path', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ path: chosenPath })
        });
        const profile = await res.json();
        if (!res.ok || !profile.success) {
          throw new Error(profile.detail || profile.error || `HTTP ${res.status}`);
        }
        await this.applyLoadedProfileToScene(profile);
        this.setModelExternalPath(profile.model_id, chosenPath);
        await this.refreshModelListDropdown();
        this.app?.toast?.(`Đã nạp model "${profile.model_name}"`, 'success');
      } catch (err) {
        this.app?.toast?.('Lỗi mở file model: ' + err.message, 'error');
      }
      return;
    }
    document.getElementById('input-import-profile')?.click();
  }

  async exportCurrentModelBundle(suggestedFilename = null, skipPreSave = false) {
    try {
      const defaultName = suggestedFilename || `${this.activeModelId || 'robot_model'}.robot.json`;

      // 1. Native Windows Save As dialog (defaults to exports_dir instead of internal robot_models DB folder!)
      if (window.pywebview?.api?.save_file_dialog) {
        const paths = await this.getLibraryPaths();
        let lastDir = '';
        try { lastDir = localStorage.getItem('lakrobo6_last_save_dir') || ''; } catch (_) {}
        const initDir = lastDir || paths?.exports_dir || paths?.user_data_dir || '';
        const rawChosen = await window.pywebview.api.save_file_dialog(defaultName, initDir);
        const chosenPath = Array.isArray(rawChosen) ? rawChosen[0] : rawChosen;
        if (!chosenPath || typeof chosenPath !== 'string') {
          this.app?.toast?.('Đã hủy chọn thư mục lưu file', 'info');
          return false;
        }
        // Save internal state AFTER dialog closes so even if folders were modified in Explorer while dialog was open, model.json is fresh!
        const nameVal = document.getElementById('assembly-model-name')?.value?.trim() || this.activeModelName;
        await this.saveFullRobotModel(nameVal, false);

        const saveRes = await fetch(`/api/models/${encodeURIComponent(this.activeModelId)}/export_to_path`, {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ path: chosenPath })
        });
        const saveData = await saveRes.json();
        if (!saveRes.ok || !saveData.success) {
          const detailMsg = saveData.error || (typeof saveData.detail === 'string' ? saveData.detail : JSON.stringify(saveData.detail || ''));
          throw new Error(detailMsg || 'Không thể ghi file vào đường dẫn đã chọn');
        }
        this.setModelExternalPath(this.activeModelId, saveData.path);
        this.app?.updateHUDStatus(`💾 Đã lưu: ${saveData.path}`, 'normal');
        this.app?.toast?.(`💾 Đã lưu file thành công tại: ${saveData.path}`, 'success', 4200);
        return true;
      }

      if (!skipPreSave) {
        await this.saveFullRobotModel(this.activeModelName, false);
      }

      // 2. Fetch bundle for Browser Save As / fallback download
      const res = await fetch(`/api/models/${encodeURIComponent(this.activeModelId)}/export_bundle`);
      if (!res.ok) throw new Error('Không thể xuất gói dữ liệu model');
      const bundle = await res.json();
      const jsonText = JSON.stringify(bundle, null, 2);

      if (typeof window.showSaveFilePicker === 'function') {
        try {
          const handle = await window.showSaveFilePicker({
            suggestedName: defaultName,
            types: [{
              description: 'LAKRobo6 Robot Model (.robot.json)',
              accept: { 'application/json': ['.robot.json', '.json'] }
            }]
          });
          const writable = await handle.createWritable();
          await writable.write(jsonText);
          await writable.close();
          this.setModelExternalPath(this.activeModelId, handle.name);
          this.app?.toast?.(`💾 Đã lưu file "${handle.name}"`, 'success', 3500);
          return true;
        } catch (pickerErr) {
          if (pickerErr && pickerErr.name === 'AbortError') return false;
          // fall through to anchor download if picker not permitted
        }
      }

      // 3. Fallback anchor download
      const blob = new Blob([jsonText], { type: 'application/json' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = defaultName;
      a.click();
      setTimeout(() => URL.revokeObjectURL(url), 1000);
      this.app?.toast?.(`Đã xuất file "${defaultName}"`, 'success');
      return true;
    } catch (err) {
      this.app?.toast?.('Lỗi lưu file: ' + err.message, 'error');
      return false;
    }
  }

  async importModelBundleFile(file) {
    try {
      const text = await file.text();
      const data = JSON.parse(text);
      const res = await fetch('/api/models/import_bundle', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(data)
      });
      const profile = await res.json();
      if (profile.success) {
        this.setModelExternalPath(profile.model_id, null);
        await this.applyLoadedProfileToScene(profile);
        await this.refreshModelListDropdown();
        alert(`✅ Đã nạp thành công toàn bộ cơ cấu cánh tay "${profile.model_name}"!`);
      }
    } catch (err) {
      alert('Lỗi khi nạp file cánh tay (.robot.json): ' + err.message);
    }
  }

  /* --------- Workcell 3D Objects --------- */
  _arrayBufferToBase64(buffer) {
    const bytes = new Uint8Array(buffer);
    let binary = '';
    const chunkSize = 0x8000;
    for (let i = 0; i < bytes.length; i += chunkSize) {
      binary += String.fromCharCode.apply(null, bytes.subarray(i, i + chunkSize));
    }
    return btoa(binary);
  }

  _base64ToArrayBuffer(b64) {
    const binary = atob(b64);
    const bytes = new Uint8Array(binary.length);
    for (let i = 0; i < binary.length; i++) {
      bytes[i] = binary.charCodeAt(i);
    }
    return bytes.buffer;
  }

  getWorkcellPayload() {
    const d = (rad) => Math.round(THREE.MathUtils.radToDeg(rad) * 100) / 100;
    const r2 = (v) => Math.round(v * 100) / 100;
    const tmpEuler = new THREE.Euler();
    return this.workcellObjects
      .filter(o => o.mesh && (o.stl_b64 || o.stl_file || o.kind === 'box' || o.kind === 'cylinder'))
      .map(o => {
        // If a workpiece is temporarily parented to TCP during playback, persist its resting home pose (never local TCP offset!).
        const useHome = o.is_workpiece && o.mesh.parent !== this.scene && o.homePos;
        const p = useHome ? o.homePos : o.mesh.position;
        const q = useHome ? (o.homeQuat || o.mesh.quaternion) : o.mesh.quaternion;
        tmpEuler.setFromQuaternion(q, 'XYZ');
        return {
          name: o.name,
          kind: o.kind || 'stl',
          dims: o.dims || null,
          stl_file: o.stl_file || null,
          stl_b64: o.stl_file ? null : (o.stl_b64 || null),
          auto_center: !!o.auto_center,
          pos: [r2(p.x), r2(-p.z), r2(p.y)],
          rot_deg: [d(tmpEuler.x), d(-tmpEuler.z), d(tmpEuler.y)],
          scale: r2(o.mesh.scale.x || 1.0),
          // Per-axis scale in Robotics Z-up order: [Sx, Sy, Sz] = [three.x, three.z, three.y]
          scale_xyz: [r2(o.mesh.scale.x || 1.0), r2(o.mesh.scale.z || 1.0), r2(o.mesh.scale.y || 1.0)],
          is_workpiece: !!o.is_workpiece
        };
      });
  }

  async saveWorkcellToServer() {
    try {
      await fetch('/api/dh_config', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          dh_table: this.robot.dhTable,
          link_offsets: this.robot.linkOffsets,
          tcp_offset: this.robot.tcpOffset,
          workcell_objects: this.getWorkcellPayload(),
          save_to_disk: true
        })
      });
    } catch (err) {
      console.warn('Failed to persist workcell objects:', err);
    }
  }

  addPrimitiveBox(isWorkpiece = false) {
    const idx = this.workcellObjects.length + 1;
    const name = isWorkpiece ? `Phoi_Hop_${idx}` : `Hop_Can_${idx}`;
    const w = isWorkpiece ? 45 : 70;
    const d = isWorkpiece ? 45 : 70;
    const h = isWorkpiece ? 45 : 180;
    // Three.js BoxGeometry(X=w, Y=h_up, Z=d)
    const geometry = new THREE.BoxGeometry(w, h, d);
    const material = new THREE.MeshStandardMaterial({
      color: isWorkpiece ? 0x10b981 : 0xf59e0b,
      roughness: 0.4,
      metalness: 0.15,
      transparent: true,
      opacity: isWorkpiece ? 0.92 : 0.85
    });
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.set(isWorkpiece ? 200 : 190, h / 2, isWorkpiece ? -60 : -100);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.name = `PRIM_${name}`;
    mesh.userData = { workcellIndex: this.workcellObjects.length };
    this.scene.add(mesh);
    this.workcellObjects.push({
      name, kind: 'box', dims: { w, d, h }, mesh, stl_b64: null, auto_center: true,
      is_workpiece: !!isWorkpiece,
      homePos: mesh.position.clone(),
      homeQuat: mesh.quaternion.clone()
    });
    this.updateWorkcellUI();
    this.refreshSafetyEnvelope();
    this.saveWorkcellToServer();
    if (this.app) {
      this.app.updatePickableObjects();
      this.app.selectWorkcellObject(this.workcellObjects.length - 1);
      if (isWorkpiece) this.app.selectWorkpieceForInteraction?.(this.workcellObjects.length - 1);
      this.app.toast?.(`Đã thêm ${name} (kéo Gizmo để đặt vị trí)`, 'success');
    }
  }

  addPrimitiveCylinder(isWorkpiece = false) {
    const idx = this.workcellObjects.length + 1;
    const name = isWorkpiece ? `Phoi_Tru_${idx}` : `Tru_Can_${idx}`;
    const radius = isWorkpiece ? 20 : 38;
    const h = isWorkpiece ? 55 : 210;
    const geometry = new THREE.CylinderGeometry(radius, radius, h, 28);
    const material = new THREE.MeshStandardMaterial({
      color: isWorkpiece ? 0x10b981 : 0xf97316,
      roughness: 0.38,
      metalness: 0.2,
      transparent: true,
      opacity: isWorkpiece ? 0.92 : 0.85
    });
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.set(isWorkpiece ? 200 : 180, h / 2, isWorkpiece ? 60 : -110);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    mesh.name = `PRIM_${name}`;
    mesh.userData = { workcellIndex: this.workcellObjects.length };
    this.scene.add(mesh);
    this.workcellObjects.push({
      name, kind: 'cylinder', dims: { radius, h }, mesh, stl_b64: null, auto_center: true,
      is_workpiece: !!isWorkpiece,
      homePos: mesh.position.clone(),
      homeQuat: mesh.quaternion.clone()
    });
    this.updateWorkcellUI();
    this.refreshSafetyEnvelope();
    this.saveWorkcellToServer();
    if (this.app) {
      this.app.updatePickableObjects();
      this.app.selectWorkcellObject(this.workcellObjects.length - 1);
      if (isWorkpiece) this.app.selectWorkpieceForInteraction?.(this.workcellObjects.length - 1);
      this.app.toast?.(`Đã thêm ${name} (kéo Gizmo để đặt vị trí)`, 'success');
    }
  }

  setSafetyEnvelopeVisible(visible) {
    this.showSafetyEnv = !!visible;
    this.refreshSafetyEnvelope();
  }

  refreshSafetyEnvelope() {
    if (this.safetyEnvGroup) {
      this.scene.remove(this.safetyEnvGroup);
      this.safetyEnvGroup.traverse((c) => {
        if (c.geometry) c.geometry.dispose();
        if (c.material) c.material.dispose();
      });
      this.safetyEnvGroup = null;
    }
    if (!this.showSafetyEnv || this.workcellObjects.length === 0) return;

    const margin = window.trajectoryManager?.getAvoidanceSettings?.().safety_margin_mm ?? 15;
    const group = new THREE.Group();
    group.name = 'SafetyEnvelopeOverlay';
    const envMat = new THREE.MeshBasicMaterial({
      color: 0xfbbf24,
      wireframe: true,
      transparent: true,
      opacity: 0.35,
      depthWrite: false
    });

    const obsList = this.getWorkcellObstaclesAABB();
    obsList.forEach((obs) => {
      if (obs.type === 'cylinder') {
        const r = (obs.radius || 30) + margin;
        const h = (obs.z_max - obs.z_min) + margin * 2;
        const geo = new THREE.CylinderGeometry(r, r, Math.max(10, h), 20);
        const m = new THREE.Mesh(geo, envMat);
        m.position.set(obs.center[0], (obs.z_min + obs.z_max) / 2, -obs.center[1]);
        group.add(m);
      } else {
        const sx = (obs.max[0] - obs.min[0]) + margin * 2;
        const sy = (obs.max[1] - obs.min[1]) + margin * 2;
        const sz = (obs.max[2] - obs.min[2]) + margin * 2;
        const geo = new THREE.BoxGeometry(Math.max(5, sx), Math.max(5, sz), Math.max(5, sy));
        const m = new THREE.Mesh(geo, envMat);
        m.position.set(
          (obs.min[0] + obs.max[0]) / 2,
          (obs.min[2] + obs.max[2]) / 2,
          -(obs.min[1] + obs.max[1]) / 2
        );
        group.add(m);
      }
    });

    this.scene.add(group);
    this.safetyEnvGroup = group;
  }

  async restoreWorkcellObjects(items) {
    this.workcellObjects.forEach(o => {
      if (o.mesh) this.scene.remove(o.mesh);
    });
    this.workcellObjects = [];

    if (Array.isArray(items)) {
      const r = (deg) => THREE.MathUtils.degToRad(deg || 0);
      for (const item of items) {
        if (!item) continue;
        const kind = item.kind || 'stl';
        const pos = item.pos || [0, 0, 0];
        const rot = item.rot_deg || [0, 0, 0];
        const sc = item.scale || 1.0;
        const sxyz = (Array.isArray(item.scale_xyz) && item.scale_xyz.length >= 3)
          ? [Math.max(0.05, parseFloat(item.scale_xyz[0]) || 1), Math.max(0.05, parseFloat(item.scale_xyz[1]) || 1), Math.max(0.05, parseFloat(item.scale_xyz[2]) || 1)]
          : [sc, sc, sc];

        if (kind === 'box' && item.dims) {
          const { w = 70, d = 70, h = 180 } = item.dims;
          const isWp = !!item.is_workpiece;
          const mesh = new THREE.Mesh(
            new THREE.BoxGeometry(w, h, d),
            new THREE.MeshStandardMaterial({ color: isWp ? 0x10b981 : 0xf59e0b, roughness: 0.45, metalness: 0.15, transparent: true, opacity: isWp ? 0.92 : 0.85 })
          );
          mesh.position.set(pos[0] || 0, pos[2] || 0, -(pos[1] || 0));
          mesh.rotation.set(r(rot[0]), r(rot[2]), r(-(rot[1] || 0)));
          mesh.scale.set(sxyz[0], sxyz[2], sxyz[1]);
          mesh.castShadow = true;
          mesh.receiveShadow = true;
          mesh.name = `PRIM_${item.name || 'box'}`;
          mesh.userData = { workcellIndex: this.workcellObjects.length };
          this.scene.add(mesh);
          this.workcellObjects.push({
            name: item.name || 'Hop_Can', kind: 'box', dims: item.dims, mesh, stl_b64: null, stl_file: null, auto_center: true,
            is_workpiece: isWp, homePos: mesh.position.clone(), homeQuat: mesh.quaternion.clone()
          });
          continue;
        }

        if (kind === 'cylinder' && item.dims) {
          const { radius = 38, h = 210 } = item.dims;
          const isWp = !!item.is_workpiece;
          const mesh = new THREE.Mesh(
            new THREE.CylinderGeometry(radius, radius, h, 28),
            new THREE.MeshStandardMaterial({ color: isWp ? 0x10b981 : 0xf97316, roughness: 0.4, metalness: 0.2, transparent: true, opacity: isWp ? 0.92 : 0.85 })
          );
          mesh.position.set(pos[0] || 0, pos[2] || 0, -(pos[1] || 0));
          mesh.rotation.set(r(rot[0]), r(rot[2]), r(-(rot[1] || 0)));
          mesh.scale.set(sxyz[0], sxyz[2], sxyz[1]);
          mesh.castShadow = true;
          mesh.receiveShadow = true;
          mesh.name = `PRIM_${item.name || 'cyl'}`;
          mesh.userData = { workcellIndex: this.workcellObjects.length };
          this.scene.add(mesh);
          this.workcellObjects.push({
            name: item.name || 'Tru_Can', kind: 'cylinder', dims: item.dims, mesh, stl_b64: null, stl_file: null, auto_center: true,
            is_workpiece: isWp, homePos: mesh.position.clone(), homeQuat: mesh.quaternion.clone()
          });
          continue;
        }

        let buf = null;
        if (item.stl_url) {
          try {
            const wcRes = await fetch(item.stl_url);
            if (wcRes.ok) buf = await wcRes.arrayBuffer();
          } catch (e) {
            console.warn('Could not fetch external workcell STL:', item.stl_url, e);
          }
        }
        if (!buf && item.stl_b64) {
          try {
            buf = this._base64ToArrayBuffer(item.stl_b64);
          } catch (e) {
            console.warn('Invalid base64 workcell STL:', item.name, e);
          }
        }
        if (!buf) continue;

        try {
          const geometry = this.loader.parse(buf);
          geometry.rotateX(-Math.PI / 2);
          geometry.computeVertexNormals();
          if (item.auto_center) geometry.center();

          const material = new THREE.MeshStandardMaterial({
            color: 0x94a3b8,
            roughness: 0.6,
            metalness: 0.2
          });
          const mesh = new THREE.Mesh(geometry, material);
          mesh.position.set(pos[0] || 0, pos[2] || 0, -(pos[1] || 0));
          mesh.rotation.set(r(rot[0]), r(rot[2]), r(-(rot[1] || 0)));
          mesh.scale.set(sxyz[0], sxyz[2], sxyz[1]);
          mesh.castShadow = true;
          mesh.receiveShadow = true;
          mesh.name = `CAD_${item.name || 'object.stl'}`;

          const idx = this.workcellObjects.length;
          mesh.userData = { workcellIndex: idx };
          this.scene.add(mesh);
          this.workcellObjects.push({
            name: item.name || `object_${idx + 1}.stl`,
            kind: 'stl',
            mesh: mesh,
            stl_file: item.stl_file || null,
            stl_b64: item.stl_file ? null : (item.stl_b64 || null),
            auto_center: !!item.auto_center,
            is_workpiece: !!item.is_workpiece,
            homePos: mesh.position.clone(),
            homeQuat: mesh.quaternion.clone()
          });
          if (item.is_workpiece && mesh.material) {
            mesh.material.color.setHex(0x10b981);
          }
        } catch (err) {
          console.warn('Failed to restore workcell object:', item.name, err);
        }
      }
    }

    this.updateWorkcellUI();
    this.refreshSafetyEnvelope();
    if (this.app) this.app.updatePickableObjects();
  }

  loadWorkcellCADFromInput() {
    const fileInput = document.getElementById('cad-object-file');
    if (!fileInput || !fileInput.files || !fileInput.files[0]) {
      alert("Vui lòng chọn 1 file STL!");
      return;
    }

    const file = fileInput.files[0];
    const posX = parseFloat(document.getElementById('cad-pos-x')?.value) || 0;
    const posY = parseFloat(document.getElementById('cad-pos-y')?.value) || 0;
    const posZ = parseFloat(document.getElementById('cad-pos-z')?.value) || 0;
    const rotX = parseFloat(document.getElementById('cad-rot-x')?.value) || 0;
    const rotY = parseFloat(document.getElementById('cad-rot-y')?.value) || 0;
    const rotZ = parseFloat(document.getElementById('cad-rot-z')?.value) || 0;
    const scale = parseFloat(document.getElementById('cad-scale')?.value) || 1.0;
    const autoCenter = document.getElementById('cad-auto-center')?.checked || false;

    const reader = new FileReader();
    reader.onload = (e) => {
      try {
        const stlB64 = this._arrayBufferToBase64(e.target.result);
        const geometry = this.loader.parse(e.target.result);
        geometry.rotateX(-Math.PI / 2);
        geometry.computeVertexNormals();
        if (autoCenter) {
          geometry.center();
        }

        const material = new THREE.MeshStandardMaterial({
          color: 0x94a3b8,
          roughness: 0.6,
          metalness: 0.2
        });

        const mesh = new THREE.Mesh(geometry, material);
        const r = (deg) => THREE.MathUtils.degToRad(deg);
        mesh.position.set(posX, posZ, -posY);
        mesh.rotation.set(r(rotX), r(rotZ), r(-rotY));
        mesh.scale.set(scale, scale, scale);
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        mesh.name = `CAD_${file.name}`;

        const idx = this.workcellObjects.length;
        mesh.userData = { workcellIndex: idx };

        this.scene.add(mesh);
        this.workcellObjects.push({ name: file.name, kind: 'stl', mesh: mesh, stl_b64: stlB64, auto_center: autoCenter });

        this.updateWorkcellUI();
        this.refreshSafetyEnvelope();
        this.saveWorkcellToServer();
        if (this.app) {
          this.app.updatePickableObjects();
          this.app.toast?.(`Đã nạp vật cản STL "${file.name}"`, 'success');
        }
      } catch (err) {
        alert("Lỗi đọc file STL: " + err.message);
      }
    };
    reader.readAsArrayBuffer(file);
  }

  importWorkpieceSTL(file) {
    if (!file) return;
    const reader = new FileReader();
    reader.onload = (e) => {
      try {
        const stlB64 = this._arrayBufferToBase64(e.target.result);
        const geometry = this.loader.parse(e.target.result);
        geometry.rotateX(-Math.PI / 2);
        geometry.computeVertexNormals();
        geometry.computeBoundingBox();
        const bb = geometry.boundingBox;
        // Center X/Z and place bottom at Y=0
        if (bb) {
          const cx = (bb.min.x + bb.max.x) * 0.5;
          const cz = (bb.min.z + bb.max.z) * 0.5;
          geometry.translate(-cx, -bb.min.y, -cz);
        }
        const material = new THREE.MeshStandardMaterial({
          color: 0x10b981,
          roughness: 0.4,
          metalness: 0.2,
          transparent: true,
          opacity: 0.92
        });
        const mesh = new THREE.Mesh(geometry, material);
        mesh.position.set(200, 0, 0);
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        mesh.name = `WP_${file.name}`;
        const idx = this.workcellObjects.length;
        mesh.userData = { workcellIndex: idx };
        this.scene.add(mesh);
        this.workcellObjects.push({
          name: file.name, kind: 'stl', mesh, stl_b64: stlB64, auto_center: true,
          is_workpiece: true, homePos: mesh.position.clone(), homeQuat: mesh.quaternion.clone()
        });
        this.updateWorkcellUI();
        this.refreshSafetyEnvelope();
        this.saveWorkcellToServer();
        if (this.app) {
          this.app.updatePickableObjects();
          this.app.selectWorkcellObject(idx);
          this.app.selectWorkpieceForInteraction?.(idx);
          this.app.toast?.(`📦 Đã nạp Phôi STL "${file.name}"`, 'success');
        }
      } catch (err) {
        alert("Lỗi đọc file STL: " + err.message);
      }
    };
    reader.readAsArrayBuffer(file);
  }

  snapshotWorkpieceHomePoses() {
    this.workcellObjects.forEach(o => {
      if (!o.is_workpiece || !o.mesh) return;
      if (o.mesh.parent === this.scene) {
        o.homePos = o.mesh.position.clone();
        o.homeQuat = o.mesh.quaternion.clone();
      }
    });
  }

  restoreWorkpieceHomePoses() {
    this.workcellObjects.forEach(o => {
      if (!o.is_workpiece || !o.mesh) return;
      if (o.mesh.parent !== this.scene) {
        this.scene.add(o.mesh);
      }
      if (o.homePos) o.mesh.position.copy(o.homePos);
      if (o.homeQuat) o.mesh.quaternion.copy(o.homeQuat);
      o.mesh.updateMatrixWorld(true);
    });
  }

  updateWorkcellUI() {
    const esc = (s) => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));

    const wpList = document.getElementById('workpiece-objects-list');
    if (wpList) {
      const workpieces = this.workcellObjects.map((o, i) => ({ o, i })).filter(x => x.o.is_workpiece);
      if (workpieces.length === 0) {
        wpList.innerHTML = 'Chưa có Phôi/Vật thao tác. Bấm + Hộp / + Trụ / + STL ở trên.';
      } else {
        wpList.innerHTML = workpieces.map(({ o: obj, i: idx }) => `
          <div class="obstacle-row" style="border-color:rgba(16,185,129,0.3);">
            <div style="display:flex;align-items:center;gap:5px;min-width:0;">
              <span class="obstacle-badge" style="background:rgba(16,185,129,0.2);color:#34d399;">PHÔI</span>
              <span style="overflow:hidden;text-overflow:ellipsis;white-space:nowrap;max-width:105px;color:var(--text-main);">${esc(obj.name)}</span>
            </div>
            <div style="display:flex;gap:3px;flex-shrink:0;">
              <button class="btn btn-primary" style="padding:2px 6px;font-size:10px;" onclick="window.app.selectWorkpieceForInteraction(${idx})" title="Hiện Tool tại phôi này & lập trình quỹ đạo">🎯 Tool</button>
              <button class="btn" style="padding:2px 5px;font-size:10px;" onclick="window.app.selectWorkcellObject(${idx})">Chỉnh</button>
              <button class="btn btn-danger" style="padding:2px 5px;font-size:10px;" onclick="window.stlManager.removeWorkcellObject(${idx})">✕</button>
            </div>
          </div>
        `).join('');
      }
    }

    const list = document.getElementById('workcell-objects-list');
    if (!list) return;
    const obstaclesOnly = this.workcellObjects.map((o, i) => ({ o, i })).filter(x => !x.o.is_workpiece);
    if (obstaclesOnly.length === 0) {
      list.innerHTML = "Chưa có vật cản nào được nạp.";
      return;
    }

    list.innerHTML = obstaclesOnly.map(({ o: obj, i: idx }) => {
      const tag = obj.kind === 'cylinder' ? '<span class="obstacle-badge prim">TRỤ</span>'
                : obj.kind === 'box' ? '<span class="obstacle-badge prim">HỘP</span>'
                : '<span class="obstacle-badge">STL</span>';
      return `
        <div class="obstacle-row">
          <div style="display:flex;align-items:center;gap:5px;min-width:0;">
            ${tag}
            <span style="overflow:hidden;text-overflow:ellipsis;white-space:nowrap;max-width:130px;color:var(--text-main);">${esc(obj.name)}</span>
          </div>
          <div style="display:flex;gap:3px;flex-shrink:0;">
            <button class="btn" style="padding:2px 6px;font-size:10px;" onclick="window.app.selectWorkcellObject(${idx})">Chỉnh</button>
            <button class="btn btn-danger" style="padding:2px 6px;font-size:10px;" onclick="window.stlManager.removeWorkcellObject(${idx})">✕</button>
          </div>
        </div>
      `;
    }).join('');
  }

  removeWorkcellObject(index) {
    if (this.workcellObjects[index]) {
      this.scene.remove(this.workcellObjects[index].mesh);
      this.workcellObjects.splice(index, 1);
      this.workcellObjects.forEach((o, i) => { o.mesh.userData.workcellIndex = i; });
      this.updateWorkcellUI();
      this.refreshSafetyEnvelope();
      this.saveWorkcellToServer();
      if (this.app) {
        this.app.updatePickableObjects();
        this.app.deselectPart();
      }
    }
  }

  /**
   * Builds a collision obstacle dict in Robotics Z-up (mm) for a single workcell object.
   */
  _buildCollisionDict(obj) {
    if (!obj || !obj.mesh) return null;
    obj.mesh.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(obj.mesh);
    const bMin = [
      Math.round(box.min.x * 10) / 10,
      Math.round(-box.max.z * 10) / 10,
      Math.round(box.min.y * 10) / 10
    ];
    const bMax = [
      Math.round(box.max.x * 10) / 10,
      Math.round(-box.min.z * 10) / 10,
      Math.round(box.max.y * 10) / 10
    ];

    if (obj.kind === 'cylinder' && obj.dims) {
      const scR = Math.max(obj.mesh.scale.x || 1.0, obj.mesh.scale.z || 1.0);
      return {
        name: obj.name,
        type: 'cylinder',
        is_workpiece: !!obj.is_workpiece,
        center: [
          Math.round(obj.mesh.position.x * 10) / 10,
          Math.round(-obj.mesh.position.z * 10) / 10,
          bMin[2]
        ],
        radius: Math.round(obj.dims.radius * scR * 10) / 10,
        z_min: bMin[2],
        z_max: bMax[2],
        min: bMin,
        max: bMax
      };
    }

    if (obj.kind === 'box') {
      const hasRot = Math.abs(obj.mesh.rotation.x) > 1e-3 || Math.abs(obj.mesh.rotation.y) > 1e-3 || Math.abs(obj.mesh.rotation.z) > 1e-3;
      if (hasRot && obj.dims) {
        // Send exact 3D Oriented Bounding Box (OBB) in Robotics Z-up coordinates!
        const { w = 70, d = 70, h = 180 } = obj.dims;
        const hx = (w * (obj.mesh.scale.x || 1)) / 2;
        const hy = (d * (obj.mesh.scale.z || 1)) / 2;
        const hz = (h * (obj.mesh.scale.y || 1)) / 2;
        const q = obj.mesh.quaternion;
        const axX = new THREE.Vector3(1, 0, 0).applyQuaternion(q);
        const axY = new THREE.Vector3(0, 0, -1).applyQuaternion(q);
        const axZ = new THREE.Vector3(0, 1, 0).applyQuaternion(q);
        const toRobArr = (v) => [Math.round(v.x * 10000) / 10000, Math.round(-v.z * 10000) / 10000, Math.round(v.y * 10000) / 10000];
        return {
          name: obj.name,
          type: 'obb',
          is_workpiece: !!obj.is_workpiece,
          center: [
            Math.round(obj.mesh.position.x * 10) / 10,
            Math.round(-obj.mesh.position.z * 10) / 10,
            Math.round(obj.mesh.position.y * 10) / 10
          ],
          half_extents: [Math.round(hx * 10) / 10, Math.round(hy * 10) / 10, Math.round(hz * 10) / 10],
          axes: [toRobArr(axX), toRobArr(axY), toRobArr(axZ)],
          min: bMin,
          max: bMax
        };
      }
      return {
        name: obj.name,
        type: 'box',
        is_workpiece: !!obj.is_workpiece,
        min: bMin,
        max: bMax
      };
    }

    const matWorld = obj.mesh.matrixWorld;
    const geom = obj.mesh.geometry;

    if (geom && geom.attributes && geom.attributes.position) {
      const posAttr = geom.attributes.position;
      const v = new THREE.Vector3();
      const totalVerts = posAttr.count;
      const stride = totalVerts > 4000 ? Math.floor(totalVerts / 2000) : 1;

      const buildCells = (stepMm) => {
        const cellMap = new Map();
        for (let idx = 0; idx < totalVerts; idx += stride) {
          v.fromBufferAttribute(posAttr, idx).applyMatrix4(matWorld);
          const rx = v.x;
          const ry = -v.z;
          const rz = v.y;
          const cx = Math.floor(rx / stepMm);
          const cy = Math.floor(ry / stepMm);
          const cz = Math.floor(rz / stepMm);
          const key = `${cx},${cy},${cz}`;
          if (!cellMap.has(key)) {
            cellMap.set(key, {
              min: [cx * stepMm, cy * stepMm, cz * stepMm],
              max: [(cx + 1) * stepMm, (cy + 1) * stepMm, (cz + 1) * stepMm]
            });
          }
        }
        return Array.from(cellMap.values());
      };

      let subBoxes = buildCells(40.0);
      if (subBoxes.length > 250) {
        subBoxes = buildCells(65.0);
      }
      return {
        name: obj.name,
        type: 'stl',
        is_workpiece: !!obj.is_workpiece,
        min: bMin,
        max: bMax,
        sub_boxes: subBoxes
      };
    }

    return {
      name: obj.name,
      type: 'box',
      is_workpiece: !!obj.is_workpiece,
      min: bMin,
      max: bMax
    };
  }

  /**
   * Returns static workcell obstacles (boxes, cylinders, STL voxel sub-boxes)
   * in Robotics Z-up (mm).
   */
  getWorkcellObstaclesAABB() {
    const obstacles = [];
    this.workcellObjects.forEach((obj) => {
      if (!obj.mesh || obj.is_workpiece) return;
      const d = this._buildCollisionDict(obj);
      if (d) obstacles.push(d);
    });
    return obstacles;
  }

  /**
   * Returns workpiece objects (`is_workpiece: true`) in Robotics Z-up (mm)
   * for state-aware pick/place collision checking & avoidance.
   */
  getWorkcellWorkpiecesAABB() {
    const workpieces = [];
    this.workcellObjects.forEach((obj) => {
      if (!obj.mesh || !obj.is_workpiece) return;
      const d = this._buildCollisionDict(obj);
      if (d) workpieces.push(d);
    });
    return workpieces;
  }
}
