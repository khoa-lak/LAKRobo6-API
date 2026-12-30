/**
 * Trajectory Programming, Drag-and-Drop Waypoint Sorting, MoveJ / MoveL / MoveC (3-Point Arc),
 * and Safe Interlocked 3D Simulation / Hardware Execution (LAKRobo6-API v3.2)
 */
class TrajectoryManager {
  constructor(robot, wsClient) {
    this.robot = robot;
    this.wsClient = wsClient;
    this.waypoints = [];
    this.savedTrajectories = [];
    this.isPlaying = false;
    this.isHardwareStreaming = false;
    this.previewGroup = null;
    this.editingIndex = -1;
    this.dragSrcIndex = -1;
    this._previewReqSeq = 0;
    this.lastPlannedSegments = [];

    this.setupUI();
  }

  setupUI() {
    document.getElementById('btn-add-movej').onclick = () => this.addWaypoint('MoveJ');
    document.getElementById('btn-add-movel').onclick = () => this.addWaypoint('MoveL');
    const btnAddMoveC = document.getElementById('btn-add-movec');
    if (btnAddMoveC) btnAddMoveC.onclick = () => this.addWaypoint('MoveC');
    const btnAddHomeWp = document.getElementById('btn-add-home-wp');
    if (btnAddHomeWp) btnAddHomeWp.onclick = () => this.addHomeWaypoint();

    document.getElementById('btn-add-gripper-open').onclick = () => this.addGripperWaypoint('OPEN');
    document.getElementById('btn-add-gripper-close').onclick = () => this.addGripperWaypoint('CLOSE');
    const btnAddGripCustom = document.getElementById('btn-add-gripper-custom');
    if (btnAddGripCustom) {
      btnAddGripCustom.onclick = () => {
        const curMm = window.app?.currentGripperMm ?? 30;
        this.addGripperWaypoint('CUSTOM', -1, curMm);
      };
    }
    const btnAddWait = document.getElementById('btn-add-wait');
    if (btnAddWait) btnAddWait.onclick = () => this.addWaitWaypoint(500);

    const btnGuide = document.getElementById('btn-motion-guide');
    const guideBox = document.getElementById('motion-guide-box');
    if (btnGuide && guideBox) {
      btnGuide.onclick = (e) => {
        e.stopPropagation();
        guideBox.style.display = guideBox.style.display === 'none' ? 'block' : 'none';
      };
    }

    document.getElementById('btn-clear-waypoints').onclick = () => {
      if (this.isPlaying) {
        window.app?.toast?.('Không thể xóa kịch bản khi robot đang chạy!', 'warning');
        return;
      }
      if (confirm('Bạn có chắc muốn xóa toàn bộ kịch bản không?')) {
        this.waypoints = [];
        this.editingIndex = -1;
        this.updateListUI();
      }
    };

    document.getElementById('btn-play-sim').onclick = () => this.toggleSimulation(false);
    const btnPlayReal = document.getElementById('btn-play-real');
    if (btnPlayReal) btnPlayReal.onclick = () => this.toggleSimulation(true);
    document.getElementById('btn-export-gcode').onclick = () => this.exportGCodeFile();
    document.getElementById('btn-stream-usb').onclick = () => this.streamToUSB();

    const btnCheckCol = document.getElementById('btn-check-collision');
    if (btnCheckCol) btnCheckCol.onclick = () => this.checkTrajectoryCollisionsUI();
    const btnApproach = document.getElementById('btn-auto-approach');
    if (btnApproach) btnApproach.onclick = () => this.autoWrapPickPlaceApproach({ liftMm: 65, silent: false });
    const btnAvoid = document.getElementById('btn-auto-avoid');
    if (btnAvoid) btnAvoid.onclick = () => this.openAvoidanceOptionsPanel({ silentIfClear: false });

    const btnSaveTraj = document.getElementById('btn-save-trajectory');
    if (btnSaveTraj) btnSaveTraj.onclick = () => this.saveNamedTrajectory();
    const btnLoadTraj = document.getElementById('btn-load-trajectory');
    if (btnLoadTraj) btnLoadTraj.onclick = () => this.loadNamedTrajectory();
    const btnDelTraj = document.getElementById('btn-delete-trajectory');
    if (btnDelTraj) btnDelTraj.onclick = () => this.deleteNamedTrajectory();

    const btnCopyGcode = document.getElementById('btn-copy-gcode');
    if (btnCopyGcode) {
      btnCopyGcode.onclick = async () => {
        const txt = document.getElementById('generated-code-text')?.value || '';
        if (!txt) return;
        try {
          await navigator.clipboard.writeText(txt);
          btnCopyGcode.innerText = '✅ Đã copy';
          setTimeout(() => { btnCopyGcode.innerText = 'Copy'; }, 1500);
        } catch (_) {
          document.getElementById('generated-code-text')?.select();
          document.execCommand('copy');
        }
      };
    }
    const btnCloseGcode = document.getElementById('btn-close-gcode');
    if (btnCloseGcode) {
      btnCloseGcode.onclick = () => {
        const box = document.getElementById('generated-code-box');
        if (box) box.style.display = 'none';
      };
    }

    this.setupAvoidanceSettingsUI();
  }

  getAvoidanceSettings() {
    const defaults = {
      safety_margin_mm: 15,
      radius_scale: 1.0,
      floor_z_mm: 5,
      max_iters: 2000,
      time_budget_sec: 4.0,
      auto_avoid_on_sim: true
    };
    if (this._avoidSettingsCache) {
      return { ...defaults, ...this._avoidSettingsCache };
    }
    try {
      const saved = localStorage.getItem('lakrobo6_avoid_settings');
      return saved ? { ...defaults, ...JSON.parse(saved) } : defaults;
    } catch (_) {
      return defaults;
    }
  }

  setupAvoidanceSettingsUI() {
    const ids = {
      safety_margin_mm: document.getElementById('cfg-avoid-margin'),
      radius_scale: document.getElementById('cfg-avoid-radius-scale'),
      floor_z_mm: document.getElementById('cfg-avoid-floor-z'),
      max_iters: document.getElementById('cfg-avoid-max-iters'),
      time_budget_sec: document.getElementById('cfg-avoid-time-budget'),
      auto_avoid_on_sim: document.getElementById('cfg-auto-avoid-on-sim')
    };

    const applyToInputs = (cfg) => {
      if (ids.safety_margin_mm) ids.safety_margin_mm.value = cfg.safety_margin_mm;
      if (ids.radius_scale) ids.radius_scale.value = cfg.radius_scale;
      if (ids.floor_z_mm) ids.floor_z_mm.value = cfg.floor_z_mm;
      if (ids.max_iters) ids.max_iters.value = cfg.max_iters;
      if (ids.time_budget_sec) ids.time_budget_sec.value = cfg.time_budget_sec;
      if (ids.auto_avoid_on_sim) ids.auto_avoid_on_sim.checked = !!cfg.auto_avoid_on_sim;
    };

    const saveFromInputs = () => {
      const cfg = {
        safety_margin_mm: Math.max(0, parseFloat(ids.safety_margin_mm?.value ?? 15) || 0),
        radius_scale: Math.min(1.5, Math.max(0.5, parseFloat(ids.radius_scale?.value ?? 1.0) || 1.0)),
        floor_z_mm: parseFloat(ids.floor_z_mm?.value ?? 5) || 0,
        max_iters: Math.min(6000, Math.max(300, parseInt(ids.max_iters?.value ?? 2000, 10) || 2000)),
        time_budget_sec: Math.min(15, Math.max(1, parseFloat(ids.time_budget_sec?.value ?? 4.0) || 4.0)),
        auto_avoid_on_sim: ids.auto_avoid_on_sim ? !!ids.auto_avoid_on_sim.checked : true
      };
      this._avoidSettingsCache = cfg;
      try {
        localStorage.setItem('lakrobo6_avoid_settings', JSON.stringify(cfg));
      } catch (_) {}
      fetch('/api/app_settings', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ avoid_settings: cfg })
      }).catch(() => {});
    };

    applyToInputs(this.getAvoidanceSettings());
    // Load persisted avoidance settings from backend disk (survives port changes & restarts)
    fetch('/api/app_settings')
      .then(r => r.ok ? r.json() : null)
      .then(res => {
        if (res?.success && res.settings?.avoid_settings) {
          const merged = { ...this.getAvoidanceSettings(), ...res.settings.avoid_settings };
          this._avoidSettingsCache = merged;
          try { localStorage.setItem('lakrobo6_avoid_settings', JSON.stringify(merged)); } catch (_) {}
          applyToInputs(merged);
        }
      })
      .catch(() => {});

    Object.values(ids).forEach(el => {
      if (el) {
        el.addEventListener('change', saveFromInputs);
        el.addEventListener('input', saveFromInputs);
      }
    });

    const btnReset = document.getElementById('btn-reset-avoid-settings');
    if (btnReset) {
      btnReset.onclick = () => {
        localStorage.removeItem('lakrobo6_avoid_settings');
        this._avoidSettingsCache = null;
        const defs = this.getAvoidanceSettings();
        applyToInputs(defs);
        fetch('/api/app_settings', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ avoid_settings: defs })
        }).catch(() => {});
        window.app?.toast?.('Đã khôi phục cài đặt tránh vật cản về mặc định', 'info');
      };
    }
  }

  _computeDefaultViaPoint(endCart, insertAfterIdx = -1) {
    // Find previous motion waypoint before this MoveC
    const searchUpTo = insertAfterIdx >= 0 ? insertAfterIdx : (this.waypoints.length - 1);
    let prevCart = null;
    for (let i = searchUpTo; i >= 0; i--) {
      if (this.waypoints[i]?.cartesian) {
        prevCart = this.waypoints[i].cartesian;
        break;
      }
    }
    if (!prevCart) {
      return { x: Math.round(endCart.x), y: Math.round(endCart.y), z: Math.round(endCart.z + 45) };
    }
    const mx = 0.5 * (prevCart.x + endCart.x);
    const my = 0.5 * (prevCart.y + endCart.y);
    const mz = 0.5 * (prevCart.z + endCart.z);
    const dx = endCart.x - prevCart.x;
    const dy = endCart.y - prevCart.y;
    const xyLen = Math.hypot(dx, dy);
    // Offset perpendicular in XY or upward in Z so the 3 points form a smooth non-collinear arc immediately
    const offZ = 40;
    const offX = xyLen > 10 ? (-dy / xyLen) * 25 : 25;
    const offY = xyLen > 10 ? (dx / xyLen) * 25 : 0;
    return {
      x: Math.round((mx + offX) * 10) / 10,
      y: Math.round((my + offY) * 10) / 10,
      z: Math.round((mz + offZ) * 10) / 10
    };
  }

  addWaypoint(type, insertAfterIdx = -1) {
    const tcp = this.robot.getTCPWorldPose();
    const joints = [...this.robot.joints];
    const defaultSpeed = window.serialUI?.getMotorSettings?.().speed || 100;

    const wp = {
      id: Date.now() + Math.floor(Math.random() * 1000),
      type: type,
      joints: joints,
      cartesian: { x: tcp.x, y: tcp.y, z: tcp.z },
      orientation: { roll: tcp.roll, pitch: tcp.pitch, yaw: tcp.yaw },
      speed: defaultSpeed,
      comment: ''
    };

    if (type === 'MoveC') {
      wp.via = this._computeDefaultViaPoint(wp.cartesian, insertAfterIdx);
      this.editingIndex = insertAfterIdx >= 0 ? insertAfterIdx + 1 : this.waypoints.length;
      window.app?.toast?.('⌒ Đã thêm MoveC — bạn có thể chỉnh điểm uốn Via (hoặc đưa robot tới đỉnh cung rồi bấm "Lấy TCP làm Via")', 'info', 3800);
    }

    if (insertAfterIdx >= 0 && insertAfterIdx < this.waypoints.length) {
      this.waypoints.splice(insertAfterIdx + 1, 0, wp);
    } else {
      this.waypoints.push(wp);
    }
    this.updateListUI();
  }

  addHomeWaypoint(insertAfterIdx = -1) {
    const savedJoints = [...this.robot.joints];
    const homeJoints = (Array.isArray(this.robot?.homeBackoffOffsets) && this.robot.homeBackoffOffsets.length >= 6)
      ? [...this.robot.homeBackoffOffsets]
      : [0, 0, 0, 0, 0, 0];
    this.robot.setJointAngles(homeJoints);
    const homeTcp = this.robot.getTCPWorldPose();
    this.robot.setJointAngles(savedJoints);
    const defaultSpeed = window.serialUI?.getMotorSettings?.().speed || 100;

    const wp = {
      id: Date.now() + Math.floor(Math.random() * 1000),
      type: 'MoveJ',
      joints: homeJoints,
      cartesian: { x: homeTcp.x, y: homeTcp.y, z: homeTcp.z },
      orientation: { roll: homeTcp.roll, pitch: homeTcp.pitch, yaw: homeTcp.yaw },
      speed: defaultSpeed,
      comment: 'Về Home'
    };
    if (insertAfterIdx >= 0 && insertAfterIdx < this.waypoints.length) {
      this.waypoints.splice(insertAfterIdx + 1, 0, wp);
    } else {
      this.waypoints.push(wp);
    }
    this.updateListUI();
    window.app?.toast?.('⌂ Đã thêm điểm Về Home [0°, 0°, 0°, 0°, 0°, 0°] chuẩn MoveJ an toàn!', 'success', 2800);
  }

  addToolIOWaypoint(value, label, pin = 1, dwellMs = 300, insertAfterIdx = -1) {
    const wp = {
      id: Date.now() + Math.floor(Math.random() * 1000),
      type: 'SetIO',
      value: value ? 1 : 0,
      state: value ? 'CLOSE' : 'OPEN',
      pin: pin || 1,
      label: label || (value ? 'Bật Tool' : 'Tắt Tool'),
      dwell_ms: dwellMs,
      comment: ''
    };
    if (insertAfterIdx >= 0 && insertAfterIdx < this.waypoints.length) {
      this.waypoints.splice(insertAfterIdx + 1, 0, wp);
    } else {
      this.waypoints.push(wp);
    }
    this.updateListUI();
    window.app?.toast?.(`⚡ Đã thêm lệnh: ${wp.label} (Pin ${wp.pin})`, 'success', 2000);
  }

  addGripperWaypoint(state, insertAfterIdx = -1, customMm = null) {
    const cfg = window.serialUI?.getMotorSettings?.() || {};
    const maxMm = cfg.gripper_max_mm ?? 60;
    const dwellMs = cfg.gripper_dwell_ms ?? 350;
    const st = String(state || 'OPEN').toUpperCase();
    const widthMm = (customMm !== null && !isNaN(parseFloat(customMm)))
      ? Math.max(0, Math.min(maxMm, Number(parseFloat(customMm).toFixed(1))))
      : (st === 'CLOSE' ? 0 : maxMm);
    const normState = widthMm <= 0.1 ? 'CLOSE' : (widthMm >= maxMm - 0.1 ? 'OPEN' : 'CUSTOM');

    const wp = {
      id: Date.now() + Math.floor(Math.random() * 1000),
      type: 'Gripper',
      state: normState,
      width_mm: widthMm,
      dwell_ms: dwellMs,
      pin: 'PE12',
      comment: ''
    };
    if (insertAfterIdx >= 0 && insertAfterIdx < this.waypoints.length) {
      this.waypoints.splice(insertAfterIdx + 1, 0, wp);
    } else {
      this.waypoints.push(wp);
    }
    this.updateListUI();
    window.app?.toast?.(`🤏 Đã thêm lệnh Tay gắp S3003 (PE12): mở ${widthMm.toFixed(1)} mm`, 'success', 2200);
  }

  addWaitWaypoint(ms, insertAfterIdx = -1) {
    const wp = {
      id: Date.now() + Math.floor(Math.random() * 1000),
      type: 'Wait',
      delay_ms: ms,
      comment: ''
    };
    if (insertAfterIdx >= 0 && insertAfterIdx < this.waypoints.length) {
      this.waypoints.splice(insertAfterIdx + 1, 0, wp);
    } else {
      this.waypoints.push(wp);
    }
    this.updateListUI();
  }

  /* --------- Reorder, Touch-Up & Edit Waypoints --------- */
  moveWaypoint(fromIdx, toIdx) {
    if (this.isPlaying) return;
    if (fromIdx < 0 || fromIdx >= this.waypoints.length || toIdx < 0 || toIdx >= this.waypoints.length || fromIdx === toIdx) {
      return;
    }
    const [moved] = this.waypoints.splice(fromIdx, 1);
    this.waypoints.splice(toIdx, 0, moved);
    if (this.editingIndex === fromIdx) {
      this.editingIndex = toIdx;
    } else if (this.editingIndex >= 0) {
      this.editingIndex = -1;
    }
    this.updateListUI();
  }

  touchUpWaypoint(idx) {
    if (this.isPlaying) return;
    const wp = this.waypoints[idx];
    if (!wp || !Array.isArray(wp.joints)) return;
    const tcp = this.robot.getTCPWorldPose();
    wp.joints = [...this.robot.joints];
    wp.cartesian = { x: tcp.x, y: tcp.y, z: tcp.z };
    wp.orientation = { roll: tcp.roll, pitch: tcp.pitch, yaw: tcp.yaw };
    delete wp.auto_avoid;
    this.updateListUI();
    window.app?.toast?.(`⟳ Đã cập nhật điểm #${idx + 1} theo vị trí 3D hiện tại`, 'success', 2000);
  }

  captureCurrentTCPAsVia(idx) {
    const wp = this.waypoints[idx];
    if (!wp) return;
    const tcp = this.robot.getTCPWorldPose();
    wp.type = 'MoveC';
    wp.via = { x: tcp.x, y: tcp.y, z: tcp.z };
    wp.via_orientation = { roll: tcp.roll, pitch: tcp.pitch, yaw: tcp.yaw };
    this.updateListUI();
    window.app?.toast?.(`🎯 Đã lấy TCP (${tcp.x}, ${tcp.y}, ${tcp.z}) làm điểm uốn Via cho #${idx + 1}`, 'success', 2400);
  }

  toggleEditDrawer(idx) {
    this.editingIndex = (this.editingIndex === idx) ? -1 : idx;
    this.updateListUI(false);
  }

  goToWaypoint(idx) {
    const wp = this.waypoints[idx];
    if (wp && wp.joints) {
      window.app.setJointsFromExternal(wp.joints);
      // Only move real robot on 📍 click if user explicitly enabled BOTH Live Mode AND continuous Live Jog!
      if (window.app?.isLiveModeActive?.() && document.getElementById('chk-sync-hw-jog')?.checked) {
        window.serialUI?.sendJointJog?.(wp.joints, false);
      }
    }
  }

  deleteWaypoint(idx) {
    if (this.isPlaying) {
      window.app?.toast?.('Vui lòng dừng chạy trước khi xóa điểm!', 'warning');
      return;
    }
    this.waypoints.splice(idx, 1);
    if (this.editingIndex === idx) this.editingIndex = -1;
    else if (this.editingIndex > idx) this.editingIndex--;
    this.updateListUI();
  }

  restoreWaypoints(serverWaypoints, modelId, serverSavedTrajectories) {
    const id = modelId || window.stlManager?.activeModelId || 'lakrobo6_default';
    if (Array.isArray(serverWaypoints) && serverWaypoints.length > 0) {
      this.waypoints = serverWaypoints;
    } else {
      try {
        const raw = localStorage.getItem(`lakrobo6_waypoints_${id}`);
        this.waypoints = raw ? JSON.parse(raw) : [];
      } catch (_) {
        this.waypoints = [];
      }
    }

    if (Array.isArray(serverSavedTrajectories) && serverSavedTrajectories.length > 0) {
      this.savedTrajectories = serverSavedTrajectories;
    } else {
      try {
        const rawSaved = localStorage.getItem(`lakrobo6_saved_trajectories_${id}`);
        this.savedTrajectories = rawSaved ? JSON.parse(rawSaved) : [];
      } catch (_) {
        this.savedTrajectories = [];
      }
    }
    this.editingIndex = -1;
    this.refreshSavedTrajectoriesUI();
    this.updateListUI(false);
  }

  persistWaypoints() {
    const id = window.stlManager?.activeModelId || 'lakrobo6_default';
    try {
      localStorage.setItem(`lakrobo6_waypoints_${id}`, JSON.stringify(this.waypoints));
      localStorage.setItem(`lakrobo6_saved_trajectories_${id}`, JSON.stringify(this.savedTrajectories));
    } catch (_) {}
    fetch('/api/models/waypoints', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        model_id: id,
        waypoints: this.waypoints,
        saved_trajectories: this.savedTrajectories
      })
    }).catch(() => {});
  }

  refreshSavedTrajectoriesUI(selectedId = null) {
    const sel = document.getElementById('saved-trajectory-select');
    if (!sel) return;
    if (this.savedTrajectories.length === 0) {
      sel.innerHTML = `<option value="">-- Quỹ đạo đã lưu (0) --</option>`;
      return;
    }
    const esc = (s) => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
    sel.innerHTML = `<option value="">-- Chọn quỹ đạo (${this.savedTrajectories.length}) --</option>` +
      this.savedTrajectories.map(t => (
        `<option value="${esc(t.id)}" ${t.id === selectedId ? 'selected' : ''}>${esc(t.name)} (${t.waypoints.length} điểm)</option>`
      )).join('');
  }

  saveNamedTrajectory() {
    if (this.waypoints.length === 0) {
      window.app?.toast?.('Kịch bản hiện tại đang trống! Hãy thêm điểm trước khi lưu.', 'warning');
      return;
    }
    const sel = document.getElementById('saved-trajectory-select');
    const existing = this.savedTrajectories.find(t => t.id === sel?.value);
    const defaultName = existing ? existing.name : `Quỹ đạo ${this.savedTrajectories.length + 1}`;
    const name = prompt('Nhập tên quỹ đạo để lưu trữ:', defaultName);
    if (!name || !name.trim()) return;

    const cleanName = name.trim();
    const copyWps = JSON.parse(JSON.stringify(this.waypoints));
    const idx = this.savedTrajectories.findIndex(t => t.name === cleanName);
    let targetId;
    if (idx >= 0) {
      this.savedTrajectories[idx].waypoints = copyWps;
      this.savedTrajectories[idx].updated_at = new Date().toISOString();
      targetId = this.savedTrajectories[idx].id;
    } else {
      targetId = `traj_${Date.now()}`;
      this.savedTrajectories.push({
        id: targetId,
        name: cleanName,
        waypoints: copyWps,
        updated_at: new Date().toISOString()
      });
    }
    this.persistWaypoints();
    this.refreshSavedTrajectoriesUI(targetId);
    window.app?.toast?.(`💾 Đã lưu quỹ đạo "${cleanName}" (${copyWps.length} điểm)`, 'success');
  }

  loadNamedTrajectory() {
    const sel = document.getElementById('saved-trajectory-select');
    const item = this.savedTrajectories.find(t => t.id === sel?.value);
    if (!item) {
      window.app?.toast?.('Vui lòng chọn 1 quỹ đạo trong danh sách để mở!', 'warning');
      return;
    }
    this.waypoints = JSON.parse(JSON.stringify(item.waypoints || []));
    this.editingIndex = -1;
    this.updateListUI(true);
    this.generateAndShowCodePreview();
  }

  deleteNamedTrajectory() {
    const sel = document.getElementById('saved-trajectory-select');
    const idx = this.savedTrajectories.findIndex(t => t.id === sel?.value);
    if (idx < 0) {
      window.app?.toast?.('Vui lòng chọn 1 quỹ đạo cần xóa!', 'warning');
      return;
    }
    const name = this.savedTrajectories[idx].name;
    if (!confirm(`Xóa quỹ đạo đã lưu "${name}"?`)) return;
    this.savedTrajectories.splice(idx, 1);
    this.persistWaypoints();
    this.refreshSavedTrajectoriesUI();
  }

  showGeneratedCodePreview(gcodeText) {
    const box = document.getElementById('generated-code-box');
    const ta = document.getElementById('generated-code-text');
    if (box && ta && gcodeText) {
      ta.value = gcodeText;
      box.style.display = 'block';
    }
  }

  async generateAndShowCodePreview() {
    if (this.waypoints.length === 0) return null;
    try {
      const res = await fetch('/api/export_gcode', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ waypoints: this.waypoints })
      });
      if (!res.ok) return null;
      const data = await res.json();
      if (data.gcode) {
        this.showGeneratedCodePreview(data.gcode);
      }
      return data.gcode || null;
    } catch (_) {
      return null;
    }
  }

  _getTcpOffsetArray() {
    const t = this.robot.tcpOffset || {};
    return [t.x || 0, t.y || 0, t.z || 0, t.roll || 0, t.pitch || 0, t.yaw || 0];
  }

  _computeProgramSignature(stepsPerSeg = 24) {
    return JSON.stringify({
      s: stepsPerSeg,
      w: this.waypoints,
      t: this._getTcpOffsetArray(),
      d: this.robot?.dhTable,
      o: this.robot?.simHomeOffsets || [0, 0, 0, 0, 0, 0]
    });
  }

  async _fetchPlannedProgram(stepsPerSeg = 24) {
    const sig = this._computeProgramSignature(stepsPerSeg);
    if (this._cachedPlanSig === sig && this._cachedPlanResult) {
      return this._cachedPlanResult;
    }
    if (this._inflightPlanSig === sig && this._inflightPlanPromise) {
      return await this._inflightPlanPromise;
    }
    this._inflightPlanSig = sig;
    this._inflightPlanPromise = (async () => {
      const res = await fetch('/api/plan_trajectory', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          waypoints: this.waypoints,
          steps_per_segment: stepsPerSeg,
          tcp_offset: this._getTcpOffsetArray(),
          dh_table: this.robot.dhTable,
          sim_home_offsets: this.robot.simHomeOffsets || [0, 0, 0, 0, 0, 0],
          use_quintic: false
        })
      });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const data = await res.json();
      this._cachedPlanSig = sig;
      this._cachedPlanResult = data;
      return data;
    })();
    try {
      return await this._inflightPlanPromise;
    } finally {
      if (this._inflightPlanSig === sig) {
        this._inflightPlanSig = null;
        this._inflightPlanPromise = null;
      }
    }
  }

  /* --------- True 3D Trajectory Preview (Color-coded MoveJ / MoveL / MoveC + Via Markers) --------- */
  async renderTrajectoryPreview3D() {
    const scene = this.robot?.scene;
    if (!scene || typeof THREE === 'undefined') return;

    const clearOld = () => {
      if (this.previewGroup) {
        scene.remove(this.previewGroup);
        this.previewGroup.traverse((c) => {
          if (c.geometry) c.geometry.dispose();
          if (c.material) c.material.dispose();
        });
        this.previewGroup = null;
      }
    };

    const motionWps = this.waypoints.filter(w => Array.isArray(w.joints));
    if (motionWps.length === 0) {
      clearOld();
      this.lastPlannedSegments = [];
      return;
    }

    const reqId = ++this._previewReqSeq;
    const toThree = (p) => new THREE.Vector3(p.x || 0, p.z || 0, -(p.y || 0));

    let planned = null;
    if (motionWps.length >= 2) {
      try {
        planned = await this._fetchPlannedProgram(24);
      } catch (_) {
        planned = null;
      }
    }
    if (reqId !== this._previewReqSeq) return; // Superseded by newer edit

    clearOld();
    const group = new THREE.Group();
    group.name = 'TrajectoryPreview3D';

    // Draw waypoint spheres & MoveC Via markers using live FK at wp.joints
    const savedJoints = [...this.robot.joints];
    this.waypoints.forEach((wp) => {
      if (!Array.isArray(wp.joints)) return;
      this.robot.setJointAngles(wp.joints);
      const pos = new THREE.Vector3();
      this.robot.tcpTarget.getWorldPosition(pos);
      const isAvoid = this.isAutoAvoidWaypoint(wp);
      const tUpper = String(wp.type || 'MoveJ').toUpperCase();
      const color = isAvoid ? 0xfbbf24 : (tUpper === 'MOVEC' ? 0xc084fc : (tUpper === 'MOVEL' ? 0x34d399 : 0x38bdf8));
      const marker = new THREE.Mesh(
        new THREE.SphereGeometry(isAvoid ? 5.5 : 4.8, 12, 12),
        new THREE.MeshBasicMaterial({ color })
      );
      marker.position.copy(pos);
      group.add(marker);

      if (tUpper === 'MOVEC' && wp.via) {
        const viaVec = toThree(wp.via);
        // Purple octahedron/diamond marker for MoveC Via point
        const viaMarker = new THREE.Mesh(
          new THREE.OctahedronGeometry(6.0, 0),
          new THREE.MeshBasicMaterial({ color: 0xe879f9 })
        );
        viaMarker.position.copy(viaVec);
        group.add(viaMarker);
      }
    });
    this.robot.setJointAngles(savedJoints);

    // Draw exact per-segment curves (MoveJ = blue/amber, MoveL = green straight line, MoveC = purple circular arc)
    if (planned && Array.isArray(planned.segments) && planned.segments.length > 0) {
      this.lastPlannedSegments = planned.segments;
      planned.segments.forEach((seg) => {
        const pts = (seg.points || []).map(pt => toThree(pt.cartesian));
        if (pts.length < 2) return;
        const dstWp = this.waypoints[seg.to_index];
        const isAvoid = this.isAutoAvoidWaypoint(dstWp);
        const segType = String(seg.type || 'MOVEJ').toUpperCase();
        const lineColor = !seg.ik_valid
          ? 0xef4444
          : (isAvoid ? 0xfbbf24 : (segType === 'MOVEC' ? 0xc084fc : (segType === 'MOVEL' ? 0x34d399 : 0x38bdf8)));
        const lineGeo = new THREE.BufferGeometry().setFromPoints(pts);
        const lineMat = new THREE.LineBasicMaterial({ color: lineColor, linewidth: 2 });
        group.add(new THREE.Line(lineGeo, lineMat));
      });

      if (Array.isArray(planned.ik_errors) && planned.ik_errors.length > 0) {
        const e0 = planned.ik_errors[0];
        const reasonTxt = (e0.sample_violation && e0.sample_violation[0])
          ? e0.sample_violation[0]
          : `có ${e0.failed_steps} điểm trung gian vượt giới hạn khớp/tầm với`;
        this.showCollisionReport(
          'warn',
          `<div>⚠️ Đoạn <b>#${e0.from_index + 1} → #${e0.to_index + 1} (${e0.type})</b>: ${reasonTxt} (đã tô đỏ trên 3D).</div>` +
          `<button type="button" id="btn-quick-fix-movej" class="btn btn-primary" style="margin-top:5px;width:100%;justify-content:center;padding:4px 8px;font-size:10.5px;">⚡ Đổi điểm #${e0.to_index + 1} sang MoveJ (về đúng góc đã dạy)</button>`
        );
        const btnFix = document.getElementById('btn-quick-fix-movej');
        if (btnFix) {
          btnFix.onclick = () => {
            if (this.waypoints[e0.to_index]) {
              this.waypoints[e0.to_index].type = 'MoveJ';
              this.showCollisionReport('', '');
              this.updateListUI();
              window.app?.toast?.(`✅ Đã đổi điểm #${e0.to_index + 1} sang MoveJ — hết xoắn cổ tay!`, 'success', 3000);
            }
          };
        }
      } else {
        const rep = document.getElementById('collision-report');
        if (rep && rep.innerHTML.includes('btn-quick-fix-movej')) {
          this.showCollisionReport('', '');
        }
      }
    }

    group.visible = (window.app?.activeWorkspace === 'ws-control');
    scene.add(group);
    this.previewGroup = group;
  }

  /* --------- Drag-Sortable & Inline-Editable Waypoint List UI --------- */
  updateListUI(shouldPersist = true) {
    const container = document.getElementById('waypoint-list');
    const countLbl = document.getElementById('waypoint-count');
    if (countLbl) countLbl.innerText = `${this.waypoints.length} Điểm`;

    if (shouldPersist) {
      this.persistWaypoints();
    }
    this.renderTrajectoryPreview3D();

    if (!container) return;
    if (this.waypoints.length === 0) {
      container.innerHTML = '<div style="color: var(--text-dim); text-align: center; padding: 16px;">Chưa có điểm nào. Đưa robot tới vị trí cần dạy rồi bấm +MoveJ / +MoveL / +MoveC.</div>';
      return;
    }

    const esc = (s) => String(s ?? '').replace(/[&<>"']/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
    container.innerHTML = '';

    this.waypoints.forEach((wp, idx) => {
      const card = document.createElement('div');
      card.className = 'waypoint-card waypoint-item';
      card.id = `wp-item-${idx}`;
      card.draggable = !this.isPlaying;

      let badgeClass = 'type-movej';
      let infoText = '';
      const tUpper = String(wp.type || 'MoveJ').toUpperCase();

      if (tUpper === 'MOVEJ') {
        badgeClass = 'type-movej';
        infoText = `J1:${Number(wp.joints[0]).toFixed(0)}° J2:${Number(wp.joints[1]).toFixed(0)}° J3:${Number(wp.joints[2]).toFixed(0)}°`;
      } else if (tUpper === 'MOVEL') {
        badgeClass = 'type-movel';
        const isAllZero = Array.isArray(wp.joints) && wp.joints.every(a => Math.abs(a) < 0.5);
        const jTag = isAllZero ? ' [J1..6 = 0°]' : '';
        infoText = `X:${wp.cartesian?.x ?? 0} Y:${wp.cartesian?.y ?? 0} Z:${wp.cartesian?.z ?? 0}mm${jTag}`;
      } else if (tUpper === 'MOVEC') {
        badgeClass = 'type-movec';
        const v = wp.via || { x: 0, y: 0, z: 0 };
        infoText = `⌒ Via(${v.x},${v.y},${v.z}) → Đích(${wp.cartesian?.x ?? 0},${wp.cartesian?.z ?? 0})`;
      } else if (tUpper === 'GRIPPER') {
        badgeClass = 'type-gripper';
        const maxMm = window.serialUI?.getMotorSettings?.().gripper_max_mm ?? 60;
        const wMm = (wp.width_mm !== undefined && wp.width_mm !== null)
          ? Number(wp.width_mm)
          : (wp.state === 'CLOSE' ? 0 : maxMm);
        const stTxt = wMm <= 0.1 ? 'ĐÓNG' : (wMm >= maxMm - 0.1 ? 'MỞ' : 'KẸP CỮ');
        infoText = `S3003 PE12: ${stTxt} ${wMm.toFixed(1)}mm (${wp.dwell_ms ?? 350}ms)`;
      } else if (tUpper === 'SETIO') {
        badgeClass = 'type-gripper';
        const lbl = wp.label || (wp.value ? 'BẬT Tool' : 'TẮT Tool');
        infoText = `${lbl} (Pin ${wp.pin || 1})`;
      } else if (tUpper === 'WAIT') {
        badgeClass = 'type-gripper';
        infoText = `Chờ ${wp.delay_ms ?? 500} ms`;
      }

      if (wp.comment) {
        infoText += ` · "${esc(wp.comment)}"`;
      }

      const avoidBadge = this.isAutoAvoidWaypoint(wp)
        ? `<span style="font-size:9px;padding:1px 4px;border-radius:3px;background:rgba(251,191,36,0.2);color:#fbbf24;border:1px solid rgba(251,191,36,0.4);">🛡 Né</span>`
        : '';

      const isMotion = Array.isArray(wp.joints);
      const isEditing = this.editingIndex === idx;

      const mainRow = document.createElement('div');
      mainRow.className = 'waypoint-row-main';
      mainRow.innerHTML = `
        <div style="display:flex;align-items:center;gap:5px;min-width:0;flex:1;">
          <span class="wp-drag-grip" title="Giữ kéo để đổi thứ tự">⋮⋮</span>
          <span style="color:var(--text-dim);font-size:10px;font-family:var(--font-mono);">#${idx + 1}</span>
          <span class="waypoint-type ${badgeClass} ${isMotion ? 'wp-type-clickable' : ''}" style="${isMotion ? 'cursor:pointer;' : ''}" title="${isMotion ? 'Nhấp để đổi nhanh MoveJ ↔ MoveL' : ''}">${esc(wp.type)}</span>
          ${avoidBadge}
          <span style="font-size:10.5px;color:#cbd5e1;overflow:hidden;text-overflow:ellipsis;white-space:nowrap;" title="${esc(infoText)}">${infoText}</span>
        </div>
        <div class="wp-actions">
          ${isMotion ? `<button type="button" class="wp-act-btn btn-wp-goto" title="Đưa robot 3D tới điểm này">📍</button>` : ''}
          ${isMotion ? `<button type="button" class="wp-act-btn btn-wp-touchup" title="Ghi đè vị trí 3D hiện tại vào điểm này (Touch-up)">⟳</button>` : ''}
          <button type="button" class="wp-act-btn btn-wp-up" title="Chuyển lên" ${idx === 0 ? 'disabled' : ''}>▲</button>
          <button type="button" class="wp-act-btn btn-wp-down" title="Chuyển xuống" ${idx === this.waypoints.length - 1 ? 'disabled' : ''}>▼</button>
          <button type="button" class="wp-act-btn btn-wp-edit" title="Sửa thông số / Đổi lệnh / Chèn điểm">${isEditing ? '▾' : '✎'}</button>
          <button type="button" class="wp-act-btn danger btn-wp-del" title="Xóa bước này">✕</button>
        </div>
      `;

      mainRow.querySelector('.wp-type-clickable')?.addEventListener('click', (e) => {
        e.stopPropagation();
        if (this.isPlaying || !isMotion) return;
        wp.type = (String(wp.type).toUpperCase() === 'MOVEJ') ? 'MoveL' : 'MoveJ';
        this.updateListUI();
        window.app?.toast?.(`Đã đổi điểm #${idx + 1} sang ${wp.type}`, 'info', 1800);
      });
      mainRow.querySelector('.btn-wp-goto')?.addEventListener('click', () => this.goToWaypoint(idx));
      mainRow.querySelector('.btn-wp-touchup')?.addEventListener('click', () => this.touchUpWaypoint(idx));
      mainRow.querySelector('.btn-wp-up')?.addEventListener('click', () => this.moveWaypoint(idx, idx - 1));
      mainRow.querySelector('.btn-wp-down')?.addEventListener('click', () => this.moveWaypoint(idx, idx + 1));
      mainRow.querySelector('.btn-wp-edit')?.addEventListener('click', () => this.toggleEditDrawer(idx));
      mainRow.querySelector('.btn-wp-del')?.addEventListener('click', () => this.deleteWaypoint(idx));

      card.appendChild(mainRow);

      // Drag-and-drop events
      card.addEventListener('dragstart', (e) => {
        if (e.target.closest('input, select, button')) {
          e.preventDefault();
          return;
        }
        this.dragSrcIndex = idx;
        e.dataTransfer.effectAllowed = 'move';
        try { e.dataTransfer.setData('text/plain', String(idx)); } catch (_) {}
      });
      card.addEventListener('dragover', (e) => {
        e.preventDefault();
        e.dataTransfer.dropEffect = 'move';
        card.classList.add('drag-over');
      });
      card.addEventListener('dragleave', () => card.classList.remove('drag-over'));
      card.addEventListener('drop', (e) => {
        e.preventDefault();
        card.classList.remove('drag-over');
        if (this.dragSrcIndex >= 0 && this.dragSrcIndex !== idx) {
          this.moveWaypoint(this.dragSrcIndex, idx);
        }
        this.dragSrcIndex = -1;
      });

      // Expandable Inline Edit Drawer
      if (isEditing) {
        const drawer = document.createElement('div');
        drawer.className = 'waypoint-edit-drawer';
        drawer.draggable = false;

        if (isMotion) {
          const via = wp.via || this._computeDefaultViaPoint(wp.cartesian || { x: 0, y: 0, z: 0 }, idx - 1);
          drawer.innerHTML = `
            <div style="display:grid;grid-template-columns:1fr 1fr;gap:5px;">
              <div>
                <label style="color:var(--text-dim);font-size:9.5px;">Kiểu chuyển động</label>
                <select class="num-input edit-wp-type" style="width:100%;text-align:left;">
                  <option value="MoveJ" ${tUpper === 'MOVEJ' ? 'selected' : ''}>MoveJ (Khớp cong)</option>
                  <option value="MoveL" ${tUpper === 'MOVEL' ? 'selected' : ''}>MoveL (Đường thẳng)</option>
                  <option value="MoveC" ${tUpper === 'MOVEC' ? 'selected' : ''}>MoveC (Cung tròn 3 điểm)</option>
                </select>
              </div>
              <div>
                <label style="color:var(--text-dim);font-size:9.5px;">Tốc độ F (%)</label>
                <input type="number" class="num-input edit-wp-speed" style="width:100%;" min="5" max="200" step="5" value="${wp.speed || 100}">
              </div>
            </div>
            ${tUpper === 'MOVEC' ? `
              <div style="padding:6px;border-radius:5px;background:rgba(192,132,252,0.08);border:1px solid rgba(192,132,252,0.3);">
                <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:4px;">
                  <span style="color:#d8b4fe;font-weight:700;font-size:10px;">◆ Điểm uốn giữa cung (Via Point)</span>
                  <button type="button" class="btn btn-capture-via" style="padding:2px 6px;font-size:9.5px;border-color:rgba(192,132,252,0.5);color:#e9d5ff;">🎯 Lấy TCP hiện tại làm Via</button>
                </div>
                <div style="display:grid;grid-template-columns:repeat(3,1fr);gap:4px;">
                  <div><label style="font-size:9px;color:#fca5a5;">Via X</label><input type="number" class="num-input edit-via-x" style="width:100%;" step="1" value="${via.x}"></div>
                  <div><label style="font-size:9px;color:#86efac;">Via Y</label><input type="number" class="num-input edit-via-y" style="width:100%;" step="1" value="${via.y}"></div>
                  <div><label style="font-size:9px;color:#7dd3fc;">Via Z</label><input type="number" class="num-input edit-via-z" style="width:100%;" step="1" value="${via.z}"></div>
                </div>
              </div>
            ` : ''}
            <div>
              <label style="color:var(--text-dim);font-size:9.5px;">Ghi chú lệnh</label>
              <input type="text" class="num-input edit-wp-comment" style="width:100%;text-align:left;" placeholder="VD: Điểm nhấc phôi..." value="${esc(wp.comment || '')}">
            </div>
            <div style="display:flex;gap:4px;padding-top:3px;">
              <button type="button" class="btn btn-ins-after-j" style="flex:1;justify-content:center;padding:3px 4px;font-size:9.5px;">+ Chèn MoveJ sau</button>
              <button type="button" class="btn btn-ins-after-l" style="flex:1;justify-content:center;padding:3px 4px;font-size:9.5px;">+ Chèn MoveL sau</button>
              <button type="button" class="btn btn-primary btn-done-edit" style="padding:3px 8px;font-size:9.5px;">Xong</button>
            </div>
          `;

          drawer.querySelector('.edit-wp-type')?.addEventListener('change', (e) => {
            wp.type = e.target.value;
            if (wp.type === 'MoveC' && !wp.via) {
              wp.via = this._computeDefaultViaPoint(wp.cartesian || { x: 0, y: 0, z: 0 }, idx - 1);
            }
            this.updateListUI();
          });
          drawer.querySelector('.edit-wp-speed')?.addEventListener('change', (e) => {
            wp.speed = Math.max(5, Math.min(200, parseFloat(e.target.value) || 100));
            this.updateListUI();
          });
          drawer.querySelector('.edit-wp-comment')?.addEventListener('change', (e) => {
            wp.comment = e.target.value.trim();
            this.updateListUI();
          });
          drawer.querySelector('.btn-capture-via')?.addEventListener('click', () => this.captureCurrentTCPAsVia(idx));
          ['x', 'y', 'z'].forEach(ax => {
            drawer.querySelector(`.edit-via-${ax}`)?.addEventListener('change', (e) => {
              if (!wp.via) wp.via = { ...via };
              wp.via[ax] = parseFloat(e.target.value) || 0;
              this.updateListUI();
            });
          });
        } else if (tUpper === 'GRIPPER') {
          const maxMm = window.serialUI?.getMotorSettings?.().gripper_max_mm ?? 60;
          const curW = (wp.width_mm !== undefined && wp.width_mm !== null)
            ? Number(wp.width_mm)
            : (wp.state === 'CLOSE' ? 0 : maxMm);
          const curDwell = wp.dwell_ms ?? 350;
          drawer.innerHTML = `
            <div style="display:grid;grid-template-columns:1.1fr 0.9fr 0.9fr;gap:5px;">
              <div>
                <label style="color:var(--text-dim);font-size:9.5px;">Chế độ Tay gắp PE12</label>
                <select class="num-input edit-grip-state" style="width:100%;text-align:left;">
                  <option value="OPEN" ${curW >= maxMm - 0.1 ? 'selected' : ''}>MỞ HẾT (${maxMm}mm)</option>
                  <option value="CLOSE" ${curW <= 0.1 ? 'selected' : ''}>ĐÓNG KÍN (0mm)</option>
                  <option value="CUSTOM" ${(curW > 0.1 && curW < maxMm - 0.1) ? 'selected' : ''}>KẸP CỮ (mm)</option>
                </select>
              </div>
              <div>
                <label style="color:var(--text-dim);font-size:9.5px;">Độ mở (0–${maxMm}mm)</label>
                <input type="number" class="num-input edit-grip-mm" style="width:100%;" min="0" max="${maxMm}" step="0.5" value="${curW}">
              </div>
              <div>
                <label style="color:var(--text-dim);font-size:9.5px;">Chờ kẹp (ms)</label>
                <input type="number" class="num-input edit-grip-dwell" style="width:100%;" min="0" max="5000" step="50" value="${curDwell}">
              </div>
            </div>
            <div style="display:flex;align-items:center;gap:6px;margin-top:4px;">
              <input type="range" class="edit-grip-slider" min="0" max="${maxMm}" step="0.5" value="${curW}" style="flex:1;accent-color:#10b981;">
              <button type="button" class="btn btn-primary btn-done-edit" style="padding:3px 8px;font-size:9.5px;">Xong</button>
            </div>
          `;
          const applyGripWidth = (valMm) => {
            const w = Math.max(0, Math.min(maxMm, Number((parseFloat(valMm) || 0).toFixed(1))));
            wp.width_mm = w;
            wp.state = w <= 0.1 ? 'CLOSE' : (w >= maxMm - 0.1 ? 'OPEN' : 'CUSTOM');
            wp.pin = 'PE12';
            window.app?.setGripperMm?.(w, false);
            this.updateListUI();
          };
          drawer.querySelector('.edit-grip-state')?.addEventListener('change', (e) => {
            const v = e.target.value;
            if (v === 'CLOSE') applyGripWidth(0);
            else if (v === 'OPEN') applyGripWidth(maxMm);
            else applyGripWidth(curW > 0 && curW < maxMm ? curW : Math.round(maxMm * 0.4));
          });
          drawer.querySelector('.edit-grip-mm')?.addEventListener('change', (e) => applyGripWidth(e.target.value));
          drawer.querySelector('.edit-grip-slider')?.addEventListener('input', (e) => {
            const w = parseFloat(e.target.value) || 0;
            const numEl = drawer.querySelector('.edit-grip-mm');
            if (numEl) numEl.value = w;
            window.app?.setGripperMm?.(w, false);
          });
          drawer.querySelector('.edit-grip-slider')?.addEventListener('change', (e) => applyGripWidth(e.target.value));
          drawer.querySelector('.edit-grip-dwell')?.addEventListener('change', (e) => {
            wp.dwell_ms = Math.max(0, parseInt(e.target.value, 10) || 0);
            this.updateListUI();
          });
        } else if (tUpper === 'SETIO') {
        badgeClass = 'type-gripper';
        const lbl = wp.label || (wp.value ? 'BẬT Tool' : 'TẮT Tool');
        infoText = `${lbl} (Pin ${wp.pin || 1})`;
      } else if (tUpper === 'WAIT') {
          drawer.innerHTML = `
            <div style="display:flex;align-items:center;gap:6px;">
              <label style="color:var(--text-dim);font-size:10px;white-space:nowrap;">Thời gian chờ (ms):</label>
              <input type="number" class="num-input edit-wait-ms" style="flex:1;" min="50" max="60000" step="100" value="${wp.delay_ms ?? 500}">
              <button type="button" class="btn btn-primary btn-done-edit" style="padding:3px 8px;font-size:9.5px;">Xong</button>
            </div>
          `;
          drawer.querySelector('.edit-wait-ms')?.addEventListener('change', (e) => {
            wp.delay_ms = Math.max(0, parseInt(e.target.value, 10) || 500);
            this.updateListUI();
          });
        }

        drawer.querySelector('.btn-ins-after-j')?.addEventListener('click', () => this.addWaypoint('MoveJ', idx));
        drawer.querySelector('.btn-ins-after-l')?.addEventListener('click', () => this.addWaypoint('MoveL', idx));
        drawer.querySelector('.btn-done-edit')?.addEventListener('click', () => this.toggleEditDrawer(-1));
        card.appendChild(drawer);
      }

      container.appendChild(card);
    });
  }

  /* --------- Shared Workpiece Pick & Place Controller (Sim + Real Hardware) --------- */
  _wpReparentKeepWorld(child, newParent) {
    if (!child || !newParent) return;
    child.updateMatrixWorld(true);
    newParent.updateMatrixWorld(true);
    const rel = new THREE.Matrix4().multiplyMatrices(
      new THREE.Matrix4().copy(newParent.matrixWorld).invert(),
      child.matrixWorld
    );
    newParent.add(child);
    rel.decompose(child.position, child.quaternion, child.scale);
    child.updateMatrixWorld(true);
  }

  _wpPrepareForRun() {
    window.stlManager?.restoreWorkpieceHomePoses?.();
    this._wpHeld = null;
    const maxMm = window.serialUI?.getMotorSettings?.().gripper_max_mm ?? 60;
    this._wpLastGripMm = window.app?.currentGripperMm ?? maxMm;
  }

  _wpAttachNearest(maxDistMm = 45) {
    if (this._wpHeld || !window.stlManager?.workcellObjects || !this.robot?.tcpTarget) return;
    this.robot.root.updateMatrixWorld(true);
    const tcpPos = new THREE.Vector3();
    this.robot.tcpTarget.getWorldPosition(tcpPos);

    let toolCenter = null;
    if (this.robot.mountedToolGroup && this.robot.mountedToolGroup.visible) {
      const tBox = new THREE.Box3().setFromObject(this.robot.mountedToolGroup);
      if (!tBox.isEmpty()) {
        toolCenter = new THREE.Vector3();
        tBox.getCenter(toolCenter);
      }
    }

    const findBest = (onlyWorkpieces, limitMm) => {
      let best = null;
      let bestDist = limitMm;
      for (const obj of window.stlManager.workcellObjects) {
        if (!obj?.mesh) continue;
        if (onlyWorkpieces && !obj.is_workpiece) continue;
        obj.mesh.updateMatrixWorld(true);
        const bb = new THREE.Box3().setFromObject(obj.mesh);
        const dTcp = bb.distanceToPoint(tcpPos);
        const dTool = toolCenter ? bb.distanceToPoint(toolCenter) : dTcp;
        const d = Math.min(dTcp, dTool);
        if (d <= bestDist) {
          bestDist = d;
          best = obj;
        }
      }
      return best;
    };

    const best = findBest(true, maxDistMm) || findBest(false, 25);
    if (best) {
      this._wpReparentKeepWorld(best.mesh, this.robot.tcpTarget);
      this._wpHeld = best;
      window.serialUI?.logMessage?.('SYS', `🔗 Công cụ đã gắp/giữ phôi "${best.name}"`);
      window.app?.toast?.(`🔗 Đã gắp phôi "${best.name}"`, 'info', 1400);
    }
  }

  _wpDetachHeld() {
    if (!this._wpHeld || !this._wpHeld.mesh || !this.robot?.scene) return;
    this._wpReparentKeepWorld(this._wpHeld.mesh, this.robot.scene);
    window.serialUI?.logMessage?.('SYS', `📤 Đã thả phôi "${this._wpHeld.name}"`);
    window.app?.toast?.(`📤 Đã thả phôi "${this._wpHeld.name}"`, 'info', 1400);
    this._wpHeld = null;
  }

  _wpOnGripperCommand(targetMm, stateStr = '') {
    const maxMm = window.serialUI?.getMotorSettings?.().gripper_max_mm ?? 60;
    const prevMm = (this._wpLastGripMm !== undefined) ? this._wpLastGripMm : maxMm;
    const st = String(stateStr || '').toUpperCase();
    const isClose = st === 'CLOSE' || targetMm <= maxMm * 0.5 || targetMm < prevMm - 1.0;
    const isOpen = st === 'OPEN' || targetMm >= maxMm - 1.0 || targetMm > prevMm + 1.0;
    this._wpLastGripMm = targetMm;
    if (isClose && !isOpen) {
      this._wpAttachNearest(45);
    } else if (isOpen) {
      this._wpDetachHeld();
    }
  }

  _wpOnToolIoCommand(val) {
    const cat = String(this.robot?.activeToolProfile?.category || '').toLowerCase();
    if (cat.includes('gripper') || cat.includes('vacuum') || cat.includes('pneumatic') || cat.includes('suction')) {
      if (val) this._wpAttachNearest(45);
      else this._wpDetachHeld();
    }
  }

  /* --------- WebSocket Real-Hardware Stream Progress Handlers --------- */
  handleStreamProgress(msg) {
    if (!this.isHardwareStreaming) return;
    const lbl = document.getElementById('stream-progress-label');
    if (lbl) {
      lbl.textContent = `⚡ ${msg.step}/${msg.total}`;
    }
    if (msg.phase === 'acked' && typeof msg.command === 'string') {
      const cmd = msg.command.trim().toUpperCase();
      if (cmd.startsWith('$GRIP,') && !cmd.startsWith('$GRIP,US') && cmd !== '$GRIP,OFF') {
        const val = parseFloat(cmd.split(',')[1]);
        if (!isNaN(val)) this._wpOnGripperCommand(val);
      } else if (cmd.startsWith('M3')) {
        this._wpOnGripperCommand(0, 'CLOSE');
      } else if (cmd.startsWith('M5')) {
        const maxMm = window.serialUI?.getMotorSettings?.().gripper_max_mm ?? 60;
        this._wpOnGripperCommand(maxMm, 'OPEN');
      } else if (cmd.startsWith('$IO,')) {
        const parts = cmd.split(',');
        if (parts.length >= 3) this._wpOnToolIoCommand(parseInt(parts[2], 10));
      }
    }
    // NOTE: Do NOT snap 3D joints to msg.app_joints here (msg.app_joints is queued ahead in STM32's
    // 16-block lookahead buffer!). Instead, 3D robot animates smoothly at 60 FPS from live `hw_live_pose`
    // step-counter telemetry so the 3D arm mirrors the real physical arm continuously without teleporting!
  }

  updateActiveWaypointFromLiveJoints(liveAppJoints) {
    if (!this.isHardwareStreaming || !Array.isArray(liveAppJoints) || this.waypoints.length === 0) return;
    let bestIdx = -1;
    let bestDist = Infinity;
    for (let i = 0; i < this.waypoints.length; i++) {
      const q = this.waypoints[i]?.joints;
      if (!Array.isArray(q) || q.length < 6) continue;
      let d = 0;
      for (let k = 0; k < 6; k++) {
        const diff = (liveAppJoints[k] || 0) - (q[k] || 0);
        d += diff * diff;
      }
      if (d < bestDist) {
        bestDist = d;
        bestIdx = i;
      }
    }
    if (bestIdx >= 0 && bestIdx !== this._lastHighlightedWp) {
      this._lastHighlightedWp = bestIdx;
      document.querySelectorAll('.waypoint-card').forEach(el => el.classList.remove('active'));
      document.getElementById(`wp-item-${bestIdx}`)?.classList.add('active');
    }
  }

  handleStreamDone(msg) {
    const wasStreaming = this.isHardwareStreaming;
    this.isHardwareStreaming = false;
    this.isPlaying = false;
    this._wpDetachHeld();
    this._lastHighlightedWp = -1;
    if (window.serialUI) window.serialUI.isStreaming = false;

    const btnReal = document.getElementById('btn-play-real');
    const btnSim = document.getElementById('btn-play-sim');
    const lbl = document.getElementById('stream-progress-label');
    if (lbl) lbl.textContent = '';
    if (btnSim) btnSim.innerText = '▶ Chạy Mô Phỏng';
    if (btnReal) {
      const live = window.app?.isLiveModeActive?.();
      btnReal.disabled = !live;
      btnReal.innerText = live ? '🤖 Chạy Thực Tế' : '🔒 Chạy Thực Tế';
    }
    document.querySelectorAll('.waypoint-card').forEach(el => el.classList.remove('active'));

    if (wasStreaming) {
      if (msg.success) {
        window.app?.toast?.('✅ Đã chạy hoàn tất chương trình trên cánh tay thật!', 'success');
      } else if (msg.reason) {
        window.app?.toast?.(`⚠️ Dừng chạy thực tế: ${msg.reason}`, 'warning', 3600);
      }
    }
  }

  /* --------- Simulation & Interlocked Real Execution --------- */
  async toggleSimulation(realMode = false) {
    const btnSim = document.getElementById('btn-play-sim');
    const btnReal = document.getElementById('btn-play-real');

    if (this.isPlaying) {
      if (this.isHardwareStreaming) {
        await fetch('/api/abort_stream', { method: 'POST' }).catch(() => {});
      }
      this.isPlaying = false;
      this.isHardwareStreaming = false;
      if (window.serialUI) window.serialUI.isStreaming = false;
      if (btnSim) btnSim.innerText = '▶ Chạy Mô Phỏng';
      if (btnReal) {
        const live = window.app?.isLiveModeActive?.();
        btnReal.disabled = !live;
        btnReal.innerText = live ? '🤖 Chạy Thực Tế' : '🔒 Chạy Thực Tế';
      }
      return;
    }

    if (this.waypoints.length < 2) {
      window.app?.toast?.('Cần tối thiểu 2 điểm trong kịch bản để chạy quỹ đạo!', 'warning');
      return;
    }

    // Pre-flight self-collision (gripper <-> body), floor, obstacle & workpiece check BEFORE simulation or real run!
    const colCheck = await this.runPreRunCollisionCheck({ silentIfSafe: true });
    if (colCheck && !colCheck.ok) {
      const summary = (colCheck.details || []).slice(0, 3).join('\n');
      const obsNames = new Set();
      (colCheck.data?.segments || []).forEach(s => (s.colliding_obstacles || []).forEach(n => obsNames.add(n)));
      const hasAvoidableObs = Array.from(obsNames).some(n => n !== 'Sàn máy (Z)' && !String(n).startsWith('Tự va chạm:'));

      // Propose interactive ranked avoidance options WITH 3D hover preview (user clicks to choose!)
      if (hasAvoidableObs) {
        await this.openAvoidanceOptionsPanel({ silentIfClear: true, blockedRealMode: realMode, colData: colCheck.data });
        return;
      }

      const fixTips = this._buildCollisionFixTips(colCheck.data);
      const tipHtml = fixTips.length ? `<div style="margin-top:4px;font-size:10.5px;opacity:0.9;">💡 ${fixTips.join('<br>💡 ')}</div>` : '';
      this.showCollisionReport(
        'danger',
        `⛔ <b>${realMode ? 'Đã khóa Chạy Thực Tế' : 'Đã chặn Mô Phỏng'} do va chạm:</b><br>${summary.replace(/\n/g, '<br>')}${tipHtml}`
      );
      window.app?.toast?.(
        realMode ? '⛔ Đã khóa Chạy Thực Tế — phát hiện va chạm!' : '⛔ Đã chặn Mô Phỏng — phát hiện va chạm!',
        'error',
        4500
      );
      return;
    }

    if (realMode) {
      if (!window.app?.isLiveModeActive?.()) {
        window.app?.toast?.('🔒 Đang khóa ở Chế độ Mô Phỏng! Hãy chuyển sang 🤖 Thực Tế trên thanh đầu trang trước.', 'warning', 3500);
        return;
      }
      if (!window.serialUI || !window.serialUI.isConnected) {
        window.app?.toast?.('⚠️ Chưa kết nối USB STM32! Hãy chọn cổng COM và bấm Kết Nối.', 'error');
        return;
      }
      if (window.serialUI.estopActive) {
        window.app?.toast?.('⛔ E-STOP đang kích hoạt! Hãy tắt E-STOP (M999) trước.', 'error');
        return;
      }

      // Unified ACK-synchronized hardware streaming (pauses M114 polling, checks Soft Limits, discretizes MoveL/MoveC!)
      const defaultSpeed = window.serialUI.getMotorSettings().speed || 100;
      this._wpPrepareForRun();
      this.isPlaying = true;
      this.isHardwareStreaming = true;
      window.serialUI.isStreaming = true;
      window.serialUI.setEnableButtonState(true);
      if (btnReal) btnReal.innerText = '⏹ Dừng Thực Tế';

      try {
        const res = await fetch('/api/stream', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            waypoints: this.waypoints,
            mode: 'stm32_ascii',
            apply_hw_sign: true,
            speed: defaultSpeed,
            tcp_offset: this._getTcpOffsetArray(),
            discretize_cartesian: true
          })
        });
        const data = await res.json();
        if (!data.success) {
          this.handleStreamDone({ success: false, reason: data.error || 'Không thể truyền lệnh xuống STM32' });
        } else {
          window.app?.toast?.(`🤖 Đang chạy thực tế (${data.lines_queued} bước lệnh có kiểm soát ACK)...`, 'info');
        }
      } catch (e) {
        this.handleStreamDone({ success: false, reason: e.message });
      }
      return;
    }

    // --- 3D Simulation Mode (Instant cached MoveJ / MoveL / MoveC playback!) ---
    const avoidCfg = this.getAvoidanceSettings();
    const obstacles = window.stlManager ? window.stlManager.getWorkcellObstaclesAABB() : [];
    const workpieces = window.stlManager ? window.stlManager.getWorkcellWorkpiecesAABB() : [];
    const hasCollidable = obstacles.length > 0 || workpieces.length > 0;
    const alreadyAvoided = this.waypoints.some(w => this.isAutoAvoidWaypoint(w));
    if (avoidCfg.auto_avoid_on_sim && !hasCollidable && alreadyAvoided) {
      this.waypoints = this.waypoints.filter(w => !this.isAutoAvoidWaypoint(w));
      this.updateListUI();
    }
    this._avoidVerifiedSig = JSON.stringify({ p: this._computeProgramSignature(24), obs: obstacles, wps: workpieces, cfg: avoidCfg });

    let planned = null;
    try {
      // Reuses the exact cached plan already computed by renderTrajectoryPreview3D in 0 ms!
      planned = await this._fetchPlannedProgram(24);
    } catch (_) {
      planned = null;
    }

    if (Array.isArray(planned?.ik_errors) && planned.ik_errors.length > 0) {
      const badList = planned.ik_errors
        .filter(e => e.type === 'MOVEL' || e.type === 'MOVEC')
        .map(e => e.to_index);
      if (badList.length > 0) {
        const labels = badList.map(idx => `#${idx + 1}`).join(', ');
        const fixNow = confirm(
          `⚠️ Điểm ${labels} đang để lệnh đi thẳng MoveL/MoveC cắt xuyên qua vùng kỳ dị tâm đế, làm bộ giải IK bị lật cổ tay sang góc đối xứng (VD: J4=-180°, J5=250°, J6=180°) thay vì về đúng góc khớp [0°..0°] bạn đã dạy!\n\n` +
          `Bấm OK để tự động đổi điểm ${labels} sang MoveJ (cánh tay sẽ về đúng 100% góc khớp bạn đã đặt).`
        );
        if (fixNow) {
          badList.forEach(idx => {
            if (this.waypoints[idx]) this.waypoints[idx].type = 'MoveJ';
          });
          this.showCollisionReport('', '');
          this.updateListUI();
          try {
            planned = await this._fetchPlannedProgram(24);
          } catch (_) {}
        }
      }
    }

    const segByToIdx = new Map();
    (planned?.segments || []).forEach(seg => segByToIdx.set(seg.to_index, seg));

    this._wpPrepareForRun();
    this.isPlaying = true;
    if (btnSim) btnSim.innerText = '⏹ Dừng Mô Phỏng';

    // If the robot starts low / far from waypoint #1 and #1 is a low pick point, lift/approach vertically over #1 first!
    const firstMotion = this.waypoints.find(w => Array.isArray(w.joints));
    if (firstMotion && this.waypoints[0] === firstMotion && firstMotion.auto_approach !== true) {
      const fPose = firstMotion.cartesian;
      if (fPose && typeof fPose.z === 'number' && fPose.z < 120) {
        const savedQ = [...this.robot.joints];
        const curTcp = this.robot.getTCPWorldPose();
        const distStart = Math.hypot((curTcp.x || 0) - fPose.x, (curTcp.y || 0) - fPose.y);
        if (distStart > 45 && (curTcp.z || 0) < fPose.z + 120) {
          const liftZ = Math.round((fPose.z + 65) * 10) / 10;
          try {
            const res = await fetch('/api/ik', {
              method: 'POST',
              headers: { 'Content-Type': 'application/json' },
              body: JSON.stringify({
                pose: { x: fPose.x, y: fPose.y, z: liftZ, ...(firstMotion.orientation || { roll: 180, pitch: 0, yaw: 0 }) },
                current_joints: firstMotion.joints,
                tcp_offset: this._getTcpOffsetArray(),
                sim_home_offsets: this.robot.simHomeOffsets || [0, 0, 0, 0, 0, 0]
              })
            });
            const data = await res.json();
            if (this.isPlaying && data?.success && Array.isArray(data.joint_angles)) {
              await this.animateInterpolation(savedQ, data.joint_angles);
            }
          } catch (_) {}
        }
      }
    }

    for (let i = 0; i < this.waypoints.length; i++) {
      if (!this.isPlaying) break;

      document.querySelectorAll('.waypoint-card').forEach(el => el.classList.remove('active'));
      document.getElementById(`wp-item-${i}`)?.classList.add('active');

      const wp = this.waypoints[i];
      if (Array.isArray(wp.joints)) {
        const seg = segByToIdx.get(i);
        if (seg && Array.isArray(seg.points) && seg.points.length >= 2) {
          await this.animatePointSequence(seg.points.map(p => p.joint_angles));
        } else {
          await this.animateInterpolation(this.robot.joints, wp.joints);
        }
      } else if (String(wp.type || '').toUpperCase() === 'GRIPPER') {
        const maxMm = window.serialUI?.getMotorSettings?.().gripper_max_mm ?? 60;
        const targetMm = (wp.width_mm !== undefined && wp.width_mm !== null)
          ? Number(wp.width_mm)
          : (wp.state === 'CLOSE' ? 0 : maxMm);
        const durMs = Math.min(700, Math.max(220, wp.dwell_ms ?? 350));
        window.serialUI?.logMessage?.('SYS', `[SIM] Servo S3003 PE12 -> ${targetMm.toFixed(1)} mm (${durMs} ms)`);
        const startMm = window.app?.currentGripperMm ?? maxMm;
        await new Promise((resolve) => {
          const t0 = performance.now();
          const tick = () => {
            if (!this.isPlaying) { resolve(); return; }
            const u = Math.min(1.0, (performance.now() - t0) / durMs);
            window.app?.setGripperMm?.(startMm + u * (targetMm - startMm), false);
            if (u >= 1.0) resolve();
            else requestAnimationFrame(tick);
          };
          requestAnimationFrame(tick);
        });
        this._wpOnGripperCommand(targetMm, wp.state || '');
      } else if (String(wp.type || '').toUpperCase() === 'SETIO') {
        window.serialUI?.logMessage?.('SYS', `[SIM] ${wp.label || 'Tool IO'} (Pin ${wp.pin || 1} = ${wp.value ? 1 : 0})`);
        this._wpOnToolIoCommand(wp.value);
        await new Promise(r => setTimeout(r, Math.min(400, wp.dwell_ms ?? 250)));
      } else if (String(wp.type || '').toUpperCase() === 'WAIT') {
        const ms = Math.max(0, wp.delay_ms || 0);
        await new Promise(r => setTimeout(r, Math.min(ms, 600)));
      }
    }

    this._wpDetachHeld();
    this.isPlaying = false;
    if (btnSim) btnSim.innerText = '▶ Chạy Mô Phỏng';
    document.querySelectorAll('.waypoint-card').forEach(el => el.classList.remove('active'));
  }

  computeSimDurationMs(startQ, endQ) {
    let maxDeg = 0;
    for (let k = 0; k < 6; k++) {
      const d = Math.abs((endQ[k] || 0) - (startQ[k] || 0));
      if (d > maxDeg) maxDeg = d;
    }
    if (maxDeg <= 0.01) return 140;
    return Math.max(400, Math.min(1600, (maxDeg / 105.0) * 1000.0));
  }

  animatePointSequence(jointSamples) {
    const n = jointSamples.length;
    const durationMs = this.computeSimDurationMs(jointSamples[0], jointSamples[n - 1]);
    return new Promise((resolve) => {
      const startTime = performance.now();
      const stepFrame = () => {
        if (!this.isPlaying) {
          resolve();
          return;
        }
        const u = Math.min(1.0, (performance.now() - startTime) / durationMs);
        if (u >= 1.0) {
          window.app.setJointsFromExternal(jointSamples[n - 1]);
          resolve();
          return;
        }
        // Smooth quintic ease along dense MoveJ / MoveL / MoveC IK samples
        const s = 10 * Math.pow(u, 3) - 15 * Math.pow(u, 4) + 6 * Math.pow(u, 5);
        const fIdx = s * (n - 1);
        const i0 = Math.min(n - 2, Math.floor(fIdx));
        const frac = fIdx - i0;
        const qA = jointSamples[i0];
        const qB = jointSamples[i0 + 1];
        const interpQ = qA.map((v, j) => v + frac * (qB[j] - v));
        window.app.setJointsFromExternal(interpQ);
        requestAnimationFrame(stepFrame);
      };
      requestAnimationFrame(stepFrame);
    });
  }

  animateInterpolation(startQ, endQ) {
    return this.animatePointSequence([startQ, endQ]);
  }

  async exportGCodeFile() {
    if (this.waypoints.length === 0) {
      window.app?.toast?.('Kịch bản đang trống! Hãy thêm ít nhất 1 điểm.', 'warning');
      return;
    }

    try {
      const res = await fetch('/api/export_gcode', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ waypoints: this.waypoints })
      });
      const data = await res.json();
      if (data.gcode) {
        this.showGeneratedCodePreview(data.gcode);
      }

      const blob = new Blob([data.gcode], { type: 'text/plain' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = `lakrobo6_program_${Date.now()}.gcode`;
      a.click();
      URL.revokeObjectURL(url);
      window.app?.toast?.('📤 Đã xuất file G-code', 'success');
    } catch (e) {
      window.app?.toast?.('Lỗi khi xuất G-code: ' + e.message, 'error');
    }
  }

  async streamToUSB() {
    if (!window.app?.isLiveModeActive?.()) {
      window.app?.toast?.('🔒 Hãy chuyển công tắc sang 🤖 Thực Tế trước khi gửi G-code xuống mạch!', 'warning');
      return;
    }
    if (this.waypoints.length === 0) {
      window.app?.toast?.('Chưa có điểm nào để truyền!', 'warning');
      return;
    }
    if (!window.serialUI || !window.serialUI.isConnected) {
      window.app?.toast?.('⚠️ Chưa kết nối USB STM32!', 'error');
      return;
    }
    if (window.serialUI.estopActive) {
      window.app?.toast?.('⛔ E-STOP đang kích hoạt! Hãy tắt E-STOP (M999) trước.', 'error');
      return;
    }

    if (!confirm('Truyền chương trình G-code chuẩn xuống vi điều khiển STM32 qua USB?')) return;

    const defaultSpeed = window.serialUI?.getMotorSettings?.().speed || 100;
    try {
      this.isPlaying = true;
      this.isHardwareStreaming = true;
      window.serialUI.isStreaming = true;
      const res = await fetch('/api/stream', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          waypoints: this.waypoints,
          mode: 'gcode',
          apply_hw_sign: true,
          speed: defaultSpeed
        })
      });
      const data = await res.json();
      if (data.success) {
        window.app?.toast?.(`⚡ Đã đưa ${data.lines_queued} dòng G-code vào hàng đợi USB`, 'success');
      } else {
        this.handleStreamDone({ success: false, reason: data.error || 'Không thể truyền G-code' });
      }
    } catch (e) {
      this.handleStreamDone({ success: false, reason: e.message });
    }
  }

  async autoWrapPickPlaceApproach({ liftMm = 65, silent = false } = {}) {
    const isActionWp = (w) => {
      const t = String(w?.type || '').toUpperCase();
      return t === 'GRIPPER' || t === 'SETIO' || t === 'IO' || t === 'TOOL_IO';
    };
    const getPose = (w) => {
      if (w?.cartesian && w?.orientation) return { ...w.cartesian, ...w.orientation };
      if (!Array.isArray(w?.joints)) return null;
      const saved = [...this.robot.joints];
      this.robot.setJointAngles(w.joints);
      const p = this.robot.getTCPWorldPose();
      this.robot.setJointAngles(saved);
      return p;
    };
    const isAbovePose = (candWp, basePose) => {
      if (!candWp || !Array.isArray(candWp.joints) || !basePose) return false;
      const cp = getPose(candWp);
      if (!cp) return false;
      const dxy = Math.hypot((cp.x || 0) - (basePose.x || 0), (cp.y || 0) - (basePose.y || 0));
      return dxy <= 28 && ((cp.z || 0) - (basePose.z || 0)) >= 25;
    };
    const solveAboveIK = async (basePose, seedQ) => {
      const tcpOff = this._getTcpOffsetArray();
      const simOff = this.robot.simHomeOffsets || [0, 0, 0, 0, 0, 0];
      for (const dz of [liftMm, 45, 30]) {
        const pose = {
          x: basePose.x, y: basePose.y, z: Math.round((basePose.z + dz) * 10) / 10,
          roll: basePose.roll ?? 180, pitch: basePose.pitch ?? 0, yaw: basePose.yaw ?? 0
        };
        try {
          const res = await fetch('/api/ik', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ pose, current_joints: seedQ, tcp_offset: tcpOff, sim_home_offsets: simOff })
          });
          const data = await res.json();
          if (data?.success && Array.isArray(data.joint_angles)) {
            return { joints: data.joint_angles, pose, lift: dz };
          }
        } catch (_) {}
      }
      return null;
    };

    const out = [];
    let added = 0;
    const savedJoints = [...this.robot.joints];
    const wps = this.waypoints;
    let i = 0;
    while (i < wps.length) {
      const w = wps[i];
      if (!Array.isArray(w.joints)) {
        out.push(w);
        i++;
        continue;
      }

      // Collect consecutive tool actions immediately following this motion waypoint (e.g. Gripper CLOSE/OPEN)
      let actEnd = i + 1;
      while (actEnd < wps.length && isActionWp(wps[actEnd])) actEnd++;
      const hasAction = actEnd > i + 1;

      if (!hasAction) {
        out.push(w);
        i++;
        continue;
      }

      const basePose = getPose(w);
      const prevMotion = [...out].reverse().find(x => Array.isArray(x.joints));
      const nextMotion = (actEnd < wps.length && Array.isArray(wps[actEnd].joints)) ? wps[actEnd] : null;
      const isSameSpot = (m) => {
        if (!m || !Array.isArray(m.joints)) return false;
        let maxD = 0;
        for (let k = 0; k < 6; k++) maxD = Math.max(maxD, Math.abs((m.joints[k] || 0) - (w.joints[k] || 0)));
        return maxD < 2.0;
      };
      // If tool is already sitting right there just gripping/releasing in place without moving away, skip auto-wrap!
      if ((prevMotion && isSameSpot(prevMotion)) && (!nextMotion || isSameSpot(nextMotion))) {
        out.push(w);
        for (let j = i + 1; j < actEnd; j++) out.push(wps[j]);
        i = actEnd;
        continue;
      }
      const needPre = !isAbovePose(prevMotion, basePose) && !(prevMotion && isSameSpot(prevMotion));
      const needPost = !isAbovePose(nextMotion, basePose) && !(nextMotion && isSameSpot(nextMotion));

      const above = (needPre || needPost) ? await solveAboveIK(basePose, w.joints) : null;
      const spd = w.speed || window.serialUI?.getMotorSettings?.().speed || 100;

      if (above && needPre) {
        added++;
        out.push({
          id: Date.now() + added * 10 + 1,
          type: 'MoveJ',
          joints: above.joints,
          cartesian: { x: above.pose.x, y: above.pose.y, z: above.pose.z },
          orientation: { roll: above.pose.roll, pitch: above.pose.pitch, yaw: above.pose.yaw },
          speed: spd,
          auto_approach: true,
          note: `Chờ trên cao (+${above.lift}mm)`,
          comment: `Chờ trên cao (+${above.lift}mm)`
        });
      }

      // Descend from above using MoveL for clean vertical motion (or keep MoveJ if no pre-approach added)
      out.push(above && needPre ? { ...w, type: 'MoveL' } : w);
      for (let j = i + 1; j < actEnd; j++) out.push(wps[j]);

      if (above && needPost) {
        added++;
        out.push({
          id: Date.now() + added * 10 + 2,
          type: 'MoveL',
          joints: above.joints,
          cartesian: { x: above.pose.x, y: above.pose.y, z: above.pose.z },
          orientation: { roll: above.pose.roll, pitch: above.pose.pitch, yaw: above.pose.yaw },
          speed: spd,
          auto_approach: true,
          note: `Nhấc thẳng (+${above.lift}mm)`,
          comment: `Nhấc thẳng (+${above.lift}mm)`
        });
      }

      i = actEnd;
    }

    this.robot.setJointAngles(savedJoints);
    if (added > 0) {
      this.waypoints = out;
      this.editingIndex = -1;
      this.updateListUI();
      await this.generateAndShowCodePreview();
      this.showCollisionReport(
        'safe',
        `⬆ Đã bổ sung <b>${added} điểm tiếp cận / nhấc thẳng từ trên xuống</b> cho các bước gắp–thả để tránh quẹt ngang object!`
      );
      if (!silent) window.app?.toast?.(`⬆ Đã thêm ${added} điểm tiếp cận từ trên xuống!`, 'success', 2800);
    } else if (!silent) {
      window.app?.toast?.('Các điểm gắp/thả hiện tại đã có tiếp cận từ trên xuống (hoặc không tìm được điểm trên cao).', 'info', 2600);
    }
    return added;
  }

  /* --------- Interactive Avoidance Options Panel with 3D Hover Preview --------- */
  clearCandidatePreview3D() {
    const scene = this.robot?.scene;
    if (!scene || !this._avoidPreviewGroup) return;
    scene.remove(this._avoidPreviewGroup);
    this._avoidPreviewGroup.traverse(o => {
      o.geometry?.dispose?.();
      if (o.material) {
        if (Array.isArray(o.material)) o.material.forEach(m => m.dispose?.());
        else o.material.dispose?.();
      }
    });
    this._avoidPreviewGroup = null;
  }

  previewCandidatePath3D(previewPoints, viaPoints = []) {
    const scene = this.robot?.scene;
    if (!scene || typeof THREE === 'undefined' || !Array.isArray(previewPoints) || previewPoints.length < 2) return;
    this.clearCandidatePreview3D();
    const grp = new THREE.Group();
    grp.name = 'Avoidance_Candidate_Preview';

    const pts = previewPoints.map(p => new THREE.Vector3(p[0], p[2], -p[1]));
    const curve = new THREE.CatmullRomCurve3(pts);
    const tubeGeo = new THREE.TubeGeometry(curve, Math.max(20, pts.length * 2), 2.8, 8, false);
    const tubeMat = new THREE.MeshBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.92, depthTest: false });
    const tube = new THREE.Mesh(tubeGeo, tubeMat);
    tube.renderOrder = 998;
    grp.add(tube);

    const sphereGeo = new THREE.SphereGeometry(6.5, 14, 14);
    const sphereMat = new THREE.MeshBasicMaterial({ color: 0xfacc15, transparent: true, opacity: 0.95, depthTest: false });
    (viaPoints || []).forEach(v => {
      const m = new THREE.Mesh(sphereGeo, sphereMat);
      m.position.set(v[0], v[2], -v[1]);
      m.renderOrder = 999;
      grp.add(m);
    });

    scene.add(grp);
    this._avoidPreviewGroup = grp;
  }

  closeAvoidanceOptionsPanel() {
    this.clearCandidatePreview3D();
    const panel = document.getElementById('avoid-options-panel');
    if (panel) {
      panel.style.display = 'none';
      panel.innerHTML = '';
    }
    this._avoidPendingQueue = [];
  }

  async openAvoidanceOptionsPanel({ silentIfClear = false, blockedRealMode = false, colData = null } = {}) {
    const panel = document.getElementById('avoid-options-panel');
    const obstacles = window.stlManager ? window.stlManager.getWorkcellObstaclesAABB() : [];
    const workpieces = window.stlManager ? window.stlManager.getWorkcellWorkpiecesAABB() : [];
    const allNames = [...obstacles, ...workpieces].map(o => o.name);

    const baseWaypoints = this.waypoints.filter(w => !this.isAutoAvoidWaypoint(w));
    const removedAvoidCount = this.waypoints.length - baseWaypoints.length;

    if (obstacles.length === 0 && workpieces.length === 0) {
      this.closeAvoidanceOptionsPanel();
      this.robot.clearCollisionHighlight?.();
      if (removedAvoidCount > 0) {
        this.waypoints = baseWaypoints;
        this.updateListUI();
        await this.generateAndShowCodePreview();
        this.showCollisionReport('safe', `✅ Không còn vật cản — đã gỡ <b>${removedAvoidCount} điểm né</b> và trả về quỹ đạo gốc.`);
      } else if (!silentIfClear) {
        this.showCollisionReport('safe', 'Chưa có vật cản hoặc object nào để né.');
        window.app?.toast?.('Chưa có vật cản hoặc object nào trong Workcell', 'info');
      }
      return;
    }

    const avoidCfg = this.getAvoidanceSettings();
    const tcpOff = this._getTcpOffsetArray();
    const linkRadii = this.getEstimatedLinkRadii();
    const wpSegObsMap = this._computeWorkpieceAvoidanceStates(baseWaypoints, workpieces);

    // Map colliding segment (from_id -> to_id) if check_trajectory_collision flagged it so we guarantee options!
    const colPairKeys = new Set();
    if (Array.isArray(colData?.segments)) {
      colData.segments.forEach(s => {
        const wa = this.waypoints[s.from_index];
        const wb = this.waypoints[s.to_index];
        if (wa && wb) colPairKeys.add(`${wa.id}->${wb.id}`);
      });
    }

    // Find every segment in baseWaypoints that actually collides & has alternative options
    const pendingSegments = [];
    const btnAvoid = document.getElementById('btn-auto-avoid');
    const origBtnText = btnAvoid ? btnAvoid.innerText : '';
    if (btnAvoid) {
      btnAvoid.disabled = true;
      btnAvoid.innerText = '⏳ Đang tìm phương án...';
    }

    try {
      for (let i = 0; i < baseWaypoints.length; i++) {
        const wp = baseWaypoints[i];
        if (!Array.isArray(wp.joints)) continue;
        let nextMotionIdx = -1;
        for (let k = i + 1; k < baseWaypoints.length; k++) {
          if (Array.isArray(baseWaypoints[k].joints)) {
            nextMotionIdx = k;
            break;
          }
        }
        if (nextMotionIdx === -1) continue;
        const wpNext = baseWaypoints[nextMotionIdx];

        // Skip stationary / in-place grip-release spots!
        let maxDiff = 0;
        for (let j = 0; j < 6; j++) maxDiff = Math.max(maxDiff, Math.abs((wpNext.joints[j] || 0) - (wp.joints[j] || 0)));
        if (maxDiff < 2.0) continue;

        const forceForThisSeg = colPairKeys.has(`${wp.id}->${wpNext.id}`);
        const segObstacles = [...obstacles, ...(wpSegObsMap.get(i) || [])];
        const res = await fetch('/api/plan_avoidance_alternatives', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            start_joints: wp.joints,
            goal_joints: wpNext.joints,
            obstacles: segObstacles,
            dh_table: this.robot.dhTable,
            tcp_offset: tcpOff,
            sim_home_offsets: this.robot.simHomeOffsets || [0, 0, 0, 0, 0, 0],
            safety_margin_mm: avoidCfg.safety_margin_mm,
            link_radii: linkRadii,
            max_iters: Math.min(avoidCfg.max_iters || 1400, 1400),
            time_budget_sec: 2.0,
            floor_z_mm: avoidCfg.floor_z_mm,
            force_alternatives: forceForThisSeg
          })
        });
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        const data = await res.json();
        if (!data.direct_clear && data.success && Array.isArray(data.alternatives) && data.alternatives.length > 0) {
          pendingSegments.push({
            fromBaseIdx: i,
            toBaseIdx: nextMotionIdx,
            fromWpId: wp.id,
            toWpId: wpNext.id,
            speed: wp.speed || window.serialUI?.getMotorSettings?.().speed || 100,
            alternatives: data.alternatives,
            obsLabel: allNames.join(', ')
          });
        } else if (!data.success && !data.direct_clear) {
          pendingSegments.push({
            fromBaseIdx: i,
            toBaseIdx: nextMotionIdx,
            fromWpId: wp.id,
            toWpId: wpNext.id,
            errorMsg: data.message,
            alternatives: []
          });
        }
      }
    } catch (err) {
      window.app?.toast?.('Lỗi tính phương án né: ' + err.message, 'error');
      this.showCollisionReport('danger', `⛔ Lỗi tính phương án né: ${err.message}`);
      return;
    } finally {
      if (btnAvoid) {
        btnAvoid.disabled = false;
        btnAvoid.innerText = origBtnText || '🛡 Né cản';
      }
    }

    if (pendingSegments.length === 0) {
      this.closeAvoidanceOptionsPanel();
      if (colData?.colliding) {
        const fixTips = this._buildCollisionFixTips(colData);
        this.showCollisionReport('danger', `⛔ <b>Phát hiện va chạm</b> nhưng chưa sinh được phương án né.<br>${fixTips.map(t => `💡 ${t}`).join('<br>')}`);
      } else {
        this.robot.clearCollisionHighlight?.();
        if (!silentIfClear) {
          this.showCollisionReport('safe', `✅ Quét ${allNames.length} vật thể (${allNames.join(', ')}): đường đi thông thoáng, không cần né.`);
          window.app?.toast?.('Đường đi hiện tại đã thông thoáng!', 'success');
        }
      }
      return;
    }

    this._avoidPendingQueue = pendingSegments;
    this._avoidBlockedRealMode = !!blockedRealMode;
    this._avoidQueueTotal = pendingSegments.length;
    this._renderCurrentAvoidanceOptionCard();
  }

  _renderCurrentAvoidanceOptionCard() {
    const panel = document.getElementById('avoid-options-panel');
    if (!panel) return;
    this.clearCandidatePreview3D();

    if (!Array.isArray(this._avoidPendingQueue) || this._avoidPendingQueue.length === 0) {
      panel.style.display = 'none';
      panel.innerHTML = '';
      this.robot.clearCollisionHighlight?.();
      this.showCollisionReport(
        'safe',
        `✅ Đã áp dụng phương án né bạn chọn! Đường né hiển thị màu vàng trên 3D.` +
          (this._avoidBlockedRealMode ? `<br>Hãy kiểm tra đường vàng rồi bấm <b>Chạy Thực Tế</b> lại.` : '')
      );
      window.app?.toast?.('✅ Đã cập nhật quỹ đạo né an toàn bạn đã chọn!', 'success', 3200);
      return;
    }

    const seg = this._avoidPendingQueue[0];
    const stepNum = (this._avoidQueueTotal || 1) - this._avoidPendingQueue.length + 1;
    const totalSteps = this._avoidQueueTotal || 1;
    panel.style.display = 'flex';

    if (!seg.alternatives || seg.alternatives.length === 0) {
      panel.innerHTML = `
        <div class="avoid-options-header">
          <span>⚠️ Đoạn #${seg.fromBaseIdx + 1} → #${seg.toBaseIdx + 1} (${stepNum}/${totalSteps})</span>
          <button type="button" class="btn" id="btn-close-avoid-panel" style="padding:1px 6px;font-size:10px;">✕ Đóng</button>
        </div>
        <div class="avoid-option-desc" style="color:#fecaca;">${seg.errorMsg || 'Không tìm được đường né khả thi cho đoạn này.'}</div>
      `;
      document.getElementById('btn-close-avoid-panel')?.addEventListener('click', () => this.closeAvoidanceOptionsPanel());
      return;
    }

    const cardsHtml = seg.alternatives.map((alt, idx) => `
      <div class="avoid-option-card" data-alt-idx="${idx}">
        <div class="avoid-option-top">
          <span>${alt.title}</span>
          <span class="avoid-option-badge">${alt.badge || 'An toàn'}</span>
        </div>
        <div class="avoid-option-desc">${alt.description || ''}</div>
        <div class="avoid-option-meta">
          <span>+${alt.extra_points} điểm</span>
          <span>Zmax: ${alt.max_z_mm}mm</span>
          <span>Hở: ${alt.min_clearance_mm}mm</span>
          <span>Quay: ${alt.joint_travel_deg}°</span>
        </div>
      </div>
    `).join('');

    const hasPrevAvoid = this.waypoints.some(w => this.isAutoAvoidWaypoint(w));
    panel.innerHTML = `
      <div class="avoid-options-header">
        <span>🔀 Chọn đường né #${seg.fromBaseIdx + 1}→#${seg.toBaseIdx + 1} (${stepNum}/${totalSteps})</span>
        <button type="button" class="btn" id="btn-close-avoid-panel" style="padding:1px 6px;font-size:10px;">✕ Hủy</button>
      </div>
      <div class="avoid-options-hint">Di chuột vào từng phương án để xem trước 3D · Bấm để chọn</div>
      ${cardsHtml}
      ${hasPrevAvoid ? `<button type="button" class="btn" id="btn-revert-avoid-orig" style="margin-top:2px;justify-content:center;font-size:10px;padding:3px 6px;">↩ Gỡ các điểm né cũ (về quỹ đạo gốc)</button>` : ''}
    `;

    document.getElementById('btn-close-avoid-panel')?.addEventListener('click', () => this.closeAvoidanceOptionsPanel());
    document.getElementById('btn-revert-avoid-orig')?.addEventListener('click', async () => {
      this.waypoints = this.waypoints.filter(w => !this.isAutoAvoidWaypoint(w));
      this.closeAvoidanceOptionsPanel();
      this.updateListUI();
      await this.generateAndShowCodePreview();
      window.app?.toast?.('↩ Đã gỡ các điểm né và trả về quỹ đạo gốc.', 'info');
    });

    panel.querySelectorAll('.avoid-option-card').forEach(card => {
      const idx = parseInt(card.getAttribute('data-alt-idx'), 10);
      const alt = seg.alternatives[idx];
      if (!alt) return;
      card.addEventListener('mouseenter', () => {
        this.previewCandidatePath3D(alt.preview_points, alt.via_points);
      });
      card.addEventListener('mouseleave', () => {
        this.clearCandidatePreview3D();
      });
      card.addEventListener('click', async () => {
        await this._commitAvoidanceOption(seg, alt);
      });
    });

    // Show the first recommended option's preview immediately so user sees something helpful right away
    const first = seg.alternatives[0];
    if (first) this.previewCandidatePath3D(first.preview_points, first.via_points);
  }

  async _commitAvoidanceOption(seg, alt) {
    // Replace any existing auto_avoid points strictly between fromWpId and toWpId
    const startIdx = this.waypoints.findIndex(w => w.id === seg.fromWpId);
    const endIdx = this.waypoints.findIndex(w => w.id === seg.toWpId);
    if (startIdx < 0 || endIdx <= startIdx) {
      this.closeAvoidanceOptionsPanel();
      return;
    }

    const savedJoints = [...this.robot.joints];
    const insertItems = [];
    const note = alt.strategy === 'overhead_top_down'
      ? 'Vòng từ trên xuống'
      : (alt.strategy === 'side_bypass' ? 'Vòng ngang né vật cản' : 'Né vật cản');

    for (let p = 1; p < alt.path.length - 1; p++) {
      const avoidQ = alt.path[p];
      this.robot.setJointAngles(avoidQ);
      const tcpPose = this.robot.getTCPWorldPose();
      insertItems.push({
        id: Date.now() + p * 7 + Math.floor(Math.random() * 100),
        type: 'MoveJ',
        joints: avoidQ,
        cartesian: { x: tcpPose.x, y: tcpPose.y, z: tcpPose.z },
        orientation: { roll: tcpPose.roll, pitch: tcpPose.pitch, yaw: tcpPose.yaw },
        speed: seg.speed || 100,
        auto_avoid: true,
        note,
        comment: note
      });
    }
    this.robot.setJointAngles(savedJoints);

    const middleKept = this.waypoints.slice(startIdx + 1, endIdx).filter(w => !this.isAutoAvoidWaypoint(w));
    this.waypoints = [
      ...this.waypoints.slice(0, startIdx + 1),
      ...insertItems,
      ...middleKept,
      ...this.waypoints.slice(endIdx)
    ];
    this.editingIndex = -1;
    this.clearCandidatePreview3D();
    this.updateListUI();
    await this.generateAndShowCodePreview();

    this._avoidPendingQueue.shift();
    this._renderCurrentAvoidanceOptionCard();
  }

  isAutoAvoidWaypoint(wp) {
    return !!(wp && (wp.auto_avoid === true || wp.note === 'Né vật cản' || wp.comment === 'Né vật cản'));
  }

  _buildCollisionFixTips(colData) {
    const tips = [];
    const obsSet = new Set();
    (colData?.segments || []).forEach(s => (s.colliding_obstacles || []).forEach(o => obsSet.add(String(o))));
    const list = Array.from(obsSet);
    if (list.includes('Sàn máy (Z)')) {
      tips.push('Điểm chạm sàn: nâng tọa độ Z lên trên mặt sàn hoặc kiểm tra lại Bù Home / Off 3D ở Tab 3.');
    }
    if (list.some(n => n.startsWith('Tự va chạm:'))) {
      tips.push('Tự va chạm thân máy/tay gắp: mở rộng góc J2/J3/J5 ở điểm va chạm hoặc chỉnh Bù Home ở Tab 3.');
    }
    const objNames = list.filter(n => n !== 'Sàn máy (Z)' && !n.startsWith('Tự va chạm:'));
    if (objNames.length > 0) {
      tips.push(`Chạm vật thể (${objNames.join(', ')}): bấm "🛡 Đề xuất đường né", hoặc nâng điểm trung gian / dời vật thể ra khỏi quỹ đạo.`);
    }
    return tips;
  }

  _shiftObstacleDictToTcp(obs, tcpPose) {
    const bmin = obs.min || [0, 0, 0];
    const bmax = obs.max || [0, 0, 0];
    const cx = 0.5 * (bmin[0] + bmax[0]);
    const cy = 0.5 * (bmin[1] + bmax[1]);
    const cz = 0.5 * (bmin[2] + bmax[2]);
    const dx = (tcpPose.x || 0) - cx;
    const dy = (tcpPose.y || 0) - cy;
    const dz = (tcpPose.z || 0) - cz;
    const clone = { ...obs };
    clone.min = [bmin[0] + dx, bmin[1] + dy, bmin[2] + dz];
    clone.max = [bmax[0] + dx, bmax[1] + dy, bmax[2] + dz];
    if (Array.isArray(obs.center)) {
      clone.center = [obs.center[0] + dx, obs.center[1] + dy, obs.center[2] + dz];
    }
    if (typeof obs.z_min === 'number') clone.z_min = obs.z_min + dz;
    if (typeof obs.z_max === 'number') clone.z_max = obs.z_max + dz;
    if (Array.isArray(obs.sub_boxes)) {
      clone.sub_boxes = obs.sub_boxes.map(b => ({
        min: [b.min[0] + dx, b.min[1] + dy, b.min[2] + dz],
        max: [b.max[0] + dx, b.max[1] + dy, b.max[2] + dz]
      }));
    }
    return clone;
  }

  _distPointToObsDict(pt, obs) {
    const bmin = obs.min || [0, 0, 0];
    const bmax = obs.max || [0, 0, 0];
    const cx = Math.max(bmin[0], Math.min(pt.x, bmax[0]));
    const cy = Math.max(bmin[1], Math.min(pt.y, bmax[1]));
    const cz = Math.max(bmin[2], Math.min(pt.z, bmax[2]));
    return Math.hypot(pt.x - cx, pt.y - cy, pt.z - cz);
  }

  _isCloseWp(wp) {
    const t = String(wp?.type || '').toUpperCase();
    if (t === 'GRIPPER') {
      const st = String(wp.state || '').toUpperCase();
      if (st === 'CLOSE') return true;
      if (st === 'OPEN') return false;
      if (wp.gripper_mm !== undefined && wp.gripper_mm !== null) return Number(wp.gripper_mm) <= 20;
    }
    if (t === 'IO' || t === 'TOOL' || t === 'TOOL_IO') return !!Number(wp.value || 0);
    return false;
  }

  _isOpenWp(wp) {
    const t = String(wp?.type || '').toUpperCase();
    if (t === 'GRIPPER') {
      const st = String(wp.state || '').toUpperCase();
      if (st === 'OPEN') return true;
      if (st === 'CLOSE') return false;
      if (wp.gripper_mm !== undefined && wp.gripper_mm !== null) return Number(wp.gripper_mm) > 20;
    }
    if (t === 'IO' || t === 'TOOL' || t === 'TOOL_IO') return !Number(wp.value || 0);
    return false;
  }

  _computeWorkpieceAvoidanceStates(baseWaypoints, workpieces) {
    const segMap = new Map();
    if (!Array.isArray(workpieces) || workpieces.length === 0) return segMap;
    const savedJoints = [...this.robot.joints];
    const getTcp = (q) => {
      this.robot.setJointAngles(q);
      return this.robot.getTCPWorldPose();
    };
    const motionItems = [];
    baseWaypoints.forEach((wp, idx) => {
      if (Array.isArray(wp.joints) && wp.joints.length >= 6) motionItems.push({ idx, wp });
    });
    const wpStates = workpieces.map(w => ({ obs: { ...w, is_workpiece: true }, held: false }));
    const eventsBetween = (s, e) => {
      let hasClose = false, hasOpen = false;
      for (let j = s + 1; j < e; j++) {
        if (this._isCloseWp(baseWaypoints[j])) hasClose = true;
        else if (this._isOpenWp(baseWaypoints[j])) hasOpen = true;
      }
      return { hasClose, hasOpen };
    };
    const nearestResting = (pt) => {
      let bestI = -1, bestD = 130;
      wpStates.forEach((st, wi) => {
        if (st.held) return;
        const d = this._distPointToObsDict(pt, st.obs);
        if (d <= bestD) { bestD = d; bestI = wi; }
      });
      return bestI;
    };

    for (let k = 0; k < motionItems.length - 1; k++) {
      const { idx: idxA, wp: wpA } = motionItems[k];
      const { idx: idxB, wp: wpB } = motionItems[k + 1];
      const departNames = new Set();

      // Events between idxA and idxB execute physically AT idxA BEFORE moving to idxB!
      const { hasClose, hasOpen } = eventsBetween(idxA, idxB);
      if (hasClose || hasOpen) {
        const ptA = getTcp(wpA.joints);
        if (hasClose) {
          const pickI = nearestResting(ptA);
          if (pickI >= 0) wpStates[pickI].held = true;
        }
        if (hasOpen) {
          wpStates.forEach(st => {
            if (st.held) {
              st.held = false;
              st.obs = this._shiftObstacleDictToTcp(st.obs, ptA);
              departNames.add(st.obs.name);
            }
          });
        }
      }

      const nextEnd = (k + 2 < motionItems.length) ? motionItems[k + 2].idx : baseWaypoints.length;
      const { hasClose: bClose } = eventsBetween(idxB, nextEnd);
      const approachNames = new Set();
      if (bClose) {
        const pickB = nearestResting(getTcp(wpB.joints));
        if (pickB >= 0) approachNames.add(wpStates[pickB].obs.name);
      }
      const segObs = wpStates
        .filter(st => !st.held)
        .map(st => {
          const allowTcp = approachNames.has(st.obs.name) || departNames.has(st.obs.name);
          return allowTcp ? { ...st.obs, ignore_links: [7] } : st.obs;
        });
      segMap.set(idxA, segObs);
    }
    this.robot.setJointAngles(savedJoints);
    return segMap;
  }

  showCollisionReport(level, htmlMsg) {
    const el = document.getElementById('collision-report');
    if (!el) return;
    el.className = `collision-report ${level || ''}`;
    el.innerHTML = htmlMsg;
  }

  getEstimatedLinkRadii() {
    const avoidCfg = this.getAvoidanceSettings();
    const rScale = avoidCfg.radius_scale || 1.0;
    const toolRadius = Math.max(16, this.robot?.activeToolProfile?.collision?.radius_mm || 28);
    const linkRadii = [36, 36, 32, 30, 28, 26, 24, toolRadius].map(r => Math.round(r * rScale));
    for (let li = 0; li <= 6; li++) {
      const b = this.robot.stlBounds?.[li];
      if (b) {
        const sc = this.robot.linkOffsets?.[li]?.scale || 1.0;
        const dims = [b.width * sc, b.depth * sc, b.height * sc].sort((a, c) => a - c);
        linkRadii[li] = Math.round(Math.min(48, Math.max(24, Math.round(dims[0] * 0.45))) * rScale);
      }
    }
    return linkRadii;
  }

  async runPreRunCollisionCheck({ silentIfSafe = false } = {}) {
    const obstacles = window.stlManager ? window.stlManager.getWorkcellObstaclesAABB() : [];
    const workpieces = window.stlManager ? window.stlManager.getWorkcellWorkpiecesAABB() : [];
    const avoidCfg = this.getAvoidanceSettings();
    const tcpOff = this._getTcpOffsetArray();

    try {
      const payload = {
        obstacles,
        workpieces,
        dh_table: this.robot.dhTable,
        tcp_offset: tcpOff,
        sim_home_offsets: this.robot.simHomeOffsets || [0, 0, 0, 0, 0, 0],
        safety_margin_mm: avoidCfg.safety_margin_mm,
        link_radii: this.getEstimatedLinkRadii(),
        floor_z_mm: avoidCfg.floor_z_mm
      };
      if (this.waypoints.some(w => Array.isArray(w.joints))) {
        payload.waypoints = this.waypoints;
      } else {
        payload.joints = this.robot.joints;
      }

      const res = await fetch('/api/check_collision', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload)
      });
      if (!res.ok) throw new Error(`HTTP ${res.status}`);
      const data = await res.json();

      document.querySelectorAll('.waypoint-card').forEach(el => el.classList.remove('colliding'));
      if (data.colliding) {
        const badLinks = new Set();
        const details = [];
        const obsNames = new Set();
        if (Array.isArray(data.segments)) {
          data.segments.forEach(seg => {
            (seg.colliding_links || []).forEach(l => badLinks.add(l));
            (seg.colliding_obstacles || []).forEach(o => obsNames.add(String(o)));
            document.getElementById(`wp-item-${seg.from_index}`)?.classList.add('colliding');
            document.getElementById(`wp-item-${seg.to_index}`)?.classList.add('colliding');
            details.push(`#${seg.from_index + 1}→#${seg.to_index + 1} chạm ${(seg.colliding_obstacles || []).join(', ')} (${seg.min_clearance_mm} mm)`);
          });
        } else {
          (data.colliding_links || []).forEach(l => badLinks.add(l));
          (data.colliding_obstacles || []).forEach(o => obsNames.add(String(o)));
          details.push(`Chạm ${(data.colliding_obstacles || []).join(', ')} (${data.min_clearance_mm} mm)`);
        }
        const canSuggestAvoid = Array.from(obsNames).some(n => n !== 'Sàn máy (Z)' && !n.startsWith('Tự va chạm:'));
        const fixTips = this._buildCollisionFixTips(data);
        const tipsHtml = fixTips.length
          ? `<div style="margin-top:4px;font-size:11px;opacity:0.9;">💡 ${fixTips.join('<br>💡 ')}</div>`
          : '';
        const btnHtml = canSuggestAvoid
          ? `<button type="button" class="btn btn-warning" style="margin-top:6px;width:100%;justify-content:center;font-size:11px;padding:5px 8px;" onclick="window.trajectoryManager.openAvoidanceOptionsPanel({silentIfClear:false})">🔀 Xem &amp; Chọn phương án né trên 3D</button>`
          : '';
        this.robot.setCollisionHighlight?.(Array.from(badLinks));
        this.showCollisionReport('danger', `⛔ <b>Phát hiện va chạm!</b><br>${details.slice(0, 3).join('<br>')}${tipsHtml}${btnHtml}`);
        if (!silentIfSafe) {
          window.app?.toast?.('Phát hiện va chạm — đã tô đỏ khâu va chạm & gợi ý hướng xử lý', 'error');
        }
        return { ok: false, data, details };
      }

      this.robot.clearCollisionHighlight?.();
      if (!silentIfSafe) {
        this.showCollisionReport(
          'safe',
          `✅ <b>An toàn — Không có va chạm</b><br>Khoảng hở nhỏ nhất: <b>${data.min_clearance_mm} mm</b> (lề: ${avoidCfg.safety_margin_mm} mm)`
        );
        window.app?.toast?.(`Không có va chạm (hở ${data.min_clearance_mm} mm)`, 'success');
      }
      return { ok: true, data, details: [] };
    } catch (err) {
      if (!silentIfSafe) {
        this.showCollisionReport('danger', `Lỗi kiểm tra va chạm: ${err.message}`);
        window.app?.toast?.('Lỗi kiểm tra va chạm: ' + err.message, 'error');
      }
      return null;
    }
  }

  async checkTrajectoryCollisionsUI() {
    return this.runPreRunCollisionCheck({ silentIfSafe: false });
  }
}
