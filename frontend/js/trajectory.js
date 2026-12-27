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
    const btnAvoid = document.getElementById('btn-auto-avoid');
    if (btnAvoid) btnAvoid.onclick = () => this.autoAvoidObstacles();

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

  /* --------- WebSocket Real-Hardware Stream Progress Handlers --------- */
  handleStreamProgress(msg) {
    if (!this.isHardwareStreaming) return;
    const lbl = document.getElementById('stream-progress-label');
    if (lbl) {
      lbl.textContent = `⚡ ${msg.step}/${msg.total}`;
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

    // Pre-flight self-collision (gripper <-> body), floor & obstacle check BEFORE simulation or real run!
    const colCheck = await this.runPreRunCollisionCheck({ silentIfSafe: true });
    if (colCheck && !colCheck.ok) {
      const summary = (colCheck.details || []).slice(0, 3).join('\n');
      if (realMode) {
        window.app?.toast?.('⛔ PHÁT HIỆN VA CHẠM — Đã khóa Chạy Thực Tế để bảo vệ tay máy & tay gắp!', 'error', 4500);
        return;
      }
      const proceedInspect = confirm(
        `⛔ PHÁT HIỆN VA CHẠM (Tay gắp / Thân máy / Sàn / Vật cản):\n` +
        `${summary}\n\n` +
        `Các khâu va chạm đã được tô ĐỎ trên 3D.\n` +
        `Bấm HỦY (Cancel) để dừng lại chỉnh sửa, hoặc OK nếu bạn chỉ muốn chạy thử để quan sát điểm va chạm.`
      );
      if (!proceedInspect) {
        window.app?.toast?.('⛔ Đã dừng mô phỏng do phát hiện va chạm!', 'warning', 3000);
        return;
      }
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
    const hasObstacles = obstacles.length > 0;
    const motionCount = this.waypoints.filter(w => Array.isArray(w.joints)).length;
    const alreadyAvoided = this.waypoints.some(w => this.isAutoAvoidWaypoint(w));
    const avoidSig = JSON.stringify({ p: this._computeProgramSignature(24), obs: obstacles, cfg: avoidCfg });
    if (
      avoidCfg.auto_avoid_on_sim &&
      motionCount >= 2 &&
      this._avoidVerifiedSig !== avoidSig &&
      (hasObstacles ? !alreadyAvoided : alreadyAvoided)
    ) {
      const ok = await this.autoAvoidObstacles({ silentIfClear: true });
      if (!ok) return;
      this._avoidVerifiedSig = JSON.stringify({ p: this._computeProgramSignature(24), obs: obstacles, cfg: avoidCfg });
    } else {
      this._avoidVerifiedSig = avoidSig;
    }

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

    this.isPlaying = true;
    if (btnSim) btnSim.innerText = '⏹ Dừng Mô Phỏng';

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
      } else if (String(wp.type || '').toUpperCase() === 'SETIO') {
        window.serialUI?.logMessage?.('SYS', `[SIM] ${wp.label || 'Tool IO'} (Pin ${wp.pin || 1} = ${wp.value ? 1 : 0})`);
        await new Promise(r => setTimeout(r, Math.min(400, wp.dwell_ms ?? 250)));
      } else if (String(wp.type || '').toUpperCase() === 'WAIT') {
        const ms = Math.max(0, wp.delay_ms || 0);
        await new Promise(r => setTimeout(r, Math.min(ms, 600)));
      }
    }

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

  isAutoAvoidWaypoint(wp) {
    return !!(wp && (wp.auto_avoid === true || wp.note === 'Né vật cản' || wp.comment === 'Né vật cản'));
  }

  async autoAvoidObstacles(opts = {}) {
    const silentIfClear = !!opts.silentIfClear;
    const obstacles = window.stlManager ? window.stlManager.getWorkcellObstaclesAABB() : [];

    const baseWaypoints = this.waypoints.filter(w => !this.isAutoAvoidWaypoint(w));
    const removedAvoidCount = this.waypoints.length - baseWaypoints.length;

    if (obstacles.length === 0) {
      this.robot.clearCollisionHighlight?.();
      if (removedAvoidCount > 0) {
        this.waypoints = baseWaypoints;
        this.updateListUI();
        await this.generateAndShowCodePreview();
        this.showCollisionReport(
          'safe',
          `✅ Không còn vật cản — đã gỡ <b>${removedAvoidCount} điểm né vật cản</b> và trả về quỹ đạo ban đầu.`
        );
        if (!silentIfClear) {
          window.app?.toast?.(`Đã gỡ ${removedAvoidCount} điểm né và khôi phục quỹ đạo ban đầu`, 'success');
        }
        return true;
      }
      if (!silentIfClear) {
        this.showCollisionReport('safe', 'Chưa có vật cản nào để né. Thêm hộp cản, trụ cản hoặc STL ở mục Vật Cản.');
        window.app?.toast?.('Chưa có vật cản nào trong Workcell', 'info');
      }
      return false;
    }

    const motionIndices = [];
    baseWaypoints.forEach((wp, idx) => {
      if (wp.joints) motionIndices.push(idx);
    });
    if (motionIndices.length < 2) {
      if (!silentIfClear) {
        window.app?.toast?.('Cần ít nhất 2 điểm chuyển động để tính đường né vật cản!', 'warning');
      }
      return false;
    }

    const tcpOff = this._getTcpOffsetArray();
    const avoidCfg = this.getAvoidanceSettings();
    const linkRadii = this.getEstimatedLinkRadii();

    const btnAvoid = document.getElementById('btn-auto-avoid');
    const origBtnText = btnAvoid ? btnAvoid.innerText : '';
    if (btnAvoid) {
      btnAvoid.disabled = true;
      btnAvoid.innerText = '⏳ Đang tính RRT...';
    }

    try {
      const newWaypoints = [];
      let addedAvoidPoints = 0;

      for (let i = 0; i < baseWaypoints.length; i++) {
        const wp = baseWaypoints[i];
        newWaypoints.push(wp);

        if (!wp.joints) continue;
        let nextMotionIdx = -1;
        for (let k = i + 1; k < baseWaypoints.length; k++) {
          if (baseWaypoints[k].joints) {
            nextMotionIdx = k;
            break;
          }
        }
        if (nextMotionIdx === -1) continue;

        const wpNext = baseWaypoints[nextMotionIdx];
        const res = await fetch('/api/plan_avoidance', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            start_joints: wp.joints,
            goal_joints: wpNext.joints,
            obstacles: obstacles,
            dh_table: this.robot.dhTable,
            tcp_offset: tcpOff,
            sim_home_offsets: this.robot.simHomeOffsets || [0, 0, 0, 0, 0, 0],
            safety_margin_mm: avoidCfg.safety_margin_mm,
            link_radii: linkRadii,
            max_iters: avoidCfg.max_iters,
            time_budget_sec: avoidCfg.time_budget_sec,
            floor_z_mm: avoidCfg.floor_z_mm
          })
        });
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        const data = await res.json();
        if (!data.success) {
          this.showCollisionReport('danger', `⚠️ Đoạn #${i + 1} → #${nextMotionIdx + 1}: ${data.message}`);
          window.app?.toast?.(`Đoạn #${i + 1}→#${nextMotionIdx + 1}: ${data.message}`, 'error', 3600);
          return false;
        }
        if (!data.direct_clear && data.path && data.path.length > 2) {
          const savedJoints = [...this.robot.joints];
          const avoidSpeed = wp.speed || window.serialUI?.getMotorSettings?.().speed || 100;
          for (let p = 1; p < data.path.length - 1; p++) {
            addedAvoidPoints++;
            const avoidQ = data.path[p];
            this.robot.setJointAngles(avoidQ);
            const tcpPose = this.robot.getTCPWorldPose();
            newWaypoints.push({
              id: Date.now() + addedAvoidPoints,
              type: 'MoveJ',
              joints: avoidQ,
              cartesian: { x: tcpPose.x, y: tcpPose.y, z: tcpPose.z },
              orientation: { roll: tcpPose.roll, pitch: tcpPose.pitch, yaw: tcpPose.yaw },
              speed: avoidSpeed,
              auto_avoid: true,
              note: 'Né vật cản',
              comment: 'Né vật cản'
            });
          }
          this.robot.setJointAngles(savedJoints);
        }
      }

      const obsNames = obstacles.map(o => o.name).join(', ');
      this.robot.clearCollisionHighlight?.();
      this.waypoints = newWaypoints;
      this.editingIndex = -1;
      if (addedAvoidPoints > 0) {
        this.updateListUI();
        await this.generateAndShowCodePreview();
        this.showCollisionReport(
          'warn',
          `🛡 Đã quét ${obstacles.length} vật cản (${obsNames}) và sinh <b>${addedAvoidPoints} điểm MoveJ</b> né an toàn. Đường tránh hiển thị màu vàng trên 3D.`
        );
        if (!silentIfClear) {
          window.app?.toast?.(`Đã sinh ${addedAvoidPoints} điểm né vật cản an toàn`, 'success');
        }
      } else {
        this.updateListUI();
        await this.generateAndShowCodePreview();
        this.showCollisionReport(
          'safe',
          `✅ Quét ${obstacles.length} vật cản (${obsNames}): đường đi thông thoáng, không va chạm.`
        );
        if (!silentIfClear) {
          window.app?.toast?.('Đường đi hiện tại thông thoáng!', 'success');
        }
      }
      return true;
    } catch (err) {
      this.showCollisionReport('danger', `⛔ Lỗi tính toán né vật cản: ${err.message}`);
      window.app?.toast?.('Lỗi né vật cản: ' + err.message, 'error');
      return false;
    } finally {
      if (btnAvoid) {
        btnAvoid.disabled = false;
        btnAvoid.innerText = origBtnText || '🛡 Né vật cản';
      }
    }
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
    const avoidCfg = this.getAvoidanceSettings();
    const tcpOff = this._getTcpOffsetArray();

    try {
      const payload = {
        obstacles,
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
        if (Array.isArray(data.segments)) {
          data.segments.forEach(seg => {
            (seg.colliding_links || []).forEach(l => badLinks.add(l));
            document.getElementById(`wp-item-${seg.from_index}`)?.classList.add('colliding');
            document.getElementById(`wp-item-${seg.to_index}`)?.classList.add('colliding');
            details.push(`#${seg.from_index + 1}→#${seg.to_index + 1} chạm ${(seg.colliding_obstacles || []).join(', ')} (${seg.min_clearance_mm} mm)`);
          });
        } else {
          (data.colliding_links || []).forEach(l => badLinks.add(l));
          details.push(`Chạm ${(data.colliding_obstacles || []).join(', ')} (${data.min_clearance_mm} mm)`);
        }
        this.robot.setCollisionHighlight?.(Array.from(badLinks));
        this.showCollisionReport('danger', `⛔ <b>Phát hiện va chạm!</b><br>${details.slice(0, 3).join('<br>')}`);
        if (!silentIfSafe) {
          window.app?.toast?.('Phát hiện va chạm — các khâu bị tô đỏ trên 3D', 'error');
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
