/**
 * Trajectory Programming & 3D Simulation Player (LAKRobo6-API)
 */
class TrajectoryManager {
  constructor(robot, wsClient) {
    this.robot = robot;
    this.wsClient = wsClient;
    this.waypoints = [];
    this.savedTrajectories = [];
    this.isPlaying = false;
    this.previewGroup = null;

    this.setupUI();
  }

  setupUI() {
    document.getElementById('btn-add-movej').onclick = () => this.addWaypoint('MoveJ');
    document.getElementById('btn-add-movel').onclick = () => this.addWaypoint('MoveL');
    document.getElementById('btn-add-gripper-open').onclick = () => this.addGripperWaypoint('OPEN');
    document.getElementById('btn-add-gripper-close').onclick = () => this.addGripperWaypoint('CLOSE');
    document.getElementById('btn-add-wait').onclick = () => this.addWaitWaypoint(500);

    document.getElementById('btn-clear-waypoints').onclick = () => {
      if (this.isPlaying) {
        alert("Không thể xóa kịch bản khi robot đang chạy!");
        return;
      }
      if (confirm("Bạn có chắc muốn xóa toàn bộ kịch bản không?")) {
        this.waypoints = [];
        this.updateListUI();
      }
    };

    document.getElementById('btn-play-sim').onclick = () => this.toggleSimulation(false);
    const btnPlayReal = document.getElementById('btn-play-real');
    if (btnPlayReal) btnPlayReal.onclick = () => this.toggleSimulation(true);
    document.getElementById('btn-export-gcode').onclick = () => this.exportGCodeFile();
    document.getElementById('btn-stream-usb').onclick = () => this.streamToUSB();
    const btnCheckCol = document.getElementById('btn-check-collision');
    if (btnCheckCol) {
      btnCheckCol.onclick = () => this.checkTrajectoryCollisionsUI();
    }
    const btnAvoid = document.getElementById('btn-auto-avoid');
    if (btnAvoid) {
      btnAvoid.onclick = () => this.autoAvoidObstacles();
    }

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
          setTimeout(() => { btnCopyGcode.innerText = '📋 Copy'; }, 1500);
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
      try {
        localStorage.setItem('lakrobo6_avoid_settings', JSON.stringify(cfg));
      } catch (_) {}
    };

    applyToInputs(this.getAvoidanceSettings());
    Object.values(ids).forEach(el => {
      if (el) el.onchange = saveFromInputs;
    });

    const btnReset = document.getElementById('btn-reset-avoid-settings');
    if (btnReset) {
      btnReset.onclick = () => {
        localStorage.removeItem('lakrobo6_avoid_settings');
        applyToInputs(this.getAvoidanceSettings());
      };
    }
  }

  addWaypoint(type) {
    const tcp = this.robot.getTCPWorldPose();
    const joints = [...this.robot.joints];
    const defaultSpeed = window.serialUI?.getMotorSettings?.().speed || 100;
    
    const wp = {
      id: Date.now(),
      type: type,
      joints: joints,
      cartesian: { x: tcp.x, y: tcp.y, z: tcp.z },
      orientation: { roll: tcp.roll, pitch: tcp.pitch, yaw: tcp.yaw },
      speed: defaultSpeed
    };

    this.waypoints.push(wp);
    this.updateListUI();
  }

  addGripperWaypoint(state) {
    this.waypoints.push({
      id: Date.now(),
      type: 'Gripper',
      state: state,
      pin: 1
    });
    this.updateListUI();
  }

  addWaitWaypoint(ms) {
    this.waypoints.push({
      id: Date.now(),
      type: 'Wait',
      delay_ms: ms
    });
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
      alert("Kịch bản hiện tại đang trống! Hãy thêm điểm trước khi lưu.");
      return;
    }
    const sel = document.getElementById('saved-trajectory-select');
    const existing = this.savedTrajectories.find(t => t.id === sel?.value);
    const defaultName = existing ? existing.name : `Quỹ đạo ${this.savedTrajectories.length + 1}`;
    const name = prompt("Nhập tên quỹ đạo để lưu trữ cho những lần mở sau:", defaultName);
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
    alert(`✅ Đã lưu quỹ đạo "${cleanName}" (${copyWps.length} điểm)!`);
  }

  loadNamedTrajectory() {
    const sel = document.getElementById('saved-trajectory-select');
    const item = this.savedTrajectories.find(t => t.id === sel?.value);
    if (!item) {
      alert("Vui lòng chọn 1 quỹ đạo trong danh sách để mở!");
      return;
    }
    this.waypoints = JSON.parse(JSON.stringify(item.waypoints || []));
    this.updateListUI(true);
    this.generateAndShowCodePreview();
  }

  deleteNamedTrajectory() {
    const sel = document.getElementById('saved-trajectory-select');
    const idx = this.savedTrajectories.findIndex(t => t.id === sel?.value);
    if (idx < 0) {
      alert("Vui lòng chọn 1 quỹ đạo cần xóa!");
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

  renderTrajectoryPreview3D() {
    const scene = this.robot?.scene;
    if (!scene || typeof THREE === 'undefined') return;

    if (this.previewGroup) {
      scene.remove(this.previewGroup);
      this.previewGroup.traverse((c) => {
        if (c.geometry) c.geometry.dispose();
        if (c.material) c.material.dispose();
      });
      this.previewGroup = null;
    }

    const motionWps = this.waypoints.filter(w => Array.isArray(w.joints));
    if (motionWps.length === 0) return;

    const group = new THREE.Group();
    group.name = 'TrajectoryPreview3D';

    const savedJoints = [...this.robot.joints];
    const tmpVec = new THREE.Vector3();
    const pathPts = [];
    const hasAvoidance = motionWps.some(w => this.isAutoAvoidWaypoint(w));

    for (let i = 0; i < motionWps.length; i++) {
      const wp = motionWps[i];
      this.robot.setJointAngles(wp.joints);
      this.robot.tcpTarget.getWorldPosition(tmpVec);
      const wpPos = tmpVec.clone();

      // Add waypoint sphere marker
      const isAvoid = this.isAutoAvoidWaypoint(wp);
      const markerGeo = new THREE.SphereGeometry(isAvoid ? 5.5 : 4.5, 10, 10);
      const markerMat = new THREE.MeshBasicMaterial({ color: isAvoid ? 0xfbbf24 : 0x22c55e });
      const marker = new THREE.Mesh(markerGeo, markerMat);
      marker.position.copy(wpPos);
      group.add(marker);

      if (i === 0) {
        pathPts.push(wpPos);
      } else {
        const prevQ = motionWps[i - 1].joints;
        const nextQ = wp.joints;
        const steps = 12;
        for (let s = 1; s <= steps; s++) {
          const t = s / steps;
          const interp = prevQ.map((q, j) => q + t * (nextQ[j] - q));
          this.robot.setJointAngles(interp);
          this.robot.tcpTarget.getWorldPosition(tmpVec);
          pathPts.push(tmpVec.clone());
        }
      }
    }

    this.robot.setJointAngles(savedJoints);

    if (pathPts.length >= 2) {
      const lineGeo = new THREE.BufferGeometry().setFromPoints(pathPts);
      const lineMat = new THREE.LineBasicMaterial({
        color: hasAvoidance ? 0xfbbf24 : 0x38bdf8,
        linewidth: 2
      });
      group.add(new THREE.Line(lineGeo, lineMat));
    }

    scene.add(group);
    this.previewGroup = group;
  }

  updateListUI(shouldPersist = true) {
    const container = document.getElementById('waypoint-list');
    document.getElementById('waypoint-count').innerText = `${this.waypoints.length} Điểm`;

    if (shouldPersist) {
      this.persistWaypoints();
    }
    this.renderTrajectoryPreview3D();

    if (this.waypoints.length === 0) {
      container.innerHTML = '<div style="color: var(--text-dim); text-align: center; padding: 16px;">Chưa có điểm nào trong kịch bản.</div>';
      return;
    }

    container.innerHTML = this.waypoints.map((wp, idx) => {
      let badgeClass = 'type-movej';
      let infoText = '';

      if (wp.type === 'MoveJ') {
        badgeClass = 'type-movej';
        infoText = `J1:${wp.joints[0]}° J2:${wp.joints[1]}°...`;
      } else if (wp.type === 'MoveL') {
        badgeClass = 'type-movel';
        infoText = `X:${wp.cartesian.x} Y:${wp.cartesian.y} Z:${wp.cartesian.z}`;
      } else if (wp.type === 'Gripper') {
        badgeClass = 'type-gripper';
        infoText = `Kẹp ${wp.state === 'OPEN' ? 'MỞ' : 'ĐÓNG'}`;
      } else if (wp.type === 'Wait') {
        badgeClass = 'type-gripper';
        infoText = `Chờ ${wp.delay_ms}ms`;
      }

      const avoidBadge = this.isAutoAvoidWaypoint(wp)
        ? `<span style="font-size: 9px; padding: 1px 4px; border-radius: 3px; background: rgba(251, 191, 36, 0.2); color: #fbbf24; border: 1px solid rgba(251, 191, 36, 0.4);">🛡 Né</span>`
        : '';

      return `
        <div class="waypoint-item" id="wp-item-${idx}">
          <div style="display: flex; align-items: center; gap: 6px;">
            <span style="color: var(--text-dim); font-size: 10px;">#${idx + 1}</span>
            <span class="waypoint-type ${badgeClass}">${wp.type}</span>
            ${avoidBadge}
            <span style="font-size: 11px; color: #cbd5e1;">${infoText}</span>
          </div>
          <div style="display: flex; gap: 4px;">
            <button class="btn" style="padding: 2px 4px; font-size: 10px;" onclick="window.trajectoryManager.goToWaypoint(${idx})" title="Di chuyển robot tới điểm này">📍</button>
            <button class="btn" style="padding: 2px 4px; font-size: 10px;" onclick="window.trajectoryManager.deleteWaypoint(${idx})" title="Xóa">✕</button>
          </div>
        </div>
      `;
    }).join('');
  }

  goToWaypoint(idx) {
    const wp = this.waypoints[idx];
    if (wp && wp.joints) {
      window.app.setJointsFromExternal(wp.joints);
    }
  }

  deleteWaypoint(idx) {
    if (this.isPlaying) {
      alert("Vui lòng dừng mô phỏng/chạy thực tế trước khi xóa điểm!");
      return;
    }
    this.waypoints.splice(idx, 1);
    this.updateListUI();
  }

  async toggleSimulation(realMode = false) {
    const btnSim = document.getElementById('btn-play-sim');
    const btnReal = document.getElementById('btn-play-real');
    if (this.isPlaying) {
      this.isPlaying = false;
      if (btnSim) btnSim.innerText = "▶ Chạy Mô Phỏng";
      if (btnReal) btnReal.innerText = "🤖 Chạy Thực Tế";
      return;
    }

    if (this.waypoints.length < 2) {
      alert("Cần tối thiểu 2 điểm để mô phỏng đường đi!");
      return;
    }

    if (realMode && (!window.serialUI || !window.serialUI.isConnected)) {
      alert("⚠️ Chưa kết nối USB STM32! Hãy kết nối cổng COM trước khi bấm Chạy Thực Tế.");
      return;
    }
    if (realMode && window.serialUI?.estopActive) {
      alert("⛔ E-STOP đang kích hoạt! Hãy tắt E-STOP (M999) trước khi chạy thực tế.");
      return;
    }

    // Automatically check & insert obstacle-avoidance points before simulation if enabled
    const avoidCfg = this.getAvoidanceSettings();
    const hasObstacles = window.stlManager && window.stlManager.workcellObjects.length > 0;
    const motionCount = this.waypoints.filter(w => Array.isArray(w.joints)).length;
    const alreadyAvoided = this.waypoints.some(w => this.isAutoAvoidWaypoint(w));
    if (avoidCfg.auto_avoid_on_sim && motionCount >= 2 && (hasObstacles ? !alreadyAvoided : alreadyAvoided)) {
      const ok = await this.autoAvoidObstacles({ silentIfClear: true });
      if (!ok) return;
    }

    this.isPlaying = true;
    if (realMode) {
      if (btnReal) btnReal.innerText = "⏹ Dừng Thực Tế";
      if (window.serialUI) window.serialUI.setEnableButtonState(true);
    } else if (btnSim) {
      btnSim.innerText = "⏹ Dừng Mô Phỏng";
    }

    for (let i = 0; i < this.waypoints.length; i++) {
      if (!this.isPlaying) break;
      if (realMode && window.serialUI?.estopActive) {
        this.isPlaying = false;
        break;
      }

      document.querySelectorAll('.waypoint-item').forEach(el => el.classList.remove('active'));
      const activeEl = document.getElementById(`wp-item-${i}`);
      if (activeEl) activeEl.classList.add('active');

      const wp = this.waypoints[i];
      if (wp.joints) {
        if (realMode && window.serialUI && window.serialUI.isConnected) {
          window.serialUI.sendJointJog(wp.joints, false);
        }
        await this.animateInterpolation(this.robot.joints, wp.joints, 30, realMode);
      } else if (wp.type === 'Gripper') {
        if (realMode && window.serialUI?.isConnected) {
          await window.serialUI.sendGripper(wp.state, wp.pin || 1);
        } else {
          window.serialUI?.logMessage?.('SYS', `[SIM] Gripper ${wp.state === 'CLOSE' ? 'CLOSE' : 'OPEN'} (Pin ${wp.pin || 1})`);
        }
        await new Promise(r => setTimeout(r, 250));
      } else if (wp.type === 'Wait') {
        const ms = Math.max(0, wp.delay_ms || 0);
        await new Promise(r => setTimeout(r, realMode ? ms : Math.min(ms, 500)));
      }
    }

    this.isPlaying = false;
    if (btnSim) btnSim.innerText = "▶ Chạy Mô Phỏng";
    if (btnReal) btnReal.innerText = "🤖 Chạy Thực Tế";
    document.querySelectorAll('.waypoint-item').forEach(el => el.classList.remove('active'));
  }

  computeMoveDurationMs(startQ, endQ) {
    const cfg = window.serialUI?.getMotorSettings?.() || {};
    const fScale = Math.max(0.05, Math.min(3.0, (cfg.speed || 100) / 100.0));
    const hardCap = Math.min(cfg.max_steps_sec || 4000, 24000);
    const accel = Math.max(50, parseFloat(cfg.accel) || 2500);
    let durationSec = 0;

    for (let k = 0; k < 6; k++) {
      const deltaDeg = Math.abs((endQ[k] || 0) - (startQ[k] || 0));
      if (deltaDeg <= 0.001) continue;
      const ppr = cfg.ppr?.[k] || 3200;
      const gear = cfg.gear?.[k] || 1;
      const deltaSteps = (deltaDeg * ppr * gear) / 360.0;
      const baseSpd = cfg.axis_speed?.[k] || 2000;
      const effSpeed = Math.max(50, Math.min(hardCap, baseSpd * fScale));
      // Trapezoidal / triangular stepper timing profile matching STM32 accel & max speed
      const dRamp = (effSpeed * effSpeed) / accel;
      const t = (deltaSteps >= dRamp)
        ? (deltaSteps / effSpeed) + (effSpeed / accel)
        : 2.0 * Math.sqrt(deltaSteps / accel);
      if (t > durationSec) durationSec = t;
    }
    return durationSec * 1000.0;
  }

  computeSimDurationMs(startQ, endQ) {
    // Fast, smooth, comfortable-to-watch 3D preview independent of real motor gear/speed limits
    let maxDeg = 0;
    for (let k = 0; k < 6; k++) {
      const d = Math.abs((endQ[k] || 0) - (startQ[k] || 0));
      if (d > maxDeg) maxDeg = d;
    }
    if (maxDeg <= 0.01) return 120;
    // ~110 deg/s visual speed, clamped cleanly to [380 ms, 1500 ms] per segment
    return Math.max(380, Math.min(1500, (maxDeg / 110.0) * 1000.0));
  }

  animateInterpolation(startQ, endQ, steps = 30, realMode = false) {
    const durationMs = realMode
      ? Math.max(150, this.computeMoveDurationMs(startQ, endQ) * 1.03 + 60)
      : this.computeSimDurationMs(startQ, endQ);

    return new Promise((resolve) => {
      const startTime = performance.now();
      const stepFrame = () => {
        if (!this.isPlaying) {
          resolve();
          return;
        }
        const elapsed = performance.now() - startTime;
        const t = Math.min(1.0, elapsed / durationMs);
        if (t >= 1.0) {
          window.app.setJointsFromExternal(endQ);
          resolve();
          return;
        }
        const s = realMode ? t : (10 * Math.pow(t, 3) - 15 * Math.pow(t, 4) + 6 * Math.pow(t, 5));
        const interpQ = startQ.map((q, i) => q + s * ((endQ[i] || 0) - (q || 0)));
        window.app.setJointsFromExternal(interpQ);
        requestAnimationFrame(stepFrame);
      };
      requestAnimationFrame(stepFrame);
    });
  }

  async exportGCodeFile() {
    if (this.waypoints.length === 0) {
      alert("Kịch bản đang trống! Hãy thêm ít nhất 1 điểm.");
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
    } catch (e) {
      alert("Lỗi khi xuất G-code: " + e.message);
    }
  }

  async streamToUSB() {
    if (this.waypoints.length === 0) {
      alert("Chưa có điểm nào để truyền!");
      return;
    }
    if (!window.serialUI || !window.serialUI.isConnected) {
      alert("⚠️ Chưa kết nối USB STM32! Hãy kết nối cổng COM trước khi truyền chương trình.");
      return;
    }
    if (window.serialUI.estopActive) {
      alert("⛔ E-STOP đang kích hoạt! Hãy tắt E-STOP (M999) trước khi truyền chương trình.");
      return;
    }

    if (!confirm("Bắt đầu truyền toàn bộ kịch bản xuống vi điều khiển STM32 qua USB?")) return;

    const defaultSpeed = window.serialUI?.getMotorSettings?.().speed || 100;
    try {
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
        alert(`Đã đưa ${data.lines_queued} lệnh vào hàng đợi truyền USB! Theo dõi tiến trình trong Terminal.`);
      } else {
        alert("Lỗi: " + (data.error || "Không thể truyền dữ liệu. Hãy đảm bảo đã kết nối cổng USB!"));
      }
    } catch (e) {
      alert("Lỗi kết nối API: " + e.message);
    }
  }

  isAutoAvoidWaypoint(wp) {
    return !!(wp && (wp.auto_avoid === true || wp.note === 'Né vật cản' || wp.comment === 'Né vật cản'));
  }

  async autoAvoidObstacles(opts = {}) {
    const silentIfClear = !!opts.silentIfClear;
    const obstacles = window.stlManager ? window.stlManager.getWorkcellObstaclesAABB() : [];

    // Strip previous auto-generated avoidance points before re-planning / restoring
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
        alert("Cần ít nhất 2 điểm MoveJ/MoveL trong kịch bản để tính đường né vật cản!");
      }
      return false;
    }

    const tcpOff = [
      this.robot.tcpOffset.x, this.robot.tcpOffset.y, this.robot.tcpOffset.z,
      this.robot.tcpOffset.roll, this.robot.tcpOffset.pitch, this.robot.tcpOffset.yaw
    ];

    const avoidCfg = this.getAvoidanceSettings();
    const rScale = avoidCfg.radius_scale || 1.0;

    // Estimate each robot link's cross-section radius from its loaded STL bounds (use smallest dim, capped sensibly)
    const linkRadii = [36, 36, 32, 30, 28, 26, 24].map(r => Math.round(r * rScale));
    for (let li = 0; li <= 6; li++) {
      const b = this.robot.stlBounds?.[li];
      if (b) {
        const sc = this.robot.linkOffsets?.[li]?.scale || 1.0;
        const dims = [b.width * sc, b.depth * sc, b.height * sc].sort((a, c) => a - c);
        linkRadii[li] = Math.round(Math.min(48, Math.max(24, Math.round(dims[0] * 0.45))) * rScale);
      }
    }

    const btnAvoid = document.getElementById('btn-auto-avoid');
    const origBtnText = btnAvoid ? btnAvoid.innerText : '';
    if (btnAvoid) {
      btnAvoid.disabled = true;
      btnAvoid.innerText = '⏳ Đang quét & né...';
    }

    try {
      const newWaypoints = [];
      let addedAvoidPoints = 0;

      for (let i = 0; i < baseWaypoints.length; i++) {
        const wp = baseWaypoints[i];
        newWaypoints.push(wp);

        // Find next motion waypoint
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
        if (!res.ok) {
          throw new Error(`HTTP ${res.status}`);
        }
        const data = await res.json();
        if (!data.success) {
          alert(`⚠️ Đoạn #${i + 1} → #${nextMotionIdx + 1}: ${data.message}`);
          return false;
        }
        if (!data.direct_clear && data.path && data.path.length > 2) {
          const savedJoints = [...this.robot.joints];
          const avoidSpeed = wp.speed || window.serialUI?.getMotorSettings?.().speed || 100;
          // Insert intermediate avoidance MoveJ waypoints with real FK poses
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
      this.collidingWpIndices = new Set();
      this.waypoints = newWaypoints;
      if (addedAvoidPoints > 0) {
        this.updateListUI();
        await this.generateAndShowCodePreview();
        const restoredNote = removedAvoidCount > 0 ? ` (đã dọn ${removedAvoidCount} điểm né cũ)` : '';
        this.showCollisionReport(
          'warn',
          `🛡 Đã quét ${obstacles.length} vật cản (${obsNames}) và sinh <b>${addedAvoidPoints} điểm MoveJ</b> né an toàn${restoredNote}. Đường tránh hiển thị màu vàng trên 3D.`
        );
        if (!silentIfClear) {
          window.app?.toast?.(`Đã sinh ${addedAvoidPoints} điểm né vật cản an toàn`, 'success');
        }
      } else {
        if (removedAvoidCount > 0) {
          this.updateListUI();
          await this.generateAndShowCodePreview();
          this.showCollisionReport(
            'safe',
            `✅ Đã quét ${obstacles.length} vật cản (${obsNames}): không còn bị cản — đã gỡ <b>${removedAvoidCount} điểm né cũ</b> và trả về quỹ đạo ban đầu.`
          );
          if (!silentIfClear) {
            window.app?.toast?.(`Đã gỡ ${removedAvoidCount} điểm né cũ và khôi phục quỹ đạo ban đầu`, 'success');
          }
        } else {
          await this.generateAndShowCodePreview();
          this.showCollisionReport(
            'safe',
            `✅ Quét ${obstacles.length} vật cản (${obsNames}): đường đi thông thoáng, không va chạm.`
          );
          if (!silentIfClear) {
            window.app?.toast?.('Đường đi hiện tại thông thoáng!', 'success');
          }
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
    const linkRadii = [36, 36, 32, 30, 28, 26, 24].map(r => Math.round(r * rScale));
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

  async checkTrajectoryCollisionsUI() {
    const obstacles = window.stlManager ? window.stlManager.getWorkcellObstaclesAABB() : [];
    const avoidCfg = this.getAvoidanceSettings();
    const tcpOff = [
      this.robot.tcpOffset.x, this.robot.tcpOffset.y, this.robot.tcpOffset.z,
      this.robot.tcpOffset.roll, this.robot.tcpOffset.pitch, this.robot.tcpOffset.yaw
    ];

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

      document.querySelectorAll('.waypoint-item').forEach(el => el.classList.remove('colliding'));
      if (data.colliding) {
        const badLinks = new Set();
        const details = [];
        if (Array.isArray(data.segments)) {
          data.segments.forEach(seg => {
            (seg.colliding_links || []).forEach(l => badLinks.add(l));
            const elA = document.getElementById(`wp-item-${seg.from_index}`);
            const elB = document.getElementById(`wp-item-${seg.to_index}`);
            if (elA) elA.classList.add('colliding');
            if (elB) elB.classList.add('colliding');
            details.push(`#${seg.from_index + 1}→#${seg.to_index + 1} chạm ${(seg.colliding_obstacles || []).join(', ')} (${seg.min_clearance_mm} mm)`);
          });
        } else {
          (data.colliding_links || []).forEach(l => badLinks.add(l));
          details.push(`Chạm ${(data.colliding_obstacles || []).join(', ')} (${data.min_clearance_mm} mm)`);
        }
        this.robot.setCollisionHighlight?.(Array.from(badLinks));
        this.showCollisionReport(
          'danger',
          `⛔ <b>Phát hiện va chạm!</b><br>${details.slice(0, 3).join('<br>')}`
        );
        window.app?.toast?.('Phát hiện va chạm — các khâu bị tô đỏ trên 3D', 'error');
      } else {
        this.robot.clearCollisionHighlight?.();
        this.showCollisionReport(
          'safe',
          `✅ <b>An toàn — Không có va chạm</b><br>Khoảng hở nhỏ nhất: <b>${data.min_clearance_mm} mm</b> (lề: ${avoidCfg.safety_margin_mm} mm)`
        );
        window.app?.toast?.(`Không có va chạm (hở ${data.min_clearance_mm} mm)`, 'success');
      }
    } catch (err) {
      this.showCollisionReport('danger', `Lỗi kiểm tra va chạm: ${err.message}`);
      window.app?.toast?.('Lỗi kiểm tra va chạm: ' + err.message, 'error');
    }
  }
}
