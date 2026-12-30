/**
 * USB Serial UI Manager (LAKRobo6-API)
 */
class SerialUI {
  constructor() {
    this.portSelect = document.getElementById('serial-port-select');
    this.baudSelect = document.getElementById('serial-baudrate-select');
    this.btnConnect = document.getElementById('btn-connect-usb');
    this.btnRefresh = document.getElementById('btn-refresh-ports');
    this.btnEnable = document.getElementById('btn-toggle-enable');
    this.btnEStop = document.getElementById('btn-estop');
    this.terminal = document.getElementById('serial-terminal');
    this.manualInput = document.getElementById('manual-gcode-input');
    this.btnManualSend = document.getElementById('btn-manual-send');
    this.btnClearTerm = document.getElementById('btn-clear-term');

    this.isConnected = false;
    this.isStreaming = false;
    this.motorsEnabled = false;
    this.estopActive = false;
    this.lastHwJoints = null;
    this.lastAppJoints = null;
    this._motorSettings = null;
    this.sensorPollTimer = null;
    this.silentPollPending = false;
    this._jogTimer = null;
    this._lastJogSentAt = 0;
    this._gripTimer = null;
    this._lastGripSentAt = 0;
    this.lastHwGripperMm = null;
    this.setupListeners();
    this.setupMotorSettingsUI();
    this.refreshPorts();
    setInterval(() => {
      if (!this.isConnected) this.refreshPorts();
    }, 3000);
  }

  setupListeners() {
    this.btnRefresh.onclick = () => this.refreshPorts();
    this.btnConnect.onclick = () => this.toggleConnect();
    if (this.btnEnable) this.btnEnable.onclick = () => this.toggleMotorsEnable();
    this.btnEStop.onclick = () => this.triggerEStop();

    const btnPoll = document.getElementById('btn-poll-sensors');
    if (btnPoll) btnPoll.onclick = () => this.pollSensorsOnce(false);

    const btnReadMcu = document.getElementById('btn-read-stm32-info');
    if (btnReadMcu) {
      btnReadMcu.onclick = async () => {
        if (!this.isConnected) {
          window.app?.toast?.('⚠️ Hãy kết nối cổng COM tới STM32F103VET6 trước!', 'warning');
          return;
        }
        await this.queryBoardInfo();
        await fetch('/api/send', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ command: '$CFG,SHOW' })
        }).catch(() => { });
        window.app?.toast?.('🔍 Đã gửi lệnh đọc thông tin STM32F103VET6 (M115 & $CFG,SHOW)', 'info');
      };
    }

    this.btnManualSend.onclick = () => this.sendManualCommand();
    this.manualInput.addEventListener('keypress', (e) => {
      if (e.key === 'Enter') this.sendManualCommand();
    });

    this.btnClearTerm.onclick = () => {
      this.terminal.innerHTML = '';
    };
  }

  async refreshPorts() {
    try {
      const res = await fetch('/api/ports');
      const data = await res.json();
      const prevVal = this.portSelect.value;
      const sig = data.ports.map(p => `${p.port}:${p.is_stm32}`).join('|');
      if (this._lastPortsSig === sig && this.portSelect.options.length > 0) return;
      this._lastPortsSig = sig;
      this.portSelect.innerHTML = '';

      if (data.ports.length === 0) {
        this.portSelect.innerHTML = '<option value="">Không tìm thấy cổng COM</option>';
        return;
      }

      data.ports.forEach(p => {
        const opt = document.createElement('option');
        opt.value = p.port;
        opt.innerText = `${p.port} (${p.description})`;
        if (prevVal && p.port === prevVal) {
          opt.selected = true;
        } else if (!prevVal && p.is_stm32) {
          opt.selected = true;
        }
        this.portSelect.appendChild(opt);
      });
    } catch (e) {
      console.warn("Could not query ports:", e);
    }
  }

  async toggleConnect() {
    if (this.isConnected) {
      try {
        await fetch('/api/disconnect', { method: 'POST' });
        this.isConnected = false;
        this.setEnableButtonState(false);
        this.setEStopButtonState(false);
        this.stopSensorPolling();
        this.updateLimitLEDs([null, null, null, null, null, null]);
        const badge = document.getElementById('hw-state-badge');
        if (badge) { badge.textContent = 'CHƯA KẾT NỐI'; badge.style.color = 'var(--text-dim)'; }
        this.btnConnect.innerText = "Kết Nối";
        this.btnConnect.classList.remove('btn-danger');
        this.btnConnect.classList.add('btn-primary');
        this.logMessage("SYS", "Đã ngắt kết nối cổng USB");
      } catch (e) {
        alert("Lỗi ngắt kết nối: " + e.message);
      }
    } else {
      const port = this.portSelect.value;
      const baud = parseInt(this.baudSelect.value);
      if (!port) {
        alert("Vui lòng chọn cổng COM!");
        return;
      }

      try {
        const res = await fetch('/api/connect', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ port: port, baudrate: baud })
        });
        const data = await res.json();
        if (data.success) {
          this.isConnected = true;
          this.btnConnect.innerText = "Ngắt Kết Nối";
          this.btnConnect.classList.remove('btn-primary');
          this.btnConnect.classList.add('btn-danger');
          this.logMessage("SYS", `Đã kết nối thành công tới ${port} @ ${baud} bps`);
          // Wait 380ms for STM32F103 USB/DTR soft re-enumeration (250ms in setup()) to finish before sending $CFG!
          await new Promise(r => setTimeout(r, 380));
          await this.queryBoardInfo();
          const latestCfg = await this.loadMotorSettingsFromBackend();
          await this.pushSettingsToSTM32(latestCfg, true, true);
          this.startSensorPolling();
        } else {
          alert("Không thể kết nối cổng: " + (data.error || "Lỗi không xác định"));
        }
      } catch (e) {
        alert("Lỗi gọi API: " + e.message);
      }
    }
  }

  setEStopButtonState(active) {
    this.estopActive = !!active;
    if (!this.btnEStop) return;
    if (this.estopActive) {
      this.btnEStop.innerText = '🔓 Tắt E-STOP';
      this.btnEStop.classList.remove('btn-danger');
      this.btnEStop.style.background = '#d97706';
      this.btnEStop.style.borderColor = '#f59e0b';
      this.btnEStop.style.color = '#fff';
      this.btnEStop.title = 'E-STOP đang kích hoạt! Bấm để tắt E-STOP (gửi M999)';
    } else {
      this.btnEStop.innerText = '⛔ E-STOP';
      this.btnEStop.classList.add('btn-danger');
      this.btnEStop.style.background = '';
      this.btnEStop.style.borderColor = '';
      this.btnEStop.style.color = '';
      this.btnEStop.title = 'Dừng khẩn cấp robot!';
    }
  }

  async triggerEStop() {
    if (this.estopActive) {
      this.logMessage('TX', 'M999');
      try {
        await fetch('/api/send', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ command: 'M999' })
        });
        this.setEStopButtonState(false);
        this.logMessage('INFO', '✅ Đã tắt E-STOP (M999).');
      } catch (e) {
        alert('Lỗi tắt E-STOP: ' + e.message);
      }
      return;
    }

    try {
      await fetch('/api/emergency_stop', { method: 'POST' });
      this.setEStopButtonState(true);
      this.logMessage("ERR", "⛔ DỪNG KHẨN CẤP (E-STOP) ĐÃ ĐƯỢC KÍCH HOẠT — Đã dừng chuyển động, vẫn giữ Enable (EN) khóa vị trí! Bấm lại nút để tắt E-STOP (M999).");
    } catch (e) {
      alert("Lỗi E-Stop: " + e.message);
    }
  }

  setEnableButtonState(enabled) {
    this.motorsEnabled = !!enabled;
    if (!this.btnEnable) return;
    if (this.motorsEnabled) {
      this.btnEnable.innerText = '⚡ EN: BẬT';
      this.btnEnable.classList.add('btn-success');
      this.btnEnable.style.borderColor = '#22c55e';
    } else {
      this.btnEnable.innerText = '⚡ Enable';
      this.btnEnable.classList.remove('btn-success');
      this.btnEnable.style.borderColor = '#64748b';
    }
  }

  async toggleMotorsEnable() {
    if (!this.isConnected) {
      alert('⚠️ Chưa kết nối USB STM32! Hãy chọn cổng COM và bấm Kết Nối trước.');
      return;
    }
    const nextState = !this.motorsEnabled;
    const cmd = nextState ? 'M17' : 'M18';
    this.logMessage('TX', cmd);
    try {
      await fetch('/api/send', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ command: cmd })
      });
      this.setEnableButtonState(nextState);
    } catch (e) {
      alert('Lỗi bật/tắt Enable động cơ: ' + e.message);
    }
  }

  async sendManualCommand() {
    const text = this.manualInput.value.trim();
    if (!text) return;

    this.logMessage("TX", text);
    this.manualInput.value = '';

    try {
      await fetch('/api/send', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ command: text })
      });
    } catch (e) {
      this.logMessage("ERR", "Lỗi gửi lệnh: " + e.message);
    }
  }

  async queryBoardInfo() {
    if (!this.isConnected) return;
    try {
      await fetch('/api/send', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ command: 'M115' })
      });
    } catch (_) { }
  }

  logMessage(direction, msg) {
    if (direction === 'RX' && typeof msg === 'string') {
      if (msg.includes('INFO:HOMING_START') || msg.includes('OK:MOTORS_ON') || msg.includes('EN=1')) {
        this.setEnableButtonState(true);
      } else if (msg.includes('OK:MOTORS_OFF') || msg.includes('EN=0')) {
        this.setEnableButtonState(false);
      }

      // If STM32 resets mid-session (printing "LAKRobo6 ... READY"), re-sync active $CFG immediately!
      if (msg.includes('READY (FW')) {
        setTimeout(() => {
          if (this.isConnected && !this._isPushingCfg) {
            this.pushSettingsToSTM32(this.getMotorSettings(), true, false);
          }
        }, 120);
      }

      // Match all STM32F103VET6 E-STOP & Safety Fault responses (ERR:ESTOP_SW, ERR:ESTOP_HW, ERR:HARD_LIMIT_J*, ERR:HOME_TIMEOUT_J*, STATE=ESTOP/FAULT)
      const wasFaulted = this.estopActive;
      if (
        msg.includes('ERR:ESTOP_') ||
        msg.includes('ERR:FAULT_ACTIVE') ||
        msg.includes('ERR:HARD_LIMIT') ||
        msg.includes('ERR:HOME_TIMEOUT') ||
        msg.includes('ERR:COMM_TIMEOUT') ||
        msg.includes('STATE=ESTOP') ||
        msg.includes('STATE=FAULT')
      ) {
        this.setEStopButtonState(true);
        // Only show toast ONCE on fresh fault event (do NOT spam on background M114 "POS: ... | ERR=..." polls)
        const isDirectErrEvent = msg.startsWith('ERR:');
        if (isDirectErrEvent || !wasFaulted) {
          const hlMatch = msg.match(/HARD_LIMIT_J(\d)/);
          if (hlMatch && (!this._lastFaultToastAt || Date.now() - this._lastFaultToastAt > 2500)) {
            this._lastFaultToastAt = Date.now();
            const ax = hlMatch[1];
            window.app?.toast?.(
              `⛔ Trục J${ax} dừng bảo vệ do đèn LIM ${ax} đang ĐỎ (HARD_LIMIT_J${ax})! Vào Tab 3. Cài Đặt bỏ tích "Dừng khẩn khi chạm Limit cứng" (hoặc đảo ô Lim J${ax}), rồi bấm "🔓 Tắt E-STOP".`,
              'error',
              6000
            );
          } else if (msg.includes('HOME_TIMEOUT') && (!this._lastFaultToastAt || Date.now() - this._lastFaultToastAt > 2500)) {
            this._lastFaultToastAt = Date.now();
            window.app?.toast?.('⛔ Quá thời gian dò cảm biến Home (HOME_TIMEOUT)! Bấm "🔓 Tắt E-STOP" (M999) để mở khóa.', 'error', 5000);
          }
        }
      } else if (msg.includes('OK:ESTOP_CLEARED') || msg.includes('STATE=IDLE')) {
        this.setEStopButtonState(false);
      }

      // Parse M115 MCU Identity banner (e.g. BOARD:STM32F103VET6 CPU_HZ:72000000 STEP_TIMER_HZ:25000 HSE_OK:1)
      if (msg.includes('FIRMWARE_NAME:') || msg.includes('BOARD:')) {
        const getTag = (k) => {
          const m = msg.match(new RegExp(`${k}:([^\\s]+)`));
          return m ? m[1] : null;
        };
        const board = getTag('BOARD') || 'STM32F103VET6';
        const ver = getTag('VERSION') || '2.0';
        const cpuHz = parseInt(getTag('CPU_HZ') || '72000000', 10);
        const timerHz = parseInt(getTag('STEP_TIMER_HZ') || '25000', 10);
        const hseOk = getTag('HSE_OK') !== '0';
        this.detectedStepTimerHz = timerHz;
        const banner = document.getElementById('stm32-mcu-banner');
        if (banner) {
          banner.innerHTML =
            `✅ Đã nhận diện: <b style="color:#4ade80;">${board}</b> (FW v${ver}) · ` +
            `<b>${Math.round(cpuHz / 1e6)} MHz</b> · Timer <b>${(timerHz / 1000).toFixed(0)} kHz</b> ` +
            `(Max ${(timerHz - 1000).toLocaleString()} step/s) · Clock: <b style="color:${hseOk ? '#4ade80' : '#fbbf24'};">${hseOk ? 'HSE 8MHz OK' : 'HSI Fallback!'}</b>`;
        }
      }

      // Parse STATE=... and HOMED=0x... from M114 status line
      if (msg.includes('STATE=')) {
        const stM = msg.match(/STATE=([A-Z_]+)/);
        const hmM = msg.match(/HOMED=0x([0-9A-Fa-f]+)/);
        const errM = msg.match(/ERR=([A-Z0-9_]+)/);
        const badge = document.getElementById('hw-state-badge');
        if (badge && stM) {
          const st = stM[1];
          const mask = hmM ? parseInt(hmM[1], 16) : 0;
          const homedTxt = mask === 0x3F ? 'Homed ✓' : (mask > 0 ? `Homed 0x${mask.toString(16).toUpperCase()}` : 'Chưa Home');
          badge.textContent = errM ? `${st} (${errM[1]})` : `${st} · ${homedTxt}`;
          badge.style.color = (st === 'ESTOP' || st === 'FAULT')
            ? '#ef4444'
            : (st === 'MOVING' || st === 'HOMING')
              ? '#fbbf24'
              : '#4ade80';
          this._hwState = st;
        }
      }
    }

    // Parse hardware joint feedback: "POS: J1=... J2=... " and convert back to App sign convention!
    if (direction === 'RX' && typeof msg === 'string' && msg.includes('POS:')) {
      const mNamed = [];
      for (let i = 1; i <= 6; i++) {
        const jm = msg.match(new RegExp(`J${i}\\s*[:=]\\s*(-?\\d+(?:\\.\\d+)?)`));
        if (jm) mNamed.push(parseFloat(jm[1]));
      }
      if (mNamed.length === 6) {
        this.lastHwJoints = mNamed;
        const signs = window.app?.robot?.appToHwSign || [-1, 1, -1, 1, -1, 1];
        this.lastAppJoints = mNamed.map((v, i) => Number((v * (signs[i] || 1)).toFixed(2)));
        const ro = document.getElementById('hw-joints-readout');
        if (ro) {
          ro.textContent = this.lastAppJoints.map((v, i) => `J${i + 1}:${v.toFixed(1)}°`).join(' ');
        }
        if (this._isHoming || this._hwState === 'HOMING') {
          window.app?.setJointsFromExternal?.(this.lastAppJoints);
          if (this._hwState && this._hwState !== 'HOMING') {
            this._isHoming = false;
          }
        }
      }
      const gm = msg.match(/GRIP=([-+]?\d+(?:\.\d+)?)/);
      if (gm) {
        this.lastHwGripperMm = parseFloat(gm[1]);
      }
    }

    // Parse sensor status lines: "POS: ... | SENS: S1=0 S2=1 ..."
    if (direction === 'RX' && typeof msg === 'string' && msg.includes('SENS:')) {
      const states = [];
      for (let i = 1; i <= 6; i++) {
        const m = msg.match(new RegExp(`S${i}=([01])`));
        states.push(m ? parseInt(m[1], 10) : null);
      }
      this.updateLimitLEDs(states);
      if (this.silentPollPending) {
        this.silentPollPending = false;
        return; // Don't spam terminal during background sensor polling
      }
    }

    const line = document.createElement('div');
    line.className = 'term-line';
    const time = new Date().toTimeString().split(' ')[0];

    const timeSpan = document.createElement('span');
    timeSpan.className = 'term-time';
    timeSpan.textContent = `[${time}]`;

    const dirSpan = document.createElement('span');
    dirSpan.className = `term-dir ${String(direction).toLowerCase()}`;
    dirSpan.textContent = `[${direction}]`;

    const msgSpan = document.createElement('span');
    msgSpan.className = 'term-msg';
    msgSpan.textContent = String(msg);

    line.appendChild(timeSpan);
    line.appendChild(document.createTextNode(' '));
    line.appendChild(dirSpan);
    line.appendChild(document.createTextNode(' '));
    line.appendChild(msgSpan);

    this.terminal.appendChild(line);
    // Keep terminal DOM bounded for long sessions
    while (this.terminal.children.length > 500) {
      this.terminal.removeChild(this.terminal.firstChild);
    }
    this.terminal.scrollTop = this.terminal.scrollHeight;
  }

  handleUnexpectedDisconnect(port) {
    this.isConnected = false;
    this.isStreaming = false;
    this.setEnableButtonState(false);
    this.setEStopButtonState(false);
    this.stopSensorPolling();
    this.updateLimitLEDs([null, null, null, null, null, null]);
    this.btnConnect.innerText = "Kết Nối";
    this.btnConnect.classList.remove('btn-danger');
    this.btnConnect.classList.add('btn-primary');
    this.logMessage("ERR", `⚠️ Mất kết nối USB đột ngột (${port || 'COM'})!`);
    if (window.trajectoryManager && window.trajectoryManager.isPlaying) {
      window.trajectoryManager.isPlaying = false;
    }
  }

  async sendToolIO(pin, value, label = '') {
    if (!this.isConnected || this.estopActive) {
      window.app?.toast?.('⚠️ Hãy kết nối USB STM32 và tắt E-STOP trước khi bật/tắt Tool!', 'warning');
      return false;
    }
    const p = Math.max(1, parseInt(pin, 10) || 1);
    const v = value ? 1 : 0;
    const cmd = `$IO,${p},${v}`;
    this.logMessage('TX', `${cmd} (${label || (v ? 'BẬT' : 'TẮT')})`);
    try {
      await fetch('/api/send', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ command: cmd })
      });
      return true;
    } catch (e) {
      this.logMessage('ERR', 'Lỗi điều khiển Tool IO: ' + e.message);
      return false;
    }
  }

  async sendGripper(state, pin = 1) {
    const cfg = this.getMotorSettings();
    const maxMm = cfg.gripper_max_mm ?? 60;
    const dwellMs = cfg.gripper_dwell_ms ?? 350;
    const targetMm = (typeof state === 'number')
      ? state
      : (String(state).toUpperCase() === 'CLOSE' ? 0 : maxMm);
    return this.sendGripperMm(targetMm, false, dwellMs);
  }

  async _sendGripperCommandQueued(cmd, logLabel = null, throttled = false) {
    if (this._gripTimer) {
      clearTimeout(this._gripTimer);
      this._gripTimer = null;
    }
    this._gripPendingCmd = { cmd, logLabel, throttled };
    if (this._gripInFlight) return true;

    this._gripInFlight = true;
    try {
      while (this._gripPendingCmd) {
        const next = this._gripPendingCmd;
        this._gripPendingCmd = null;
        this._lastGripSentAt = Date.now();
        if (!next.throttled && next.logLabel) {
          this.logMessage('TX', next.logLabel);
        }
        try {
          await fetch('/api/send', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ command: next.cmd })
          });
        } catch (e) {
          if (!next.throttled) this.logMessage('ERR', 'Lỗi điều khiển tay gắp S3003: ' + e.message);
        }
      }
    } finally {
      this._gripInFlight = false;
    }
    return true;
  }

  async sendGripperMm(widthMm, throttled = false, dwellMs = 0) {
    if (!this.isConnected || this.estopActive) return false;
    const maxMm = this.getMotorSettings().gripper_max_mm ?? 60;
    const clamped = Math.max(0, Math.min(maxMm, parseFloat(widthMm) || 0));
    const cmd = dwellMs > 0
      ? `$GRIP,${clamped.toFixed(1)},${Math.round(dwellMs)}`
      : `$GRIP,${clamped.toFixed(1)}`;
    const label = `${cmd} (S3003 PE12)`;

    if (!throttled) {
      return this._sendGripperCommandQueued(cmd, label, false);
    }
    const elapsed = Date.now() - (this._lastGripSentAt || 0);
    if (elapsed >= 60 && !this._gripInFlight) {
      return this._sendGripperCommandQueued(cmd, label, true);
    }
    if (this._gripTimer) clearTimeout(this._gripTimer);
    this._gripTimer = setTimeout(() => {
      this._gripTimer = null;
      this._sendGripperCommandQueued(cmd, label, true);
    }, Math.max(15, 60 - elapsed));
    return true;
  }

  async sendGripperPulseUs(pulseUs, throttled = false) {
    if (!this.isConnected || this.estopActive) {
      if (!throttled) {
        window.app?.toast?.('⚠️ Hãy kết nối cổng COM tới STM32 trước khi dò xung Servo PE12!', 'warning');
      }
      return false;
    }
    const us = Math.max(400, Math.min(2600, Math.round(parseFloat(pulseUs) || 1500)));
    const cmd = `$GRIP,US,${us}`;
    const label = `${cmd} (Dò S3003 PE12)`;
    if (!throttled) {
      return this._sendGripperCommandQueued(cmd, label, false);
    }
    const elapsed = Date.now() - (this._lastGripSentAt || 0);
    if (elapsed >= 55 && !this._gripInFlight) {
      return this._sendGripperCommandQueued(cmd, label, true);
    }
    if (this._gripTimer) clearTimeout(this._gripTimer);
    this._gripTimer = setTimeout(() => {
      this._gripTimer = null;
      this._sendGripperCommandQueued(cmd, label, true);
    }, Math.max(15, 55 - elapsed));
    return true;
  }

  async releaseGripper() {
    if (!this.isConnected) {
      window.app?.toast?.('⚠️ Chưa kết nối USB STM32!', 'warning');
      return false;
    }
    if (this._gripTimer) {
      clearTimeout(this._gripTimer);
      this._gripTimer = null;
    }
    this._gripPendingCmd = null;
    await this._sendGripperCommandQueued('$GRIP,OFF', '$GRIP,OFF (Nhả xung PE12)', false);
    window.app?.toast?.('⚡ Đã ngắt xung PWM chân PE12 — Servo S3003 ở trạng thái nghỉ', 'info', 2200);
    return true;
  }

  updateLimitLEDs(states) {
    const invertLed = !!this.getMotorSettings().invert_limit_led;
    for (let i = 0; i < 6; i++) {
      const el = document.getElementById(`limit-led-${i + 1}`);
      if (!el) continue;
      let st = states[i];
      if (invertLed && (st === 0 || st === 1)) {
        st = st === 1 ? 0 : 1;
      }
      if (st === 1) {
        el.style.background = '#ef4444';
        el.style.boxShadow = '0 0 8px #ef4444';
      } else if (st === 0) {
        el.style.background = '#22c55e';
        el.style.boxShadow = '0 0 4px rgba(34,197,94,0.6)';
      } else {
        el.style.background = '#475569';
        el.style.boxShadow = 'none';
      }
    }
  }

  async pollSensorsOnce(silent = true) {
    if (!this.isConnected) return;
    // Keep polling M114 even during FAULT/ESTOP so the live fault reason & LIM LEDs update immediately!
    if (silent && this.isStreaming) return;
    try {
      if (silent) this.silentPollPending = true;
      await fetch('/api/send', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ command: 'M114' })
      });
    } catch (_) { }
  }

  startSensorPolling() {
    this.stopSensorPolling();
    this.pollSensorsOnce(false);
    this.sensorPollTimer = setInterval(() => this.pollSensorsOnce(true), 600);
  }

  stopSensorPolling() {
    if (this.sensorPollTimer) {
      clearInterval(this.sensorPollTimer);
      this.sensorPollTimer = null;
    }
  }

  getMotorSettings() {
    const defaults = {
      speed: 100,
      max_steps_sec: 4000,
      accel: 2500,
      home_speed_pct: 30,
      home_backoff_deg: 2.0,
      home_backoff_deg_axes: [2.0, 2.0, 2.0, 2.0, 2.0, 2.0],
      home_backoff_ms: 6000,
      home_order: '3,2,6,5,4,1',
      limit_active_level: 0,
      en_active_level: 0,
      hard_limits_enabled: true,
      invert_limit_led: false,
      gripper_max_mm: 60,
      gripper_dwell_ms: 350,
      gripper_close_us: 550,
      gripper_open_us: 1550,
      gripper_mid_us: 883,
      gripper_linkage_mode: 0,
      ppr: [3200, 3200, 3200, 3200, 3200, 3200],
      gear: [6.4, 20.0, 18.1, 4.0, 4.0, 10.0],
      axis_speed: [2000, 2000, 2000, 2000, 2000, 2000],
      sim_home_offset: [0, 0, 0, 0, 0, 0],
      invert: [false, false, false, false, false, false],
      invert_limit: [false, false, false, false, false, false]
    };
    if (this._motorSettings) {
      return { ...defaults, ...this._motorSettings };
    }
    try {
      const raw = localStorage.getItem('lakrobo6_motor_settings');
      return raw ? { ...defaults, ...JSON.parse(raw) } : defaults;
    } catch (_) {
      return defaults;
    }
  }

  async loadMotorSettingsFromBackend() {
    let current = this.getMotorSettings();
    try {
      const r = await fetch('/api/motor_settings');
      const res = await r.json();
      if (res && res.success && res.settings) {
        current = { ...current, ...res.settings };
        this._motorSettings = current;
        try {
          localStorage.setItem('lakrobo6_motor_settings', JSON.stringify(current));
        } catch (_) { }
        if (typeof this._applySettingsToUI === 'function') {
          this._applySettingsToUI(current);
        }
        if (window.app?.robot?.setSimHomeOffsets && Array.isArray(current.sim_home_offset)) {
          window.app.robot.setSimHomeOffsets(current.sim_home_offset);
          if (typeof window.app.syncFromJoints === 'function') {
            window.app.syncFromJoints(window.app.robot.joints);
          }
        }
      }
    } catch (_) { }
    return current;
  }

  setupMotorSettingsUI() {
    const tbody = document.getElementById('cfg-axes-table-body');
    const cfg = this.getMotorSettings();

    if (tbody) {
      tbody.innerHTML = [0, 1, 2, 3, 4, 5].map(i => `
        <tr style="border-bottom: 1px solid rgba(255,255,255,0.05);">
          <td style="padding: 3px 2px; font-weight: 600;">J${i + 1}</td>
          <td style="padding: 2px;"><input type="number" id="cfg-ppr-${i}" class="num-input" style="width: 52px; text-align: left;" min="200" max="51200" step="200" value="${cfg.ppr[i]}"></td>
          <td style="padding: 2px;"><input type="number" id="cfg-gear-${i}" class="num-input" style="width: 44px; text-align: left;" min="0.1" max="200" step="0.1" value="${cfg.gear[i]}"></td>
          <td style="padding: 2px;"><input type="number" id="cfg-spd-${i}" class="num-input" style="width: 52px; text-align: left;" min="50" max="24000" step="100" value="${(cfg.axis_speed && cfg.axis_speed[i]) || 2000}" title="Tốc độ riêng của trục J${i + 1} (step/s, tối đa 24000 trên STM32F103VET6 TIM2 25kHz)"></td>
          <td style="padding: 2px;"><input type="number" id="cfg-sim-off-${i}" class="num-input" style="width: 48px; text-align: left;" min="-360" max="360" step="1" value="${(cfg.sim_home_offset && cfg.sim_home_offset[i]) || 0}" title="Góc bù hiển thị 3D tại gốc Home 0° cho J${i + 1}"></td>
          <td style="padding: 2px;"><input type="number" id="cfg-home-off-${i}" class="num-input" style="width: 46px; text-align: left;" min="-120" max="120" step="0.5" value="${(Array.isArray(cfg.home_backoff_deg_axes) ? cfg.home_backoff_deg_axes[i] : cfg.home_backoff_deg) ?? 2.0}" title="Số độ đi thêm sau khi chạm công tắc Home cho J${i + 1} (+ rút ra, - đi tiếp hướng ngược lại)"></td>
          <td style="padding: 2px; text-align: center;"><input type="checkbox" id="cfg-inv-${i}" ${cfg.invert[i] ? 'checked' : ''}></td>
          <td style="padding: 2px; text-align: center;"><input type="checkbox" id="cfg-inv-lim-${i}" ${cfg.invert_limit && cfg.invert_limit[i] ? 'checked' : ''}></td>
        </tr>
      `).join('');
    }

    const elSpeed = document.getElementById('cfg-motor-speed');
    const elMax = document.getElementById('cfg-motor-max-steps');
    const elAccel = document.getElementById('cfg-motor-accel');
    const elHomePct = document.getElementById('cfg-home-speed-pct');
    const elBackoffDeg = document.getElementById('cfg-home-backoff-deg');
    const elBackoffMs = document.getElementById('cfg-home-backoff-ms');
    const elHomeOrder = document.getElementById('cfg-home-order');
    const elLimitLvl = document.getElementById('cfg-limit-active-level');
    const elEnLvl = document.getElementById('cfg-en-active-level');
    const elHardLim = document.getElementById('cfg-hard-limits');
    const elInvLed = document.getElementById('cfg-invert-limit-led');
    const elGripMaxMm = document.getElementById('cfg-grip-max-mm');
    const elGripDwellMs = document.getElementById('cfg-grip-dwell-ms');
    const elGripCloseUs = document.getElementById('cfg-grip-close-us');
    const elGripOpenUs = document.getElementById('cfg-grip-open-us');
    const elGripMidUs = document.getElementById('cfg-grip-mid-us');
    const elGripMode = document.getElementById('cfg-grip-mode');

    if (elSpeed) elSpeed.value = cfg.speed;
    if (elMax) elMax.value = cfg.max_steps_sec;
    if (elAccel) elAccel.value = cfg.accel;
    if (elHomePct) elHomePct.value = cfg.home_speed_pct ?? 30;
    if (elBackoffDeg) elBackoffDeg.value = cfg.home_backoff_deg;
    if (elBackoffMs) elBackoffMs.value = cfg.home_backoff_ms;
    if (elHomeOrder) elHomeOrder.value = cfg.home_order || '3,2,6,5,4,1';
    if (elLimitLvl) elLimitLvl.value = String(cfg.limit_active_level);
    if (elEnLvl) elEnLvl.value = String(cfg.en_active_level);
    if (elHardLim) elHardLim.checked = cfg.hard_limits_enabled !== false;
    if (elInvLed) elInvLed.checked = !!cfg.invert_limit_led;
    if (elGripMaxMm) elGripMaxMm.value = cfg.gripper_max_mm ?? 60;
    if (elGripDwellMs) elGripDwellMs.value = cfg.gripper_dwell_ms ?? 350;
    if (elGripCloseUs) elGripCloseUs.value = cfg.gripper_close_us ?? 550;
    if (elGripOpenUs) elGripOpenUs.value = cfg.gripper_open_us ?? 1550;
    if (elGripMidUs) elGripMidUs.value = cfg.gripper_mid_us ?? 883;
    if (elGripMode) elGripMode.value = String(cfg.gripper_linkage_mode ?? 0);

    const applySettingsToUI = (data) => {
      if (!data) return;
      if (elSpeed && data.speed !== undefined) elSpeed.value = data.speed;
      if (elMax && data.max_steps_sec !== undefined) elMax.value = data.max_steps_sec;
      if (elAccel && data.accel !== undefined) elAccel.value = data.accel;
      if (elHomePct && data.home_speed_pct !== undefined) elHomePct.value = data.home_speed_pct;
      if (elBackoffDeg && data.home_backoff_deg !== undefined) elBackoffDeg.value = data.home_backoff_deg;
      if (elBackoffMs && data.home_backoff_ms !== undefined) elBackoffMs.value = data.home_backoff_ms;
      if (elHomeOrder && data.home_order !== undefined) elHomeOrder.value = data.home_order;
      if (elLimitLvl && data.limit_active_level !== undefined) elLimitLvl.value = String(data.limit_active_level);
      if (elEnLvl && data.en_active_level !== undefined) elEnLvl.value = String(data.en_active_level);
      if (elHardLim && data.hard_limits_enabled !== undefined) elHardLim.checked = !!data.hard_limits_enabled;
      if (elInvLed && data.invert_limit_led !== undefined) elInvLed.checked = !!data.invert_limit_led;
      if (elGripMaxMm && data.gripper_max_mm !== undefined) elGripMaxMm.value = data.gripper_max_mm;
      if (elGripDwellMs && data.gripper_dwell_ms !== undefined) elGripDwellMs.value = data.gripper_dwell_ms;
      if (elGripCloseUs && data.gripper_close_us !== undefined) elGripCloseUs.value = data.gripper_close_us;
      if (elGripOpenUs && data.gripper_open_us !== undefined) elGripOpenUs.value = data.gripper_open_us;
      if (elGripMidUs && data.gripper_mid_us !== undefined) elGripMidUs.value = data.gripper_mid_us;
      if (elGripMode && data.gripper_linkage_mode !== undefined) {
        const gm = parseInt(data.gripper_linkage_mode, 10);
        elGripMode.value = String(gm === 2 ? 3 : gm);
      }
      window.app?.syncGripperMaxRange?.(data.gripper_max_mm ?? 60);
      window.app?.refreshGripperCalSummary?.();
      if (this.baudSelect && data.baudrate) this.baudSelect.value = String(data.baudrate);
      for (let i = 0; i < 6; i++) {
        const p = document.getElementById(`cfg-ppr-${i}`);
        const g = document.getElementById(`cfg-gear-${i}`);
        const s = document.getElementById(`cfg-spd-${i}`);
        const simOff = document.getElementById(`cfg-sim-off-${i}`);
        const homeOff = document.getElementById(`cfg-home-off-${i}`);
        const inv = document.getElementById(`cfg-inv-${i}`);
        const invLim = document.getElementById(`cfg-inv-lim-${i}`);
        if (p && Array.isArray(data.ppr) && data.ppr[i] !== undefined) p.value = data.ppr[i];
        if (g && Array.isArray(data.gear) && data.gear[i] !== undefined) g.value = data.gear[i];
        if (s && Array.isArray(data.axis_speed) && data.axis_speed[i] !== undefined) s.value = data.axis_speed[i];
        if (simOff && Array.isArray(data.sim_home_offset) && data.sim_home_offset[i] !== undefined) simOff.value = data.sim_home_offset[i];
        if (homeOff) {
          const val = (Array.isArray(data.home_backoff_deg_axes) && data.home_backoff_deg_axes[i] !== undefined)
            ? data.home_backoff_deg_axes[i]
            : (data.home_backoff_deg ?? 2.0);
          homeOff.value = val;
        }
        if (inv && Array.isArray(data.invert) && data.invert[i] !== undefined) inv.checked = !!data.invert[i];
        if (invLim && Array.isArray(data.invert_limit) && data.invert_limit[i] !== undefined) invLim.checked = !!data.invert_limit[i];
      }
      const homeBackoffs = Array.isArray(data.home_backoff_deg_axes) && data.home_backoff_deg_axes.length >= 6
        ? data.home_backoff_deg_axes
        : [0, 1, 2, 3, 4, 5].map(() => data.home_backoff_deg ?? 2.0);
      window.app?.robot?.setHomeBackoffOffsets?.(homeBackoffs);
    };

    this._applySettingsToUI = applySettingsToUI;
    this.loadMotorSettingsFromBackend();

    const saveToBackend = async (data) => {
      try {
        await fetch('/api/motor_settings', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify(data)
        });
      } catch (_) { }
    };

    const normalizeHomeOrder = (rawStr) => {
      const nums = String(rawStr || '').split(/[^0-9]+/).map(n => parseInt(n, 10)).filter(n => n >= 1 && n <= 6);
      const out = [];
      for (const n of nums) {
        if (!out.includes(n)) out.push(n);
      }
      for (const fallback of [3, 2, 6, 5, 4, 1]) {
        if (!out.includes(fallback)) out.push(fallback);
      }
      return out.join(',');
    };

    const readFromUI = () => {
      const normalizedOrder = normalizeHomeOrder(elHomeOrder?.value);
      if (elHomeOrder) elHomeOrder.value = normalizedOrder;
      const maxStepCeiling = Math.max(4000, (this.detectedStepTimerHz || 25000) - 1000);
      const perAxisSpeeds = [0, 1, 2, 3, 4, 5].map(i =>
        Math.max(50, Math.min(maxStepCeiling, parseFloat(document.getElementById(`cfg-spd-${i}`)?.value ?? 2000) || 2000))
      );
      const highestAxisSpd = Math.max(...perAxisSpeeds);
      let globalMaxSteps = Math.max(200, Math.min(maxStepCeiling, parseFloat(elMax?.value ?? 4000) || 4000));
      // Prevent global Max step/s from silently choking a per-joint speed that the user explicitly raised!
      if (globalMaxSteps < highestAxisSpd) {
        globalMaxSteps = highestAxisSpd;
        if (elMax) elMax.value = globalMaxSteps;
      }
      const next = {
        speed: Math.max(5, Math.min(300, parseFloat(elSpeed?.value ?? 100) || 100)),
        max_steps_sec: globalMaxSteps,
        accel: Math.max(100, Math.min(50000, parseFloat(elAccel?.value ?? 2500) || 2500)),
        home_speed_pct: Math.max(5, Math.min(100, parseFloat(elHomePct?.value ?? 30) || 30)),
        home_backoff_deg: Math.max(-120, Math.min(120, parseFloat(elBackoffDeg?.value ?? 2.0) || 0)),
        home_backoff_deg_axes: [0, 1, 2, 3, 4, 5].map(i => Math.max(-120, Math.min(120, parseFloat(document.getElementById(`cfg-home-off-${i}`)?.value ?? (elBackoffDeg?.value ?? 2.0)) || 0))),
        home_backoff_ms: Math.max(500, Math.min(30000, parseInt(elBackoffMs?.value ?? '6000', 10) || 6000)),
        home_order: normalizedOrder,
        baudrate: parseInt(this.baudSelect?.value ?? '115200', 10) || 115200,
        limit_active_level: parseInt(elLimitLvl?.value ?? '0', 10) || 0,
        en_active_level: parseInt(elEnLvl?.value ?? '0', 10) || 0,
        hard_limits_enabled: elHardLim ? !!elHardLim.checked : true,
        invert_limit_led: elInvLed ? !!elInvLed.checked : false,
        gripper_max_mm: Math.max(5, Math.min(200, parseFloat(elGripMaxMm?.value ?? 60) || 60)),
        gripper_dwell_ms: Math.max(0, Math.min(5000, parseInt(elGripDwellMs?.value ?? '350', 10) || 0)),
        gripper_close_us: Math.max(400, Math.min(2600, parseInt(elGripCloseUs?.value ?? '550', 10) || 550)),
        gripper_open_us: Math.max(400, Math.min(2600, parseInt(elGripOpenUs?.value ?? '1550', 10) || 1550)),
        gripper_mid_us: Math.max(400, Math.min(2600, parseInt(elGripMidUs?.value ?? '883', 10) || 883)),
        gripper_linkage_mode: Math.max(0, Math.min(3, parseInt(elGripMode?.value ?? '0', 10) || 0)),
        ppr: [0, 1, 2, 3, 4, 5].map(i => Math.max(200, parseFloat(document.getElementById(`cfg-ppr-${i}`)?.value ?? 3200) || 3200)),
        gear: [0, 1, 2, 3, 4, 5].map(i => Math.max(0.1, parseFloat(document.getElementById(`cfg-gear-${i}`)?.value ?? 1) || 1)),
        axis_speed: perAxisSpeeds,
        sim_home_offset: [0, 1, 2, 3, 4, 5].map(i => Math.max(-360, Math.min(360, parseFloat(document.getElementById(`cfg-sim-off-${i}`)?.value ?? 0) || 0))),
        invert: [0, 1, 2, 3, 4, 5].map(i => !!document.getElementById(`cfg-inv-${i}`)?.checked),
        invert_limit: [0, 1, 2, 3, 4, 5].map(i => !!document.getElementById(`cfg-inv-lim-${i}`)?.checked)
      };
      this._motorSettings = next;
      try {
        localStorage.setItem('lakrobo6_motor_settings', JSON.stringify(next));
      } catch (_) { }
      saveToBackend(next);
      window.app?.syncGripperMaxRange?.(next.gripper_max_mm);
      window.app?.refreshGripperCalSummary?.();
      window.app?.robot?.setHomeBackoffOffsets?.(next.home_backoff_deg_axes);
      return next;
    };
    this._readMotorSettingsFromUI = readFromUI;
    this._saveMotorSettingsToBackend = saveToBackend;

    const onSettingChanged = () => {
      const next = readFromUI();
      if (this.isConnected) {
        this.pushSettingsToSTM32(next, true);
      }
    };

    let inputDebounceTimer = null;
    const onInputAutoSave = () => {
      if (inputDebounceTimer) clearTimeout(inputDebounceTimer);
      inputDebounceTimer = setTimeout(() => { readFromUI(); }, 250);
    };

    [elSpeed, elMax, elAccel, elHomePct, elBackoffDeg, elBackoffMs, elHomeOrder, elLimitLvl, elEnLvl, elHardLim, elGripMaxMm, elGripDwellMs, elGripCloseUs, elGripOpenUs, elGripMidUs, elGripMode, this.baudSelect].forEach(el => {
      if (el) {
        el.addEventListener('change', onSettingChanged);
        el.addEventListener('input', onInputAutoSave);
      }
    });

    const btnTestClose = document.getElementById('btn-test-grip-close');
    if (btnTestClose) {
      btnTestClose.onclick = () => {
        const next = readFromUI();
        window.app?.setGripperMm?.(0, false);
        this.sendGripperPulseUs(next.gripper_close_us, false);
      };
    }
    const btnTestMid = document.getElementById('btn-test-grip-mid');
    if (btnTestMid) {
      btnTestMid.onclick = () => {
        const next = readFromUI();
        window.app?.setGripperMm?.(next.gripper_max_mm * 0.5, false);
        this.sendGripperPulseUs(next.gripper_mid_us, false);
      };
    }
    const btnTestOpen = document.getElementById('btn-test-grip-open');
    if (btnTestOpen) {
      btnTestOpen.onclick = () => {
        const next = readFromUI();
        window.app?.setGripperMm?.(next.gripper_max_mm, false);
        this.sendGripperPulseUs(next.gripper_open_us, false);
      };
    }
      const updateHomeBackoffPreview = (offs) => {
        window.app?.robot?.setHomeBackoffOffsets?.(offs);
        window.app?.syncFromJoints?.(offs);
      };
      if (elBackoffDeg) {
        const syncCommonBackoff = () => {
          const v = Math.max(-120, Math.min(120, parseFloat(elBackoffDeg.value ?? 2.0) || 0));
          for (let i = 0; i < 6; i++) {
            const hEl = document.getElementById(`cfg-home-off-${i}`);
            if (hEl) hEl.value = v;
          }
          updateHomeBackoffPreview([v, v, v, v, v, v]);
        };
        elBackoffDeg.addEventListener('input', syncCommonBackoff);
        elBackoffDeg.addEventListener('change', syncCommonBackoff);
      }
    for (let i = 0; i < 6; i++) {
      ['ppr', 'gear', 'spd', 'home-off', 'inv', 'inv-lim'].forEach(prefix => {
        const el = document.getElementById(`cfg-${prefix}-${i}`);
        if (el) {
          el.addEventListener('change', onSettingChanged);
          el.addEventListener('input', onInputAutoSave);
        }
      });
      const elHomeOff = document.getElementById(`cfg-home-off-${i}`);
      if (elHomeOff) {
        const updateHomeBackoff3D = () => {
          const offs = [0, 1, 2, 3, 4, 5].map(idx => Math.max(-120, Math.min(120, parseFloat(document.getElementById(`cfg-home-off-${idx}`)?.value ?? 0) || 0)));
          updateHomeBackoffPreview(offs);
        };
        elHomeOff.addEventListener('input', updateHomeBackoff3D);
        elHomeOff.addEventListener('change', updateHomeBackoff3D);
      }
      const elSimOff = document.getElementById(`cfg-sim-off-${i}`);
      if (elSimOff) {
        const update3DPreview = () => {
          const offsets = [0, 1, 2, 3, 4, 5].map(idx => Math.max(-360, Math.min(360, parseFloat(document.getElementById(`cfg-sim-off-${idx}`)?.value ?? 0) || 0)));
          if (window.app?.robot?.setSimHomeOffsets) {
            window.app.robot.setSimHomeOffsets(offsets);
          }
        };
        elSimOff.addEventListener('input', update3DPreview);
        elSimOff.addEventListener('change', () => {
          update3DPreview();
          readFromUI();
        });
      }
    }
    if (elInvLed) {
      elInvLed.addEventListener('change', () => {
        readFromUI();
        if (this.isConnected && typeof this.pollSensorsOnce === 'function') {
          this.pollSensorsOnce(true);
        }
      });
    }

    const btnSave = document.getElementById('btn-save-robot-settings');
    if (btnSave) {
      btnSave.onclick = async () => {
        const next = readFromUI();
        await saveToBackend(next);
        if (this.isConnected) {
          await this.pushSettingsToSTM32(next, true, true);
        }
        window.app?.toast?.('✅ Đã lưu vĩnh viễn toàn bộ tham số động cơ, tốc độ & cảm biến!', 'success', 3200);
      };
    }

    const btnPush = document.getElementById('btn-push-stm32-settings');
    if (btnPush) {
      btnPush.onclick = async () => {
        const next = readFromUI();
        await saveToBackend(next);
        await this.pushSettingsToSTM32(next, false, true);
      };
    }
  }

  async pushSettingsToSTM32(cfg, silent = false, saveToFlash = false) {
    if (!this.isConnected) {
      if (!silent) {
        window.app?.toast?.('⚠️ Chưa kết nối USB STM32F103VET6! Hãy kết nối cổng COM trước khi nạp tham số.', 'warning');
      }
      return;
    }
    const maxStepCeiling = Math.max(4000, (this.detectedStepTimerHz || 25000) - 1000);
    const stepsPerDeg = cfg.ppr.map((ppr, i) => ((ppr * cfg.gear[i]) / 360.0).toFixed(4));
    const axisSpeeds = (Array.isArray(cfg.axis_speed) ? cfg.axis_speed : [2000, 2000, 2000, 2000, 2000, 2000])
      .map(v => Math.min(maxStepCeiling, Math.max(50, Math.round(v))));
    const dirs = cfg.invert.map(v => (v ? 1 : 0));
    const limInvs = (Array.isArray(cfg.invert_limit) ? cfg.invert_limit : [false, false, false, false, false, false]).map(v => (v ? 1 : 0));
    const maxStepsClamped = Math.min(maxStepCeiling, Math.max(200, Math.round(cfg.max_steps_sec || 4000)));
    const cmds = [
      `$CFG,STEPS,${stepsPerDeg.join(',')}`,
      `$CFG,SPEED,${axisSpeeds.join(',')}`,
      `$CFG,DIR,${dirs.join(',')}`,
      `$CFG,LIMINV,${limInvs.join(',')}`,
      `$CFG,LEVEL,${cfg.en_active_level},${cfg.limit_active_level}`,
      `$CFG,HLIM,${cfg.hard_limits_enabled === false ? 0 : 1}`,
      `$CFG,ACCEL,${cfg.accel},${maxStepsClamped}`,
      `$CFG,HOME6,${(Array.isArray(cfg.home_backoff_deg_axes) && cfg.home_backoff_deg_axes.length >= 6 ? cfg.home_backoff_deg_axes : [0,1,2,3,4,5].map(() => cfg.home_backoff_deg ?? 2.0)).join(',')},${cfg.home_backoff_ms ?? 6000},${cfg.home_speed_pct ?? 30}`,
      `$CFG,HORDER,${cfg.home_order || '3,2,6,5,4,1'}`,
      `$CFG,GRIP,${cfg.gripper_close_us ?? 550},${cfg.gripper_open_us ?? 1550},${cfg.gripper_max_mm ?? 60},${cfg.gripper_linkage_mode ?? 0},${cfg.gripper_mid_us ?? 883}`
    ];
    // Keep wide +-360 deg bounds on MCU so untouched/unhomed axes in single-axis G0 Jk=... are NEVER clamped into moving!
    // (Exact per-model DH limits are strictly enforced on the PC App sliders, IK, and /api/stream).
    cmds.push('$CFG,LIMITS,-360,360,-360,360,-360,360,-360,360,-360,360,-360,360');
    if (saveToFlash) {
      // Writes CRC32-protected RobotConfig into STM32F103VET6 Flash page 0x0807F800
      cmds.push('$CFG,SAVE');
    }
    try {
      this._isPushingCfg = true;
      for (const cmd of cmds) {
        this.logMessage('TX', cmd);
        await fetch('/api/send', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ command: cmd })
        });
        // Pace 18ms between $CFG lines so STM32F103 64-byte USB CDC RX buffer never drops early lines ($CFG,STEPS)!
        await new Promise(r => setTimeout(r, 18));
      }
      if (!silent) {
        const flashNote = saveToFlash ? ' & ghi vĩnh viễn vào Flash STM32F103VET6 ($CFG,SAVE)' : '';
        window.app?.toast?.(`✅ Đã nạp cấu hình${flashNote}!`, 'success', 3800);
      }
    } catch (e) {
      if (!silent) {
        window.app?.toast?.('Lỗi gửi cấu hình xuống STM32F103VET6: ' + e.message, 'error');
      }
    } finally {
      this._isPushingCfg = false;
    }
  }

  async homeRobot() {
    if (!this.isConnected) return false;
    this._isHoming = true;
    const speed = this.getMotorSettings().speed || 100;
    const cmd = `G28 F${speed}`;
    this.logMessage('TX', cmd);
    this.setEnableButtonState(true);
    try {
      await fetch('/api/send', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ command: cmd })
      });
      return true;
    } catch (e) {
      this.logMessage('ERR', 'Lỗi gửi lệnh về Home: ' + e.message);
      return false;
    }
  }

  sendSingleJointJog(jointIdx, angleDeg, throttled = true, forceInLiveMode = false) {
    // Sends ONLY the single modified joint via `G0 J<k>=<hwDeg> F<speed>` so the other 5 axes on STM32F103VET6
    // remain completely stationary (0 steps) and never trip unrelated limit switches!
    if (window.app && typeof window.app.isLiveModeActive === 'function' && !window.app.isLiveModeActive()) {
      return;
    }
    if (!forceInLiveMode) {
      const chk = document.getElementById('chk-sync-hw-jog');
      if (!chk || !chk.checked) return;
    }
    if (!this.isConnected || this.estopActive || jointIdx < 0 || jointIdx > 5) return;
    const speed = this.getMotorSettings().speed || 100;
    const signs = window.app?.robot?.appToHwSign || [-1, 1, -1, 1, -1, 1];
    const hwVal = ((parseFloat(angleDeg) || 0) * (signs[jointIdx] || 1)).toFixed(2);
    const cmd = `G0 J${jointIdx + 1}=${hwVal} F${Math.round(speed)}`;
    this._dispatchJogCmd(cmd, throttled);
  }

  sendSubsetJointsJog(jointsDeg, axisIndices, throttled = false, forceInLiveMode = false) {
    if (!Array.isArray(axisIndices) || axisIndices.length === 0 || axisIndices.length >= 6) {
      return this.sendJointJog(jointsDeg, throttled, forceInLiveMode);
    }
    if (window.app && typeof window.app.isLiveModeActive === 'function' && !window.app.isLiveModeActive()) {
      return;
    }
    if (!forceInLiveMode) {
      const chk = document.getElementById('chk-sync-hw-jog');
      if (!chk || !chk.checked) return;
    }
    if (!this.isConnected || this.estopActive || !Array.isArray(jointsDeg)) return;
    const speed = this.getMotorSettings().speed || 100;
    const signs = window.app?.robot?.appToHwSign || [-1, 1, -1, 1, -1, 1];
    const tokens = axisIndices.map(idx => {
      const hwVal = ((parseFloat(jointsDeg[idx]) || 0) * (signs[idx] || 1)).toFixed(2);
      return `J${idx + 1}=${hwVal}`;
    });
    const cmd = `G0 ${tokens.join(' ')} F${Math.round(speed)}`;
    this._dispatchJogCmd(cmd, throttled);
  }

  _dispatchJogCmd(cmd, throttled = true) {
    const dispatch = () => {
      this._lastJogSentAt = Date.now();
      fetch('/api/send', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ command: cmd })
      }).catch(() => { });
    };

    if (!throttled) {
      if (this._jogTimer) {
        clearTimeout(this._jogTimer);
        this._jogTimer = null;
      }
      dispatch();
      return;
    }

    const elapsed = Date.now() - this._lastJogSentAt;
    if (elapsed >= 90) {
      dispatch();
    } else {
      if (this._jogTimer) clearTimeout(this._jogTimer);
      this._jogTimer = setTimeout(dispatch, 90 - elapsed);
    }
  }

  sendJointJog(jointsDeg, throttled = true, forceInLiveMode = false) {
    // Hard safety interlock: NEVER transmit jog commands while App is in Simulation Mode!
    if (window.app && typeof window.app.isLiveModeActive === 'function' && !window.app.isLiveModeActive()) {
      return;
    }
    if (!forceInLiveMode) {
      const chk = document.getElementById('chk-sync-hw-jog');
      if (!chk || !chk.checked) return;
    }
    if (!this.isConnected || this.estopActive || !Array.isArray(jointsDeg) || jointsDeg.length < 6) return;
    const speed = this.getMotorSettings().speed || 100;
    const signs = window.app?.robot?.appToHwSign || [-1, 1, -1, 1, -1, 1];
    const hwJoints = jointsDeg.slice(0, 6).map((v, idx) => ((parseFloat(v) || 0) * (signs[idx] || 1)).toFixed(2));
    const cmd = `$MJ,${hwJoints.join(',')},${speed}`;
    this._dispatchJogCmd(cmd, throttled);
  }
}
