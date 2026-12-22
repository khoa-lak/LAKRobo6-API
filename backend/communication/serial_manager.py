"""
USB Serial Communication Manager for LAKRobo6 STM32F103VET6 Robot Controller
(72 MHz Cortex-M3, 512 KB Flash, TIM2 25 kHz Step ISR, Protocol v2).
Thread-safe with immediate E-Stop abort, M400 motion-completion sync, and disconnect notifications.
"""
import re
import time
import threading
import serial
import serial.tools.list_ports

ACK_PATTERN = re.compile(r"^(ok|done)\b", re.IGNORECASE)
ERR_PATTERN = re.compile(r"^(err|error|alarm)\b", re.IGNORECASE)
ESTOP_OR_FAULT_TOKENS = (
    "ESTOP_TRIGGERED",
    "ESTOP_ACTIVE",
    "ERR:ESTOP_SW",
    "ERR:ESTOP_HW",
    "ERR:FAULT_ACTIVE",
    "ERR:HARD_LIMIT",
    "ERR:HOME_TIMEOUT",
    "ERR:COMM_TIMEOUT",
    "STATE=ESTOP",
    "STATE=FAULT",
)


class SerialManager:
    def __init__(self):
        self.ser = None
        self.port = None
        self.baudrate = 115200
        self.is_connected = False
        self.is_streaming = False
        self.estop_active = False
        self.stream_thread = None
        self.rx_callbacks = []
        self.on_disconnect_callbacks = []
        self.rx_thread = None
        self._stop_event = threading.Event()
        self._abort_stream_event = threading.Event()
        self.lock = threading.RLock()
        self.write_lock = threading.Lock()
        self.callbacks_lock = threading.Lock()
        self.log_history = []
        self.last_hw_joints = None

    def log(self, direction: str, message: str):
        entry = {"time": time.strftime("%H:%M:%S"), "dir": direction, "msg": message}
        self.log_history.append(entry)
        if len(self.log_history) > 200:
            self.log_history.pop(0)

    def get_status(self) -> dict:
        return {
            "is_connected": self.is_connected,
            "port": self.port if self.is_connected else None,
            "baudrate": self.baudrate,
            "is_streaming": self.is_streaming,
            "estop_active": self.estop_active,
            "last_hw_joints": list(self.last_hw_joints) if self.last_hw_joints else None,
        }

    def list_ports(self) -> list[dict]:
        ports = serial.tools.list_ports.comports()
        result = []
        for p in ports:
            desc_u = (p.description or "").upper()
            hwid_u = (p.hwid or "").upper()
            # Match STM32F103VET6 native USB CDC (0483:5740) as well as common onboard UART bridges (CH340 1A86, CP210x 10C4, FTDI 0403)
            is_stm = any(tok in desc_u or tok in hwid_u for tok in (
                "STM", "0483", "5740", "CH340", "1A86", "CP210", "10C4", "VIRTUAL", "CDC"
            ))
            result.append({
                "port": p.device,
                "description": p.description,
                "hwid": p.hwid,
                "is_stm32": is_stm
            })
        return result

    def _disconnect_locked(self, notify: bool = False):
        self.is_streaming = False
        self._abort_stream_event.set()
        self._stop_event.set()
        ser = self.ser
        self.ser = None
        self.is_connected = False
        self.estop_active = False
        if ser is not None:
            try:
                if ser.is_open:
                    ser.close()
            except Exception:
                pass
        self.log("SYS", "Disconnected from serial port")
        if notify:
            for cb in list(self.on_disconnect_callbacks):
                try:
                    cb(self.port)
                except Exception:
                    pass

    def connect(self, port: str, baudrate: int = 115200) -> dict:
        with self.lock:
            if self.is_connected:
                self._disconnect_locked(notify=False)

            try:
                ser = serial.Serial(
                    port=port,
                    baudrate=baudrate,
                    timeout=0.5,
                    write_timeout=1.0,
                    dsrdtr=False,
                    rtscts=False
                )
                # STM32 USB CDC (USBSerial) requires DTR asserted by host to stream TX/RX
                try:
                    ser.dtr = True
                    ser.rts = True
                except Exception:
                    pass
                self.ser = ser
                self.port = port
                self.baudrate = baudrate
                self.is_connected = True
                self.estop_active = False
                self._stop_event.clear()
                self._abort_stream_event.clear()

                self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
                self.rx_thread.start()
                self.log("SYS", f"Connected to {port} @ {baudrate} bps")
                return {"success": True, "message": f"Connected to {port}"}
            except Exception as e:
                self.ser = None
                self.is_connected = False
                self.log("ERR", f"Connection failed: {str(e)}")
                return {"success": False, "error": str(e)}

    def disconnect(self) -> dict:
        with self.lock:
            self._disconnect_locked(notify=False)
            return {"success": True, "message": "Disconnected"}

    def _add_rx_callback(self, cb):
        with self.callbacks_lock:
            if cb not in self.rx_callbacks:
                self.rx_callbacks.append(cb)

    def _remove_rx_callback(self, cb):
        with self.callbacks_lock:
            if cb in self.rx_callbacks:
                self.rx_callbacks.remove(cb)

    def send_line(self, line: str, quiet: bool = False) -> bool:
        if not self.is_connected or not self.ser:
            return False
        cmd_clean = line.strip()
        if not cmd_clean:
            return False
        # Clear local E-stop latch only when M999 is explicitly sent
        if cmd_clean.upper().startswith("M999"):
            self.estop_active = False
        try:
            payload = (cmd_clean + "\n").encode("utf-8")
            with self.write_lock:
                if not self.ser or not self.ser.is_open:
                    return False
                self.ser.write(payload)
                self.ser.flush()
            if not quiet:
                self.log("TX", cmd_clean)
            return True
        except Exception as e:
            self.log("ERR", f"Send error: {str(e)}")
            return False

    def abort_stream(self):
        """Gracefully stops active program streaming without latching hardware E-STOP."""
        self.is_streaming = False
        self._abort_stream_event.set()
        self.log("WRN", "Program stream stop requested by user.")

    def emergency_stop(self):
        self.is_streaming = False
        self.estop_active = True
        self._abort_stream_event.set()
        if self.is_connected and self.ser:
            try:
                with self.write_lock:
                    if self.ser and self.ser.is_open:
                        # STM32F103VET6 protocol_parser parses newline-delimited commands (no 0x18 control byte)
                        self.ser.write(b"\nM112\n")
                        self.ser.flush()
                self.log("TX", "[EMERGENCY STOP TRIGGERED: M112]")
            except Exception as e:
                self.log("ERR", f"Emergency stop write error: {str(e)}")

    def _rx_loop(self):
        unexpected_disconnect = False
        while not self._stop_event.is_set():
            ser = self.ser
            if not ser or not ser.is_open:
                unexpected_disconnect = not self._stop_event.is_set()
                break
            try:
                if ser.in_waiting:
                    line = ser.readline().decode("utf-8", errors="replace").strip()
                    if line:
                        is_m400_poll = (line in ("BUSY", "OK") and self.is_streaming)
                        if not is_m400_poll:
                            self.log("RX", line)
                        if any(tok in line for tok in ESTOP_OR_FAULT_TOKENS):
                            self.estop_active = True
                            self.is_streaming = False
                            self._abort_stream_event.set()
                        elif "ESTOP_CLEARED" in line or "STATE=IDLE" in line:
                            self.estop_active = False
                        with self.callbacks_lock:
                            cbs = list(self.rx_callbacks)
                        for cb in cbs:
                            try:
                                if is_m400_poll and cb is not None and getattr(cb, "__name__", "") == "on_serial_rx":
                                    continue
                                cb(line)
                            except Exception:
                                pass
                else:
                    time.sleep(0.005)
            except Exception as e:
                self.log("ERR", f"RX loop error: {str(e)}")
                unexpected_disconnect = not self._stop_event.is_set()
                break

        if unexpected_disconnect:
            with self.lock:
                self._disconnect_locked(notify=True)

    def stream_program(
        self,
        command_lines: list[str],
        progress_callback=None,
        complete_callback=None,
        ack_timeout_sec: float = 30.0
    ) -> bool:
        if not self.is_connected or self.estop_active:
            return False
        if self.is_streaming:
            self.log("WRN", "Stream already in progress")
            return False

        self._abort_stream_event.clear()

        def _streamer():
            self.is_streaming = True
            total = len(command_lines)
            aborted = False
            abort_reason = ""
            try:
                for idx, cmd in enumerate(command_lines):
                    if self._abort_stream_event.is_set() or not self.is_streaming or not self.is_connected or self.estop_active:
                        aborted = True
                        abort_reason = "Đã dừng truyền chương trình."
                        self.log("WRN", "Program streaming aborted.")
                        break

                    cmd_str = cmd.strip()
                    if not cmd_str or cmd_str.startswith(";"):
                        continue

                    if progress_callback:
                        try:
                            progress_callback(idx, total, cmd_str, "sending")
                        except Exception:
                            pass

                    # Local dwell handling for $DWELL,<ms> in case controller doesn't implement $DWELL natively
                    if cmd_str.upper().startswith("$DWELL,"):
                        try:
                            ms = max(0, int(cmd_str.split(",", 1)[1]))
                        except Exception:
                            ms = 500
                        deadline_dw = time.monotonic() + (ms / 1000.0)
                        while time.monotonic() < deadline_dw:
                            if self._abort_stream_event.is_set() or not self.is_connected or self.estop_active:
                                aborted = True
                                break
                            time.sleep(0.03)
                        if progress_callback and not aborted:
                            try:
                                progress_callback(idx + 1, total, cmd_str, "acked")
                            except Exception:
                                pass
                        continue

                    cmd_upper = cmd_str.upper()
                    is_homing_cmd = cmd_upper == "G28" or cmd_upper.startswith("G28 ")
                    is_motion_cmd = (
                        cmd_upper.startswith("$MJ,")
                        or cmd_upper.startswith("G0 ")
                        or cmd_upper.startswith("G4 ")
                        or cmd_upper == "G4"
                    )
                    is_optional_io_cmd = (
                        cmd_upper.startswith("$IO,")
                        or cmd_upper.startswith("M3")
                        or cmd_upper.startswith("M5")
                    )

                    ack_event = threading.Event()
                    err_holder = {"msg": None}

                    def on_rx(response_line: str):
                        text = response_line.strip()
                        if ERR_PATTERN.match(text):
                            err_holder["msg"] = text
                            ack_event.set()
                        elif is_homing_cmd:
                            # STM32F103VET6 emits OK:HOME_J1..J6 per axis and OK:HOMED when all 6 finish
                            if text.upper().startswith("OK:HOMED"):
                                ack_event.set()
                        elif ACK_PATTERN.match(text):
                            ack_event.set()

                    self._add_rx_callback(on_rx)
                    try:
                        sent = self.send_line(cmd_str)
                        if not sent:
                            aborted = True
                            abort_reason = f"Không gửi được lệnh: {cmd_str}"
                            self.log("ERR", f"Failed to send command: {cmd_str}")
                            break

                        cmd_tmo = max(ack_timeout_sec, 120.0) if is_homing_cmd else ack_timeout_sec
                        deadline = time.monotonic() + cmd_tmo
                        got_ack = False
                        while time.monotonic() < deadline:
                            if self._abort_stream_event.is_set() or not self.is_connected or self.estop_active:
                                aborted = True
                                abort_reason = "Đã hủy trong khi chờ mạch phản hồi."
                                break
                            if ack_event.wait(timeout=0.05):
                                got_ack = True
                                break

                        if aborted:
                            self.log("WRN", f"Streaming aborted during command: {cmd_str}")
                            break

                        if err_holder["msg"]:
                            # STM32F103VET6 FW v2.0 does not bind Gripper IO pins by default; don't crash program on optional IO
                            if is_optional_io_cmd and "UNKNOWN_CMD" in err_holder["msg"].upper():
                                self.log("WRN", f"Firmware STM32F103VET6 chưa khai báo chân IO ({cmd_str}) — tiếp tục bước tiếp theo.")
                                err_holder["msg"] = None
                            else:
                                aborted = True
                                abort_reason = f"Lỗi từ mạch STM32F103VET6 trên lệnh '{cmd_str}': {err_holder['msg']}"
                                self.log("ERR", f"Controller error on '{cmd_str}': {err_holder['msg']} — aborting stream.")
                                break

                        if not got_ack:
                            aborted = True
                            abort_reason = f"Quá thời gian chờ ACK ({cmd_tmo:.0f}s) cho lệnh: {cmd_str}"
                            self.log("ERR", f"Timeout waiting for ACK on command: {cmd_str} — aborting stream for safety.")
                            break
                    finally:
                        self._remove_rx_callback(on_rx)

                    # CRITICAL FOR STM32F103VET6 (Protocol v2):
                    # $MJ and G0 reply "OK" immediately when motion STARTS (non-blocking).
                    # Poll M400 quietly until firmware replies "OK" (not "BUSY") so moves never overwrite each other!
                    if is_motion_cmd and not aborted:
                        m400_deadline = time.monotonic() + max(ack_timeout_sec, 60.0)
                        while time.monotonic() < m400_deadline:
                            if self._abort_stream_event.is_set() or not self.is_connected or self.estop_active:
                                aborted = True
                                abort_reason = "Đã dừng trong khi cánh tay đang di chuyển."
                                break

                            m400_evt = threading.Event()
                            m400_state = {"reply": None, "err": None}

                            def on_m400_rx(resp: str):
                                t = resp.strip()
                                tu = t.upper()
                                if ERR_PATTERN.match(t):
                                    m400_state["err"] = t
                                    m400_evt.set()
                                elif tu == "BUSY" or tu == "OK" or tu.startswith("OK:DWELL_DONE"):
                                    m400_state["reply"] = tu
                                    m400_evt.set()

                            self._add_rx_callback(on_m400_rx)
                            try:
                                if not self.send_line("M400", quiet=True):
                                    aborted = True
                                    abort_reason = "Mất kết nối khi đồng bộ M400."
                                    break
                                m400_evt.wait(timeout=0.25)
                            finally:
                                self._remove_rx_callback(on_m400_rx)

                            if m400_state["err"]:
                                aborted = True
                                abort_reason = f"Cảnh báo an toàn từ STM32F103VET6: {m400_state['err']}"
                                break
                            if m400_state["reply"] and m400_state["reply"] != "BUSY":
                                break
                            time.sleep(0.03)

                        if aborted:
                            break

                    if progress_callback:
                        try:
                            progress_callback(idx + 1, total, cmd_str, "acked")
                        except Exception:
                            pass
            finally:
                self.is_streaming = False
                status = "aborted" if aborted else "completed"
                self.log("SYS", f"Program streaming {status}.")
                if complete_callback:
                    try:
                        complete_callback(not aborted, abort_reason)
                    except Exception:
                        pass

        self.stream_thread = threading.Thread(target=_streamer, daemon=True)
        self.stream_thread.start()
        return True


serial_manager = SerialManager()
