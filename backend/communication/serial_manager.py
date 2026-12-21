"""
USB Serial Communication Manager for STM32F407VET6 Robot Controller.
Thread-safe with immediate E-Stop abort, strict ACK/ERR handling, and disconnect notifications.
"""
import re
import time
import threading
import serial
import serial.tools.list_ports

ACK_PATTERN = re.compile(r"^(ok|done)\b", re.IGNORECASE)
ERR_PATTERN = re.compile(r"^(err|error|alarm)\b", re.IGNORECASE)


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
            is_stm = ("STM" in desc_u or "VIRTUAL" in desc_u or "CDC" in desc_u or "0483" in hwid_u)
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

    def send_line(self, line: str) -> bool:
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
                        self.ser.write(b"\x18\nM112\n")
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
                        self.log("RX", line)
                        if "ESTOP_TRIGGERED" in line or "ESTOP_ACTIVE" in line:
                            self.estop_active = True
                            self.is_streaming = False
                            self._abort_stream_event.set()
                        elif "ESTOP_CLEARED" in line:
                            self.estop_active = False
                        with self.callbacks_lock:
                            cbs = list(self.rx_callbacks)
                        for cb in cbs:
                            try:
                                cb(line)
                            except Exception:
                                pass
                else:
                    time.sleep(0.01)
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

                    ack_event = threading.Event()
                    err_holder = {"msg": None}

                    def on_rx(response_line: str):
                        text = response_line.strip()
                        if ERR_PATTERN.match(text):
                            err_holder["msg"] = text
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

                        deadline = time.monotonic() + ack_timeout_sec
                        got_ack = False
                        while time.monotonic() < deadline:
                            if self._abort_stream_event.is_set() or not self.is_connected or self.estop_active:
                                aborted = True
                                abort_reason = "Đã hủy trong khi chờ mạch phản hồi."
                                break
                            if ack_event.wait(timeout=0.1):
                                got_ack = True
                                break

                        if aborted:
                            self.log("WRN", f"Streaming aborted during command: {cmd_str}")
                            break

                        if err_holder["msg"]:
                            aborted = True
                            abort_reason = f"Lỗi từ mạch trên lệnh '{cmd_str}': {err_holder['msg']}"
                            self.log("ERR", f"Controller error on '{cmd_str}': {err_holder['msg']} — aborting stream.")
                            break

                        if not got_ack:
                            aborted = True
                            abort_reason = f"Quá thời gian chờ ACK ({ack_timeout_sec:.0f}s) cho lệnh: {cmd_str}"
                            self.log("ERR", f"Timeout waiting for ACK on command: {cmd_str} — aborting stream for safety.")
                            break
                    finally:
                        self._remove_rx_callback(on_rx)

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
