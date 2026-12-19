# LAKRobo6-API — LAKRobo6 3D OLP Studio

Phần mềm mô phỏng, điều khiển và lập trình ngoại tuyến (Offline Programming - OLP) 3D cho cánh tay robot 6 bậc tự do **LAKRobo6**.

## Tính năng chính

- **Giao diện 3D Desktop Studio (Three.js + PyWebView)**: Hiển thị và thao tác trực tiếp mô hình robot 6-DOF, workcell và vật cản.
- **Động học thuận / nghịch (FK / IK)**: Tự động cập nhật theo bảng tham số DH tùy chỉnh trong thời gian thực qua WebSocket.
- **Quản lý đa mô hình robot & STL**: Nạp/lưu trọn bộ 7 file STL link, bảng DH, offset từng khâu và TCP offset (`user_data/robot_models/`).
- **Hoạch định quỹ đạo & né vật cản**: Hỗ trợ MoveJ, MoveL và tự động tránh va chạm.
- **Kết nối Serial USB & Homing**: Điều khiển phần cứng LAKRobo6 qua cổng Serial, cấu hình thông số động cơ và thứ tự Home từng trục.
- **Xuất G-code / Post-processor**: Xuất chương trình quỹ đạo sang G-code (`LAKROBO6_JOB`).

## Cấu trúc thư mục

```text
LAKRobo6-API/
├── main.py                      # Điểm khởi chạy ứng dụng Desktop (FastAPI + PyWebView)
├── requirements.txt             # Thư viện Python cần thiết
├── backend/
│   ├── server.py                # FastAPI server & WebSocket hub
│   ├── communication/
│   │   └── serial_manager.py    # Quản lý giao tiếp Serial USB
│   ├── kinematics/
│   │   ├── dh_lakrobo6.py       # Bảng DH & giới hạn khớp LAKRobo6
│   │   ├── forward.py           # Động học thuận (FK)
│   │   ├── inverse.py           # Động học nghịch (IK)
│   │   ├── trajectory.py        # Nội suy quỹ đạo MoveJ / MoveL
│   │   └── collision_planner.py # Hoạch định đường đi né vật cản
│   └── postprocessor/
│       └── gcode_exporter.py    # Xuất mã G-code
├── frontend/
│   ├── index.html
│   ├── css/style.css
│   └── js/
│       ├── app.js               # Điều phối giao diện chính
│       ├── robot.js             # Mô hình 3D & cây động học DH
│       ├── serial.js            # Quản lý kết nối & cấu hình động cơ/Home
│       ├── stl_manager.js       # Nạp STL & thư viện mô hình robot
│       ├── trajectory.js        # Lập trình quỹ đạo & mô phỏng
│       └── viewport.js          # Three.js viewport
└── user_data/
    ├── active_state.json
    ├── motor_settings.json
    ├── robot_profile.json
    └── robot_models/
        └── lakrobo6_default/    # Mô hình mặc định + 7 file STL
```

## Cài đặt & chạy

Yêu cầu: Python >= 3.11

```bash
pip install -r requirements.txt
python main.py
```

Ứng dụng sẽ khởi chạy backend tại `http://127.0.0.1:8000` (tự chọn cổng trống khác nếu cổng 8000 đang bận) và mở cửa sổ Desktop qua PyWebView (tự động fallback mở trình duyệt mặc định nếu PyWebView không khả dụng).

## Đóng gói file `.exe` & bộ cài đặt cho khách hàng

Yêu cầu trên máy build: Windows 10/11, Python >= 3.11, kết nối Internet (lần đầu để tải Three.js offline & thư viện). Tùy chọn: cài **Inno Setup 6** nếu muốn xuất bộ cài `LAKRobo6_Setup_v2.3.0.exe`.

```powershell
# Chạy một lệnh để tải Three.js offline, làm sạch dữ liệu mẫu, build .exe và bộ cài đặt
powershell -ExecutionPolicy Bypass -File packaging\build_exe.ps1
```

Kết quả build:
- Bản chạy trực tiếp (portable folder): `dist\LAKRobo6Studio\LAKRobo6Studio.exe`
  *(Thêm file rỗng `portable.flag` cạnh `.exe` nếu muốn lưu `user_data/` ngay cạnh phần mềm thay vì `%APPDATA%\LAKRobo6\user_data`)*
- Bộ cài đặt cho khách hàng (nếu có Inno Setup 6): `dist\LAKRobo6_Setup_v2.3.0.exe`

Ghi chú khi bàn giao khách hàng:
- Ở bản cài đặt `.exe`, dữ liệu khách hàng (model, STL, cài đặt động cơ, log) được lưu an toàn tại `%APPDATA%\LAKRobo6\user_data` (không bị lỗi quyền ghi dưới `C:\Program Files\` và không mất dữ liệu khi cập nhật phiên bản mới).
- Dữ liệu mẫu mặc định trong `build\default_user_data\` tự động lọc bỏ quỹ đạo test & vật cản mẫu (truyền `-KeepTestData` nếu muốn giữ nguyên).
- Nếu máy khách chưa có **Microsoft Edge WebView2 Runtime**, bộ cài sẽ cảnh báo và mở trang tải chính thức của Microsoft.
- Để bật DevTools khi debug bản `.exe`, đặt biến môi trường `LAKROBO6_DEBUG=1`.
- Nếu có file icon `packaging\app.ico`, PyInstaller sẽ tự gắn icon cho `.exe`.
