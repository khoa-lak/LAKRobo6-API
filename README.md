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

Ứng dụng sẽ khởi chạy backend tại `http://127.0.0.1:8000` và mở cửa sổ Desktop qua PyWebView (tự động fallback mở trình duyệt mặc định nếu PyWebView không khả dụng).
