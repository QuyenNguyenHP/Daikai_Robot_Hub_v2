# R1 controller trong Daikai Robot Hub

Đây là bản copy độc lập từ `/home/daikai/Robot Unitree/Deploy_Real_Robot`,
bao gồm cập nhật Space chuyển firmware ↔ controller và xác nhận Passive
trước khi trả quyền. Chỉnh sửa bản này không tự cập nhật dự án nguồn và ngược lại.

Controller chạy riêng trong terminal; chưa nối vào backend hoặc giao diện web.

## Cấu trúc và nơi chỉnh sửa

```text
deploy/
├── include/                         Header chung, FSM, xử lý observation/action
├── thirdparty/                      cnpy, ONNX Runtime x86_64 và ARM64, licenses
└── robots/r1/
    ├── CMakeLists.txt
    ├── main.cpp                     Khởi động, giao tiếp handover qua stdin
    ├── include/                     Header dành cho R1
    ├── src/                         Cài đặt policy locomotion và imitation
    ├── config/
    │   ├── config.yaml              FSM, phím remote, model/motion paths
    │   └── policy/                  ONNX, deploy.yaml, motion .npz
    ├── switch_controller.py         Space đổi bộ điều khiển, S đọc trạng thái
    ├── test_debug_mode.py           Chỉ đọc lowstate và quan sát lowcmd
    └── test_switch_controller.py    Kiểm thử offline, không kết nối robot
```

Không mang theo build cache, log hoặc bytecode từ dự án cũ. Thư mục `build/`
được tạo mới tại đây. Giữ executable trong `build/` để tự tìm đúng `config/`.
Tất cả model được bật trong `config.yaml` được nạp lúc khởi động ở chế độ đầy đủ.

## Build

Trên máy hiện tại, SDK2 C++/CycloneDDS và các thư viện hệ thống đã được cài.
Máy mới cần Unitree SDK2 C++, CycloneDDS C/C++, Eigen3, Boost Program Options,
yaml-cpp, zlib và spdlog >= 1.11 cùng compiler C++17/CMake. Tham khảo thêm
[hướng dẫn triển khai](JETSON_DEPLOYMENT_VI.md); các đường dẫn dự án cũ trong
tài liệu tham khảo cần thay bằng đường dẫn bản copy này.

Từ thư mục gốc Hub:

```bash
cmake -S controllers/unitree_r1/deploy/robots/r1 \
      -B controllers/unitree_r1/deploy/robots/r1/build \
      -DCMAKE_BUILD_TYPE=Release
cmake --build controllers/unitree_r1/deploy/robots/r1/build -j2
ldd controllers/unitree_r1/deploy/robots/r1/build/r1_ctrl
controllers/unitree_r1/deploy/robots/r1/build/r1_ctrl --help
```

`ldd` không được báo `not found`. CMake chọn ONNX Runtime theo kiến trúc máy.
Nếu chuyển máy hoặc đổi kiến trúc, tạo build mới; không copy CMake cache hoặc
binary x86_64 sang Jetson ARM64. Không cần Python package `onnxruntime` để chạy
binary C++ này, nhưng script handover cần `unitree_sdk2py` trong Python đang dùng.

## Kiểm thử offline

```bash
cd controllers/unitree_r1/deploy/robots/r1
python3 -m unittest -v test_switch_controller.py
python3 switch_controller.py --help
```

Các lệnh trên không gửi lệnh đến robot. Không coi build/test offline là xác nhận
policy hoạt động trên robot thật.

## Chạy và bàn giao

Trước mỗi lần bàn giao, đưa robot về Zero Torque/Damping hoặc Passive và để
giá treo chịu toàn bộ trọng lượng. Chỉ chạy một controller low-level; dừng
các tác vụ chuyển động tự động của Hub trước khi thử controller trong terminal.
Script chưa điều phối hoặc khóa các lệnh chuyển động từ backend Hub.

Từ thư mục gốc Hub, dùng tên card mạng thật:

```bash
python3 controllers/unitree_r1/deploy/robots/r1/switch_controller.py --network enp4s0
```

| Phím | Chức năng |
|---|---|
| Space | Firmware `ai` ↔ controller R1 |
| S | Đọc và in trạng thái hiện tại |
| Q / Ctrl+C | Thử trả quyền nếu đang giữ controller, rồi thoát |

Controller bắt đầu ở Passive. Ở chế độ đầy đủ, dùng remote theo `config.yaml`:
L2 + Up → FixStand; RT + A → Velocity; RB + A → OneLeg; L2 + B → Passive.
Các động tác imitation cần tư thế đầu vào và không gian phù hợp với từng policy.

Trước khi Space trả quyền: bảo đảm robot được giá đỡ. Script yêu cầu FSM
chuyển về Passive, chờ xác nhận sau khi phát lệnh Passive, dừng tiến trình mình
tạo, kiểm tra kênh lệnh im rồi gọi `SelectMode("ai")`. Nếu chưa xác nhận Passive,
script giữ controller chạy và báo lỗi. Sau timeout `3104`, script đọc lại mode
để xác nhận thay vì gửi lặp lệnh chọn mode.

Nếu muốn chỉ thử chuyển quyền, khóa Stand/policy bằng:

```bash
python3 controllers/unitree_r1/deploy/robots/r1/switch_controller.py \
  --network enp4s0 --passive-only
```

Không chạy thêm `r1_ctrl` riêng khi script đang quản lý controller. Đừng đóng
cứng terminal để bàn giao: mất pipe sẽ yêu cầu controller về Passive, nhưng
không tự chọn lại firmware.

## Thêm hoặc thay policy

Xem [ADDING_ACTIONS.md](ADDING_ACTIONS.md). Mỗi policy cần ONNX, `params/deploy.yaml`,
motion `.npz` cho imitation và external data nếu ONNX sử dụng. Sửa
`deploy/robots/r1/config/config.yaml` để cấu hình đường dẫn, trạng thái và phím.
Đường dẫn tương đối được tính từ thư mục `deploy/robots/r1/`, không phụ thuộc
thư mục terminal hiện tại. Thay đổi C++ cần build lại; model/config được nạp
khi khởi động tiến trình controller mới.
