# Bản đồ mã nguồn Daikai Robot Hub

Bắt đầu từ trang cần sửa trong bảng dưới. Mỗi thư mục frontend chứa trang React, các thành phần riêng, CSS và API riêng nếu có. Ở backend, mở `router.py` để tìm endpoint, `schemas.py` để xem dữ liệu đầu vào và module nghiệp vụ để theo dõi xử lý. Các API dùng chung nằm trong `backend/shared` và `frontend/src/shared/api`.

| Trang | React | FastAPI | Thành phần cần xem thêm |
|---|---|---|---|
| Robot Monitor | [monitor](../../frontend/src/features/monitor) | [monitor](../../backend/features/monitor) | [Pin và IMU](../../backend/shared/telemetry), [DDS](../../backend/infrastructure/dds), mô hình GLB |
| Console | [console](../../frontend/src/features/console) | [console](../../backend/features/console) | [Điều khiển](../../backend/shared/control), [nhận diện](../../backend/shared/vision), âm thanh và đăng ký khuôn mặt |
| Teleoperation | [teleoperation](../../frontend/src/features/teleoperation) | [teleoperation](../../backend/features/teleoperation) | `xr_process.py` tạo lệnh chạy Quest, `service.py` quản lý phiên, tay và kẹp dùng `shared/control` |
| Robot Navigation | [robot-navigation](../../frontend/src/features/robot-navigation) | [robot_navigation](../../backend/features/robot_navigation) | `depth_worker.py` (tiến trình ROS2) và `depth_obstacles.py` tìm vật cản từ D415, `low_obstacles.py` ghi vật thấp vào lớp riêng của bản đồ, `detour.py` vòng qua vật cản trên đường vẽ, [camera](../../backend/shared/camera) |
| Lidar & SLAM | [lidar-slam](../../frontend/src/features/lidar-slam) | [lidar_slam](../../backend/features/lidar_slam) | `navigation.py` quản lý mục tiêu Nav2, `worker.py` chạy riêng, `launch/config` chứa tham số ROS2 |
| Development | [development](../../frontend/src/features/development) | [development](../../backend/features/development) | [Bàn giao controller](../../controllers/unitree_r1/deploy/robots/r1/switch_controller.py), [quy tắc DDS](../../backend/DDS_RESPONSIVENESS.md) |
| System Services | [system-services](../../frontend/src/features/system-services) | [system_services](../../backend/features/system_services) | `RobotServicesPanel` quản lý dịch vụ Unitree, `Ros2CameraPanel` gọi API camera dùng chung |

Mục Robot Navigation vẫn dùng khóa giao diện `object-distance`. API mục tiêu và đường đi `/api/robot/navigation/*` nằm trong `backend/features/lidar_slam`; phần `/api/robot/navigation/depth*` của D415 nằm trong `backend/features/robot_navigation`.

## Một luồng xử lý cụ thể

Khi sửa tính năng lưu vùng cấm, lần theo [MapEditor.jsx](../../frontend/src/features/lidar-slam/components/MapEditor.jsx) → [setLidarMapZones](../../frontend/src/shared/api/lidar.js) → [router.py](../../backend/features/lidar_slam/router.py) → [service.py](../../backend/features/lidar_slam/service.py) → [keepout.py](../../backend/features/lidar_slam/keepout.py). Chạy `python3 -m unittest discover -s tests -p test_keepout_maps.py` để kiểm tra.

## Quyền sở hữu tài nguyên

- [main.py](../../backend/main.py) tạo ứng dụng. [core/router.py](../../backend/core/router.py) đăng ký API trước khi gắn frontend vào đường dẫn gốc. [core/lifespan.py](../../backend/core/lifespan.py) tạo và đóng các dịch vụ trong một worker.
- Mỗi trang dùng lại dịch vụ qua `app.state`. Đặt logic dùng chung trong `shared`. Giữ mã giao tiếp DDS, môi trường ROS2 và giám sát tiến trình trong [infrastructure](../../backend/infrastructure).
- [coordination.py](../../backend/shared/control/coordination.py) cung cấp khóa bắt đầu chuyển động. Từng router giữ điều kiện cụ thể của thao tác. Không đặt truy vấn nền trong khóa lệnh. Giữ riêng kênh đọc và ghi RPC. Nếu lệnh ghi timeout, kết quả có thể chưa xác định. Không tự gửi lại.
- [useStatusSocket](../../frontend/src/shared/hooks/useStatusSocket.js) quản lý kết nối trạng thái. Console chia sẻ một luồng giữa hai panel. Thông tin chế độ cuối cùng khi mất kết nối chỉ giúp giữ khả năng bấm Stop. Heartbeat và việc trả quyền điều khiển thuộc phiên Navigation.
- ROS2 chạy trong tiến trình riêng. Giữ nguyên thư mục model và hiệu chuẩn khi nâng cấp. Các script trong `reference_script/` có thể được XR gọi trực tiếp. Giữ dữ liệu khuôn mặt, bản đồ và model cục bộ khi triển khai.

## Thêm hoặc sửa một trang

1. Đăng ký trang trong [navigation.js](../../frontend/src/app/navigation.js) và [App.jsx](../../frontend/src/app/App.jsx). Tạo thư mục theo tên chức năng. Đăng ký stylesheet theo thứ tự trong [index.css](../../frontend/src/shared/styles/index.css).
2. Tạo router FastAPI khi cần API mới, đăng ký tại `backend/core/router.py`. Kiểm tra tên, HTTP method, URL và schema. Cập nhật [danh sách API](../../tests/integration/routes.txt) khi chủ động thay đổi hợp đồng.
3. Đặt test theo cùng nhóm trong `tests/features`, `tests/shared` hoặc `tests/infrastructure`. Thêm `__init__.py` để unittest tìm thấy package mới. Kiểm thử xuyên module nằm trong `tests/integration`.

## Kiểm tra và triển khai

Từ thư mục gốc, chạy các lệnh sau trong môi trường đã cài phụ thuộc theo [SETUP.md](../../SETUP.md).

```bash
python3 -m unittest discover -s tests
(cd frontend && npm ci && npm test && npm run build)
```

Giữ `frontend/dist` đồng bộ với mã nguồn cho chế độ `R1_SERVE_FRONTEND=1`. Sau khi triển khai, khởi động lại backend khi robot đã an toàn để giải phóng các reader cũ. Xem [kiểm tra DDS trên Jetson](../../backend/DDS_RESPONSIVENESS.md), [camera ROS2](../../backend/ROS2.md) và [Lidar](../../backend/LIDAR_ROS2.md). Trước khi sử dụng robot thực, đo lặp lại độ trễ và số lần timeout khi đọc trạng thái với các observer Development hoạt động. Không dùng lệnh chuyển động để kiểm tra tự động.
