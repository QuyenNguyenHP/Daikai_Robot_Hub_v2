# xr_teleop (vendored)

Copy của các phần cần thiết từ fork `xr_teleoperate` (Unitree, Apache-2.0, xem
`LICENSE`) để Robot Hub chạy teleoperation Quest 3 mà không phụ thuộc thư mục
ngoài dự án. Chỉ giữ đường R1_A5 + ST3215 + D415:

| Đường dẫn | Nội dung | Nguồn |
| --- | --- | --- |
| `teleop/robot_control/robot_arm.py` | chỉ `R1_A5_ArmController` + joint index | fork f39ff7f + thay đổi local (walk/manipulation, head pose) |
| `teleop/robot_control/robot_arm_ik.py` | chỉ `R1_A5_ArmIK` | như trên |
| `teleop/robot_control/robot_gripper_st3215.py`, `dds_utils.py` | gripper ST3215, chờ DDS | như trên |
| `teleop/utils/motion_switcher.py` | chỉ `R1LocoClientWrapper` (tốc độ joystick) | như trên, tốc độ đã chỉnh |
| `teleop/utils/ipc.py` | chỉ `IPC_Server` | như trên |
| `teleop/utils/xr_layout.py`, `weighted_moving_filter.py` | ghép ảnh head + gripper, lọc IK | như trên |
| `teleop/televuer/` | thư viện XR (Vuer) | submodule televuer 766de45 |
| `teleop/teleimager/` | camera server/client + `cam_config_server.yaml` (D415 + camera gripper) | submodule teleimager 57cf2a4 |
| `assets/r1/` | `r1_a5.urdf` + 14 mesh nó dùng | fork |

Đã bỏ: các robot khác (G1/H1/H2/R1_A7), bàn tay Dex/Inspire/BrainCo,
dex-retargeting, ghi dữ liệu (episode_writer/rerun), Isaac sim, dry-run, điều
khiển bàn phím, debug mode, certificate (vẫn ở `~/.config/xr_teleoperate/`).

Entry script là `reference_script/teleop_hand_and_arm.py`; backend chạy nó với
cwd `xr_teleop/teleop` để `../assets/r1/r1_a5.urdf` resolve đúng. Cache IK
`r1_a5_model_cache.pkl` được tạo lần đầu trong `xr_teleop/teleop/`.

Khi sửa code teleop, sửa trực tiếp ở đây.
