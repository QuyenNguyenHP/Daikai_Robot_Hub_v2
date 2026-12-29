# Các chuyển động của controller R1

Trạng thái theo `deploy/robots/r1/config/config.yaml`.

| Chuyển động | State (id) | Trang Development | Tay cầm |
|---|---|---|---|
| Stand on one leg | `Mimic_OneLeg` (5) | Có | RB + A |
| Sit down on a chair | `Mimic_SitDown` (8) → `SeatHold` (10) | Có | RB + B |
| Stand up from a chair | `Mimic_StandUp` (11), chỉ từ `SeatHold` | Có | RB + X |
| Crouch Walk | `Mimic_CrouchWalk` (9) | Có | LB + A |
| Arm exercise | `Mimic_Exercise` (12) | Có | LB + X |
| Stand to Lie | `Mimic_StandToLie` (7) | Không | RB + Y |
| Lie to Stand | `Mimic_LieToStand` (6) | Không | **Đã tắt** |

## Ngồi xuống ghế và đứng lên từ ghế

| | Ngồi xuống | Đứng lên |
|---|---|---|
| Thư mục trong `config/policy/mimic/` | `sit_down/` | `stand_up/` |
| Run huấn luyện (`logs/rsl_rl/r1_tracking/`) | `2026-12-02_10-20-50_neck_sit_down`, `model_6800.pt` | `2026-12-02_15-08-56_neck_stand_up_holdinit`, `model_15600.pt` |

- Policy dùng 26 khớp (24 khớp thân + motor cổ 29 pitch, 30 yaw), observation 139 chiều.
- Trình tự: `Velocity` → `Mimic_SitDown` (6 s) → `SeatHold` giữ tư thế, không giới hạn thời gian → `Mimic_StandUp` (6 s) → `Velocity`.
- `chair_height` trong `config.yaml` chọn đoạn chuyển động cho chiều cao ghế (0.25–0.35 m). Đổi xong phải khởi động lại controller. Ngoài khoảng này controller không khởi động.
- Mép trước của ghế cách hông robot 15 cm về phía sau.
- LT + B về Passive ở mọi bước. Thân nghiêng quá 1 rad (`max_tilt`) thì tự về Passive.
- Các policy 24 khớp không điều khiển cổ; `Neck` trong `config.yaml` đưa cổ về góc 0 và giữ ở đó.
- Đã chạy `r1_ctrl` trong MuJoCo với ghế 0.25, 0.30, 0.35 m và ghế lệch ±5 cm. **Chưa thử trên robot thật.**
- Với thông số tiếp xúc mặc định của MuJoCo, robot trượt dần khỏi ghế sau 22–27 s giữ tư thế. Đây là hiện tượng tự trượt của mô phỏng: với `noslip_iterations=10` (ma sát ghế 1.0 và 0.4) hoặc `impratio=100` + cone elliptic, robot ngồi yên đủ 45 s rồi đứng lên được. Lần đầu trên robot thật vẫn cần theo dõi xem robot có trượt không.

## Arm exercise

- Run huấn luyện `2026-12-17_20-19-08_exercise`, `model_9999.pt`; 26 khớp, cổ cố định (`scale` = 0), dài 17.7 s. Từ `Velocity`, tự kết thúc về `Velocity`.
- Policy bám chuyển động mẫu chưa sát: mẫu giơ tay quá đầu (vai ~2.8 rad), policy chỉ nâng tới ~1.3–1.6 rad.
- Tay vung nhanh: cần trống ít nhất 1 m xung quanh.
- Dừng giữa chừng chỉ bằng LT + B (Passive, robot mềm người ra). Không cho về `Velocity` giữa chừng: khi chưa có `arm_blend`, trong mô phỏng tay bị quật xuống ~19 rad/s, mô-men vai chạm trần.
- `arm_blend` của `Velocity` trong `config.yaml` cho 10 khớp tay chuyển êm trong 0.5 s mỗi khi vào Velocity, từ bất kỳ chuyển động nào. Chân không bị làm chậm, để giữ thăng bằng. Trong mô phỏng, tốc độ khớp tay khi hết bài giảm từ ~12 xuống ~3 rad/s.
- Đã chạy `r1_ctrl` trong MuJoCo. **Chưa thử trên robot thật.**

## File ONNX của policy mới

Controller chỉ cung cấp đầu vào `obs`. Mỗi thư mục huấn luyện có hai file ONNX: dùng `policy.onnx`, **không dùng** `<tên run>.onnx` (đòi thêm `time_step`, làm controller dừng đột ngột ngay khi vào chuyển động). `make_deploy.py` của R1 Video-to-Motion Pipeline lấy file mới nhất nên có thể chọn nhầm; thêm `--onnx <run>/policy.onnx` để chọn đúng.

## Lie to Stand (đã tắt)

Transition từ FixStand đã bị tắt: trong mô phỏng chỉ đứng dậy được 3/7 lần, khi thất bại robot vùng vẫy trên sàn. Phần dưới là thông tin của policy.

| | |
|---|---|
| Run huấn luyện | `unitree_rl_mjlab/logs/rsl_rl/r1_tracking/2026-11-12_12-39-53_lie_to_stand_v2`, checkpoint `model_4000.pt` |
| ONNX | `deploy/robots/r1/config/policy/mimic/lie_to_stand/exported/policy.onnx` (đã đối chiếu trọng số với `model_4000.pt`) |
| Motion | `deploy/robots/r1/config/policy/mimic/lie_to_stand/params/lie_to_stand.npz` (thu từ firmware nhà sản xuất bằng `record_motion.py`, 6.4 s) |
| deploy.yaml | Như `one_leg`, riêng `actions.scale` gấp 4 lần (đúng cấu hình huấn luyện) |
| FSM | `Mimic_LieToStand` (id 6). Vào từ **FixStand** bằng **RB + X** (không vào được từ Passive); thoát về Passive bằng LT + B; hết 6.4 s tự chuyển sang **Velocity** |

Policy dùng observation 129 chiều (không cần ước lượng vị trí/vận tốc thân), giống `one_leg`.

Điều kiện an toàn khi chạy thật:

- Robot **nằm ngửa** trên sàn → L2 + ↑ (FixStand, khớp cứng lại trong 3 s) → RB + X. Chỉ nhấn RB + X khi robot **nằm ngửa** trên sàn, đầu–chân thẳng hàng, tay xuôi hai bên (giống tư thế lúc thu motion). Nhấn khi robot đang đứng/treo sẽ làm robot cố "nằm lại" theo khung đầu tiên.
- Cần khoảng trống ~1 m phía trước: hông tiến ~0.8 m khi đứng dậy.
- Giữ dây an toàn chùng nhưng sẵn sàng; người giám sát giữ LT + B để về Passive.
- `bad_orientation` trong `include/isaaclab/envs/mdp/terminations.h` đang luôn trả `false`, nên controller **không tự ngắt** khi robot ngã.
- Chưa kiểm chứng sim2sim với `unitree_mujoco` (cần scene có robot nằm sẵn). Đã đánh giá trong mjlab: 64/64 lần đứng dậy thành công, sai lệch body tối đa ~10 cm.

## Stand to Lie (đã kích hoạt)

- Policy: `config/policy/mimic/stand_to_lie/exported/policy.onnx` (run `2026-11-12_22-59-02_stand_to_lie_v3`, `model_5999.pt`)
- Motion: `config/policy/mimic/stand_to_lie/params/stand_to_lie.npz` (11.3 s, thu từ firmware gốc)
- `deploy.yaml`: giống lie_to_stand (action scale 4x)
- FSM: `Mimic_StandToLie` (id 7). Chỉ vào được từ **Velocity** bằng **RB + Y**; kết thúc -> **Passive**.
- An toàn: robot đứng yên, phía sau trống ~1 m (pelvis lùi ~0.6 m). Đứng dậy lại đang tắt: phải nâng robot lên.
- Eval mjlab: 64/64 hoàn thành, sai lệch body 3–9 cm. Chưa thử sim2sim / robot thật.
