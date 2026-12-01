# Thêm Sit Chair và Crouch Walk

## Các file đã bổ sung

| Action | ONNX | Motion đúng theo `params/env.yaml` của run huấn luyện |
|---|---|---|
| Sit Chair Antislip | `deploy/robots/r1/config/policy/mimic/sit_chair_antislip/exported/policy.onnx` | `deploy/robots/r1/config/policy/mimic/sit_chair_antislip/params/sit_chair_deep.npz` |
| Crouch Walk | `deploy/robots/r1/config/policy/mimic/crouch_walk/exported/policy.onnx` | `deploy/robots/r1/config/policy/mimic/crouch_walk/params/crouch_walk.npz` |

Đây là bản **đóng gói artifact**, chưa kích hoạt hai action trong FSM. Không thử trên robot thật ở trạng thái này. `config/config.yaml` vẫn chỉ khai báo `Mimic_OneLeg`.

## Vì sao chưa thể kích hoạt bằng cách thêm mục FSM

Hai ONNX nhận observation 135 chiều, xuất action 24 chiều. Quan sát actor lúc huấn luyện gồm: motion command (48), anchor position (3), anchor orientation (6), base linear velocity (3), base angular velocity (3), joint position (24), joint velocity (24), last action (24). Tổng là 135.

Controller mimic hiện tại chỉ tạo 129 chiều, thiếu `motion_anchor_pos_b` và `base_lin_vel`. `unitree_articulation.h` chỉ đọc IMU orientation/angular velocity và trạng thái khớp; nó không đọc hoặc ước lượng vị trí/vận tốc tuyến tính thân. Thêm hai term bằng số 0 hoặc chép `deploy.yaml` của one-leg sẽ làm sai ý nghĩa đầu vào policy, dù tensor có đủ 135 chiều. Hai action này chỉ nên kích hoạt sau khi có nguồn ước lượng trạng thái phù hợp và được kiểm chứng trong sim2sim.

Đặc biệt Sit Chair huấn luyện với vật thể **chair** trong môi trường. Motion tham chiếu là `sit_chair_deep.npz`, không phải `sit_chair.npz`. Phải kiểm tra tư thế bắt đầu, vị trí ghế, kích thước và tiếp xúc trước khi chạy thật. Crouch Walk cần kiểm tra vùng di chuyển và chuyển trạng thái vào/ra action.

## Các bước để hoàn thiện

1. Thêm nguồn ước lượng vận tốc tuyến tính và vị trí thân/anchor cho R1; xác nhận hệ tọa độ và thứ tự trục khớp với `motion_anchor_pos_b` và `base_lin_vel` lúc huấn luyện.
2. Tạo `params/deploy.yaml` riêng cho từng policy, đúng thứ tự 8 term và scale/offset/action/joint map theo cấu hình run. Xác nhận observation 135 chiều và action 24 chiều bằng một phép chạy ONNX trên dữ liệu ghi từ robot/simulator.
3. Kiểm tra cả hai policy và motion trong sim2sim bằng `unitree_mujoco`, đặc biệt thao tác ngồi cần mô hình ghế phù hợp.
4. Khi các phép kiểm tra đạt, thêm hai state `type: Mimic` và đường chuyển trạng thái/tổ hợp nút riêng vào `config/config.yaml`. Không tái sử dụng tổ hợp nút của `Mimic_OneLeg`. Chọn `end_state` phù hợp với tư thế kết thúc; không mặc định quay về `Velocity` nếu robot đang ngồi hoặc cúi.
5. Biên dịch lại controller, thử với robot treo đỡ và phương án dừng khẩn cấp.

## Sơ đồ hiện trạng

```mermaid
flowchart LR
  R[Robot R1 / LowState] --> F[FSM trong r1_ctrl]
  F --> V[Velocity - đang hoạt động]
  F --> M[Mimic OneLeg - đang hoạt động]
  M --> O[Observation 129 chiều]
  O --> P[ONNX OneLeg]
  P --> C[LowCmd]
  V --> C
  C --> R
  A[ONNX Sit Chair + sit_chair_deep.npz] -. cần 135 chiều, vị trí/vận tốc .-> I[Tích hợp observation và kiểm thử]
  B[ONNX Crouch Walk + crouch_walk.npz] -. cần 135 chiều, vị trí/vận tốc .-> I
  I -. sau khi đạt kiểm thử .-> F
```

## Lie to Stand (đã kích hoạt)

| | |
|---|---|
| Run huấn luyện | `unitree_rl_mjlab/logs/rsl_rl/r1_tracking/2026-11-12_12-39-53_lie_to_stand_v2`, checkpoint `model_4000.pt` |
| ONNX | `deploy/robots/r1/config/policy/mimic/lie_to_stand/exported/policy.onnx` (đã đối chiếu trọng số với `model_4000.pt`) |
| Motion | `deploy/robots/r1/config/policy/mimic/lie_to_stand/params/lie_to_stand.npz` (thu từ firmware nhà sản xuất bằng `record_motion.py`, 6.4 s) |
| deploy.yaml | Như `one_leg`, riêng `actions.scale` gấp 4 lần (đúng cấu hình huấn luyện) |
| FSM | `Mimic_LieToStand` (id 6). Vào từ **FixStand** bằng **RB + X** (không vào được từ Passive); thoát về Passive bằng LT + B; hết 6.4 s tự chuyển sang **Velocity** |

Khác với Sit Chair / Crouch Walk, policy này dùng observation 129 chiều (không cần ước lượng vị trí/vận tốc thân), giống `one_leg`, nên chạy được với controller hiện tại.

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
- An toàn: robot đứng yên, phía sau trống ~1 m (pelvis lùi ~0.6 m). Muốn đứng dậy lại: L2 + Up (FixStand) rồi RB + X.
- Eval mjlab: 64/64 hoàn thành, sai lệch body 3–9 cm. Chưa thử sim2sim / robot thật.
