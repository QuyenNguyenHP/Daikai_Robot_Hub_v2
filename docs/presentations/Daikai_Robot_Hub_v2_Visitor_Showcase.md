# Daikai Robot Hub v2 — Kịch bản trình bày cho khách tham quan

> **Mục đích:** nguồn nội dung để dựng slide giới thiệu Daikai Robot Hub v2 cho khách đến thăm công ty, kết hợp demo trực tiếp trên robot Unitree R1.
> **Thời lượng gợi ý:** 30–35 phút (≈10 phút slide, ≈20 phút demo, 5 phút hỏi đáp).
> **Cập nhật theo mã nguồn:** 10/12/2026.

## Cách dùng file này

Mỗi slide có các mục:

- **Trên slide**: chữ hiển thị (ngắn, dạng tiêu đề và gạch đầu dòng).
- **Hình ảnh**: ảnh chụp màn hình, ảnh/video robot hoặc sơ đồ cần chuẩn bị.
- **Lời thoại**: ý chính người thuyết trình nói (không cần đọc nguyên văn).
- **Demo trực tiếp**: thao tác trên giao diện và robot, nếu có.

Tên nút và tên trang trong giao diện giữ nguyên tiếng Anh, đúng như trên màn hình, để khách dễ theo dõi khi bạn thao tác.

**Bảng màu theo giao diện thật** (dùng cho slide để đồng bộ với ứng dụng):

| Vai trò                 | Mã màu    |
| ------------------------ | ----------- |
| Nền tối                | `#070d17` |
| Xanh cyan (nhấn chính) | `#4fc3f7` |
| Xanh đậm               | `#0d65a9` |
| Chữ                     | `#e6f1ff` |
| Chữ phụ                | `#7f95b3` |
| Trạng thái tốt        | `#3ddc97` |
| Cảnh báo               | `#ffb547` |
| Nguy hiểm / Stop        | `#ff5d6c` |

Logo: `frontend/photos/DRUMS_logo.png`. Phong cách: giao diện HUD tối, chữ nhãn nhỏ viết hoa giãn chữ (ví dụ `UNITREE R1 · ROBOT TELEMETRY`).

---

## Phần 1 — Mở đầu (khoảng 5 phút, chưa cần robot)

### Slide 1 — Trang bìa

**Trên slide**

- **Daikai Robot Hub v2**
- Một trình duyệt web để *nhìn thấy, trò chuyện và điều khiển* robot hình người Unitree R1 — an toàn.
- Logo DRUMS · Tháng 12/2026

**Hình ảnh:** ảnh robot R1 đứng cạnh màn hình đang mở trang **Robot Monitor** (mô hình 3D robot phát sáng trên nền tối).

**Lời thoại:** "Hôm nay chúng tôi sẽ cho anh chị xem cách đội ngũ Daikai biến một robot hình người thương mại thành một nền tảng làm việc thực tế — và tất cả được điều khiển từ một tab trình duyệt."

---

### Slide 2 — Bài toán

**Trên slide**

| Trước đây                                                                                                                         | Bây giờ                                                                                             |
| ------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------- |
| Hàng chục script Python riêng lẻ: pin, đi bằng bàn phím, động tác tay, đèn LED, nhận diện khuôn mặt, đánh bóng... | Một bảng điều khiển web duy nhất chạy ngay trên máy tính của robot                         |
| Phải mở terminal, chạy từng script, từng lần một                                                                               | Mở trình duyệt trên laptop/tablet cùng mạng — không cần cài đặt gì                       |
| Chỉ kỹ sư mới vận hành được                                                                                                  | Người vận hành được hướng dẫn bằng trạng thái, khóa an toàn và hộp thoại xác nhận |

**Hình ảnh:** bên trái là ảnh terminal với nhiều cửa sổ script (thư mục `reference_script/`); bên phải là ảnh chụp giao diện Hub.

**Lời thoại:** "Robot mua về có SDK rất mạnh, nhưng để dùng được hằng ngày thì cần một lớp vận hành. Daikai Robot Hub chính là lớp đó."

---

### Slide 3 — Ba giá trị cốt lõi

**Trên slide**

1. **Không cần cài đặt** — mở trình duyệt là dùng.
2. **Mọi thứ ở một nơi** — sức khỏe robot, camera, giọng nói, tay máy, di chuyển tự động, dịch vụ hệ thống.
3. **An toàn ngay từ thiết kế** — mỗi lúc chỉ một chế độ di chuyển, kiểm tra chế độ robot trước khi chạy, tự dừng khi mất tín hiệu.

**Hình ảnh:** 3 biểu tượng lớn (trình duyệt · lưới bảng điều khiển · khiên an toàn).

---

### Slide 4 — Bản đồ giao diện: 6 trang

**Trên slide**

| # | Trang                      | Dùng để                                                                                       |
| - | -------------------------- | ------------------------------------------------------------------------------------------------ |
| 1 | **Robot Monitor**    | Sức khỏe robot theo thời gian thực: pin, cảm biến tư thế, mô hình 3D                   |
| 2 | **Console**          | Camera AI, nhận diện khuôn mặt, nói, đèn LED, đi bộ, động tác tay                    |
| 3 | **Teleoperation**    | Điều khiển tay máy bằng kính thực tế ảo Meta Quest 3, chỉnh từng khớp tay, kẹp gắp |
| 4 | **Robot Navigation** | Tự tránh vật cản, đi theo mã đánh dấu, điều khiển bằng cử chỉ bàn tay            |
| 5 | **Development**      | Chuyển quyền điều khiển từ firmware hãng sang bộ điều khiển riêng của Daikai        |
| 6 | **System Services**  | Bật camera RealSense, quản lý các dịch vụ trên robot                                      |

**Hình ảnh:** ảnh chụp thanh điều hướng trên cùng (logo DAIKAI ROBOT HUB, 6 tab, đèn **API online**).

**Lời thoại:** "Sáu trang, một thanh điều hướng. Góc phải luôn cho biết máy chủ có đang kết nối hay không."

---

### Slide 5 — Kiến trúc tổng quan

**Trên slide** (sơ đồ khối từ trái sang phải)

```text
Trình duyệt          Máy chủ trên robot         Kết nối robot           Bộ điều khiển
React + Vite    →    FastAPI (Python)      →    Unitree SDK2 / DDS  →   Firmware Unitree
6 trang, 19 thành    59 API REST & WebSocket     Di chuyển, âm thanh,     hoặc R1 Control (C++)
phần, mô hình 3D     dịch vụ nền, AI thị giác    pin, IMU; ROS2 cho       của Daikai: chính sách
dữ liệu trực tiếp                                camera RealSense         học máy ONNX
```

- Chạy trên **NVIDIA Jetson Orin Nano** gắn theo robot (GPU cho AI), hoặc trên PC.
- Mọi xử lý AI chạy **tại chỗ, không cần cloud**.

**Hình ảnh:** sơ đồ 4 khối có mũi tên; ảnh nhỏ của Jetson Orin Nano, camera Intel RealSense D415, kính Quest 3.

**Lời thoại:** "Toàn bộ hệ thống chạy trên máy tính nhỏ gắn trên robot. Khách hàng không cần internet để robot nhìn, nhận diện và di chuyển."

---

## Phần 2 — Tham quan từng trang + demo trực tiếp (khoảng 20 phút)

> Trước phần này: robot đã bật, đứng vững, có người vận hành an toàn cầm remote dừng khẩn cấp. Xem **Phụ lục A**.

### Slide 6 — Robot Monitor: biết sức khỏe robot trong một cái nhìn

**Trên slide**

- **Pin**: % sạc, điện áp, dòng điện, nhiệt độ, độ lệch giữa các cell, điện áp từng cell.
- **Tư thế (IMU)**: Roll / Pitch / Yaw, vận tốc góc, gia tốc, quaternion.
- **Mô hình 3D robot R1** xoay theo tư thế thật của robot.
- **Biểu đồ 60 giây gần nhất**: điện áp, dòng điện, nhiệt độ.
- Nhãn **LIVE / OFFLINE** rõ ràng — không bao giờ hiển thị số liệu cũ như số liệu trực tiếp.

**Hình ảnh:** ảnh chụp toàn trang Robot Monitor khi robot đang kết nối (pill **Telemetry live**).

**Demo trực tiếp**

1. Mở **Robot Monitor**, chỉ vào mức pin và pill **Telemetry live**.
2. Kéo chuột để xoay mô hình 3D, bấm **Wireframe** rồi **Reset view**.
3. Người vận hành nghiêng nhẹ thân robot (khi robot đang được đỡ an toàn) → mô hình 3D và số Roll/Pitch thay đổi theo.

**Lời thoại:** "Trước khi bất kỳ ai cho robot di chuyển, người vận hành thấy được pin, thăng bằng và trạng thái của robot."

---

### Slide 7 — Console · Vision: robot nhìn thấy ai

**Trên slide**

- Phát hiện người và **nhận diện khuôn mặt** trực tiếp từ camera robot.
- **Register face**: đăng ký người mới từ ảnh, nhận diện được ngay sau vài giây.
- Hiển thị FPS, độ trễ AI (ms), số người, tên người được nhận diện.
- Chọn nguồn camera: RealSense D415 (mặc định) hoặc camera stereo của robot.

**Hình ảnh:** ảnh chụp khung **Vision** đang có khung bao quanh khuôn mặt kèm tên.

**Demo trực tiếp**

1. Trong **Vision**, chọn camera, bấm **Start live view**.
2. Người thuyết trình đứng trước robot → khuôn mặt được khoanh và gắn tên.
3. *(Điểm nhấn)* Mời một vị khách đồng ý tham gia: bấm **Register face**, nhập tên, chọn ảnh → khách được nhận diện ngay.

> Lưu ý quyền riêng tư: chỉ đăng ký khách khi họ đồng ý, và xóa dữ liệu của họ sau buổi demo nếu họ yêu cầu.

**Lời thoại:** "Nhận diện chạy hoàn toàn trên máy tính của robot — hình ảnh không rời khỏi thiết bị."

---

### Slide 8 — Console · Giọng nói, đèn và động tác

**Trên slide**

- **Text to Speech**: gõ câu (tối đa 200 ký tự), chỉnh âm lượng, robot nói bằng giọng tích hợp.
- **LED color**: 8 màu nhanh, màu tùy chọn, chế độ giữ màu liên tục.
- **Robot actions**: thư viện động tác tay lấy trực tiếp từ robot — vẫy tay, bắt tay, vỗ tay, tim, ôm, high five, cúi chào...
- Có khoảng chờ 5 giây giữa hai động tác để tránh chồng lệnh.

**Hình ảnh:** ảnh chụp lưới nút **Robot actions** với các biểu tượng; ảnh robot đang vẫy tay.

**Demo trực tiếp**

1. **Text to Speech**: gõ lời chào khách (ví dụ "Xin chào quý khách, chào mừng đến với Daikai!") → **Speak on robot**.
2. **LED color**: đổi sang màu thương hiệu (xanh cyan) → **Apply color**.
3. **Robot actions**: bấm **Wave** hoặc **Handshake**, robot bắt tay khách.

**Lời thoại:** "Chỉ vài cú bấm, robot có thể chào đón khách tại sảnh, trong triển lãm hoặc showroom."

---

### Slide 9 — Console · Robot controls: đi bộ có kiểm soát

**Trên slide**

- Hiển thị **chế độ FSM** hiện tại của robot (Zero torque, Stance, Locomotion...).
- Quy trình rõ ràng: **Enter stance mode → Enable locomotion → di chuyển**.
- Bàn phím di chuyển 8 hướng: tiến, lùi, sang trái/phải, xoay trái/phải, **Stop**.
- Mỗi lệnh chỉ kéo dài 1 giây — buông tay là robot dừng.
- Hộp thoại cảnh báo an toàn trước mỗi bước chuyển chế độ.
- Động tác đặc biệt: **Lie to stand / Stand to lie**, **Crankshaft polishing** (động tác đánh bóng trục khuỷu, chọn tay, tốc độ, thời gian giữ).

**Hình ảnh:** ảnh chụp khung **Robot controls** (pill **Enabled**) và hộp thoại *SAFETY WARNING*.

**Demo trực tiếp**

1. Chỉ vào **FSM MODE** đang hiển thị Locomotion.
2. Bấm **Forward** một lần → robot bước tới khoảng 1 giây → bấm **Stop**.
3. *(Tùy chọn)* Mở **Crankshaft polishing** để khách xem các tham số — giới thiệu đây là ứng dụng công nghiệp mẫu.

**Lời thoại:** "Nút chỉ mở khi robot đúng chế độ. Giao diện không cho phép người vận hành bấm sai thứ tự."

---

### Slide 10 — Teleoperation: điều khiển robot bằng kính thực tế ảo

**Trên slide**

- Đeo **Meta Quest 3** → nhìn qua camera đầu robot (D415) và camera trên kẹp gắp, đặt cạnh nhau.
- **WALK**: cần trái để đi, cần phải để xoay.
- Nhấn **X** → **MANIPULATION**: robot đứng yên, hai tay robot bám theo tay người vận hành.
- Bóp cò → đóng kẹp gắp cùng bên.
- Khởi động 1 nút: kiểm tra kẹp gắp → bật camera → mở phiên XR → hiện địa chỉ cho kính Quest.

**Hình ảnh:** ảnh/video ghép đôi: người đeo Quest 3 giơ tay — robot giơ tay theo. Ảnh chụp thẻ **QUEST 3 ACCESS**.

**Demo trực tiếp** *(nếu đủ không gian và người vận hành đã luyện tập)*

1. Robot ở chế độ Locomotion 811 → **Launch teleoperation**.
2. Mở địa chỉ hiển thị trên kính Quest → **Enter VR**.
3. **Start robot tracking** → đi vài bước → nhấn X → cử động tay, gắp một vật nhẹ.
4. **Stop teleoperation**: tay robot về vị trí nghỉ, camera tắt.

**Lời thoại:** "Đây là nền tảng cho 'dạy bằng cách làm mẫu' — người vận hành làm, robot học, áp dụng cho gắp đặt hay đánh bóng."

---

### Slide 11 — Teleoperation · Điều khiển tay và kẹp gắp thủ công

**Trên slide**

- Thanh trượt cho từng khớp: vai (3 trục), khuỷu, cổ tay — cả hai tay.
- Hiển thị **góc thực tế** và **góc mục tiêu** của mỗi khớp.
- Chỉnh tốc độ tay, nút **Home** về tư thế chuẩn, **Stop / Release control**.
- Kẹp gắp servo ST3215 (trái ID 4, phải ID 6): chỉnh % mở, đọc tải, nhiệt độ.
- **Gripper camera**: xem trực tiếp từ camera trên kẹp, xoay 90°.

**Hình ảnh:** ảnh chụp khung **Arm control** và camera kẹp gắp.

**Demo trực tiếp**

1. Kéo thanh trượt **Elbow** của một tay → robot co tay chậm.
2. Kẹp gắp: **Open** → đặt vật nhẹ → **Close** (kẹp tự dừng khi chạm tải giới hạn).
3. **Home both arms** → **Stop / Release control**.

---

### Slide 12 — Robot Navigation: robot tự di chuyển và tự dừng

**Trên slide**

| Chế độ                            | Cách hoạt động                                                              | Hành vi an toàn                                                              |
| ------------------------------------ | ------------------------------------------------------------------------------- | ------------------------------------------------------------------------------ |
| **01 · Obstacle avoidance**   | Đo độ sâu trong hành lang phía trước; đường bị chặn thì rẽ phải | Cần vùng độ sâu đáng tin cậy, không phản ứng với điểm nhiễu lẻ |
| **02 · Marker following**     | Bám theo mã ArUco (ID 0) ở khoảng cách chọn trước, ví dụ 0,6 m        | Mất mã là dừng ngay                                                        |
| **03 · Hand gesture control** | Cử chỉ bàn tay trước camera quyết định hướng đi                      | Nhận diện không chắc chắn là dừng                                       |

- Mỗi lúc **chỉ một chế độ** được chạy.
- Bản đồ độ sâu dạng heatmap cho thấy robot "nhìn" khoảng cách thế nào.

**Hình ảnh:** ảnh chụp 3 thẻ chế độ; ảnh ghép camera D415 + **Metric depth heatmap**.

**Demo trực tiếp**

1. **Show depth monitor** → khách thấy heatmap, dòng chữ "x.xx m clearance".
2. **Obstacle avoidance**: đặt một thùng carton trên đường → robot rẽ phải.
3. **Marker following**: một tình nguyện viên cầm tờ mã ArUco đi chậm → robot đi theo; giấu mã → robot dừng.

**Lời thoại:** "Hãy nhìn bản đồ độ sâu: màu sắc là cách robot ước lượng khoảng cách tới vật."

---

### Slide 13 — Điểm nhấn: lái robot bằng một cái vẫy tay

**Trên slide**

| ✋ Mở lòng bàn tay | 👇 Ngón trỏ hoặc ngón cái chỉ xuống | ☝️ Ngón trỏ chỉ lên | ✊ Nắm tay hoặc 👍 |
| --------------------- | ------------------------------------------ | ------------------------- | -------------------- |
| Đi tới              | Đi lùi                                   | Rẽ phải                 | Dừng                |

- Tốc độ mặc định nhẹ nhàng **0,4 m/s**.
- Hạ tay xuống: robot giữ hướng cuối cùng; camera mất tay hoặc đọc sai → robot dừng.
- Nhận diện cử chỉ bằng MediaPipe trên luồng RGB của camera RealSense, tối đa 30 lần/giây.

**Hình ảnh:** 4 biểu tượng cử chỉ thật lớn; ảnh xem trước có khung xương bàn tay (luồng `/hand_gesture/image`).

**Demo trực tiếp**

1. Robot ở Locomotion 811, camera ở profile **Hand Control · RGB only · 30 FPS**.
2. Bấm **Hand Control Enable**.
3. Mở lòng bàn tay → robot đi tới; nắm tay → dừng; chỉ ngón trỏ lên → rẽ phải.
4. **Mời khách thử** (người vận hành an toàn đứng cạnh, cầm remote).
5. **Stop gesture control**.

**Lời thoại:** "Không cần tay cầm, không cần ứng dụng — chỉ cần bàn tay."

---

### Slide 14 — System Services: phòng máy của robot

**Trên slide**

- Bật camera RealSense bằng một nút, chọn profile:
  - **RGB + Depth · 15 FPS** — thị giác và cả 3 chế độ di chuyển.
  - **RGB + Depth · 30 FPS (USB 3)**.
  - **Hand Control · RGB only · 30 FPS**.
- Danh sách dịch vụ đang chạy trên robot, bật/tắt không cần terminal; dịch vụ được robot bảo vệ thì không thể tắt.

**Hình ảnh:** ảnh chụp trang System Services (khung **RealSense · ROS2** với trạng thái **RGB live** và danh sách **Robot services** ON/OFF).

**Demo:** chỉ cho xem, không thao tác.

---

### Slide 15 — Development: bộ điều khiển riêng của Daikai

**Trên slide**

```text
Firmware (Zero Torque)  →  R1 Control: Passive → Stand → Locomotion  →  Động tác mới  →  Trả lại firmware
```

- **R1 Control**: bộ điều khiển C++ thời gian thực do Daikai phát triển, chạy chính sách học máy (ONNX).
- Động tác mới: **đứng một chân**, **ngồi xuống ghế và đứng dậy** (ghế cao 30 cm), **đi khom (Crouch Walk)**.
- Chuyển giao an toàn: robot phải được đỡ bằng giá treo, firmware ở Zero Torque; trả quyền chỉ khi robot ở Passive và kênh lệnh đã im lặng.
- Trạng thái không rõ → mọi nút bị khóa.

**Hình ảnh:** video ngắn robot đứng một chân / ngồi ghế (quay trước); ảnh chụp trang Development.

**Demo:** chỉ trình chiếu video, **không** thao tác chuyển giao trước khách.

**Lời thoại:** "Không chỉ dùng phần mềm của hãng — Daikai tự huấn luyện và triển khai kỹ năng mới cho robot, với quy trình chuyển giao có kiểm chứng."

---

## Phần 3 — Triển khai thực tế và độ tin cậy (khoảng 5 phút)

### Slide 16 — Triển khai thực tế trên robot

**Trên slide**

- **Phần cứng**: Unitree R1 · NVIDIA Jetson Orin Nano (JetPack 5.1.1, CUDA 11.4) · Intel RealSense D415 · camera stereo của robot · kẹp gắp servo ST3215 + camera kẹp · Meta Quest 3.
- **Khởi động cùng máy**: backend chạy như dịch vụ `systemd`, tự khởi động lại khi lỗi, phục vụ luôn giao diện web.
- **AI trên GPU**: YOLO-World nhận diện vật thể theo từ khóa tự nhập, đo khoảng cách bằng stereo/độ sâu.
- **Camera tách biệt**: ROS2 chạy trong tiến trình riêng, tự dừng khi Hub dừng.

**Hình ảnh:** ảnh thật robot với Jetson, camera D415 và kẹp gắp được chú thích bằng mũi tên.

---

### Slide 17 — Câu chuyện độ tin cậy: từ 7 xuống 0 lỗi timeout

**Trên slide**

- **Vấn đề**: sau một thời gian chạy, lệnh di chuyển chậm dần, xuất hiện lỗi `3104` (hết thời gian chờ phản hồi).
- **Nguyên nhân**: dữ liệu trạng thái robot đến gần **1.000 lần/giây**; xử lý từng gói bằng Python làm nghẽn kênh nhận phản hồi.
- **Giải pháp**: chỉ giữ mẫu mới nhất và đọc 20 lần/giây; tách riêng kênh đọc và kênh ghi lệnh; truy vấn trạng thái không chặn lệnh di chuyển.
- **Kết quả**: lỗi timeout **7 → 0** trong 105 lần kiểm tra đọc trên Jetson.

**Hình ảnh:** con số lớn **7 → 0**, biểu đồ cột trước/sau.

**Lời thoại:** "Chúng tôi đo đạc, tìm ra nguyên nhân và giữ lại bộ kiểm thử để lỗi không quay lại."

> Ghi chú cho người thuyết trình: đây là kết quả kiểm tra đọc, không phải đo độ trễ di chuyển vật lý. Nếu khách hỏi sâu, nói rõ điều này.

---

### Slide 18 — An toàn được thiết kế sẵn

**Trên slide**

- Chỉ mở nút khi robot ở **đúng chế độ FSM** (ví dụ động tác tay cần Locomotion 811).
- **Mỗi lúc một chế độ di chuyển**; chế độ khác bị khóa.
- **Tự dừng** khi mất mã, mất bàn tay, mất kết nối trình duyệt (quá 2 giây không có tín hiệu), kết quả camera cũ hơn 0,4 giây.
- Lệnh di chuyển ngắn (1 giây); tay máy tự nhả sau 6 giây nếu trang đóng.
- **Hộp thoại xác nhận** trước mọi bước chuyển chế độ nguy hiểm.
- Không tự gửi lại lệnh di chuyển khi kết quả không rõ.
- Luôn có người vận hành cầm **remote dừng khẩn cấp**.

**Hình ảnh:** biểu tượng khiên; ảnh chụp một hộp thoại *SAFETY WARNING*.

---

### Slide 19 — Những con số

**Trên slide**

| Con số               | Ý nghĩa                                                   |
| --------------------- | ----------------------------------------------------------- |
| **6**           | trang giao diện                                            |
| **19**          | thành phần giao diện (panel)                             |
| **59**          | API REST và WebSocket (6 kênh WebSocket thời gian thực) |
| **~7,8k**       | dòng mã Python backend                                    |
| **~4,3k**       | dòng mã giao diện React/CSS                              |
| **26 / 184**    | file kiểm thử / ca kiểm thử tự động                  |
| **3**           | chế độ di chuyển tự động                             |
| **~3,5 tháng** | phát triển (29/08 → 10/12/2026)                          |

**Hình ảnh:** dạng thẻ số lớn, nền tối, số màu cyan.

---

### Slide 20 — Công nghệ sử dụng

**Trên slide** (dạng lưới logo)

| Lớp            | Công nghệ                                                                          |
| --------------- | ------------------------------------------------------------------------------------ |
| Giao diện      | React, Vite, Three.js (mô hình 3D), WebSocket                                      |
| Máy chủ       | Python, FastAPI, Uvicorn                                                             |
| Robot           | Unitree SDK2, Cyclone DDS, ROS2                                                      |
| Thị giác / AI | OpenCV (YuNet, SFace, ArUco, StereoSGBM), MediaPipe, YOLO-World + CLIP, PyTorch CUDA |
| Điều khiển   | C++17, ONNX Runtime                                                                  |
| Thực tế ảo   | Meta Quest 3, WebXR (Vuer)                                                           |
| Triển khai     | NVIDIA Jetson Orin Nano, systemd, Linux                                              |

---

### Slide 21 — Hướng phát triển tiếp theo

**Trên slide**

- **Di chuyển thông minh hơn**: kết hợp tránh vật cản với đi theo mã hoặc điều khiển cử chỉ.
- **Thêm kỹ năng cho R1 Control**: động tác và chính sách học máy mới.
- **Học từ trình diễn**: dùng teleoperation để dạy các tác vụ gắp đặt, đánh bóng.
- **Kiểm chứng vận hành dài hạn**: đo độ trễ và độ ổn định liên tục nhiều giờ trên Jetson.

> Điều chỉnh mục này theo lộ trình thực tế của công ty trước buổi trình bày.

---

### Slide 22 — Cảm ơn

**Trên slide**

- **Một bảng điều khiển. Nhiều khả năng. An toàn sẵn có.**
- Cảm ơn quý khách — mời đặt câu hỏi và trải nghiệm trực tiếp.
- Thông tin liên hệ / QR code của công ty.

**Hình ảnh:** ảnh robot vẫy tay chào.

**Demo kết thúc:** robot nói lời tạm biệt bằng **Text to Speech** và vẫy tay (**Wave**).

---

## Phụ lục A — Checklist ngày demo

### Một ngày trước

- [ ] Sạc đầy pin robot.
- [ ] Bật Hub, kiểm tra cả 6 trang mở được, đèn **API online**.
- [ ] Chạy thử từng bài demo theo đúng thứ tự trong slide.
- [ ] In mã ArUco `DICT_4X4_50`, ID `0`, đủ to (gợi ý ≥ 15 cm).
- [ ] Chuẩn bị thùng carton làm vật cản, một vật nhẹ để kẹp gắp.
- [ ] Sạc kính Quest 3, kiểm tra kính truy cập được địa chỉ Hub và đã chấp nhận chứng chỉ.
- [ ] Quay sẵn video dự phòng cho từng demo (đặc biệt Development, Teleoperation, Hand Control).
- [ ] Chụp các ảnh màn hình liệt kê ở Phụ lục B.

### Trước khi khách đến

- [ ] Khu vực demo phẳng, trống; đánh dấu vùng khách đứng cách xa đường robot di chuyển.
- [ ] Người vận hành an toàn cầm **remote dừng khẩn cấp**, không làm việc khác.
- [ ] Bật camera: **System Services → RealSense · ROS2 → Start ROS2 camera**, chờ **RGB live**.
- [ ] Đưa robot vào Locomotion (FSM 811) theo quy trình trong **Robot controls**.
- [ ] Mở sẵn Hub trên màn hình lớn; tab đầu tiên là **Robot Monitor**.

### Thứ tự profile camera

1. **RGB + Depth · 15 FPS** cho Vision, Obstacle avoidance, Marker following.
2. Dừng các chế độ đang dùng camera → dừng camera → chuyển sang **Hand Control · RGB only · 30 FPS** cho demo cử chỉ.

### Nguyên tắc an toàn khi demo

- Không cho khách đứng trên đường đi của robot.
- Chỉ mời khách thử Hand Control khi người vận hành an toàn đứng cạnh.
- Không thực hiện chuyển giao **Development** trước khách — chỉ chiếu video.
- Khi có thông báo lỗi `3104` hoặc kết quả lệnh không rõ: **không bấm lại liên tục**; kiểm tra trạng thái robot trước.
- Độ sâu camera là ước lượng, **không phải cảm biến an toàn**. Hand Control không tự tránh vật cản.

### Nếu có sự cố

| Tình huống                              | Xử lý                                                                                     |
| ----------------------------------------- | ------------------------------------------------------------------------------------------- |
| Robot không phản hồi lệnh             | Bấm **Stop**, dùng remote dừng khẩn cấp nếu cần, chuyển sang video dự phòng |
| Camera không lên hình                  | Kiểm tra **RGB live** ở System Services, khởi động lại camera                   |
| Banner "Cannot reach the FastAPI backend" | Kiểm tra mạng; trên Jetson: `sudo systemctl restart daikai-robot-hub`                  |
| Nhận diện khuôn mặt sai               | Giải thích ánh sáng ảnh hưởng; đăng ký thêm ảnh                                 |

---

## Phụ lục B — Danh sách ảnh và video cần chuẩn bị

| #  | Nội dung                                        | Dùng cho slide |
| -- | ------------------------------------------------ | --------------- |
| 1  | Robot R1 đứng cạnh màn hình Hub             | 1, 22           |
| 2  | Terminal nhiều script cũ                       | 2               |
| 3  | Thanh điều hướng 6 trang                     | 4               |
| 4  | Trang Robot Monitor đầy đủ, đang LIVE       | 6               |
| 5  | Khung Vision có khuôn mặt + tên              | 7               |
| 6  | Lưới Robot actions; robot đang bắt tay       | 8               |
| 7  | Robot controls + hộp thoại cảnh báo          | 9, 18           |
| 8  | Người đeo Quest 3 và robot làm theo (video) | 10              |
| 9  | Arm control + camera kẹp gắp                   | 11              |
| 10 | 3 thẻ chế độ Navigation + heatmap độ sâu  | 12              |
| 11 | Ảnh xem trước cử chỉ bàn tay               | 13              |
| 12 | Trang System Services                            | 14              |
| 13 | Video đứng một chân, ngồi ghế, đi khom    | 15              |
| 14 | Ảnh phần cứng có chú thích                 | 16              |

Mẹo: chụp màn hình khi robot **đang kết nối** để mọi nhãn hiện **LIVE**. Ảnh chụp khi không có robot sẽ hiện **OFFLINE / No signal**.

---

## Phụ lục C — Câu hỏi khách thường hỏi

**Có cần internet không?**
Không. Giao diện, AI thị giác, nhận diện khuôn mặt và điều khiển đều chạy trên máy tính gắn theo robot, trong mạng nội bộ.

**Dữ liệu khuôn mặt lưu ở đâu?**
Trên máy của robot, dưới dạng vector đặc trưng (embedding) trong file cục bộ. Không gửi lên cloud.

**Có dùng được với robot khác không?**
Hiện tối ưu cho Unitree R1. Kiến trúc tách lớp (giao diện, API, kết nối robot), nên có thể mở rộng sang robot khác dùng Unitree SDK2/DDS.

**Robot tự tránh vật cản có an toàn tuyệt đối không?**
Không. Camera độ sâu là ước lượng nhận thức, không phải cảm biến an toàn được chứng nhận. Vì vậy luôn có người vận hành và remote dừng khẩn cấp.

**Robot nhận diện được những vật gì?**
YOLO-World cho phép nhập tên vật bằng tiếng Anh (person, chair, bottle, door...) mà không cần huấn luyện lại.

**Bao lâu thì đăng ký được một người?**
Vài giây: chọn ảnh, nhập tên, lưu — người đó được nhận diện ngay trong luồng camera.

**Ứng dụng công nghiệp?**
Ví dụ đã có: động tác đánh bóng trục khuỷu (Crankshaft polishing) với tay trái/phải/cả hai, chỉnh tốc độ và thời gian giữ. Teleoperation là nền tảng để dạy thêm các tác vụ gắp đặt.

**Mất bao lâu để phát triển?**
Khoảng 3,5 tháng cho phiên bản v2 (từ cuối tháng 8 đến tháng 12/2026).

---

## Phụ lục D — Những điều KHÔNG nên khẳng định

Để giữ uy tín, tránh nói các điều sau vì chưa được kiểm chứng:

- "Robot tránh vật cản an toàn tuyệt đối" — độ sâu chỉ là ước lượng.
- "Forward command time là quãng đường robot đi" — đó là **số giây** ra lệnh tiến, không phải bước chân hay mét.
- "Đã chạy ổn định liên tục nhiều giờ" — việc kiểm chứng dài hạn vẫn là hướng phát triển tiếp theo.
- "Đã đo độ trễ di chuyển" — kết quả 7 → 0 là kiểm tra **đọc**, không phải đo độ trễ chuyển động.
- "Robot trò chuyện bằng giọng nói AI" — khung Voice chat đang **tắt mặc định** trên giao diện; chỉ nhắc đến nếu đã bật và chạy thử máy chủ Voice AI trước buổi demo.
- "Robot nói được mọi ngôn ngữ" — Text to Speech dùng giọng tích hợp; khả năng ngôn ngữ phụ thuộc firmware. Thử câu tiếng Việt trước buổi demo.
