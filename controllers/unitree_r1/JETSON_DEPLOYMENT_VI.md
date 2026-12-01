# Triển khai controller R1 trên Jetson Nano / Orin Nano

Hướng dẫn dành cho thư mục `Deploy_Real_Robot` hiện tại, kiểm tra ngày 12/11/2026. Thực hiện các bước cài đặt/build trên Jetson; chỉ bước copy chạy trên PC. Chưa thử trực tiếp trên Jetson của robot, vì vậy các bước kiểm tra bên dưới là điều kiện trước khi vận hành.

## 1. Xác định đúng máy trước khi cài

Trên Jetson chạy:

```bash
tr -d '\0' </proc/device-tree/model
uname -m
cat /etc/os-release
cat /etc/nv_tegra_release
getconf GNU_LIBC_VERSION
g++ --version
cmake --version
free -h
df -h ~
ip -br addr
```

- Kiến trúc cần là `aarch64`.
- **Jetson Nano đời cũ** thường dùng JetPack 4 / Ubuntu 18.04. Không nhầm với **Jetson Orin Nano**, có nền tảng JetPack mới hơn. Không flash hoặc nâng cấp OS máy trên robot chỉ để làm theo hướng dẫn này.
- SDK2 upstream công bố môi trường prebuilt Ubuntu 20.04, GCC 9.4 và ARM64. Do đó Ubuntu 18.04 cần kiểm tra ABI riêng; build thành công chưa chứng minh điều khiển tương thích.
- Binary `build/r1_ctrl` đang có trong bản copy là x86_64 và cache CMake còn đường dẫn PC. Không dùng lại trên Jetson.
- Controller hiện dùng ONNX Runtime CPU; không có cấu hình CUDA/TensorRT trong mã nạp policy. Không cần cài PyTorch, MuJoCo hoặc CUDA mới để chạy controller này.

Giữ lại kết quả các lệnh trên để chẩn đoán. Nếu đã có SDK/dependencies do Unitree cài, kiểm tra và ưu tiên bộ tương thích firmware đó; không ghi đè bằng SDK mới một cách mặc định.

## 2. Copy từ PC sang Jetson

Thay `JETSON_USER` và `JETSON_IP` bằng tài khoản/IP SSH thực tế. Chạy trên PC:

```bash
rsync -av --progress --exclude 'build/' \
  '/home/daikai/Robot Unitree/Deploy_Real_Robot/' \
  JETSON_USER@JETSON_IP:~/Deploy_Real_Robot/
ssh JETSON_USER@JETSON_IP
```

Lệnh không dùng `--delete`. Nếu Jetson đã có policy/config được chỉnh riêng, sao lưu thư mục đích trước khi copy vì các file trùng tên có thể bị cập nhật.

Sau khi SSH vào Jetson:

```bash
cd ~/Deploy_Real_Robot
ls deploy/robots/r1/config
file deploy/thirdparty/onnxruntime-linux-aarch64-1.22.0/lib/libonnxruntime.so.1.22.0
```

Kết quả `file` phải là thư viện ELF ARM aarch64.

## 3. Cài công cụ và dependencies

### Ubuntu 20.04 / 22.04 hoặc mới hơn

```bash
sudo apt update
sudo apt install -y build-essential cmake git rsync pkg-config binutils \
  libboost-program-options-dev libyaml-cpp-dev libeigen3-dev \
  zlib1g-dev libfmt-dev libspdlog-dev python3
```

Dùng GCC 9 trở lên để tránh vấn đề `std::filesystem`. Kiểm tra `g++ --version` và `cmake --version`; dự án cần CMake >= 3.12. SDK upstream hiện dùng một số tính năng CMake mới hơn nên nên dùng >= 3.16.

### Nano đời cũ / Ubuntu 18.04

Không coi `apt install` mặc định là đủ: compiler/CMake và spdlog/fmt trong kho cũ có thể không phù hợp. Có thể thử công cụ GCC 9 từ PPA Ubuntu Toolchain, nếu chính sách máy cho phép thêm nguồn package bên ngoài:

```bash
sudo apt update
sudo apt install -y software-properties-common build-essential git rsync \
  wget pkg-config binutils python3 libboost-program-options-dev \
  libyaml-cpp-dev libeigen3-dev zlib1g-dev
sudo add-apt-repository ppa:ubuntu-toolchain-r/test
sudo apt update
sudo apt install -y gcc-9 g++-9
export CC=gcc-9
export CXX=g++-9
```

Nếu PPA không còn cung cấp package ARM64 cho Bionic, dừng ở bước chuẩn bị toolchain; cần toolchain do nhà cung cấp cung cấp hoặc môi trường build phù hợp. Không thay glibc hệ thống hay trộn package Ubuntu khác phiên bản.

CMake ARM64 riêng trong home, không thay CMake hệ thống:

```bash
mkdir -p ~/tools
cd ~/tools
wget https://github.com/Kitware/CMake/releases/download/v3.27.9/cmake-3.27.9-linux-aarch64.tar.gz
tar -xzf cmake-3.27.9-linux-aarch64.tar.gz
export PATH="$HOME/tools/cmake-3.27.9-linux-aarch64/bin:$PATH"
cmake --version
```

CMake yêu cầu spdlog >= 1.11 và lấy include/link flags từ target `spdlog::spdlog`; bản spdlog cũ hơn sẽ bị báo ngay khi configure. Để tránh header spdlog/fmt lệch phiên bản, cài fmt 9.1.0 và spdlog 1.11.0 từ source nếu package hệ thống không đạt yêu cầu. Hai phiên bản được ghim để dễ tái lập:

```bash
mkdir -p ~/src
cd ~/src
git clone --branch 9.1.0 --depth 1 https://github.com/fmtlib/fmt.git fmt-9.1.0
cmake -S fmt-9.1.0 -B fmt-9.1.0/build \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON -DFMT_TEST=OFF
cmake --build fmt-9.1.0/build -j2
sudo cmake --install fmt-9.1.0/build

git clone --branch v1.11.0 --depth 1 https://github.com/gabime/spdlog.git spdlog-1.11.0
cmake -S spdlog-1.11.0 -B spdlog-1.11.0/build \
  -DCMAKE_BUILD_TYPE=Release -DSPDLOG_FMT_EXTERNAL=ON \
  -DSPDLOG_BUILD_SHARED=ON -DSPDLOG_BUILD_TESTS=OFF
cmake --build spdlog-1.11.0/build -j2
sudo cmake --install spdlog-1.11.0/build
sudo ldconfig
```

Các lệnh cài source dùng `/usr/local`; kiểm tra bản có sẵn trước để tránh trộn nhiều phiên bản. Với Nano ít RAM, đổi `-j2` thành `-j1` nếu compiler bị `Killed`. Giữ cùng shell để các biến `CC`, `CXX`, `PATH` còn hiệu lực.

## 4. SDK2 và DDS

Kiểm tra bộ đã có:

```bash
ls /usr/local/include/unitree
ls /usr/local/include/ddscxx
ls /usr/local/lib/libunitree_sdk2*
ldconfig -p | grep -E 'libddsc|libddscxx'
```

Nếu SDK do Unitree cung cấp nằm ở nơi khác, dùng đường dẫn đó và chỉnh CMake tương ứng; các lệnh trên chỉ kiểm tra vị trí `/usr/local` mà dự án hiện kỳ vọng.

Nếu chưa có SDK, lấy bản SDK2 hỗ trợ đúng R1/firmware. Ví dụ cài upstream dưới đây dùng nhánh hiện tại; đối với triển khai lặp lại, checkout commit đã xác nhận với robot và lưu hash:

```bash
mkdir -p ~/src
cd ~/src
git clone https://github.com/unitreerobotics/unitree_sdk2.git
cd unitree_sdk2
git rev-parse HEAD
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=/usr/local -DCMAKE_INSTALL_LIBDIR=lib \
  -DBUILD_EXAMPLES=OFF
cmake --build build -j2
sudo cmake --install build
sudo ldconfig
```

SDK2 chứa thư viện SDK prebuilt và thư viện DDS theo kiến trúc; lệnh này không tự biên dịch lại mọi binary upstream cho Ubuntu cũ. Kiểm tra:

```bash
ldd /usr/local/lib/libddsc.so
ldd /usr/local/lib/libddscxx.so
```

Không được có `not found` hoặc lỗi phiên bản `GLIBC`/`GLIBCXX`. Không cài thêm một bản CycloneDDS ngẫu nhiên để chữa lỗi, vì header và thư viện phải cùng bộ SDK.

## 5. Kiểm tra ONNX Runtime ARM64 trước khi build controller

```bash
cd ~/Deploy_Real_Robot
export ORT_LIB="$PWD/deploy/thirdparty/onnxruntime-linux-aarch64-1.22.0/lib"
ldd "$ORT_LIB/libonnxruntime.so.1.22.0"
python3 - <<'PY'
import ctypes, os
ctypes.CDLL(os.path.join(os.environ['ORT_LIB'], 'libonnxruntime.so.1.22.0'))
print('OK: nap duoc ONNX Runtime ARM64')
PY
```

Kiểm tra trên PC bằng `readelf` cho thấy binary ARM64 đi kèm tham chiếu tối đa `GLIBC_2.27` và `GLIBCXX_3.4.22`. Đây chỉ là kiểm tra phiên bản symbol, chưa phải xác nhận chạy trên Nano. `ldd` và `ctypes` trên chính Jetson mới kiểm tra được loader/phụ thuộc thực tế; nạp thư viện thành công cũng chưa chứng minh chạy được model hay đủ tốc độ.

Nếu không nạp được, lưu lỗi đầy đủ; dùng bản ONNX Runtime C++ tương thích hệ điều hành hoặc build từ source theo tài liệu upstream. Headers và `.so` phải cùng phiên bản, và CMake hiện ghi cứng tên `libonnxruntime.so.1.22.0`, nên đổi runtime cần sửa cả đường dẫn CMake. `pip install onnxruntime` không tự sửa bộ thư viện C++ của dự án.

## 6. Build controller trên Jetson

Giữ thư mục output tên `build`: mã tìm `config` dựa trên vị trí executable.

```bash
cd ~/Deploy_Real_Robot/deploy/robots/r1
```

Nếu đã copy cả cache build từ PC, đổi tên để giữ lại:

```bash
mv build "build.pc-backup-$(date +%Y%m%d-%H%M%S)"
```

Chỉ chạy lệnh `mv` nếu thư mục `build` đang tồn tại. Sau đó:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
file build/r1_ctrl
ldd build/r1_ctrl
./build/r1_ctrl --help
```

`file` phải hiển thị ARM aarch64. `ldd` không được có lỗi. `--help` thoát trước khi khởi tạo DDS/controller, nhưng **không** kiểm tra policy inference hoặc kết nối robot.

Nếu linker không tìm thấy SDK ở `/usr/local/lib`, configure lại:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXE_LINKER_FLAGS='-L/usr/local/lib -Wl,-rpath,/usr/local/lib'
cmake --build build -j2
```

Nếu lỗi compile trỏ tới `spdlog.h` với `format_string_t` chưa khai báo, thường compiler đang ghép header spdlog không đồng bộ (ví dụ `spdlog.h` mới nhưng `common.h` cũ), hoặc spdlog < 1.11. Kiểm tra version và vị trí header đang được dùng:

```bash
grep -E 'SPDLOG_VER_(MAJOR|MINOR|PATCH)' /usr/local/include/spdlog/version.h
printf '#include <spdlog/spdlog.h>\nint main() { spdlog::info("{}", "ok"); }\n' \
  | g++ -std=c++17 -I/usr/local/include -x c++ -fsyntax-only -
```

Nếu phép thử này lỗi, cài lại cặp fmt/spdlog trong cùng prefix theo bước 3; tránh để header chép thủ công hoặc bản cũ còn sót trong `/usr/local/include/spdlog`. Sau đó đổi tên build cũ như trên và configure lại để CMake tìm `spdlog::spdlog` mới. Không sửa `spdlog.h` thủ công.

Nếu compiler quá cũ, chọn GCC 9 khi tạo build mới bằng `-DCMAKE_C_COMPILER=gcc-9 -DCMAKE_CXX_COMPILER=g++-9`. Đổi compiler sau khi đã configure cần tạo lại cache build.

## 7. Xác nhận policy/config trước khi bật điều khiển

Bản cấu hình hiện có trong `config/config.yaml` bật:

| State | Chức năng |
|---|---|
| Passive | Damping khớp |
| FixStand | Nội suy đến tư thế đứng đặt sẵn |
| Velocity | Policy vận tốc `config/policy/velocity/v0` |
| Mimic_OneLeg | Policy/motion một chân mẫu |

Các file cần có:

```bash
ls config/policy/velocity/v0/exported/policy.onnx
ls config/policy/velocity/v0/params/deploy.yaml
ls config/policy/mimic/one_leg/exported/policy.onnx
ls config/policy/mimic/one_leg/params/deploy.yaml
ls config/policy/mimic/one_leg/params/one_leg_left.npz
```

Get-up chưa được tích hợp. Sit-chair và crouch-walk có model/motion trong bản copy nhưng thiếu `deploy.yaml` và chưa bật trong FSM; xem `ADDING_ACTIONS.md`. Không chọn model chỉ dựa vào tên file: joint map, observation, action scale, gains và trạng thái bắt đầu phải đúng R1 thực tế.

Policy velocity đặt `step_dt: 0.02`, tương ứng 50 Hz. Cần đo thời gian inference cộng xử lý trên Jetson bằng harness offline hoặc sim2sim trước khi dùng thật; `--help` và CPU usage thấp không chứng minh đáp ứng chu kỳ 20 ms. Controller hiện không có tùy chọn CLI benchmark offline. Không dùng robot thật làm phép thử hiệu năng đầu tiên.

## 8. Kết nối mạng robot

SSH vào Jetson không đồng nghĩa Jetson đã kết nối DDS tới bộ điều khiển khớp. Tìm interface nối nội bộ robot:

```bash
ip -br link
ip -br addr
ip route
```

Dùng tên thực tế, ví dụ `eth0`; không lấy `enp4s0` của PC. Giữ cấu hình mạng nội bộ Unitree đang hoạt động. Nếu phải đặt IP, lấy địa chỉ/subnet từ tài liệu robot hoặc cấu hình đang có, tránh trùng IP. Không có IP R1 nào được giả định trong hướng dẫn này.

Kiểm tra robot theo IP đã xác nhận:

```bash
ping -c 3 ROBOT_IP
```

Ping thành công chỉ kiểm tra IP, không đảm bảo DDS multicast hoạt động; ping thất bại cũng có thể do ICMP bị chặn. Nếu DDS không kết nối, kiểm tra interface, VLAN/subnet, firewall UDP/multicast và biến cấu hình DDS:

```bash
printenv CYCLONEDDS_URI
sudo ufw status
```

Không tắt toàn bộ firewall mặc định. Nếu có cấu hình DDS cũ ép interface khác, điều chỉnh đúng môi trường robot. Chương trình hiện khởi tạo DDS domain **0**; hai đầu phải tương thích domain/topic/message.

## 9. Chạy lần đầu trên robot

Trước bước này: policy đã được kiểm tra trong mô phỏng, xác nhận đúng R1/firmware, robot được treo đỡ phù hợp với thử nghiệm và có người trực nút dừng khẩn cấp. Passive có thể làm robot mất tư thế, không tương đương giữ đứng hoặc emergency stop.

Dừng tiến trình điều khiển cũ theo quy trình Unitree dành cho robot này. Kiểm tra một phần bằng:

```bash
pgrep -af 'r1_ctrl|lowlevel|low_level'
```

Danh sách này không phát hiện hết mọi publisher, nhất là publisher trên máy khác. Mã có kiểm tra kênh `LowCmd` lúc khởi động nhưng không thay thế việc xác nhận độc quyền điều khiển. Không dùng `killall` hàng loạt hoặc tự đoán service cần tắt. Thực hiện chế độ debug/low-level nếu firmware yêu cầu, theo quy trình R1 tương ứng.

Chạy từ thư mục controller, thay `eth0` nếu cần:

```bash
cd ~/Deploy_Real_Robot/deploy/robots/r1
./build/r1_ctrl --network eth0 --log
```

Log nằm ở `deploy/robots/r1/log/log.txt`. Chờ `Connected to robot.`; nếu báo `Unmatched robot type`, dừng và xác minh bản phần cứng/SDK, không bỏ qua check trong source.

| Phím remote | Chuyển trạng thái hiện được cấu hình |
|---|---|
| LT + Up | Passive → FixStand |
| RT + A | FixStand → Velocity; OneLeg → Velocity |
| RB + A | Velocity → Mimic_OneLeg |
| LT + B | FixStand / Velocity / OneLeg → Passive |
| LT + Up | Velocity → FixStand; cấu hình ghi rõ chỉ dùng khi dây treo căng, chân chạm sàn |

Chỉ chuyển sang từng bước sau khi trạng thái trước ổn định. Không kích hoạt one-leg như bước kiểm tra ban đầu. Giữ SSH/terminal để quan sát; chưa thiết lập tự chạy khi boot.

Dừng theo quy trình an toàn của robot, bảo đảm có đỡ trước khi về Passive. `Ctrl+C` chỉ kết thúc tiến trình; mã `main.cpp` hiện không có trình tự shutdown an toàn riêng, nên không coi `Ctrl+C` hoặc ngắt SSH là emergency stop hay cơ chế giữ đứng.

## 10. Lỗi thường gặp

| Hiện tượng | Kiểm tra / xử lý |
|---|---|
| `Exec format error` | Đang dùng binary x86_64; build lại trên ARM64. |
| CMake nhắc đường dẫn PC | Đổi tên build cũ rồi configure lại. |
| `filesystem` không tồn tại / undefined reference | Dùng GCC 9+; kiểm tra compiler thật trong cache. |
| Thiếu header `spdlog/...` hoặc lỗi API logger | Cài spdlog phù hợp; nhánh Nano ở trên dùng 1.11.0 với fmt 9.1.0. |
| Thiếu `dds/...`, `unitree/...` | SDK/header chưa cài đúng prefix; kiểm tra `/usr/local/include` và include DDS. |
| `cannot find -lunitree_sdk2` / `-lddsc` | SDK ARM64 chưa cài hoặc thiếu library search path; xem bước 4 và 6. |
| `libonnxruntime.so.1: cannot open` | Kiểm tra symlink `.so.1`, `ldd`; có thể dùng `LD_LIBRARY_PATH` tạm như bên dưới. |
| `GLIBC_* not found` / `GLIBCXX_* not found` | ABI không tương thích; chọn bộ binary/toolchain phù hợp, không chép glibc mới đè hệ thống. |
| Compiler bị `Killed` | Thiếu RAM; build `-j1`, dừng tác vụ nặng. |
| `Waiting for connection to robot...` mãi | Sai interface, DDS domain/config hoặc robot chưa phát LowState. |
| Báo có process khác dùng LowCmd | Dừng và tìm publisher cũ theo quy trình robot; không bỏ check. |
| ONNX lỗi shape/operator | Model và cấu hình/runtime không khớp; quay về xác minh export offline. |
| Rung, đổ, chuyển động sai | Dừng khẩn theo quy trình; kiểm tra joint map/gains/pose/policy, không tiếp tục thử nút khác. |

Ví dụ đường dẫn runtime tạm, chỉ khi loader cần:

```bash
cd ~/Deploy_Real_Robot/deploy/robots/r1
export LD_LIBRARY_PATH="$HOME/Deploy_Real_Robot/deploy/thirdparty/onnxruntime-linux-aarch64-1.22.0/lib:/usr/local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
ldd build/r1_ctrl
./build/r1_ctrl --help
```

## 11. Thông tin cần lưu cho một bản triển khai đã xác nhận

Lưu model Jetson, OS/L4T, compiler, commit SDK2, firmware R1, log build, interface/IP nội bộ, config FSM và checksum policy. Tạo checksum trên Jetson:

```bash
cd ~/Deploy_Real_Robot/deploy/robots/r1
sha256sum config/config.yaml \
  config/policy/velocity/v0/exported/policy.onnx \
  config/policy/velocity/v0/params/deploy.yaml
```

Chỉ coi triển khai hoàn tất khi đã xác nhận loader, model/config, kết nối LowState, độc quyền LowCmd, thời gian xử lý theo chu kỳ và thử vận hành có giám sát.

## Nguồn tham khảo

- [NVIDIA Jetson FAQ](https://developer.nvidia.com/embedded/faq): JetPack 4 hỗ trợ Nano và dùng Ubuntu 18.04; phân biệt Nano với Orin.
- [Unitree SDK2 README](https://github.com/unitreerobotics/unitree_sdk2/blob/main/README.md): môi trường prebuilt và cài đặt SDK.
- [SDK2 CMake](https://github.com/unitreerobotics/unitree_sdk2/blob/main/CMakeLists.txt), [DDS đi kèm SDK2](https://github.com/unitreerobotics/unitree_sdk2/blob/main/thirdparty/CMakeLists.txt): import/cài thư viện theo kiến trúc.
- [ONNX Runtime: build inference](https://onnxruntime.ai/docs/build/inferencing.html): hướng dẫn build runtime nếu binary không tương thích.
- [CMake releases](https://github.com/Kitware/CMake/releases/tag/v3.27.9), [fmt 9.1.0](https://github.com/fmtlib/fmt/tree/9.1.0), [spdlog 1.11.0](https://github.com/gabime/spdlog/tree/v1.11.0).

Nguồn local đã đối chiếu: `deploy/robots/r1/CMakeLists.txt`, `main.cpp`, `config/config.yaml`, `deploy/include/param.h`, `deploy/include/isaaclab/algorithms/algorithms.h` và version symbols của ONNX ARM64 đi kèm.
