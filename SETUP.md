# Simple Setup Guide

Use these steps after cloning Daikai Robot Hub from GitHub.

## 1. Clone the project

```bash
git clone <repository-url>
cd Daikai_Robot_Hub
```

Replace `<repository-url>` with this repository's GitHub URL.

## 2. Install Node.js 22

The frontend requires Node.js 22 and npm 10 or newer. Install them with `nvm`:

```bash
curl -fsSL https://raw.githubusercontent.com/nvm-sh/nvm/v0.40.6/install.sh -o /tmp/nvm-install.sh && bash /tmp/nvm-install.sh
export NVM_DIR="$HOME/.nvm"
[ -s "$NVM_DIR/nvm.sh" ] && . "$NVM_DIR/nvm.sh"
nvm install 22
nvm use 22
nvm alias default 22
```

Verify the versions:

```bash
node --version
npm --version
```

Node should report `v22.x.x` and npm should report `10.x.x` or newer.

### Unitree Ubuntu: certificate error or ROS selection prompt

If curl reports `SSL certificate problem: certificate is not yet valid`, check
the Unitree computer's clock first. A clock set too far in the past can cause
this error:

```bash
date -Is
timedatectl status
sudo timedatectl set-ntp true
```

With internet access, allow time synchronization to complete, then run
`timedatectl status` again and check that the date and time are correct. If
automatic synchronization is unavailable, set the current time manually using
the computer's configured timezone:

```bash
sudo timedatectl set-ntp false
sudo timedatectl set-time 'YYYY-MM-DD HH:MM:SS'
```

Replace the placeholder with the actual current date and time, then retry the
installation commands above. Do not bypass certificate verification with
`curl -k`. If the clock is correct and the error persists, check the network's
HTTPS proxy and certificate configuration.

The `ros:foxy(1) noetic(2) ?` prompt comes from the computer's shell startup
configuration when `source ~/.bashrc` runs. It is separate from the failed
download and does not mean nvm was installed. If you are currently at this prompt,
press **Ctrl+C** to return to the shell. The commands above load nvm directly,
without rerunning `.bashrc` or selecting a ROS distribution.

## 3. Set up the backend

For Orin Nano / JetPack 5.1.1 stereo detection, also follow the JetPack 5
section below. The generic backend requirements alone do not install the GPU
inference stack.

From the project root, create a Python virtual environment and install the
dependencies:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```

If Ubuntu reports that `ensurepip` is unavailable, install the venv package
matching your Python version, then repeat the commands above. For the Unitree
computer running Python 3.8:

```bash
sudo apt update
sudo apt install -y python3.8-venv
```

After activation, the terminal prompt should show `(.venv)`. Run the remaining
Python installation and startup commands in that environment, without `sudo`.

On Python 3.8, if startup reports
`Unable to evaluate type annotation 'dict[str, object]'`, install the typing
compatibility package in the active environment:

```bash
python -m pip install eval-type-backport
```

For local development without a robot connection, start the backend with:

```bash
python backend/app.py
```

The API will run at `http://localhost:8000`.

### Install Unitree SDK2 Python for a robot connection

Unitree SDK2 Python is required to connect to the robot. With the project's
`(.venv)` still active, install it from the official repository:

```bash
cd ~
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git
cd unitree_sdk2_python
python -m pip install -e .
```

If you already cloned the SDK, use its existing directory and run the pip
command there.

#### Fix: `Could not locate cyclonedds`

If SDK installation fails with
`Could not locate cyclonedds. Try to set CYCLONEDDS_HOME or CMAKE_PREFIX_PATH`,
build the native Cyclone DDS library first, following the
[Unitree SDK2 Python FAQ](https://github.com/unitreerobotics/unitree_sdk2_python#faq).
Keep the project's `(.venv)` active and run each step below. Stop if a command
fails and resolve that error before continuing.

Install the build tools:

```bash
sudo apt update
sudo apt install -y build-essential cmake git
```

Download and build Cyclone DDS:

```bash
cd ~
git clone --branch releases/0.10.x https://github.com/eclipse-cyclonedds/cyclonedds.git
cd ~/cyclonedds
cmake -S . -B build -DCMAKE_INSTALL_PREFIX="$HOME/cyclonedds/install"
cmake --build build --target install -j2
```

If `~/cyclonedds` already contains a checkout of `releases/0.10.x`, skip the
clone command and use that directory.

Point the Python build at the installed library and retry SDK installation:

```bash
export CYCLONEDDS_HOME="$HOME/cyclonedds/install"
export CMAKE_PREFIX_PATH="$CYCLONEDDS_HOME${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$CYCLONEDDS_HOME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cd ~/unitree_sdk2_python
python -m pip install -e .
```

The export applies to the current terminal. If you retry installation in a new
terminal, activate the project's `.venv` and repeat the export first.
`CYCLONEDDS_HOME` and `CMAKE_PREFIX_PATH` locate the native library during
builds; `LD_LIBRARY_PATH` makes its shared libraries discoverable at runtime.

#### Start with a robot connection

After SDK installation succeeds, return to the project directory (adjust the
path if you cloned it elsewhere):

```bash
cd ~/Daikai_Robot_Hub_v2
```

Start the backend with the network interface connected to the robot:

```bash
python backend <robot-network-interface>
```

For example:

```bash
python backend eth10
```

Replace `eth10` with your actual robot network interface. Use `ip -br link` to
list the available interfaces. SDK2 is optional for local development using
`python backend/app.py`.

### Optional: Intel RealSense D415 USB camera

If the web interface reports
`D415 requires pyrealsense2 in the backend Python environment.`, the Python
running the backend cannot find the RealSense binding. Install it on the
machine running the backend, in the same environment as the backend and
Unitree SDK2, rather than the frontend terminal or the separate XR `tv`
environment.

Stop the backend with **Ctrl+C** before installing. For the project's `.venv`:

```bash
cd ~/Daikai_Robot_Hub_v2
source .venv/bin/activate
which python
python --version
python -m pip install pyrealsense2
```

If your backend uses a different environment, activate that environment instead.
Keep the JetPack 5 constraints from the section below if using that profile;
do not upgrade the existing GPU packages to install the camera binding.

On Jetson Orin, a compatible wheel depends on the Python and JetPack versions.
The current ARM64 wheels are CUDA builds with a Python-to-JetPack mapping;
check the [official Jetson installation guide](https://github.com/realsenseai/librealsense/blob/master/doc/installation_jetson.md)
and its linked PyPI compatibility table. If no compatible wheel is available
(including for an older Python 3.8 deployment), follow the official source-build
instructions for the backend's interpreter. Do not switch the working backend
Python or install a wheel for a different JetPack just to satisfy pip.

Connect the D415 to a USB 3 port on the backend host, then check the binding
and camera discovery from that same environment:

```bash
python - <<'PY'
import sys
import pyrealsense2 as rs

print('Python:', sys.executable)
print('Driver:', rs.__file__)
devices = rs.context().query_devices()
print('Connected cameras:', len(devices))
for device in devices:
    print(device.get_info(rs.camera_info.name))
PY
```

If the D415 is listed, restart the backend with your usual command, reload the
frontend, stop active camera views and autonomous modes, then select
**Intel RealSense D415 (USB)**. Discovery verifies the import and device
visibility; opening a camera view verifies streaming. If zero cameras are
listed, check USB cable/port, power, and the SDK's device-permission (udev)
setup in the official guide.

For `No matching distribution found`, CUDA/shared-library errors, or import
failures, capture the full error and these version details before choosing a
wheel or source build:

```bash
python --version
python -m pip --version
uname -m
cat /etc/nv_tegra_release
```

If using the systemd service described below, install with its exact interpreter
and restart the service after installation:

```bash
sudo systemctl stop daikai-robot-hub.service
/home/unitree/Daikai_Robot_Hub_v2/.venv/bin/python -m pip install pyrealsense2
# Run the import/device check above with this interpreter before restarting.
sudo systemctl start daikai-robot-hub.service
```

Adjust the path for your service configuration. If installation or verification
fails, resolve that error before restarting; installing into Conda `base` does
not make the package available to this service's `.venv`.

## 4. Set up the frontend

Open a second terminal and run:

```bash
cd Daikai_Robot_Hub/frontend
nvm use
npm install
npm run dev
```

Open `http://localhost:5173` in a browser.

## Start the project again later

Backend terminal:

```bash
cd Daikai_Robot_Hub
source .venv/bin/activate
python backend/app.py
```

Frontend terminal:

```bash
cd Daikai_Robot_Hub/frontend
nvm use
npm run dev
```

## Common Node.js problem

If `node --version` still reports Node 18, load `nvm` and select Node 22:

```bash
export NVM_DIR="$HOME/.nvm"
[ -s "$NVM_DIR/nvm.sh" ] && . "$NVM_DIR/nvm.sh"
nvm use 22
hash -r
node --version
```

## Jetson Orin Nano: stereo trên JetPack 5.1.1 / Python 3.8

Phần này dành cho **Orin Nano, L4T R35.3.1, CUDA 11.4, Python 3.8**.
Không áp dụng nguyên xi cho Jetson Nano đời cũ hoặc JetPack 6. Tham khảo
[profile triển khai đầy đủ](deploy/jetpack5/README.md), đặc biệt nếu chuyển từ
môi trường Python 3.10 cũ. Không thay thế Python hệ thống.

Các lệnh dưới đây dùng duy nhất môi trường
`~/Daikai_Robot_Hub_v2/.venv`. Nếu môi trường hiện tại nằm ở đường dẫn khác,
hãy dùng đúng môi trường đó xuyên suốt; không trộn SDK và torch ở hai venv.
Dừng backend trước khi cài, chạy từng bước và dừng khi gặp lỗi.

### Mục đích các thành phần

| Thành phần                           | Vì sao cần                                                                                                                 |
| -------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------- |
| `python3.8-venv`                     | Tạo môi trường riêng có pip; sửa lỗi thiếu `ensurepip`.                                                           |
| `python3.8-dev`, `build-essential` | Header Python và compiler để build extension native.                                                                      |
| `wheel`, `setuptools`, `pip`     | Công cụ đóng gói và build; thiếu `wheel` gây `invalid command 'bdist_wheel'` khi dùng `--no-build-isolation`. |
| `ninja-build`                        | Backend build giúp giới hạn tác vụ bằng `MAX_JOBS`, giảm nguy cơ hết RAM khi build torchvision.                   |
| CUDA toolkit / `nvcc`                | Biên dịch extension CUDA của torchvision; torch nhận GPU chưa chứng minh có compiler CUDA.                            |
| NVIDIA PyTorch                         | Chạy inference trên GPU với binary phù hợp JetPack; không thay bằng `pip install torch` thông thường.            |
| torchvision build từ source           | Cung cấp toán tử CUDA như NMS tương thích với NVIDIA torch đang dùng.                                              |
| NumPy 1.24.4 và constraints           | Giữ bộ phiên bản phù hợp profile Python 3.8, tránh pip thay torch/torchvision bằng binary khác.                     |
| JPEG, zlib, OpenBLAS                   | Thư viện native hỗ trợ ảnh và tính toán cho bộ dependency.                                                          |
| GStreamer và plugins                  | Nhận/giải mã video stereo; ứng dụng dùng `gst-launch-1.0` khi pip OpenCV không có GStreamer.                       |
| Ultralytics và OpenAI CLIP            | Chạy YOLO-World và mã hóa nhãn văn bản tùy chỉnh.                                                                   |
| Unitree SDK2 + Cyclone DDS             | Giao tiếp với robot; đây là lớp riêng với xử lý GPU.                                                               |

### 1. Công cụ hệ thống và công cụ build Python

```bash
sudo apt update
sudo apt install -y python3.8-venv python3.8-dev libopenblas-dev \
  build-essential git cmake ninja-build libjpeg-dev zlib1g-dev \
  gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly gstreamer1.0-libav

cd ~/Daikai_Robot_Hub_v2
# Chỉ cần tạo nếu chưa có môi trường tại đây:
# python3.8 -m venv .venv
source .venv/bin/activate
python --version
python -m pip install 'pip==24.3.1' 'setuptools==69.5.1' 'wheel==0.44.0'
/usr/local/cuda/bin/nvcc --version
```

Python phải là 3.8. Nếu thiếu `nvcc`, dừng và cài CUDA toolkit phù hợp
JetPack đang có theo tài liệu NVIDIA; không cài driver NVIDIA desktop.

### 2. Cài NVIDIA torch và kiểm tra GPU

```bash
cd ~/Daikai_Robot_Hub_v2
export PIP_CONSTRAINT="$PWD/deploy/jetpack5/constraints.txt"
python -m pip install 'numpy==1.24.4'
python -m pip install 'https://developer.download.nvidia.com/compute/redist/jp/v511/pytorch/torch-2.0.0+nv23.05-cp38-cp38-linux_aarch64.whl'
python -c "import torch; print(torch.__version__); assert torch.cuda.is_available(); print(torch.cuda.get_device_name(0))"
```

Nếu đã có `2.0.0+nv23.05` và CUDA hoạt động, không cần cài lại torch.
Lỗi `No module named 'torch'` nghĩa là môi trường chạy backend chưa có torch;
kiểm tra `which python` và `echo "$VIRTUAL_ENV"` trước khi cài vào môi trường khác.

### 3. Build torchvision

```bash
python -m pip install 'pillow==10.4.0' 'requests==2.32.3'
vision_build_dir=$(mktemp -d /tmp/robot-torchvision.XXXXXX)
git clone --depth 1 --branch v0.15.1 https://github.com/pytorch/vision.git "$vision_build_dir"
cd "$vision_build_dir"
CUDA_HOME=/usr/local/cuda FORCE_CUDA=1 TORCH_CUDA_ARCH_LIST=8.7 \
  BUILD_VERSION=0.15.1 MAX_JOBS=2 \
  python -m pip install --no-build-isolation --no-deps .
```

`8.7` là kiến trúc GPU của Orin; không dùng cho Jetson Nano đời cũ.
`--no-deps` tránh thay NVIDIA torch, còn `--no-build-isolation` dùng torch và
công cụ build trong chính venv. Vì vậy phải cài `wheel` ở bước 1 trước.

Nếu gặp `invalid command 'bdist_wheel'`, chạy lại lệnh cài pip/setuptools/wheel
ở bước 1, rồi chạy lại lệnh build ngay trong thư mục source torchvision hiện tại.
Không cần clone lại. Cảnh báo thiếu NVJPEG hoặc video codec support không phải
nguyên nhân của lỗi `bdist_wheel`. Nếu hết RAM khi build, giảm `MAX_JOBS=1`.

### 4. Cài profile, kiểm tra GPU và Python 3.8

Sau khi torchvision build thành công, giữ `(.venv)` đang bật và chạy lần lượt:

```bash
cd ~/Daikai_Robot_Hub_v2
export PIP_CONSTRAINT="$PWD/deploy/jetpack5/constraints.txt"
python -m pip install -r deploy/jetpack5/requirements.txt
python -m pip check
python deploy/jetpack5/check_gpu.py
python -m unittest discover -s tests -p 'test_python38_deployment.py'
```

`pip check` kiểm tra xung đột dependency; `check_gpu.py` kiểm tra CUDA NMS,
YOLO-World custom prompt và FastAPI; unittest kiểm tra tương thích Python 3.8
và cách nạp CLIP. Các kiểm tra này không điều khiển robot. Dừng nếu có lỗi.
Lần kiểm tra model đầu tiên cần internet nếu chưa có CLIP cache.

Nếu unittest báo annotation `dict[...]` trong backend chưa tương thích, đồng bộ
code đã sửa từ GitHub sang Jetson rồi chạy lại test; không cần build lại
torchvision chỉ vì lỗi annotation. Nếu có thay đổi code cục bộ, lưu lại trước
khi cập nhật bằng `git pull`.

Giữ constraints khi cài thêm package trong profile này. Các file cần có dưới
`backend/r1_yolo_world_stereo/`:

| File                          | Mục đích                                                                                                                |
| ----------------------------- | -------------------------------------------------------------------------------------------------------------------------- |
| `yolov8s-worldv2.pt`        | Checkpoint YOLO-World dùng để phát hiện vật thể trong ảnh.                                                         |
| `r1_stereo_calibration.npz` | Thông số hiệu chỉnh đúng cặp camera để xử lý stereo và tính khoảng cách.                                    |
| `weights/clip/ViT-B-32.pt`  | Trọng số CLIP mã hóa nhãn văn bản cho custom prompt; không dùng để hiệu chỉnh camera hay tính khoảng cách. |

CLIP cache không nằm trong Git. Copy từ deployment cũ hoặc chạy kiểm tra
custom prompt khi có internet để tải trước khi đưa Jetson offline. Nếu muốn
đổi checkpoint YOLO, cần kiểm tra cấu hình model và tính tương thích riêng;
chỉ đổi tên file không đảm bảo hoạt động.

### 5. Khởi động sau khi các kiểm tra thành công

```bash
cd ~/Daikai_Robot_Hub_v2
export CYCLONEDDS_HOME="$HOME/cyclonedds/install"
export CMAKE_PREFIX_PATH="$CYCLONEDDS_HOME${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$CYCLONEDDS_HOME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
R1_YOLO_DEVICE=cuda:0 python backend eth10 --port 8010
```

SDK phải được cài trong cùng venv theo phần Unitree phía trên. Thay `eth10`
bằng interface nối robot thực tế. Port `8010` khớp proxy của frontend hiện tại.
Sau khi kiểm tra thành công, mở frontend và bật stereo để kiểm tra ảnh và khoảng cách.

### Phân biệt lỗi mạng với lỗi cài package

- `ECONNREFUSED 127.0.0.1:8010`: frontend chưa kết nối được backend tại port đó.
- HTTP `409` với `Another robot service request is in progress`: một yêu cầu
  khác đang giữ khóa; đóng các tab web, đợi rồi kiểm tra lại.
- `ServiceList failed with code 3102`: SDK báo lỗi gửi yêu cầu. Kiểm tra
  interface, kết nối DDS và dịch vụ robot; không kết luận thiếu torch hay SDK.
- `ip neigh` hiện `FAILED`: chưa phân giải được MAC của địa chỉ đó trên mạng
  cục bộ. Kiểm tra dây/cổng/nguồn, IP và subnet thực tế của robot.
- `ufw: command not found`: chưa cài công cụ UFW; không cần cài nó để sửa DDS,
  và kết quả này không chứng minh máy không có firewall khác.

Kiểm tra chỉ đọc khi gặp lỗi kết nối:

```bash
ip -br addr
ip route
ip neigh show dev eth10
cat /sys/class/net/eth10/carrier
curl --max-time 15 -i http://127.0.0.1:8010/api/robot/services
```

## Lưu ý trên Orin: giới hạn đọc IMU ở 20 Hz

Robot có thể phát `rt/lowstate` khoảng 1.000 bản tin/giây. Backend chỉ cần
đọc IMU để hiển thị, nên `IMU_READ_HZ = 20` trong `backend/shared/telemetry/imu.py`
giới hạn việc đọc vào Python ở tối đa 20 bản tin/giây. DDS dùng best-effort
và history một mẫu để luôn lấy mẫu mới nhất, không xử lý hàng đợi bản tin cũ.
Đây là giới hạn phía backend, không thay đổi tần số phát hay vòng điều khiển robot.

Giữ cơ chế này khi triển khai trên Orin; không quay lại callback Python cho
từng bản tin LowState 1 kHz. Trong lần kiểm tra triển khai, backend có tải CPU
cao, mất gói ở socket DDS và timeout RPC `3104`; tiến trình SDK riêng vẫn đọc
được FSM. Giảm tải IMU là biện pháp xử lý cần kiểm chứng trong backend đầy đủ,
không phải bằng chứng rằng mọi lỗi `3104` đều do IMU.

Sau khi đồng bộ source, khởi động lại backend để áp dụng. Kiểm tra trạng thái
FSM và mức tăng `message_count` ở `GET /api/robot/imu` (khoảng 20/giây khi có
dữ liệu), rồi kiểm tra lại khi bật camera/AI. WebSocket IMU vẫn gửi 5 lần/giây.
`3104` nghĩa là hết thời gian chờ phản hồi, không xác nhận robot đã từ chối
lệnh; kiểm tra trạng thái robot trước khi gửi lại lệnh chuyển chế độ.

## XR teleoperation: môi trường riêng cho `backend/features/teleoperation/`

`backend/features/teleoperation/service.py` là bộ quản lý subprocess được backend gọi qua
web, không phải script chạy độc lập bằng `python backend/features/teleoperation/service.py`.
Nó chạy bản tùy chỉnh `reference_script/teleop_hand_and_arm.py` của dự án,
nhưng vẫn cần modules và robot assets từ repo Unitree `xr_teleoperate`.

### Những thành phần bắt buộc

| Thành phần                                              | Mục đích                                                                                    |
| --------------------------------------------------------- | ---------------------------------------------------------------------------------------------- |
| Miniconda Linux aarch64 tại `/home/unitree/miniconda3` | Cung cấp môi trường XR độc lập trên Jetson ARM64.                                      |
| Conda environment `tv`, Python 3.10                     | Runtime cho XR; không thay `.venv` Python 3.8 đang dùng stereo.                           |
| `xr_teleoperate` và submodules                         | Controller R1, inverse kinematics, URDF/mesh assets, IPC và XR transport.                     |
| Pinocchio 3.1.0                                           | Tính động học robot / inverse kinematics.                                                  |
| `televuer` và HTTPS certificate                        | Nhận pose tay/controller từ kính XR qua kết nối bảo mật.                                |
| `teleimager`, `libjpeg-turbo`                         | Thư viện camera XR; bản script đã sửa chỉ import API camera cũ khi bật image server.  |
| Unitree SDK2 + Cyclone DDS trong `tv`                   | Gửi lệnh robot từ subprocess; bản cài trong `.venv` không tự xuất hiện trong Conda. |
| `pyzmq` ở backend và `tv`                           | Kết nối nút Start/Stop trên web với tiến trình XR qua IPC.                              |
| Kính XR hỗ trợ và kết nối mạng tới Jetson         | Nguồn dữ liệu hand/controller tracking; trang web Robot Hub không tự tạo pose XR.        |

Hướng dẫn nguồn: [Unitree xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate#1--installation).
Profile này chưa được xác minh trên phần cứng từ workspace này. Dùng revision
có các controller `R1_A5`/`R1_A7` và giữ submodules đúng commit của revision đó.

### 1. Chuẩn bị Conda và source

Nếu chưa có Miniconda, cài bản **Linux aarch64** theo
[hướng dẫn Miniconda](https://www.anaconda.com/docs/getting-started/miniconda/install)
vào `/home/unitree/miniconda3`. Không tải installer Linux x86_64 cho Jetson.
Mở terminal riêng để cài XR, không cài các package này vào `.venv` stereo:

```bash
source /home/unitree/miniconda3/etc/profile.d/conda.sh
# Chỉ tạo khi chưa có environment tv:
conda create -n tv python=3.10 pinocchio=3.1.0 numpy=1.26.4 -c conda-forge
conda activate tv
# Không mang constraints torch/Python 3.8 sang environment XR:
unset PIP_CONSTRAINT
cd /home/unitree
git clone https://github.com/unitreerobotics/xr_teleoperate.git
cd xr_teleoperate
git submodule update --init --recursive
```

Nếu đã có source/environment hoạt động, giữ lại và kiểm tra thay vì tạo đè.
Không chạy freeze/requirements của stereo trong environment `tv`.

### 2. Cài submodules và SDK trong `tv`

Trước hết cài requirements của repo XR, không chỉ requirements của Robot Hub.
File này chứa `matplotlib`, `meshcat`, `sshkeyboard` và `rerun-sdk` theo phiên
bản của checkout. Module lọc import matplotlib ngay khi nạp; module IK import
meshcat dù không bật visualization. CasADi và binding Pinocchio/CasADi phục vụ
bài toán inverse kinematics. Không dùng `pip install pinocchio` để thay bản
Pinocchio đã cài bằng conda-forge.

```bash
conda activate tv
unset PIP_CONSTRAINT
conda install -c conda-forge 'python=3.10' 'pinocchio=3.1.0' 'numpy=1.26.4' casadi libjpeg-turbo
cd /home/unitree/xr_teleoperate
python -m pip install -r requirements.txt
python -m pip install logging_mp pyzmq pyyaml aiohttp aiohttp-cors 'params-proto==2.13.2'
```

Với Vuer 0.0.60, pin `params-proto==2.13.2` cung cấp API `Flag`, `PrefixProto`
và `Proto`. Thông báo Vuer thiếu aiohttp là thông báo chung bắt mọi ImportError,
nên có thể che lỗi phiên bản params-proto. `pip check` không phát hiện được
mọi lỗi import/API. Nếu dùng revision XR/Vuer khác, xác minh pin lại thay vì
nâng toàn bộ package một cách tự động.

```bash
conda install -c conda-forge libjpeg-turbo
cd /home/unitree/xr_teleoperate/teleop/teleimager
python -m pip install -e .
cd /home/unitree/xr_teleoperate/teleop/televuer
python -m pip install -e .

export CYCLONEDDS_HOME="$HOME/cyclonedds/install"
export CMAKE_PREFIX_PATH="$CYCLONEDDS_HOME${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$CYCLONEDDS_HOME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
python -m pip install -e /home/unitree/unitree_sdk2_python
python -m pip check
```

Cài các dependency còn lại theo README/metadata của revision XR đã checkout.
Theo README upstream được kiểm tra khi viết phần này, teleimager được pin ở
v2.0.8; không tự nâng lên 2.1.x vì có thay đổi API không tương thích.

### 3. HTTPS cho kính XR

Với PICO/Quest, nếu chưa có certificate, tạo trong thư mục mới để không ghi đè
certificate đang dùng:

```bash
xr_cert_dir=$(mktemp -d "$HOME/xr-certs.XXXXXX")
openssl req -x509 -nodes -days 365 -newkey rsa:2048 \
  -keyout "$xr_cert_dir/key.pem" -out "$xr_cert_dir/cert.pem"
export XR_TELEOP_CERT="$xr_cert_dir/cert.pem"
export XR_TELEOP_KEY="$xr_cert_dir/key.pem"
```

Cho backend kế thừa hai biến certificate khi khởi động, hoặc cấu hình certificate
ở `~/.config/xr_teleoperate/` theo README upstream. Với Apple Vision Pro, dùng
quy trình root CA và SAN chứa IP host trong README upstream, không dùng nguyên
quy trình PICO/Quest ở trên. Kính phải truy cập được HTTPS/WebSocket port `8012`
của máy chạy XR.

### 4. Luồng Quest 3 + D415 + ST3215 (thay luồng pass-through cũ)

Web launcher tương đương `run_r1_quest.sh --walk` của fork xr_teleoperate, nhưng chạy ở
**locomotion mode** (`--motion`, robot giữ FSM 811 và bộ cân bằng; **không** vào
debug mode). **Mọi script đều nằm trong dự án này**, không tham chiếu thư mục
khác: entry `reference_script/teleop_hand_and_arm.py`, gripper
`reference_script/gripper.py`, còn package `teleop` (robot_arm, ST3215,
xr_layout, motion_switcher…), `televuer`, `teleimager` và URDF/mesh R1 được copy
vào `xr_teleop/` (xem `xr_teleop/README.md`). Script tự đặt các đường dẫn này lên
đầu `sys.path`, nên bản editable của televuer/teleimager trong Conda env không
được dùng. Conda env (`xr_teleoperate`) chỉ cung cấp thư viện (pinocchio, vuer,
unitree_sdk2py…). Certificate HTTPS vẫn ở `~/.config/xr_teleoperate/`
(private key, không đưa vào git). Máy chạy backend phải là máy cắm D415, camera
gripper và bus servo `/dev/ttyACM0`.

Nút **Launch** kiểm tra gripper, khởi động camera server nếu đã chọn camera,
rồi chạy `reference_script/teleop_hand_and_arm.py`. Trong **Quest View**, chọn
**No camera** để điều khiển không có video robot, hoặc chọn một hay hai camera.
Với hai camera, camera chọn trước hiển thị bên trái. Cấu hình teleop dùng R1_A5,
ST3215, tay cầm Quest, locomotion mode và IPC.
Tham số xem `reference_script/TELEOP_HAND_AND_ARM_PARAMETERS.md`. Đầu và waist
chỉ di chuyển khi vào MANIPULATION (nút X). **Start robot tracking**
thay phím `r`. **Stop** gửi `CMD_STOP` (tay về home, nhả arm_sdk), tắt camera
server, rồi yêu cầu FSM 811.

Chạy trên **Jetson Orin** (D415, camera gripper và bus servo cắm vào Jetson):

```bash
cd ~/Daikai_Robot_Hub_v2 && .venv/bin/python -m backend eth10 --host 0.0.0.0 --port 8010
```

- **Camera đầu (D415)** lấy ảnh màu từ ROS2 (`realsense2_camera`, domain 42), không dùng
  `pyrealsense2`: bridge của Robot Hub ghi `frame.npz`, camera server đọc qua
  `type: ros2` trong `cam_config_server.yaml`. Khi Launch, nếu camera ROS2 đang tắt thì
  backend tự bật (profile `hand_rgb`, 640×480 @ 30 FPS), giữ nó trong suốt phiên (user
  `teleoperation`, nên không tắt được từ panel ROS2) và tắt lại khi Stop. Nếu camera ROS2
  đã chạy sẵn (ví dụ cho Vision) thì dùng chung và để nguyên. Bản ROS2 được tự nhận
  (Jetson: `/opt/ros/foxy`); đặt `R1_ROS_PREFIX` nếu cần.
- **Camera gripper** dùng `device_path` trong `cam_config_server.yaml` theo tên ổn định
  trong `/dev/v4l/by-id/`. Đặt `GRIPPER_CAMERA_DEVICE` để đổi thiết bị cho cả Quest và
  mục xem trước trên web. Đóng cửa sổ xem trước ở các tab khác trước khi dùng camera trên Quest.
- **Gripper ST3215**: Jetson dùng driver CH343 của WCH nên cổng là `/dev/ttyCH343USB0`
  (máy PC dùng `cdc_acm`: `/dev/ttyACM0`); launcher tự chọn cổng nào đang có. User chạy
  backend phải thuộc nhóm `dialout`: `sudo usermod -aG dialout unitree`, sau đó đăng nhập lại.
- Env `tv` cần thêm: `pip install pyserial==3.5 aiortc==1.10.1 av==13.1.0 pupil-labs-uvc==1.0.8`.

Các giá trị tự nhận, có thể ghi đè bằng biến môi trường:

| Biến | Mặc định |
| --- | --- |
| `XR_TELEOP_CONDA_SETUP` | `~/miniconda3/etc/profile.d/conda.sh` |
| `XR_TELEOP_CONDA_ENV` | env đầu tiên có sẵn trong `tv`, `xr_teleoperate` |
| `XR_TELEOP_NETWORK_INTERFACE` | interface truyền cho backend (`eth10` trên Jetson) |
| `XR_TELEOP_WIFI_INTERFACE` | card Wi-Fi đầu tiên có IPv4 (`wlan0` trên Jetson); URL Quest hiển thị trên web |
| `XR_TELEOP_HEAD_POSE` | `0.0135 0.1204` khi tắt head tracking. Giới hạn theo URDF cho cả hai chế độ là ±0.62832 rad (pitch, motor 29) và ±2.0071 rad (yaw, motor 30). |
| `XR_TELEOP_HEAD_TRACKING` | `1`. Đầu R1 A5 quay và cúi/ngẩng theo Quest trong MANIPULATION. Nhìn thẳng khi bấm **X** để lấy mốc. Đặt `0` để giữ tư thế đầu cố định. |
| `XR_TELEOP_GRIPPER_PORT` | `/dev/ttyCH343USB0` hoặc `/dev/ttyACM0` (cổng nào tồn tại) |
| `XR_TELEOP_GRIPPER_SIDE` / `_ID` | `right` / `6` |
| `XR_TELEOP_SECOND_GRIPPER_ID` | `4` (gripper tay còn lại, cùng bus; `off` để tắt). Không trả lời khi khởi động thì teleop chạy với gripper phải và hiện cảnh báo |

Test không cần phần cứng: `python3 -m unittest discover -s tests -p test_robot_teleoperation.py`.

### 5. Kiểm tra trước khi bật từ web

Kiểm tra toàn bộ import, chưa chạy khối main khởi tạo controller robot:

```bash
source /home/unitree/miniconda3/etc/profile.d/conda.sh
conda activate tv
cd /home/unitree/xr_teleoperate/teleop
python - <<'PY'
import runpy
from params_proto import Flag, PrefixProto, Proto
from vuer.server import Vuer, VuerSession
import casadi
from pinocchio import casadi as cpin
runpy.run_path(
    '/home/unitree/Daikai_Robot_Hub_v2/reference_script/teleop_hand_and_arm.py',
    run_name='teleop_import_check',
)
print('Teleoperation imports OK')
PY
python -m pip check
```

Vuer có thể bắt `--help` ngay lúc import, in help riêng rồi thoát trước các
import phía sau. Vì vậy dùng phép kiểm tra `runpy` ở trên thay vì coi `--help`
là bằng chứng đã đủ dependency. Nếu báo thiếu module hoặc controller, sửa
environment/revision XR đó trước. Phép kiểm tra import chưa đảm bảo toàn bộ
assets và kết nối runtime. Các dependency của end effector tùy chọn (Dex/Inspire/
BrainCo) hoặc recording cần cài thêm theo revision upstream nếu bật các chế độ
đó; launcher hiện không truyền `--ee` hoặc `--record`.
Sau đó chạy backend trong `.venv` Python 3.8 như bình thường với các biến DDS và
certificate, dùng bảng Teleoperation trên web để launch và bắt đầu tracking.
Không chạy thêm một instance điều khiển XR song song.

### Sửa lỗi `No module named teleimager.image_client`

Teleimager 2.0.8 cung cấp `teleimager.client.TeleImageClient`, không cung cấp
API cũ `teleimager.image_client.ImageClient`. Cài lại cùng phiên bản không sửa
được khác biệt API này; không đổi tên import thành alias vì constructor và các
phương thức lấy ảnh cũng khác nhau.

Đồng bộ bản sửa `reference_script/teleop_hand_and_arm.py` từ repository sang
Jetson. Bản sửa chỉ import ImageClient cũ trong nhánh dùng image server, nên
launcher web với `--no-image-server --display-mode=pass-through` không bị chặn.
Chạy lại phép kiểm tra `runpy` ở trên sau khi đồng bộ. Chế độ image server cũ
chưa được chuyển sang TeleImageClient 2.x và sẽ báo lỗi rõ ràng nếu sử dụng.

## Chạy backend bằng systemd trên Jetson

Service mẫu: [`deploy/jetpack5/daikai-robot-hub.service`](deploy/jetpack5/daikai-robot-hub.service).
Dành cho user `unitree`, project `/home/unitree/Daikai_Robot_Hub_v2`, venv ở
`.venv`, Cyclone DDS ở `/home/unitree/cyclonedds/install`, interface `eth10`,
port `8010`. Service dùng đường dẫn Python tuyệt đối nên không cần activate
venv, Conda hay source `.bashrc`. Frontend được chạy riêng.

Trước khi cài, đồng bộ code mới sang Jetson và hoàn thành kiểm tra GPU/XR ở trên.
Backend dùng Python 3.8 `.venv`, còn launcher XR dùng chính xác
`/home/unitree/miniconda3/envs/tv/bin/python` sau khi activate Conda `tv`.
Nếu web báo thiếu `logging_mp` dù kiểm tra trong terminal thành công, xác minh:

```bash
/home/unitree/miniconda3/envs/tv/bin/python -c "import sys, logging_mp; print(sys.executable); print(logging_mp.__file__)"
```

Nếu thiếu, cài bằng chính interpreter đó:

```bash
/home/unitree/miniconda3/envs/tv/bin/python -m pip install logging_mp
```

Không cần cài logging_mp vào venv stereo để sửa subprocess XR. Bản frontend mới
bỏ thông báo launch thành công khi tiến trình đã dừng; luôn kiểm tra log runtime.

### Cài service trên Jetson (một lần)

Dừng backend chạy tay bằng Ctrl+C để giải phóng port 8010. Không chạy song song
backend thủ công và service, vì chúng dùng chung DDS/camera/IPC.

```bash
cd ~/Daikai_Robot_Hub_v2
# Nếu đã có service này, kiểm tra và lưu bản cấu hình cũ trước khi thay thế.
sudo install -m 644 deploy/jetpack5/daikai-robot-hub.service /etc/systemd/system/daikai-robot-hub.service
sudo systemctl daemon-reload
sudo systemd-analyze verify /etc/systemd/system/daikai-robot-hub.service
sudo systemctl start daikai-robot-hub.service
sudo systemctl status daikai-robot-hub.service --no-pager
```

Nếu khác username/path, sửa file unit trước khi cài. Service chạy dưới user
`unitree`, dùng quyền truy cập thiết bị như user đó; không chạy backend bằng root.
Service chỉ khởi động API, không tự launch XR hoặc bắt đầu tracking.

Chỉ khi muốn tự khởi động backend sau mỗi lần boot:

```bash
sudo systemctl enable daikai-robot-hub.service
```

### Log và các thao tác thường dùng

```bash
sudo journalctl -u daikai-robot-hub.service -n 100 --no-pager
sudo journalctl -u daikai-robot-hub.service -f
sudo systemctl restart daikai-robot-hub.service
sudo systemctl stop daikai-robot-hub.service
```

Dùng từng lệnh theo nhu cầu; `journalctl -f` chạy liên tục, Ctrl+C để thoát xem
log. Sau khi cập nhật code Python, restart service. Nếu đổi unit, chạy
`daemon-reload` trước khi restart. Service chỉ restart khi backend lỗi, không
tự restart subprocess XR hoặc bật lại tracking sau lỗi.

Kiểm tra API sau khi khởi động:

```bash
curl -i http://127.0.0.1:8010/api/health
```

### Ghi đè cấu hình interface, port và biến môi trường

Service có thể đọc `/etc/default/daikai-robot-hub`. Tạo file này từ mẫu nếu chưa
có (không ghi đè cấu hình riêng hiện có):

```bash
sudo install -m 644 deploy/jetpack5/daikai-robot-hub.env.example /etc/default/daikai-robot-hub
sudo nano /etc/default/daikai-robot-hub
sudo systemctl restart daikai-robot-hub.service
```

Dùng đường dẫn tuyệt đối trong file env, không dùng `$HOME`, `~` hay shell
expansion. Nếu đổi port, sửa proxy frontend tương ứng. Interface ở file env
chọn kết nối của backend; XR launcher hiện vẫn hard-code `eth10` riêng.
Certificate/key phải tồn tại và user unitree đọc được nếu dùng XR. Đổi IP hoặc
certificate thì kiểm tra lại HTTPS trên kính. Nếu XR cần GUI nhưng service không
có phiên desktop, cấu hình chế độ headless phù hợp trước; không tự giả định có
`DISPLAY` khi chạy bằng systemd.

Service chuyển log vào journal, đợi backend cleanup lúc stop rồi thu hồi các
tiến trình con còn lại. Không dùng stop/restart service thay cho nút dừng khẩn
cấp của robot.
