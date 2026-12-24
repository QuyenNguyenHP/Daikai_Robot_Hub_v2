# Backend Guide

> Before changing DDS telemetry or robot RPC handling, read [DDS_RESPONSIVENESS.md](DDS_RESPONSIVENESS.md) for the `3104` incident, subscriber-rate constraints, and regression checks.

[Feature map](../docs/architecture/OVERVIEW.md) · [HTTP and WebSocket contract](../tests/integration/routes.txt)

## Folder structure

| Location | Responsibility |
| --- | --- |
| [main.py](main.py) | ASGI factory, API registration and optional frontend mount |
| [core](core/) | Application lifespan, shared dependencies, CORS, paths and router registration |
| [features](features/) | Seven feature packages with HTTP handlers, schemas and page-specific services |
| [shared](shared/) | Control, camera, vision and telemetry shared across pages |
| [infrastructure](infrastructure/) | DDS readers, ROS environment and process guard |
| [r1_yolo_world_stereo](r1_yolo_world_stereo/) | Calibrated stereo pipeline and model assets |
| [tools](../tools/) | Model setup and standalone diagnostics |

## Entry points

### `__main__.py`

Command-line launcher for robot mode. It accepts the Unitree network interface,
sets `UNITREE_NETWORK_INTERFACE`, then starts Uvicorn with one worker.

From the project root:

```bash
python3 backend eth0
```

By default it listens on `0.0.0.0:8010`. You can override host and port:

```bash
python3 backend eth0 --host 127.0.0.1 --port 8010
```

This is the better launcher when you want the backend itself to set the robot
interface.

### `app.py`

Small development launcher. It adds the project root to `sys.path` and starts:

```bash
python backend/app.py
```

It always uses:

- `host="0.0.0.0"`
- `port=8010`
- `reload=True`

That makes it convenient for local development, but less ideal for Apache
reverse-proxy deployment on the Pi.

### `main.py`

Both launchers use `backend.main:app`. [core/lifespan.py](core/lifespan.py) starts battery and IMU monitoring, shares the ROS2 camera and control services, and shuts down owned resources. Keep one Uvicorn worker. [core/router.py](core/router.py) includes all routers before the optional static mount at `/`. For single-port deployment build `frontend/dist` and set `R1_SERVE_FRONTEND=1`.

## Service modules

### `shared/telemetry/battery.py`

Subscribes to the Unitree battery DDS topic and keeps the latest reading ready
for API responses. It exposes battery status without making each HTTP request
wait on DDS traffic.

The topic defaults to the built-in battery topic, and you can override it with:

```bash
export UNITREE_BATTERY_TOPIC=...
```

Live robot video is proxied as MJPEG from the newest camera frame. To keep
small Jetson devices responsive, the browser stream defaults to 12 FPS and
live recognition downsizes wide frames to 640 pixels before inference. Both
limits are configurable before starting the backend:

```bash
export ROBOT_STREAM_FPS=12
export FACE_RECOGNITION_MAX_WIDTH=640
```

`ROBOT_STREAM_FPS` is clamped to 1-30 and
`FACE_RECOGNITION_MAX_WIDTH` is clamped to 320-1920.

### `shared/control/service.py`

Provides bounded locomotion control and FSM mode queries for the Unitree R1.

It supports these actions:

- `enable`
- `disable`
- `forward`
- `backward`
- `left`
- `right`
- `turn_left`
- `turn_right`
- `stop`

Only one control action can run at a time. Busy or invalid robot state
conditions are returned as HTTP `409` errors by the API layer.

### `features/console/audio.py`

Owns the shared Unitree `AudioClient` used for English speech playback and RGB
LED control.
LED colors can optionally be kept active by resending the selected RGB value
at a configurable interval (`ROBOT_LED_KEEPALIVE_SECONDS`, default `0.5`).

Speech is sent directly to the robot with `AudioClient.TtsMaker()`. No local
TTS model, audio synthesizer, converter, or PCM streaming pipeline is used.
The speaker defaults to ID `1`; set `ROBOT_TTS_SPEAKER_ID` to override it.
Robot volume is controlled from `0` to `100` with `AudioClient.SetVolume()`.

Speech is limited to `200` characters per request, and only one speech request
can run at a time.

The Voice AI panel records the browser microphone and sends it through this
backend to the external `voice_ai_server`. Configure the backend before start:

```bash
export VOICE_AI_SERVER_URL=http://VOICE_AI_PC_IP:8000
export VOICE_AI_API_KEY=your-key-if-configured
export VOICE_AI_TIMEOUT_SECONDS=180
```

The backend requests JSON mode from `/v1/voice/chat`, converts the returned
24 kHz WAV to 16 kHz mono PCM, and sends it to the R1 speaker with
`AudioClient.PlayStream()`. The API key remains on the backend. Browser
microphone recording requires HTTPS when the frontend is opened from another
computer; browsers allow plain HTTP microphone access only on localhost.

### `features/system_services/service.py`

Lists the services advertised by the Unitree robot-state API and switches
unprotected services on or off. Requests use exact service names returned by
the robot and are serialized so list and switch operations cannot overlap.
The tested R1 firmware reports service status in reverse (`0` means running),
so the backend inverts it by default. Set
`UNITREE_SERVICE_STATUS_INVERTED=0` for firmware that uses normal Boolean
status values.

### `shared/vision/stereo_detection.py`

Adapts the R1 YOLO-World stereo reference pipeline for the web application. It
receives the left/right RTP streams, rectifies them, calculates disparity and
metric depth, runs YOLO-World, and publishes shared MJPEG detection and depth
views. Console and Robot Navigation can request views on the same pipeline.
The YOLO model defaults to `backend/r1_yolo_world_stereo/yolov8s-worldv2.pt`. Stereo helpers,
calibration, and the CLIP encoder default to
`backend/r1_yolo_world_stereo`. Override
those locations with `R1_STEREO_SOURCE_DIR`, `R1_STEREO_CALIBRATION`, and
`R1_YOLO_WORLD_MODEL`; prompts can be set with `R1_YOLO_WORLD_CLASSES`.

### Face data

[Enrollment](features/console/face_enrollment.py) and [live recognition](shared/vision/faces.py) share the [embedding database](shared/vision/face_database.py). Its default path is `data/embeddings.npz`. Use `VISION_FACE_DATABASE` to override it.

### `download_models.py`

Optional setup script that downloads missing YuNet and SFace ONNX models from
the OpenCV model zoo:

```bash
python -m backend.download_models
```

It is not imported by the running backend.

## API endpoints

See [HTTP and WebSocket routes](../tests/integration/routes.txt). FastAPI publishes the HTTP schemas at `/openapi.json`. The integration tests check route names and the order of the frontend mount.

## Run modes

### Robot mode with interface passed on the command line

```bash
python3 backend eth0
```

Use this when you want the backend launcher to set
`UNITREE_NETWORK_INTERFACE` for you.

### Apache reverse-proxy deployment on Raspberry Pi

If Apache proxies `/api/` to the backend, prefer binding only to localhost:

```bash
python3 backend eth0 --host 127.0.0.1 --port 8010
```

Or, if you already exported the interface yourself:

```bash
export UNITREE_NETWORK_INTERFACE=eth0
python -m uvicorn backend.main:app --host 127.0.0.1 --port 8010
```

This keeps port `8010` off the LAN and lets Apache be the only public entry
point.

## CORS

The default allowed origins are:

- `http://localhost:5173`
- `http://127.0.0.1:5173`

Override them with a comma-separated environment variable:

```bash
export FR_CORS_ORIGINS=http://192.168.1.20:5173,http://10.0.0.50:5173
```

If you deploy the frontend behind Apache on the same host and use the same
origin, extra CORS configuration is usually unnecessary.

## Robot speech dependencies

Robot speech uses the Unitree SDK `AudioClient` directly. No local TTS model or
system audio package is required. Install the project requirements and ensure
`unitree_sdk2py` is available in the same Python environment.

Check support and send a manual speech test:

```bash
curl http://127.0.0.1:8010/api/robot/speech/status
curl -X POST http://127.0.0.1:8010/api/robot/speak \
  -H 'Content-Type: application/json' \
  -d '{"text":"Hello from Daikai Robot Hub"}'
```

## Hardware-free verification

Run from the project root.

```bash
python3 -m unittest discover -s tests
python3 -m backend --help
```

## IMU and Vision

The backend reads the latest IMU sample at up to **20 Hz** (one read every
50 ms plus processing time). The DDS reader uses best-effort delivery and a
one-sample history, so old LowState samples are discarded before Python
deserialization instead of processing the robot's roughly 1 kHz stream.
This changes the backend's consumption rate; it does not change the robot's
publication rate or its control loop.

Monitor and Manual Arm subscribe to `/api/robot/imu/ws` (5 updates/second). The backend
reads `unitree_hg/LowState_` on `rt/lowstate`, configurable with
`UNITREE_IMU_TOPIC`, using `UNITREE_NETWORK_INTERFACE`. Readings include RPY
converted from radians to degrees, gyro in rad/s, acceleration in m/s²,
quaternion in W/X/Y/Z order, and temperature in °C. Stale or disconnected
readings are hidden by Monitor. `GET /api/robot/imu` returns the same payload.

Vision uses the existing stereo detection endpoints, with YOLO-World restricted
to `person`. It adds YuNet face detection and SFace recognition against
`data/embeddings.npz`. Names below the cosine similarity threshold are shown as
`Unknown`; the default threshold is 0.363 (`VISION_FACE_THRESHOLD`).
Face inference runs at the same interval as person detection. Vision reloads
the local database automatically when it changes. Restart Vision after changing
model settings.

Install the face models before using recognition:

```bash
python3 -m backend.download_models
```

The backend OpenCV build must provide `FaceDetectorYN` and `FaceRecognizerSF`
(OpenCV 4.8+ recommended for the 2023 YuNet model); keep the Jetson-specific
OpenCV installation used by stereo. NumPy is also required by both pipelines.
Override paths with `VISION_FACE_MODELS_DIR` and `VISION_FACE_DATABASE`.
Downloaded models are local assets excluded from Git. If face recognition
cannot initialize, person detection continues and the console shows the error.
The depth views and autonomous-walking depth consumers retain their existing
stereo processing.

## Firmware arm actions

The console's **Robot actions** box follows
`unitree_sdk2_python/my_script/r1_action.py`: it uses `G1ArmActionClient` with
the R1 firmware's `arm` service. `GET /api/robot/arm-actions` recursively reads
`GetActionList()` and returns every advertised ID/name. The UI creates a line-icon
button for each result, with **Refresh** to reload the list. It uses the firmware
IDs rather than the SDK's static G1 gesture map (`clamp` is displayed as Clap).

`POST /api/robot/arm-actions/execute` accepts `{"action_id": 7}`. The backend
checks current FSM **811**, reloads the firmware action list, validates the ID,
and calls `ExecuteAction`. It does not automatically change modes. Commands
share the locomotion lock and are rejected during polishing, teleoperation, or
autonomous walking. After dispatch, a 5-second cooldown prevents another action
or normal movement command; stop and stance/zero-torque commands remain
available. Acceptance is reported separately from completion because the arm
service has no completion event. Tests mock the robot clients and never send
physical action commands.


## Console Text to Speech and photo registration

The **Text to Speech** box calls the robot's native `AudioClient.TtsMaker`, as
in `reference_script/text_to_robot.py`. It has a 200-character message field,
the backend’s default voice, and volume 0–100 (UI default 70). Language support
is determined by firmware. `POST /api/robot/speak` accepts optional `speaker_id`
and `volume` along with `text`. Omitting options preserves the existing server
defaults. A success response indicates RPC acceptance, not completed playback.

In **Vision**, click **Register face** to open photo enrollment. Enter a name
and select 1–10 JPG, PNG or WebP photos (5 MB each, 25 MB total). Each accepted
photo must have exactly one detectable face. Results report accepted photos
and individual rejection reasons. Samples are appended to the existing
`VISION_FACE_DATABASE` archive; other people and previous samples are preserved.
Only embeddings are persisted by enrollment. Original uploaded photos are not
saved. `GET /api/vision/people` lists names and embedding counts;
`POST /api/vision/enroll` accepts multipart `name` and repeated `images` fields.

Enrollment runs in a worker thread with its own YuNet/SFace instances. Database
updates use a shared lock and atomic replacement; live Vision reloads the new
embeddings without restarting the stream. Install `python-multipart` from the
requirements file for uploads. Tests use temporary databases and mocked robot
clients, leaving real identities and robot audio untouched.


## Vision model startup cache

The stereo service retains its prepared YOLO-World model, text encoder and
predictor, and the live face-recognition models between stream start/stop
cycles. The first start still imports libraries and initializes model weights.
Later starts reuse them within the same backend process. Changes to weight file
mtime/size, device, or prompts invalidate the detector cache. This trades
retained RAM/VRAM for quicker restarts; restarting the backend clears the cache.
No inference resolution, thresholds, calibration or model weights were changed
by this optimization. `detection_model_cached` in stereo status reports whether
a detector has already been loaded.

### RealSense D415 over ROS2

Console and Robot Navigation default to Intel RealSense D415 over ROS2.
Start the shared camera from System Services. The active profile determines
the available streams. The camera driver runs in a separate process.

Robot Navigation owns the Hand Control panel. Its Enable button requests
hardware control subject to the live locomotion gates. Lowering a hand can
leave the most recent direction active while fresh images arrive. Keep a
remote stop available. See [ROS2.md](ROS2.md) for topics and verification.

Robot stereo/RTP remains an optional source in the Camera selector; stop views
and walking before switching. Set `R1_CAMERA_SOURCE=stereo` to choose it at startup.
YOLO/face recognition remain in their own bounded inference worker. Native RGB
is never replaced by an aligned depth image. Console skips metric XYZ/heatmap
work when depth is not requested, while the ROS driver keeps all enabled sensor
streams available to other consumers.

The shared vision worker is paced at a maximum of 20 processed/output frames per
second, including AI submissions and JPEG encoding. Camera capture retains a
supported SDK hardware profile; a 20 FPS hardware profile is not requested.

Stop requests acknowledge cancellation without waiting for a walking/camera
thread to join. Walking waits are interruptible and send zero velocity when
cancelled; a pending Unitree RPC still has to finish or time out. WebSocket
status exposes `stop_requested` until the worker actually exits. Releasing a
walk's depth consumer leaves any visible monitor running and does not join it.

Frontend stop requests time out after eight seconds with an explicit warning
that the action may still be pending. Walking and distance-monitor buttons use
separate pending states, so a monitor request does not block Stop walking.
Distance streams detach while their stop request is pending. Camera stop
endpoints run directly on the event loop to avoid waiting behind streaming
thread-pool work; they only signal cancellation and return the current status.

### Follow the marker

In **Autonomous Walk**, select **Follow the marker**, set **Follow distance**
(default 0.6 m), then press **Start following marker**. Use the supplied ArUco
`DICT_4X4_50`, ID `0`, printed at any suitable side length. Both robot
stereo and D415 use the shared metric depth pipeline: the marker size is a print
reference, not a monocular distance calibration. OpenCV must include `cv2.aruco`.
The left camera preview highlights the target while following.

The robot turns toward the target using a continuous velocity stream refreshed
with a 50 ms wait between synchronous RPC calls, with a 1-second expiry on each command. It stops advancing within 5 cm above the requested distance and resumes only
once more than 10 cm above it, to avoid gait chatter from depth noise. It does
not reverse. Forward requests use a 0.06 m/s minimum when approaching, capped
by the selected forward speed and ramped by the shared stream. Status includes
the requested velocity and the reason forward motion is inhibited.
Large bearing errors or an obstructed/unreliable center corridor inhibit forward
movement. Missing markers or invalid target depth leave it waiting stopped;
fresh target observations resume following. Stale frames stop motion until fresh depth returns. Camera errors end the session. **Stop walking** cancels movement and releases the
camera consumer. Follow mode runs until stopped. Obstacle avoidance uses forward/turn time
budgets (seconds) instead of discrete movement counts.

The existing `/api/robot/auto-walk/start` endpoint accepts `mode` (`avoid` or
`follow_marker`) and `follow_distance_m` (0.6–3 m), alongside existing speed and
clearance settings. Status/WebSocket events report marker distance and bearing.
