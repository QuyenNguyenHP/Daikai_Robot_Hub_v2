# Development

The web app's Development tab supervises the R1 controller, displayed as **R1 Control**.

Rebuild the controller after updating the stdin protocol:

```bash
cmake --build controllers/unitree_r1/deploy/robots/r1/build -j2
```

Configure `UNITREE_NETWORK_INTERFACE` in the backend environment. Optionally set
`UNITREE_DEVELOPMENT_BINARY` to the absolute path of `r1_ctrl`. Restart the backend
and serve the rebuilt frontend. The binary's `--help` must include `WEB_PASSIVE` and `WEB_CROUCH_WALK`;
older binaries are rejected before releasing firmware.

Support the robot and put firmware in Zero Torque (FSM 0). Check the readiness
box, then select Use R1 Control. Takeover starts in Passive. Select Stand, then
Locomotion. Stand on one leg and Sit down unlock only in confirmed Velocity.
The chair motion requires a 30 cm chair with its front edge 15 cm behind the
heels; the motion also stands up again. During a motion only transitions allowed
by the configured FSM are offered. The remote remains usable.

Return to Firmware is available only in confirmed R1 Control Passive; it requests and waits for Passive, stops the owned process,
checks the lowcmd channel is quiet, selects firmware `ai`, and verifies it.
Failure leaves the result unconfirmed and allows retry. Do not run the terminal
switcher or another low-level controller alongside the web supervisor. Run one
backend worker: controller ownership is process-local.

Checks run without connecting to a robot:

```bash
python3 -m unittest discover -s tests -p test_robot_development.py
python3 -m unittest discover -s controllers/unitree_r1/deploy/robots/r1 -p test_switch_controller.py
npm run build --prefix frontend
```

Passive is available from Stand (FixStand) and returns to damping while
keeping R1 Control ownership. Crouch Walk starts only from Velocity; keep the
area in front clear. Locomotion displays a ground-placement confirmation; only OK sends the command. The UI and API use confirmed ownership to permit only the
opposite controller switch. During unknown ownership, actions stay disabled;
handover remains locked until the required state is confirmed.

Takeover requires a fresh firmware FSM query reporting exactly 0 (Zero Torque). Damping (FSM 1), busy/stale queries, and unknown states keep the button and API locked. Shutdown uses the same Passive gate.

Development handover observers poll the newest LowState/LowCmd sample at 20 Hz
with native DDS KeepLast(1)/BestEffort. Do not replace them with per-packet
Python ChannelSubscriber callbacks: LowState can arrive near 1 kHz and delay
RPC delivery in the shared participant. A lowcmd sample is timestamped when
observed, so polling delays conservatively extend the quiet-channel interval.
Observers are closed during backend shutdown.
