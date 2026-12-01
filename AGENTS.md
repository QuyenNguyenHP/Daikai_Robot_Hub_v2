# Repository instructions

## Preserve DDS responsiveness on Jetson

Before changing robot telemetry, Development handover, RPC clients, or camera/control concurrency, read [backend/DDS_RESPONSIVENESS.md](backend/DDS_RESPONSIVENESS.md).

- `rt/lowstate` may publish near 1,000 Hz. For backend display and handover monitoring, use `LatestTelemetrySubscriber` with native DDS `KeepLast(1)` / `BestEffort`, polling at 20 Hz (`interval=0.05`). Do not introduce per-packet Python `ChannelSubscriber` callbacks for this high-rate topic in the shared backend participant. Apply the same latest-sample approach to Development's `rt/lowcmd` observer.
- Keep these monitoring readers separate from the low-level C++ control loop, which has its own real-time requirements. Do not lower controller-loop rates to match UI telemetry.
- Reuse subscribers; close their readers and polling threads during shutdown. Avoid adding duplicate subscriptions on each page visit or status request.
- Keep read-only discovery and background status polling out of movement-command locks. Preserve separate read/write RPC clients and bounded request handling.
- Preserve handover freshness, quiet-channel checks, Passive/Zero Torque gates, and unknown-outcome handling. Never bypass them to hide `3104`, automatically retry a movement command after timeout, or treat cached telemetry as a fresh safety confirmation.
- For changes to these paths, run the regression checks in the linked document and assess repeated reads over time; one successful RPC or frontend build does not establish sustained responsiveness. Do not send physical movement commands as an automated verification step.
