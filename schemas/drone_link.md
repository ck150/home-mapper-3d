# DroneLink Protocol & Safety Shield Contract (`v0.1.0`)

`DroneLink` is the real-time bidirectional interface between **Tier 1 (Drone / Onboard Flight Controller / `SimWorld`)** and **Tier 2 (Autonomous Exploration Pilot `hm3d_pilot` running onboard or on a nearby companion device over Wi-Fi)**.

`hm3d_pilot` **never** receives `house_spec.json` or `ground_truth/`. It operates strictly on live transmitted sensor telemetry, video frames, and its own hardware calibration.

---

## 1. Dual-Channel QoS Architecture

To match real Wi-Fi companion drones (e.g., PX4 MAVLink Offboard + video stream), `DroneLink` separates control/telemetry from heavy camera frames:

### Channel A — Priority Control & Light Telemetry (`10 Hz`)
* **Drone → Pilot (`SensorPacket`):**
  * `seq` (`uint64`), `timestamp_s` (`double`), `flight_state` (`ON_GROUND`, `TAKEOFF`, `AIRBORNE`, `FAILSAFE_HOVER`, `FAILSAFE_LAND`, `LANDED`)
  * `lidar_360`: 360 range readings (`meters`, `-1.0` invalid) + per-beam status (`0=valid`, `1=out_of_range`, `2=glass_passthrough`, `3=grazing_dropout`)
  * `tof_vertical`: `[down_m, up_m]` + status flags
  * `imu`: noisy `accel_body_mps2`, `gyro_body_rps`, `attitude_rpy_rad`
  * `estimated_vel_body_mps`: noisy onboard optical-flow/body velocity estimate
* **Pilot → Drone (`ControlSetpoint`):**
  * `heartbeat_seq` (`uint64`), `ack_sensor_seq` (`uint64`)
  * `mode_cmd`: `HOLD`, `TAKEOFF`, `VELOCITY`, `LAND`
  * `vx_body_mps`, `vy_body_mps`, `vz_world_mps`, `yaw_rate_rps`
  * `capture_rgb` (`bool`): requests an RGB video frame on Channel B for visual coverage and Capture Bundle recording

### Channel B — Synced Video Frame Stream (`frames/cam0`)
* **Drone → Pilot (`VideoFramePacket`):**
  * `seq` (`uint64`), `timestamp_s` (`double`), `camera_id`, `width`, `height`, lossless RGB8 payload (streamed over TCP/pipe when `capture_rgb` is set or on periodic keyframe ticks).
  * The pilot machine uses incoming frames for live visual-coverage confirmation and records `sensor_stream/` locally onto its own storage.

---

## 2. Onboard Safety Shield & Failsafes (Tier 1, Always Active)

Regardless of Wi-Fi latency, packet drops, or pilot bugs, the onboard flight controller enforces two hard safety layers:

1. **Heartbeat Watchdog (`COM_OF_LOSS_T`):**
   * `link_loss_hover_s = 0.5 s` (5 ticks @ 10 Hz): missing/stale setpoints immediately switch the drone to `FAILSAFE_HOVER` (zero velocity).
   * `link_loss_land_s = 2.0 s` (20 ticks @ 10 Hz): sustained blackout switches the drone to `FAILSAFE_LAND` (`vz = -0.35 m/s` until `tof_down <= 0.10 m`).
   * Resuming valid heartbeats recovers cleanly to `AIRBORNE` if not yet landed.
2. **Raw-LiDAR Reflexive Safety Shield:**
   * Inspects raw live `lidar_360` and `tof_vertical` beams before integrating motion.
   * Any horizontal velocity component directed toward an obstacle within `drone_radius_m + 0.22 m` is clamped/repelled outward; vertical velocity is similarly clamped within `0.30 m` of the ceiling or (when airborne) `0.25 m` of the floor.

---

## 3. Transport Modes

Both C++20 and Rust engines support two transports implementing the exact same packet schema:

1. **In-Process Deterministic Link (CI & Regression Tests):**
   * `hm3d_sim --spec <house.json> --preset <preset.json> --out <dir> --seed <u64> --autonomous [--wifi-drop <0..1>] [--wifi-latency-ticks <N>] [--wifi-blackout <start_s:dur_s>]`
2. **Live Localhost TCP Socket Link (Companion-Over-Wi-Fi Emulation):**
   * Process 1 (Drone): `hm3d_sim --spec <house.json> --preset <preset.json> --serve-port <port> --seed <u64> [--gt-out <dir>]`
   * Process 2 (Blind Pilot): `hm3d_pilot --connect 127.0.0.1:<port> --out <pilot_capture_dir>`
   * Wire framing: length-prefixed (`uint32` little-endian) messages over TCP (`'C'` = calibration JSON, `'S'` = sensor telemetry JSON, `'V'` = raw RGB video packet, `'K'` = control setpoint JSON, `'E'` = end-of-mission).
