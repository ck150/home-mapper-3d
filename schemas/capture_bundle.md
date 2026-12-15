# Capture Bundle & CLI Contract (`v0.1.0`)

This document is the authoritative contract between **Part 1 (Synthetic Drone Simulator / future real drone capture)**, **Part 2 (3D-Modeller Engine)**, and the **Conformance & Differential Test Harness**.

Both the C++20 engine (`engines/cpp`) and the Rust engine (`engines/rust`) must implement this specification identically.

---

## 1. Canonical Coordinate Conventions

All numeric units are **SI** (meters, radians, seconds, kilograms).

| Frame | Handedness | Axes | Notes |
| :--- | :--- | :--- | :--- |
| **World (`W`)** | Right-handed | `+X` East, `+Y` North, `+Z` Up | Floor sits at `Z = 0.0 m`. |
| **Drone Body (`B`)** | Right-handed (FLU) | `+X` Forward, `+Y` Left, `+Z` Up | Origin at drone center of mass. |
| **Camera (`C`)** | Right-handed (OpenCV) | `+X` Right, `+Y` Down, `+Z` Forward | Pixel `(0, 0)` is top-left; pixel centers at `(u + 0.5, v + 0.5)`. |

### Transform Naming
`T_A_from_B` is a `4x4` rigid SE(3) matrix (stored row-major as 16 floats) that maps a homogeneous point in frame `B` to frame `A`:

$$p_A = T_{A \leftarrow B}\, p_B$$

For example, a front-facing camera mounted at the drone origin with zero tilt has:
* Camera `+Z` (forward) aligned with Body `+X` (forward)
* Camera `+X` (right) aligned with Body `-Y` (right)
* Camera `+Y` (down) aligned with Body `-Z` (down)

---

## 2. Directory Layout & Strict Firewall

```text
<capture_dir>/
├── manifest.json                      # Bundle metadata, schema version, seed, engine ID
├── sensor_stream/                     # REAL-DRONE EQUIVALENT — ONLY folder Part 2 may read
│   ├── calibration.json               # Camera intrinsics/extrinsics + IR sensor ray tables
│   ├── frames/
│   │   └── <camera_id>/
│   │       └── 000000.png             # Lossless RGB PNG frames indexed sequentially
│   ├── ir_scans.jsonl                 # Timestamped IR distance readings (meters + status)
│   └── imu_telemetry.jsonl            # Timestamped noisy gyro/accel/attitude + optional drifting odom
└── ground_truth/                      # EVALUATION ONLY — FORBIDDEN to Part 2 reconstruction
    ├── house_spec.json                # Exact copy of input house specification
    ├── walls.json                     # Exact compiled semantic wall records
    ├── openings.json                  # Exact compiled doorway & window records
    ├── house_gt.ply                   # Exact watertight ground-truth triangle mesh (meters)
    ├── trajectory_gt.jsonl            # Exact noiseless SE(3) poses per timestamp
    └── depth_gt/
        └── <camera_id>/
            └── 000000.f32             # Row-major little-endian float32 linear Z-depth (meters; NaN = no hit)
```

### Firewall Rule
`hm3d_reconstruct` accepts `--input <capture_dir>/sensor_stream` and **must never access** `../ground_truth/`. Automated tests verify this by copying `sensor_stream/` into an isolated temp directory before running reconstruction.

---

## 3. File Formats

### 3.1 `manifest.json`
```json
{
  "schema_version": "0.1.0",
  "engine": "cpp|rust",
  "engine_version": "0.1.0",
  "renderer": "cpu_bvh_raytracer",
  "seed": 42,
  "house_id": "apartment_4room",
  "preset_id": "preset1_lidar360",
  "coordinate_convention": {
    "world": "ENU_Z_UP_METERS",
    "body": "FLU_X_FORWARD_Z_UP",
    "camera": "OPENCV_X_RIGHT_Y_DOWN_Z_FORWARD"
  },
  "counts": {
    "frames": 0,
    "ir_scans": 0,
    "imu_samples": 0
  }
}
```

### 3.2 `sensor_stream/calibration.json`
Contains:
* `cameras[]`: `id`, `width`, `height`, `intrinsics` (`fx`, `fy`, `cx`, `cy`), `distortion` (`model: "brown_conrady"`, `k1`, `k2`, `p1`, `p2`, `k3`), and `T_body_from_cam` (16 floats, row-major).
* `ir_sensors[]`: Generic ray-table representation:
  * `id`, `kind`, `rate_hz`, `min_range_m`, `max_range_m`, `range_noise_sigma_m`
  * `rays[]`: array of `{ "origin_body": [x, y, z], "dir_body": [dx, dy, dz] }` (unit vectors in Body frame `B`).
* `imu`: `rate_hz`, noise parameters, and `T_body_from_imu`.

### 3.3 `sensor_stream/ir_scans.jsonl`
One JSON object per sensor scan timestamp:
```json
{
  "seq": 0,
  "timestamp_s": 0.0,
  "sensor_id": "lidar_360",
  "ranges_m": [2.41, 2.45, -1.0],
  "status": [0, 0, 1]
}
```
Status codes: `0 = valid_hit`, `1 = out_of_range`, `2 = glass_passthrough`, `3 = grazing_dropout`. Invalid readings store `-1.0`.

### 3.4 `sensor_stream/imu_telemetry.jsonl`
One JSON object per IMU sample:
```json
{
  "seq": 0,
  "timestamp_s": 0.0,
  "accel_body_mps2": [0.01, -0.02, 9.81],
  "gyro_body_rps": [0.0, 0.0, 0.12],
  "attitude_rpy_rad": [0.002, -0.001, 0.45],
  "drifting_odom_world_m": [1.80, 1.50, 1.35]
}
```

### 3.5 `ground_truth/trajectory_gt.jsonl`
One JSON object per captured frame timestamp:
```json
{
  "seq": 0,
  "timestamp_s": 0.0,
  "T_world_from_body": [1,0,0,1.8, 0,1,0,1.5, 0,0,1,1.35, 0,0,0,1],
  "cameras": {
    "cam0": {
      "T_world_from_cam": [0,0,1,1.8, -1,0,0,1.5, 0,-1,0,1.35, 0,0,0,1]
    }
  }
}
```

---

## 4. Unified CLI Contract

Both C++20 and Rust engines expose identical command-line interfaces:

### Simulator (`hm3d_sim`)
```bash
hm3d_sim --spec <house_spec.json> \
         --preset <sensor_preset.json> \
         --out <capture_dir> \
         --seed <uint64> \
         [--renderer cpu_bvh_raytracer] \
         [--dry-run]
```
* Exit code `0` on success, non-zero on invalid spec/preset/args.
* Deterministic: identical inputs + `--seed` must produce byte-identical outputs across runs.

### 3D-Modeller (`hm3d_reconstruct`) — Milestone 2
```bash
hm3d_reconstruct --input <capture_dir/sensor_stream> --out <model_dir>
```
