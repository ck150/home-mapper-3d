# Home Mapper 3D

An end-to-end, locally executed **Drone-to-3D Home Automation Digital Twin** pipeline built purely with classical computer vision, computational geometry, and deterministic physics.

> **Status:** Barebone Scaffold Complete — Ready for Milestone 1 Implementation

## Vision & Two-Part Separation

In real deployments, indoor mapping drones fly through a house capturing **RGB camera feeds**, **directional IR/ToF wall-distance sensors**, and **noisy IMU telemetry**, writing the capture to storage in a predefined format. Our core **3D-Modeller Engine** ingests that stored capture and outputs a clean, metric-accurate 3D architectural model for spatial coverage analysis (CCTV, mmWave, Wi-Fi/RF attenuation) and virtual IoT rule verification.

Because we do not have physical drones yet, the project is cleanly split into two decoupled parts connected strictly by an on-disk **Capture Bundle Contract**:

1. **Part 1 — Synthetic Drone Simulator *(stand-in for a real drone)*:** Compiles a parametric `house_spec.json` into a virtual 3D house, flies a deterministic multi-room flight path, renders RGB camera frames, fires physical IR distance rays + noisy IMU telemetry into `sensor_stream/`, and exports exact `ground_truth/` strictly for automated grading.
2. **Part 2 — The 3D-Modeller Engine *(the core product)*:** Reads **only** `sensor_stream/`—blind to whether it came from our simulator or a real drone's SD card—and reconstructs a metric 3D architectural model, verified in centimeters against `ground_truth/`.

## Hard Constraints & Target Desktop Environment

1. **Zero ML / AI Inference:** Purely classical CV, computational geometry, and deterministic math/physics.
2. **100% Synthetic & Offline-Buildable:** Built and verified on a constrained Linux desktop (**4 CPU cores, 16 GB RAM, >200 GB disk, no internet, no GPU, no Docker, no `apt-get`, no native desktop GUI toolkits, partial offline package mirrors**).
3. **Minimal Vendored Dependencies:** Zero external dependencies by default across C++20, Rust, and the Python 3.12 test harness; tiny vendored libraries go in `third_party/` only when clearly justified.
4. **Verifiable Engineering Over Demos:** Shared conformance tests, quantitative error metrics, and cross-engine differential verification.

## Pipeline Architecture

```mermaid
flowchart LR
    Spec["specs/houses/*.json\n+ specs/presets/*.json"] --> M1["Part 1 (Milestone 1)\nCPU BVH Drone Simulator\n(C++20 & Rust in parallel)"]
    M1 --> Bundle["Capture Bundle\nsensor_stream/ | ground_truth/"]
    Bundle -- "sensor_stream/ ONLY" --> M2["Part 2 (Milestone 2)\nClassical 3D-Modeller Engine"]
    Bundle -. "ground_truth/ ONLY" .-> Eval["Conformance & Metric Evaluator"]
    M2 --> Model["Reconstructed 3D House\n(Watertight Mesh + Semantic Walls)"]
    Model --> Eval
    Model --> M3["Milestone 3\nNode 22 + Chrome/Playwright\n3D Digital Twin & RF Raycaster"]
    M3 --> M4["Milestone 4\nVirtual IoT State Machine\n& Rule Verifier"]
```

## Locked Architectural Decisions

| Area | Decision | Details |
| :--- | :--- | :--- |
| **Dual Native Engines** | **C++20 (`CMake`) & Rust (`Cargo`) in parallel** | Both implement the exact same CLI and Capture Bundle contracts and are cross-checked by a shared differential test suite (`tests/conformance/test_differential.py`) to compare correctness, speed, and ergonomics over time. |
| **Sensor Rig Contract** | **Generic ray-table IR schema + Preset 1** | Calibrated `cameras[]` + arbitrary body-frame IR ray tables (`ir_sensors[]`) + noisy IMU. **Preset 1:** Front wide-angle RGB camera + 360° planar IR LiDAR + up/down ToF beams + noisy IMU. |
| **Part 1 Renderer** | **Unified CPU BVH Raytracer *(extensible)*** | Reuses the exact same BVH as IR LiDAR beams and Milestone 3 spatial/RF raycasting. Abstracted behind a `CameraRenderer` interface/trait so a **CPU Z-Buffer Scanline Rasterizer** can drop in later if polygon counts grow. |
| **Storage Format** | **Self-Describing Directory Bundle** | `manifest.json`, strict `sensor_stream/` (lossless PNG frames, `calibration.json`, `ir_scans.jsonl`, `imu_telemetry.jsonl`) vs. `ground_truth/` (`house_spec.json`, `walls.json`, `openings.json`, `house_gt.ply`, `trajectory_gt.jsonl`, raw float32 `.f32` depth). See [schemas/capture_bundle.md](schemas/capture_bundle.md). |
| **Offline Dependencies** | **Minimal vendoring in `third_party/`** | Zero external deps by default (mirror-proof builds); vendor minimal permissive code under `third_party/` only when clearly justified. |

## Repository Structure

```text
home-mapper-3d/
├── Makefile                        # Unified build, unit test, conformance & differential test entrypoint
├── schemas/                        # Versioned JSON schemas & authoritative Capture Bundle contract
│   ├── capture_bundle.md
│   ├── house_spec.schema.json
│   └── sensor_preset.schema.json
├── specs/                          # Checked-in test houses & sensor rig presets
│   ├── houses/single_room_cuboid.json   # Milestone 1 Scenario 1: 5x4x2.7m light-yellow room + brown door + grey window
│   ├── houses/apartment_4room.json      # Next scenario: 4-room multi-doorway apartment
│   └── presets/preset1_lidar360.json
├── engines/
│   ├── cpp/                        # Option 1: C++20 + CMake (hm3d_sim, hm3d_reconstruct, CTest)
│   └── rust/                       # Option 2: Rust 2021 + Cargo (hm3d_sim, hm3d_reconstruct, cargo test)
├── third_party/                    # Minimal vendored dependencies (empty by default)
├── tests/
│   └── conformance/                # Shared pure Python 3.12 stdlib conformance & C++-vs-Rust diff tests
├── viewer/                         # Milestone 3 placeholder (Node 22 + Chrome/Playwright digital twin)
└── iot/                            # Milestone 4 placeholder (Virtual IoT & rule verifier)
```

## Quick Start

```bash
# Build available engines (C++20 always; Rust automatically when cargo is installed)
make build

# Run C++ unit tests, Rust unit tests, Capture Bundle conformance tests, and C++-vs-Rust differential tests
make test

# Run the simulator CLI on Scenario 1 (single cuboid room, inward-across orbit, 37 frames)
./build/cpp/hm3d_sim \
  --spec specs/houses/single_room_cuboid.json \
  --preset specs/presets/preset1_lidar360.json \
  --out /tmp/hm3d_single_room \
  --seed 42
```

## Roadmap

- [x] **Phase 0 — Architecture, Contracts & Barebone Scaffold:** Dual C++20/Rust CLI skeletons, BVH raycaster foundation, lossless PNG/depth writers, schemas, and shared conformance/differential harness.
- [x] **Milestone 1 (Scenario 1) — Single-Room Cuboid Simulator:** Parametric house compiler (light-yellow walls, recessed brown closed door, framed grey glass window, wood floor, ceiling), inward-across collision-checked 360° orbit, multithreaded Brown-Conrady BVH raytracer, 360° IR LiDAR (with glass pass-through & grazing dropout) + vertical ToF + noisy IMU, and automated reprojection/color/depth/IR verification.
- [ ] **Milestone 1 (Scenario 2) — Multi-Room Apartment Simulator:** Extend smooth $C^2$ multi-room spline trajectories through open doorways (`apartment_4room.json`) with furniture obstacles and motion-blur subframes.
- [ ] **Milestone 2 — Classical 3D-Modeller Engine:** Fuse `sensor_stream/` (IR scans + ToF + RGB visual odometry + IMU) via scan matching, loop-closure pose graph optimization, free-space ray carving, and RANSAC plane fitting into a watertight cm-accurate architectural mesh.
- [ ] **Milestone 3 — 3D Digital Twin & Spatial Raycasting:** Interactive Node 22 + Chrome cutaway viewer backed by our native BVH raycaster for camera FoV, occlusion, and multi-wall RF/mmWave attenuation, verified via Playwright.
- [ ] **Milestone 4 — Virtual IoT & Rule Verification:** Deterministic simulated smart-home event bus + formal state-space checker for deadlocks and oscillating automation rules.

## License

MIT License — see [LICENSE](LICENSE).
