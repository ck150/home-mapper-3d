# Home Mapper 3D

An end-to-end, locally executed **Drone-to-3D Home Automation Digital Twin** pipeline built purely with classical computer vision, computational geometry, and deterministic physics.

> **Status:** Milestone 1 (Scenario 1) Complete — Building Milestone 2 (Autonomous Exploration Pilot)

## Vision & Architecture Split

In real deployments, an autonomous indoor mapping drone is placed on the floor of an unknown house. Running a **classical, zero-ML pilot** (either onboard or on a nearby phone/Linux box connected over Wi-Fi), the drone takes off, maps the unknown environment in real time from its **RGB camera**, **directional IR/ToF distance sensors**, and **IMU**, explores every reachable room while avoiding walls/glass/obstacles, captures full visual coverage, and returns safely to land—recording `sensor_stream/` onto storage. Afterward, our offline **3D-Modeller Engine** ingests that recorded `sensor_stream/` to produce a metric, colored 3D architectural digital twin for spatial raycasting, smart-home device placement planning, and virtual IoT execution.

```mermaid
flowchart LR
    House["Synthetic 3D House\n(house_spec.json -> BVH)"] --> M1["Milestone 1\nSimWorld + Onboard Safety Shield\n(Stand-in for Real House + Drone)"]
    M1 -- "Live Video + IR Scans + IMU\n(DroneLink / Wi-Fi)" --> M2["Milestone 2\nhm3d_pilot (100% Blind)\nSLAM + Frontiers + Visual Coverage"]
    M2 -- "Velocity / Yaw Setpoints\n+ Heartbeat" --> M1
    M2 -- "Recorded sensor_stream/" --> M3["Milestone 3\nhm3d_reconstruct\nOffline Colored 3D-Modeller"]
    M1 -. "ground_truth/ ONLY" .-> Eval["Conformance & Metric Evaluator"]
    M3 --> Eval
    M3 --> M4["Milestone 4\n3D Digital Twin & Spatial Raycasting"]
    M4 --> M5["Milestone 5+\nSmart Home Planning & Execution\n(CCTV Placement, Multi-Device Planning, IoT)"]
```

## Locked Architectural Decisions

| Area | Decision | Details |
| :--- | :--- | :--- |
| **Dual Native Engines** | **C++20 (`CMake`) & Rust (`Cargo`) in parallel** | Both implement the exact same CLI and Capture Bundle contracts and are cross-checked by a shared differential test suite (`tests/conformance/test_differential.py`) to compare correctness, speed, and ergonomics over time. |
| **Sensor Rig Contract** | **Generic ray-table IR schema + Preset 1** | Calibrated `cameras[]` + arbitrary body-frame IR ray tables (`ir_sensors[]`) + noisy IMU. **Preset 1:** Front wide-angle RGB camera + 360° planar IR LiDAR + up/down ToF beams + noisy IMU. |
| **Part 1 Renderer** | **Unified CPU BVH Raytracer *(extensible)*** | Reuses the exact same BVH as IR LiDAR beams and Milestone 4 spatial/RF raycasting. Abstracted behind a `CameraRenderer` interface/trait so a **CPU Z-Buffer Scanline Rasterizer** can drop in later if polygon counts grow. |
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
├── viewer/                         # Milestone 4 placeholder (Node 22 + Chrome/Playwright digital twin)
└── iot/                            # Milestone 5+ placeholder (Smart Home Planning & Execution)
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
- [x] **Milestone 1 (Scenario 1) — Synthetic Drone Physics & Sensor Simulator:** Parametric house compiler (light-yellow walls, recessed brown closed door, framed grey glass window, wood floor, ceiling), multithreaded Brown-Conrady BVH raytracer, 360° IR LiDAR (glass pass-through & grazing dropout) + vertical ToF + noisy IMU, and automated reprojection/color/depth/IR verification.
- [ ] **Milestone 2 — Autonomous Indoor Exploration Drone Pilot (`hm3d_pilot`):** Dual-channel `DroneLink` (in-process + localhost TCP Wi-Fi companion mode), onboard Heartbeat Watchdog + Raw-LiDAR Safety Shield, Olson (2009) Multi-Resolution Correlative Scan Matching, glass-aware log-odds occupancy grid, Felzenszwalb O(N) ESDF, FUEL-style frontier + visual wall-coverage ATSP planning, and GBPlanner2-style multi-room topological exploration.
- [ ] **Milestone 3 — Classical 3D-Modeller Engine (`hm3d_reconstruct`):** Offline fusion of recorded `sensor_stream/` into a watertight, cm-accurate colored 3D architectural mesh + semantic wall/opening JSON.
- [ ] **Milestone 4 — 3D Digital Twin & Spatial Raycasting:** Interactive Node 22 + Chrome cutaway viewer backed by our native BVH raycaster for camera FoV, occlusion, and multi-wall RF/mmWave attenuation, verified via Playwright.
- [ ] **Milestone 5 — Smart Home Planning & Execution *(Open-Ended / Extensible)*:** An extensible planning and automation track built on top of the 3D digital twin and BVH raycaster that can branch into multiple follow-on milestones. Starts by **suggesting optimal CCTV camera placements** (evaluating wall/corner mount poses, FoV frustums, occlusion, and blind spots for maximum effective coverage), and extends toward multi-device placement planning (Wi-Fi APs, mmWave sensors, lighting, HVAC), deterministic virtual IoT execution, and formal automation rule verification.

## License

MIT License — see [LICENSE](LICENSE).
