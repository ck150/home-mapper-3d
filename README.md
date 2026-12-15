# Home Mapper 3D

An end-to-end, locally executed **Drone-to-3D Home Automation Digital Twin** pipeline built purely with classical computer vision, computational geometry, and deterministic physics.

> **Status:** Architecture & Design Phase (Pre-Milestone 1)

## Vision

Ingest a simulated indoor drone video feed of a multi-room house, reconstruct a clean, metric-accurate 3D architectural model from that footage, and load it into an interactive 3D spatial engine. Inside the resulting digital twin, users can place virtual smart-home hardware (CCTV cameras, mmWave presence sensors, Wi-Fi access points, lights, HVAC) to simulate physical coverage, blind spots, and multi-wall signal attenuation, and execute a local virtual IoT state machine to verify automation rules against deadlocks or oscillating states.

## Hard Constraints

1. **Zero ML / AI Inference:** Every stage—feature extraction, pose estimation, 3D reconstruction, plane fitting, and spatial analysis—uses purely classical computer vision, computational geometry, and deterministic math/physics. No neural depth estimators, learned feature matchers, or ML libraries.
2. **100% Synthetic & Local:** All house geometry, drone footage, camera telemetry, and IoT device states are synthetically generated and executed locally. No live home networks or external cloud dependencies.
3. **Verifiable Engineering Over Demos:** Every major subsystem ships with an automated test harness and quantitative error metrics (e.g., comparing reconstructed wall geometry in centimeters and camera poses in millimeters/degrees against the simulator's ground truth).

## Pipeline Architecture

All subsystems communicate through explicit, versioned on-disk contracts so each stage can be swapped, benchmarked, and verified independently:

```mermaid
flowchart LR
    Spec["house_spec.json\n(Parametric Rooms, Walls, Materials)"] --> M1["Milestone 1\nSimulated Drone & GT Exporter"]
    M1 --> Bundle["Capture Bundle\n(Frames, Intrinsics, GT Poses & Depth, GT Mesh)"]
    Bundle --> M2["Milestone 2\nClassical 3D Reconstruction & Metric Eval"]
    M2 --> Model["Reconstructed Model\n(Architectural Mesh + Semantic Walls)"]
    Model --> M3["Milestone 3\n3D Digital Twin & Spatial Raycasting"]
    M3 --> M4["Milestone 4\nVirtual IoT Broker & Rule Verifier"]
```

### Core Subsystems

1. **Milestone 1 — Simulated Drone & Ground-Truth Exporter:** Compiles a canonical `house_spec.json` (walls with thickness and material tags, doorway/window openings, obstacles, textures) into deterministic indoor flight footage, exact camera intrinsics/extrinsics, exact linear depth maps, and semantic/mesh ground truth.
2. **Milestone 2 — Classical 3D Reconstruction:** Recovers camera trajectories and clean metric architectural geometry via classical keyframe selection, SfM/stereo depth, and structure-aware geometric fitting (RANSAC plane extraction, Manhattan/Atlanta normal snapping, piecewise-planar meshing), verified quantitatively against ground truth.
3. **Milestone 3 — 3D Digital Twin & Spatial Raycasting:** Renders the reconstructed house with cutaway views and performs pure-geometry 3D raycasting for camera FoV frustums, line-of-sight occlusion, and material-aware RF/mmWave attenuation.
4. **Milestone 4 — Virtual IoT & Rule Verification:** Drives simulated sensors and actuators over a local broker and runs deterministic state-machine verification to catch automation deadlocks, race conditions, and oscillating feedback loops.

### Canonical Coordinate Convention

To prevent silent axis/handedness mismatches across rendering, CV, and spatial analysis:

- **World Frame:** Right-handed, `+Z` up, units in meters.
- **Camera Frame:** OpenCV pinhole convention (`+X` right, `+Y` down, `+Z` forward).
- **Pose Representation:** Explicit `4x4` SE(3) transforms `T_world_from_cam` paired with calibrated pinhole intrinsics `K` and Brown-Conrady distortion parameters.

## Hardest Technical Risks & Planned Mitigations

| Risk | Why It Breaks Naive Pipelines | Planned Mitigation |
| :--- | :--- | :--- |
| **Monocular Scale Ambiguity** | Pure monocular RGB video is only reconstructable up to an unknown global scale factor—centimeter metrics are impossible without a metric prior. | Explicitly choose a deterministic metric source in Milestone 1 (synchronized stereo rig or known-size takeoff AprilTag/ChArUco board). |
| **Textureless Drywall** | Classical descriptors (SIFT/ORB/AKAZE) and patch-based MVS fail on flat, low-contrast interior walls. | Support a configurable procedural texture difficulty ladder in Milestone 1, and use structure-aware plane fitting / piecewise-planar reconstruction rather than raw MVS meshing alone. |
| **Doorway Choke Points & Pure Rotation** | Yawing in place or pivoting through narrow doorways collapses triangulation parallax and fractures incremental SfM. | Use wide-angle indoor optics (90°–110° hFoV), parallax-preserving loop-closing splines, plus adversarial trajectories to test keyframe filtering. |
| **CPU-Only / Zero-Swap Hardware** | No CUDA eliminates GPU PatchMatch MVS (e.g., COLMAP dense stereo, AliceVision DepthMap); 15 GiB RAM with 0 swap risks OOM on unthrottled workloads. | Process curated, sharp keyframes (80–200 frames) with CPU-friendly classical engines (COLMAP CPU sparse + OpenMVS CPU, OpenMVG, or Stereo SGBM + TSDF/planes). |
| **Ground-Truth Verification** | Raw triangle soups make semantic wall/doorway accuracy metrics brittle. | Compile everything from a single parametric `house_spec.json` and export exact per-frame GT depth alongside semantic wall/opening metadata to decouple pose, depth, and meshing errors. |

## Milestone 1: Simulator Tech Stack Options

Three candidate architectures are under evaluation for Milestone 1:

| Option | Approach | Strengths | Trade-offs |
| :--- | :--- | :--- | :--- |
| **Option A *(Recommended)*** | **Custom Headless Python + ModernGL/EGL** | Renders 500 frames @ 720p in seconds on Intel Iris Xe; exact pinhole/distortion/depth math; bit-exact determinism; tiny footprint (<500 MB RAM); native `pytest` integration. | Simpler lighting model (PBR-lite / shadow maps) compared to full global illumination. |
| **Option B** | **Headless Blender (`bpy` + EEVEE Next)** | Photorealistic lighting, soft shadows, indirect bounce, realistic motion blur, mature procedural shaders. | Heavy ~1 GB binary; embedded Python hurts test ergonomics; Cycles CPU is too slow and headless EEVEE on Intel Linux can require display/Vulkan workarounds. |
| **Option C** | **Godot 4 (Scripted Runtime)** | Fast real-time PBR and potential reuse for Milestone 3 interactive digital twin UI. | Clunky deterministic frame-stepping, raw depth readback, and CI testing; splits language stack and risks coupling simulator assumptions to the viewer. |

### Proposed Milestone 1 Scope & Verification Criteria

1. **Parametric Multi-Room Schema & Compiler:** 3–4 room house with wall thicknesses, RF material tags (`drywall`, `concrete`, `wood`, `glass`), doorways, baseboards/doorframes, simple obstacles, and configurable procedural textures (difficulty levels 0–2).
2. **Deterministic Trajectory & Sensor Model:** Collision-checked, parallax-preserving $C^2$ spline traversing all rooms with loop closure, exact intrinsics `K`, optional distortion, sub-frame motion blur, and sensor noise.
3. **Standardized Capture Bundle:** Outputs `frames/`, `depth_gt/`, `camera.json`, `trajectory_gt.json`, and `ground_truth/` (`walls.json`, `openings.json`, `house_gt.ply`).
4. **Automated `pytest` Verification Harness:**
   - **Determinism:** Identical seed produces byte-identical poses and pixel-identical renders.
   - **Reprojection Consistency:** Projected 3D corners/fiducials match rendered pixels to `< 0.5 px` and exact GT depth to `< 1 mm`.
   - **Flight Safety & Parallax:** Minimum wall clearance $\ge r_{\text{drone}}$, bounded kinematics, and sufficient inter-keyframe translation baseline.
   - **Metric Mesh Audit:** Exported GT wall and doorway dimensions match `house_spec.json` to `< 1e-6 m`.

## Open Architecture Decisions

Before writing Milestone 1 code, the following four decisions are being finalized:

1. **Metric Scale Strategy:** Synchronized stereo camera pair vs. monocular camera + known-size takeoff AprilTag/ChArUco board.
2. **Milestone 1 Renderer:** Option A (Headless Python + ModernGL/EGL) vs. Blender (Option B) vs. Godot 4 (Option C).
3. **Language Split:** Python for Milestone 1 & test harnesses + C++ classical CV engines for Milestones 2–3, vs. C++ from day one.
4. **Dependency Packaging:** Local Python virtualenv (`apt` / `uv`) vs. Docker containers.

## Target Local Hardware Baseline

- **OS:** Linux Mint 22.3 (Ubuntu 24.04 Noble base, x86_64)
- **CPU:** Intel Core i7-1165G7 (4C / 8T, AVX2 + AVX-512)
- **GPU:** Intel Iris Xe integrated (Mesa OpenGL/EGL + Vulkan 1.3; **no CUDA**)
- **Memory:** 15 GiB RAM (0 B swap)

## License

MIT License — see [LICENSE](LICENSE).
