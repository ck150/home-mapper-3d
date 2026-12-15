# Milestone 5 — Smart Home Planning & Execution (Placeholder)

An open-ended, extensible milestone track built on top of the reconstructed 3D digital twin and native BVH spatial raycaster, designed to branch into multiple follow-on milestones:

- **Starting Milestone (5A) — Optimal CCTV Camera Placement:** Classical geometric optimization over candidate wall/corner mount poses (position, yaw, pitch, FoV) using 3D BVH visibility raycasting to suggest camera placements that maximize effective coverage and minimize blind spots across rooms and entryways.
- **Future Extensions (5B+):**
  - Multi-device placement recommendations (Wi-Fi access points, mmWave presence sensors, lighting, HVAC) accounting for occlusion and multi-wall RF attenuation.
  - Deterministic virtual IoT execution runtime (in-process discrete-event bus, optional pre-installed Redis / SQLite bridge) and formal state-space rule verification (deadlock & oscillation cycle detection).
