"""Milestone 2 Autonomous Drone Pilot Conformance Tests (Pure Python 3.12 stdlib).

Verifies:
1. Blind autonomous floor-takeoff, mapping, visual coverage, and landing in Single-Room Cuboid.
2. Online Olson CSM localization accuracy vs hidden ground truth.
3. Wi-Fi packet drop + latency resilience.
4. Sustained Wi-Fi blackout onboard Heartbeat Watchdog failsafe (Hover -> Land, 0 collisions).
5. Separate-process localhost TCP companion execution (hm3d_sim --serve-port <-> hm3d_pilot --connect).
"""

from __future__ import annotations

import json
import math
import socket
import subprocess
import tempfile
import unittest
from pathlib import Path

from test_bundle_contract import (
    ENGINES,
    PRESET_PATH,
    REPO_ROOT,
    available_engines,
    decode_and_validate_png,
    project_world_point_opencv,
)

FLOOR_SPAWN_SPEC = REPO_ROOT / "specs" / "houses" / "single_room_floor_spawn.json"

PILOT_BINS = {
    "cpp": REPO_ROOT / "build" / "cpp" / "hm3d_pilot",
    "rust": REPO_ROOT / "engines" / "rust" / "target" / "release" / "hm3d_pilot",
}


def find_free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def compute_gt_four_wall_coverage(gt_traj_path: Path, cal_path: Path) -> tuple[float, bool, bool]:
    cal = json.loads(cal_path.read_text())["cameras"][0]
    gt_rgb = [
        json.loads(line)
        for line in gt_traj_path.read_text().splitlines()
        if json.loads(line).get("has_rgb", False)
    ]
    wall_pts: list[tuple[float, float, float]] = []
    for i in range(50):
        x = 0.15 + 4.70 * i / 49.0
        wall_pts.append((x, 0.08, 1.35))
        wall_pts.append((x, 3.92, 1.35))
    for i in range(40):
        y = 0.15 + 3.70 * i / 39.0
        wall_pts.append((0.08, y, 1.35))
        wall_pts.append((4.92, y, 1.35))

    def visible(pt: tuple[float, float, float]) -> bool:
        for rec in gt_rgb:
            t_wc = rec["cameras"]["cam0"]["T_world_from_cam"]
            try:
                u, v, zc = project_world_point_opencv(pt, t_wc, cal)
            except AssertionError:
                continue
            if 0.4 < zc < 5.0 and 10 <= u < cal["width"] - 10 and 10 <= v < cal["height"] - 10:
                return True
        return False

    seen = sum(1 for p in wall_pts if visible(p))
    door_seen = visible((1.25, 3.98, 1.05))
    win_seen = visible((3.40, 3.992, 1.55))
    return seen / len(wall_pts), door_seen, win_seen


class TestMilestone2AutonomousPilot(unittest.TestCase):
    def test_blind_single_room_exploration_and_csm_accuracy(self) -> None:
        engines = available_engines()
        self.assertTrue(engines, "No compiled engine binaries found.")

        for eng in engines:
            with self.subTest(engine=eng):
                sim_bin = ENGINES[eng]["sim"]
                with tempfile.TemporaryDirectory(prefix=f"hm3d_m2_{eng}_") as tmp:
                    out_dir = Path(tmp) / "auto_run"
                    res = subprocess.run(
                        [
                            str(sim_bin),
                            "--spec",
                            str(FLOOR_SPAWN_SPEC),
                            "--preset",
                            str(PRESET_PATH),
                            "--out",
                            str(out_dir),
                            "--seed",
                            "42",
                        ],
                        capture_output=True,
                        text=True,
                        check=False,
                    )
                    self.assertEqual(res.returncode, 0, msg=res.stderr)

                    world_sum = json.loads((out_dir / "sim_world_summary.json").read_text())
                    pilot_met = json.loads((out_dir / "pilot_metrics.json").read_text())

                    # 1. Safety & clean autonomous landing
                    self.assertEqual(world_sum["collision_count"], 0)
                    self.assertGreaterEqual(world_sum["min_wall_clearance_m"], 0.25)
                    self.assertEqual(world_sum["final_state"], "LANDED")
                    self.assertLess(world_sum["final_pos_world"][2], 0.12)
                    self.assertTrue(pilot_met["mission_complete"])
                    self.assertAlmostEqual(pilot_met["estimated_ceiling_height_m"], 2.70, delta=0.04)

                    # 2. Online CSM localization accuracy & strict room containment (no glass-window exit!)
                    gt_lines = [
                        json.loads(l)
                        for l in (out_dir / "ground_truth" / "trajectory_gt.jsonl").read_text().splitlines()
                    ]
                    pt_lines = [
                        json.loads(l)
                        for l in (out_dir / "pilot_trajectory.jsonl").read_text().splitlines()
                    ]
                    sx, sy, syaw = 1.05, 1.05, 0.35
                    cs, sn = math.cos(syaw), math.sin(syaw)
                    pos_errs = []
                    yaw_errs = []
                    for g, p in zip(gt_lines, pt_lines[1:]):
                        m = g["T_world_from_body"]
                        gx, gy = m[3], m[7]
                        self.assertTrue(0.25 < gx < 4.75 and 0.25 < gy < 3.75, msg=f"Out of room: {(gx, gy)}")
                        gyaw = math.atan2(m[4], m[0])
                        px = sx + cs * p["x"] - sn * p["y"]
                        py = sy + sn * p["x"] + cs * p["y"]
                        pyaw = syaw + p["yaw"]
                        pos_errs.append(math.hypot(gx - px, gy - py))
                        dy = (gyaw - pyaw + math.pi) % (2.0 * math.pi) - math.pi
                        yaw_errs.append(abs(math.degrees(dy)))

                    rmse_m = math.sqrt(sum(e * e for e in pos_errs) / len(pos_errs))
                    mean_yaw_deg = sum(yaw_errs) / len(yaw_errs)
                    self.assertLess(rmse_m, 0.06, msg=f"CSM RMSE too high: {rmse_m:.4f} m")
                    self.assertLess(mean_yaw_deg, 2.0, msg=f"CSM yaw error too high: {mean_yaw_deg:.2f} deg")

                    # 3. Independent GT 4-wall + brown door + grey window RGB coverage
                    cov, door_seen, win_seen = compute_gt_four_wall_coverage(
                        out_dir / "ground_truth" / "trajectory_gt.jsonl",
                        out_dir / "sensor_stream" / "calibration.json",
                    )
                    self.assertGreaterEqual(cov, 0.95, msg=f"GT 4-wall RGB coverage={cov:.3f}")
                    self.assertTrue(door_seen, "Brown closed door was not observed in RGB frames")
                    self.assertTrue(win_seen, "Grey window was not observed in RGB frames")

                    # 4. Verify pilot recorded valid PNG frames onto sensor_stream/
                    pngs = sorted((out_dir / "sensor_stream" / "frames" / "cam0").glob("*.png"))
                    self.assertEqual(len(pngs), pilot_met["rgb_frames_received"])
                    self.assertGreaterEqual(len(pngs), 10)
                    w, h, _ = decode_and_validate_png(pngs[0])
                    self.assertEqual((w, h), (640, 480))

    def test_wifi_packet_loss_and_blackout_failsafes(self) -> None:
        engines = available_engines()
        for eng in engines:
            with self.subTest(engine=eng):
                sim_bin = ENGINES[eng]["sim"]
                with tempfile.TemporaryDirectory(prefix=f"hm3d_wifi_{eng}_") as tmp:
                    # A. 10% packet drop + 100ms latency -> still completes safely with >= 95% coverage
                    out_deg = Path(tmp) / "degraded"
                    r1 = subprocess.run(
                        [
                            str(sim_bin),
                            "--spec",
                            str(FLOOR_SPAWN_SPEC),
                            "--preset",
                            str(PRESET_PATH),
                            "--out",
                            str(out_deg),
                            "--seed",
                            "42",
                            "--wifi-drop",
                            "0.10",
                            "--wifi-latency-ticks",
                            "1",
                        ],
                        capture_output=True,
                        text=True,
                        check=False,
                    )
                    self.assertEqual(r1.returncode, 0, msg=r1.stderr)
                    ws1 = json.loads((out_deg / "sim_world_summary.json").read_text())
                    self.assertEqual(ws1["collision_count"], 0)
                    self.assertEqual(ws1["final_state"], "LANDED")
                    cov, door_seen, win_seen = compute_gt_four_wall_coverage(
                        out_deg / "ground_truth" / "trajectory_gt.jsonl",
                        out_deg / "sensor_stream" / "calibration.json",
                    )
                    self.assertGreaterEqual(cov, 0.95)
                    self.assertTrue(door_seen and win_seen)

                    # B. Sustained 8s Wi-Fi blackout mid-flight -> Watchdog triggers Hover -> Land safely
                    out_blk = Path(tmp) / "blackout"
                    r2 = subprocess.run(
                        [
                            str(sim_bin),
                            "--spec",
                            str(FLOOR_SPAWN_SPEC),
                            "--preset",
                            str(PRESET_PATH),
                            "--out",
                            str(out_blk),
                            "--seed",
                            "42",
                            "--wifi-blackout",
                            "4.0:8.0",
                        ],
                        capture_output=True,
                        text=True,
                        check=False,
                    )
                    self.assertEqual(r2.returncode, 0, msg=r2.stderr)
                    ws2 = json.loads((out_blk / "sim_world_summary.json").read_text())
                    self.assertEqual(ws2["collision_count"], 0)
                    self.assertGreater(ws2["failsafe_hover_ticks"], 0)
                    self.assertGreater(ws2["failsafe_land_ticks"], 0)
                    self.assertEqual(ws2["final_state"], "LANDED")

    def test_separate_process_tcp_companion_link(self) -> None:
        engines = available_engines()
        for eng in engines:
            pilot_bin = PILOT_BINS[eng]
            if not pilot_bin.exists():
                continue
            with self.subTest(engine=eng):
                sim_bin = ENGINES[eng]["sim"]
                port = find_free_port()
                with tempfile.TemporaryDirectory(prefix=f"hm3d_tcp_{eng}_") as tmp:
                    srv_out = Path(tmp) / "drone_gt"
                    pil_out = Path(tmp) / "pilot_disk"
                    with subprocess.Popen(
                        [
                            str(sim_bin),
                            "--spec",
                            str(FLOOR_SPAWN_SPEC),
                            "--preset",
                            str(PRESET_PATH),
                            "--serve-port",
                            str(port),
                            "--out",
                            str(srv_out),
                            "--seed",
                            "42",
                        ],
                        stdout=subprocess.PIPE,
                        stderr=subprocess.PIPE,
                        text=True,
                    ) as srv:
                        try:
                            assert srv.stdout is not None
                            ready = srv.stdout.readline().strip()
                            self.assertIn("DRONE_TCP_READY", ready)

                            pil = subprocess.run(
                                [str(pilot_bin), "--connect", f"127.0.0.1:{port}", "--out", str(pil_out)],
                                capture_output=True,
                                text=True,
                                timeout=30,
                                check=False,
                            )
                            srv.wait(timeout=10)
                            self.assertEqual(pil.returncode, 0, msg=pil.stderr)
                            self.assertEqual(srv.returncode, 0)
                        finally:
                            if srv.poll() is None:
                                srv.kill()

                    ws = json.loads((srv_out / "sim_world_summary.json").read_text())
                    pm = json.loads((pil_out / "pilot_metrics.json").read_text())
                    self.assertEqual(ws["collision_count"], 0)
                    self.assertEqual(ws["final_state"], "LANDED")
                    self.assertTrue(pm["mission_complete"])
                    cov, door_seen, win_seen = compute_gt_four_wall_coverage(
                        srv_out / "ground_truth" / "trajectory_gt.jsonl",
                        pil_out / "sensor_stream" / "calibration.json",
                    )
                    self.assertGreaterEqual(cov, 0.95)
                    self.assertTrue(door_seen and win_seen)
                    pngs = list((pil_out / "sensor_stream" / "frames" / "cam0").glob("*.png"))
                    self.assertEqual(len(pngs), pm["rgb_frames_received"])


if __name__ == "__main__":
    unittest.main()
