"""Shared Capture Bundle Conformance Tests (Pure Python 3.12 stdlib).

Validates Milestone 1 simulator outputs against quantitative geometry,
reprojection, color fidelity, IR/ToF accuracy, flight safety, determinism,
and sensor_stream/ground_truth firewall contracts.
"""

from __future__ import annotations

import json
import math
import os
import shutil
import statistics
import struct
import subprocess
import tempfile
import unittest
import zlib
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SINGLE_ROOM_SPEC = REPO_ROOT / "specs" / "houses" / "single_room_cuboid.json"
APARTMENT_SPEC = REPO_ROOT / "specs" / "houses" / "apartment_4room.json"
PRESET_PATH = REPO_ROOT / "specs" / "presets" / "preset1_lidar360.json"

ENGINES = {
    "cpp": {
        "sim": REPO_ROOT / "build" / "cpp" / "hm3d_sim",
        "reconstruct": REPO_ROOT / "build" / "cpp" / "hm3d_reconstruct",
    },
    "rust": {
        "sim": REPO_ROOT / "engines" / "rust" / "target" / "release" / "hm3d_sim",
        "reconstruct": REPO_ROOT / "engines" / "rust" / "target" / "release" / "hm3d_reconstruct",
    },
}


def decode_and_validate_png(path: Path) -> tuple[int, int, bytes]:
    """Validate PNG signature, CRC, IHDR, and zlib IDAT payload using stdlib only."""
    data = path.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise AssertionError(f"Invalid PNG signature in {path}")

    pos = 8
    width = height = 0
    idat_parts: list[bytes] = []
    saw_iend = False

    while pos < len(data):
        length = struct.unpack(">I", data[pos : pos + 4])[0]
        ctype = data[pos + 4 : pos + 8]
        payload = data[pos + 8 : pos + 8 + length]
        crc_expected = struct.unpack(">I", data[pos + 8 + length : pos + 12 + length])[0]
        crc_actual = zlib.crc32(ctype + payload) & 0xFFFFFFFF
        if crc_actual != crc_expected:
            raise AssertionError(f"CRC mismatch on chunk {ctype!r} in {path}")
        pos += 12 + length

        if ctype == b"IHDR":
            width, height, bit_depth, color_type, comp, filt, interlace = struct.unpack(
                ">IIBBBBB", payload
            )
            assert bit_depth == 8 and color_type == 2, f"Expected RGB8 PNG, got {bit_depth}/{color_type}"
            assert comp == 0 and filt == 0 and interlace == 0
        elif ctype == b"IDAT":
            idat_parts.append(payload)
        elif ctype == b"IEND":
            saw_iend = True
            break

    assert saw_iend, f"Missing IEND chunk in {path}"
    raw = zlib.decompress(b"".join(idat_parts))
    expected_len = height * (1 + width * 3)
    assert len(raw) == expected_len, f"Decoded scanline size mismatch: {len(raw)} != {expected_len}"
    return width, height, raw


def get_png_pixel(raw: bytes, width: int, u: int, v: int) -> tuple[int, int, int]:
    row_stride = 1 + width * 3
    off = v * row_stride + 1 + u * 3
    return raw[off], raw[off + 1], raw[off + 2]


def invert_se3(m: list[float]) -> list[float]:
    r00, r01, r02, tx = m[0], m[1], m[2], m[3]
    r10, r11, r12, ty = m[4], m[5], m[6], m[7]
    r20, r21, r22, tz = m[8], m[9], m[10], m[11]
    itx = -(r00 * tx + r10 * ty + r20 * tz)
    ity = -(r01 * tx + r11 * ty + r21 * tz)
    itz = -(r02 * tx + r12 * ty + r22 * tz)
    return [
        r00, r10, r20, itx,
        r01, r11, r21, ity,
        r02, r12, r22, itz,
        0.0, 0.0, 0.0, 1.0,
    ]


def transform_point(m: list[float], p: tuple[float, float, float]) -> tuple[float, float, float]:
    x, y, z = p
    return (
        m[0] * x + m[1] * y + m[2] * z + m[3],
        m[4] * x + m[5] * y + m[6] * z + m[7],
        m[8] * x + m[9] * y + m[10] * z + m[11],
    )


def transform_dir(m: list[float], d: tuple[float, float, float]) -> tuple[float, float, float]:
    x, y, z = d
    return (
        m[0] * x + m[1] * y + m[2] * z,
        m[4] * x + m[5] * y + m[6] * z,
        m[8] * x + m[9] * y + m[10] * z,
    )


def project_world_point_opencv(
    p_world: tuple[float, float, float],
    t_world_from_cam: list[float],
    cam_cal: dict,
) -> tuple[float, float, float]:
    """Forward OpenCV Brown-Conrady projection returning (u, v, z_cam)."""
    t_cam_from_world = invert_se3(t_world_from_cam)
    xc, yc, zc = transform_point(t_cam_from_world, p_world)
    assert zc > 0.0, f"Point behind camera: zc={zc}"
    xn, yn = xc / zc, yc / zc
    r2 = xn * xn + yn * yn
    d = cam_cal["distortion"]
    radial = 1.0 + d["k1"] * r2 + d["k2"] * (r2 * r2) + d["k3"] * (r2 * r2 * r2)
    xd = xn * radial + 2.0 * d["p1"] * xn * yn + d["p2"] * (r2 + 2.0 * xn * xn)
    yd = yn * radial + d["p1"] * (r2 + 2.0 * yn * yn) + 2.0 * d["p2"] * xn * yn
    intr = cam_cal["intrinsics"]
    u = intr["fx"] * xd + intr["cx"]
    v = intr["fy"] * yd + intr["cy"]
    return u, v, zc


def available_engines() -> list[str]:
    selected = os.environ.get("HM3D_ENGINE")
    if selected:
        return [selected] if ENGINES[selected]["sim"].exists() else []
    return [name for name, bins in ENGINES.items() if bins["sim"].exists()]


class TestCaptureBundleConformance(unittest.TestCase):
    def test_house_and_preset_specs_valid_json(self) -> None:
        preset = json.loads(PRESET_PATH.read_text())
        self.assertEqual(preset["schema_version"], "0.1.0")
        for spec_path in (SINGLE_ROOM_SPEC, APARTMENT_SPEC):
            house = json.loads(spec_path.read_text())
            self.assertEqual(house["schema_version"], "0.1.0")
            self.assertGreaterEqual(len(house["walls"]), 4)
            walls_by_id = {w["id"]: w for w in house["walls"]}
            for op in house["openings"]:
                wall = walls_by_id[op["wall_id"]]
                dx = wall["end_xy_m"][0] - wall["start_xy_m"][0]
                dy = wall["end_xy_m"][1] - wall["start_xy_m"][1]
                wall_len = math.hypot(dx, dy)
                self.assertGreaterEqual(op["offset_m"], 0.0)
                self.assertLessEqual(op["offset_m"] + op["width_m"], wall_len + 1e-9)
                self.assertLessEqual(
                    op["sill_height_m"] + op["height_m"], house["ceiling_height_m"] + 1e-9
                )

    def test_single_room_cuboid_full_m1_verification(self) -> None:
        engines = available_engines()
        self.assertTrue(engines, "No compiled engine binaries found. Run `make build` first.")

        for eng in engines:
            with self.subTest(engine=eng):
                sim_bin = ENGINES[eng]["sim"]
                rec_bin = ENGINES[eng]["reconstruct"]

                with tempfile.TemporaryDirectory(prefix=f"hm3d_m1_{eng}_") as tmp:
                    run1 = Path(tmp) / "run1"
                    run2 = Path(tmp) / "run2"

                    for out_dir in (run1, run2):
                        res = subprocess.run(
                            [
                                str(sim_bin),
                                "--spec",
                                str(SINGLE_ROOM_SPEC),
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
                        self.assertEqual(res.returncode, 0, msg=f"{eng} sim failed: {res.stderr}")

                    # 1. Manifest, flight safety & loop closure
                    manifest = json.loads((run1 / "manifest.json").read_text())
                    self.assertEqual(manifest["engine"], eng)
                    self.assertEqual(manifest["house_id"], "single_room_cuboid")
                    self.assertEqual(manifest["counts"]["frames"], 37)
                    self.assertGreaterEqual(manifest["min_clearance_m"], 1.0)

                    traj_lines = [
                        json.loads(line)
                        for line in (run1 / "ground_truth" / "trajectory_gt.jsonl").read_text().splitlines()
                    ]
                    self.assertEqual(len(traj_lines), 37)
                    p_start = transform_point(traj_lines[0]["T_world_from_body"], (0.0, 0.0, 0.0))
                    p_end = transform_point(traj_lines[-1]["T_world_from_body"], (0.0, 0.0, 0.0))
                    self.assertLess(
                        math.dist(p_start, p_end), 1e-5, msg="Closed-loop trajectory did not close"
                    )
                    # Every consecutive frame has real translation baseline (> 15 cm, no pure rotation)
                    for a, b in zip(traj_lines, traj_lines[1:]):
                        pa = transform_point(a["T_world_from_body"], (0.0, 0.0, 0.0))
                        pb = transform_point(b["T_world_from_body"], (0.0, 0.0, 0.0))
                        self.assertGreater(math.dist(pa, pb), 0.14)

                    # 2. Ground truth walls, openings, and watertight PLY
                    walls_gt = json.loads((run1 / "ground_truth" / "walls.json").read_text())["walls"]
                    openings_gt = json.loads((run1 / "ground_truth" / "openings.json").read_text())["openings"]
                    self.assertEqual(len(walls_gt), 4)
                    self.assertEqual(len(openings_gt), 2)

                    ply_lines = (run1 / "ground_truth" / "house_gt.ply").read_text().splitlines()
                    self.assertEqual(ply_lines[0], "ply")
                    n_verts = int([l for l in ply_lines if l.startswith("element vertex ")][0].split()[-1])
                    n_faces = int([l for l in ply_lines if l.startswith("element face ")][0].split()[-1])
                    self.assertGreater(n_faces, 50)
                    self.assertEqual(n_verts, n_faces * 3)

                    # 3. Reprojection, exact depth (< 2 mm), and RGB color fidelity on Frame 0 (North wall)
                    cal = json.loads((run1 / "sensor_stream" / "calibration.json").read_text())
                    cam0 = cal["cameras"][0]
                    w, h = cam0["width"], cam0["height"]
                    png0 = run1 / "sensor_stream" / "frames" / "cam0" / "000000.png"
                    pw, ph, raw0 = decode_and_validate_png(png0)
                    self.assertEqual((pw, ph), (w, h))

                    depth_bytes = (run1 / "ground_truth" / "depth_gt" / "cam0" / "000000.f32").read_bytes()
                    self.assertEqual(len(depth_bytes), w * h * 4)
                    depths0 = struct.unpack(f"<{w * h}f", depth_bytes)
                    t_wc0 = traj_lines[0]["cameras"]["cam0"]["T_world_from_cam"]

                    # 3a. Light-yellow North wall (between door and window, interior face Y = 4.0 - 0.08 = 3.92)
                    u_wall, v_wall, z_wall = project_world_point_opencv((2.20, 3.92, 1.40), t_wc0, cam0)
                    d_wall = depths0[int(v_wall) * w + int(u_wall)]
                    self.assertAlmostEqual(d_wall, z_wall, delta=2e-3)
                    rw, gw, bw = get_png_pixel(raw0, w, int(u_wall), int(v_wall))
                    self.assertGreater(rw, 150, msg=f"Expected light-yellow wall, got {(rw, gw, bw)}")
                    self.assertGreater(gw, 140, msg=f"Expected light-yellow wall, got {(rw, gw, bw)}")
                    self.assertGreater(rw - bw, 25, msg=f"Expected yellow warmth, got {(rw, gw, bw)}")

                    # 3b. Brown closed door panel (X in [0.85, 1.65], recessed face Y = 4.0 - 0.02 = 3.98)
                    u_door, v_door, z_door = project_world_point_opencv((1.25, 3.98, 1.05), t_wc0, cam0)
                    d_door = depths0[int(v_door) * w + int(u_door)]
                    self.assertAlmostEqual(d_door, z_door, delta=2e-3)
                    rd, gd, bd = get_png_pixel(raw0, w, int(u_door), int(v_door))
                    self.assertTrue(
                        rd > gd > bd and rd < 170 and (rd - bd) > 30,
                        msg=f"Expected brown closed door, got {(rd, gd, bd)}",
                    )

                    # 3c. Grey window glass pane (upper-left pane X=3.10, recessed face Y=4.0-0.008=3.992, Z=1.80)
                    u_win, v_win, z_win = project_world_point_opencv((3.10, 3.992, 1.80), t_wc0, cam0)
                    d_win = depths0[int(v_win) * w + int(u_win)]
                    self.assertAlmostEqual(d_win, z_win, delta=2e-3)
                    rg, gg, bg = get_png_pixel(raw0, w, int(u_win), int(v_win))
                    self.assertLess(abs(rg - gg), 22, msg=f"Expected neutral grey window, got {(rg, gg, bg)}")
                    self.assertLess(abs(gg - bg), 22, msg=f"Expected neutral grey window, got {(rg, gg, bg)}")
                    self.assertTrue(70 < gg < 200, msg=f"Expected medium grey window, got {(rg, gg, bg)}")

                    # 3d. Sub-pixel boundary transition check at door right edge (X=1.70, Y=3.92, Z=1.35)
                    u_edge, v_edge, _ = project_world_point_opencv((1.70, 3.92, 1.35), t_wc0, cam0)
                    left_rgb = get_png_pixel(raw0, w, int(round(u_edge)) - 2, int(round(v_edge)))
                    right_rgb = get_png_pixel(raw0, w, int(round(u_edge)) + 2, int(round(v_edge)))
                    # Left of edge is dark brown frame; right of edge is bright light-yellow wall
                    self.assertGreater(right_rgb[0] - left_rgb[0], 70)

                    # 4. 360-deg IR LiDAR & vertical ToF physical accuracy check
                    ir_scans = [
                        json.loads(line)
                        for line in (run1 / "sensor_stream" / "ir_scans.jsonl").read_text().splitlines()
                    ]
                    ir_cal_by_id = {s["id"]: s for s in cal["ir_sensors"]}
                    lidar_errors: list[float] = []
                    glass_passthrough_count = 0
                    ceiling_estimates: list[float] = []

                    for scan in ir_scans:
                        seq = scan["seq"]
                        t_wb = traj_lines[seq]["T_world_from_body"]
                        rays = ir_cal_by_id[scan["sensor_id"]]["rays"]
                        if scan["sensor_id"] == "lidar_360":
                            self.assertEqual(len(scan["ranges_m"]), 360)
                            for r_m, st, ray_def in zip(scan["ranges_m"], scan["status"], rays):
                                if st == 2:
                                    glass_passthrough_count += 1
                                if st == 0:
                                    ow = transform_point(t_wb, tuple(ray_def["origin_body"]))
                                    dw = transform_dir(t_wb, tuple(ray_def["dir_body"]))
                                    hx = ow[0] + dw[0] * r_m
                                    hy = ow[1] + dw[1] * r_m
                                    # Distance to nearest interior wall plane (0.08, 4.92, 0.08, 3.92)
                                    err = min(abs(hx - 0.08), abs(hx - 4.92), abs(hy - 0.08), abs(hy - 3.92))
                                    lidar_errors.append(err)
                        elif scan["sensor_id"] == "tof_vertical":
                            if scan["status"][0] == 0 and scan["status"][1] == 0:
                                # down origin z = -0.04, up origin z = +0.08 => separation 0.12 m
                                ceiling_estimates.append(scan["ranges_m"][0] + scan["ranges_m"][1] + 0.12)

                    self.assertGreater(len(lidar_errors), 10000)
                    self.assertLess(statistics.median(lidar_errors), 0.025)
                    self.assertGreater(glass_passthrough_count, 50)
                    self.assertAlmostEqual(statistics.mean(ceiling_estimates), 2.70, delta=0.015)

                    # 5. Bitwise determinism across runs with identical seed
                    for rel in (
                        "manifest.json",
                        "sensor_stream/frames/cam0/000000.png",
                        "sensor_stream/frames/cam0/000018.png",
                        "sensor_stream/ir_scans.jsonl",
                        "sensor_stream/imu_telemetry.jsonl",
                        "ground_truth/depth_gt/cam0/000000.f32",
                        "ground_truth/house_gt.ply",
                    ):
                        self.assertEqual(
                            (run1 / rel).read_bytes(),
                            (run2 / rel).read_bytes(),
                            msg=f"Non-deterministic output in {rel} for engine={eng}",
                        )

                    # 6. Strict firewall check: reconstruct CLI works with ONLY sensor_stream copied in isolation
                    isolated_input = Path(tmp) / "isolated_sensor_stream"
                    shutil.copytree(run1 / "sensor_stream", isolated_input)
                    model_out = Path(tmp) / "model_out"
                    rec = subprocess.run(
                        [str(rec_bin), "--input", str(isolated_input), "--out", str(model_out)],
                        capture_output=True,
                        text=True,
                        check=False,
                    )
                    self.assertEqual(rec.returncode, 0, msg=f"{eng} reconstruct failed: {rec.stderr}")


if __name__ == "__main__":
    unittest.main()
