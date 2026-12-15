"""Shared Capture Bundle Conformance Tests (Pure Python 3.12 stdlib).

Runs identically against any compiled engine binary implementing the hm3d_sim
and hm3d_reconstruct CLI contracts.
"""

from __future__ import annotations

import json
import math
import os
import shutil
import struct
import subprocess
import tempfile
import unittest
import zlib
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
SPEC_PATH = REPO_ROOT / "specs" / "houses" / "apartment_4room.json"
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


def available_engines() -> list[str]:
    selected = os.environ.get("HM3D_ENGINE")
    if selected:
        return [selected] if ENGINES[selected]["sim"].exists() else []
    return [name for name, bins in ENGINES.items() if bins["sim"].exists()]


class TestCaptureBundleConformance(unittest.TestCase):
    def test_house_and_preset_specs_valid_json(self) -> None:
        house = json.loads(SPEC_PATH.read_text())
        preset = json.loads(PRESET_PATH.read_text())
        self.assertEqual(house["schema_version"], "0.1.0")
        self.assertEqual(preset["schema_version"], "0.1.0")
        self.assertGreaterEqual(len(house["rooms"]), 4)
        self.assertGreaterEqual(len(house["walls"]), 4)

        # Verify every doorway/window lies strictly within its parent wall length.
        walls_by_id = {w["id"]: w for w in house["walls"]}
        for op in house["openings"]:
            wall = walls_by_id[op["wall_id"]]
            dx = wall["end_xy_m"][0] - wall["start_xy_m"][0]
            dy = wall["end_xy_m"][1] - wall["start_xy_m"][1]
            wall_len = math.hypot(dx, dy)
            self.assertGreaterEqual(op["offset_m"], 0.0)
            self.assertLessEqual(op["offset_m"] + op["width_m"], wall_len + 1e-9)
            self.assertLessEqual(op["sill_height_m"] + op["height_m"], house["ceiling_height_m"] + 1e-9)

    def test_engine_bundle_contract_and_determinism(self) -> None:
        engines = available_engines()
        self.assertTrue(engines, "No compiled engine binaries found. Run `make build` first.")

        for eng in engines:
            with self.subTest(engine=eng):
                sim_bin = ENGINES[eng]["sim"]
                rec_bin = ENGINES[eng]["reconstruct"]

                with tempfile.TemporaryDirectory(prefix=f"hm3d_{eng}_") as tmp:
                    run1 = Path(tmp) / "run1"
                    run2 = Path(tmp) / "run2"

                    for out_dir in (run1, run2):
                        res = subprocess.run(
                            [
                                str(sim_bin),
                                "--spec",
                                str(SPEC_PATH),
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

                    # 1. Manifest & directory firewall contract
                    manifest = json.loads((run1 / "manifest.json").read_text())
                    self.assertEqual(manifest["schema_version"], "0.1.0")
                    self.assertEqual(manifest["engine"], eng)
                    self.assertEqual(manifest["renderer"], "cpu_bvh_raytracer")
                    self.assertEqual(manifest["seed"], 42)

                    cal = json.loads((run1 / "sensor_stream" / "calibration.json").read_text())
                    cam0 = cal["cameras"][0]
                    w, h = cam0["width"], cam0["height"]

                    # 2. Valid lossless PNG & exact linear depth check (< 1 mm error)
                    png_path = run1 / "sensor_stream" / "frames" / "cam0" / "000000.png"
                    pw, ph, _ = decode_and_validate_png(png_path)
                    self.assertEqual((pw, ph), (w, h))

                    depth_bytes = (run1 / "ground_truth" / "depth_gt" / "cam0" / "000000.f32").read_bytes()
                    self.assertEqual(len(depth_bytes), w * h * 4)
                    depths = struct.unpack(f"<{w * h}f", depth_bytes)
                    center_depth = depths[(h // 2) * w + (w // 2)]
                    # Scaffold box East wall at X=4.0, camera at X=1.5+0.08=1.58 => exact Z = 2.42 m
                    self.assertAlmostEqual(center_depth, 2.42, delta=1e-3)

                    # 3. Analytical IR range checks (drone at (1.5, 2.0) in 4x4 box)
                    ir_line = (run1 / "sensor_stream" / "ir_scans.jsonl").read_text().splitlines()[0]
                    ir = json.loads(ir_line)
                    ranges = ir["ranges_m"]
                    self.assertAlmostEqual(ranges[0], 2.50, delta=1e-4)  # +X to X=4
                    self.assertAlmostEqual(ranges[2], 2.00, delta=1e-4)  # +Y to Y=4
                    self.assertAlmostEqual(ranges[4], 1.50, delta=1e-4)  # -X to X=0
                    self.assertAlmostEqual(ranges[6], 2.00, delta=1e-4)  # -Y to Y=0

                    # 4. Bitwise determinism across runs with identical seed
                    for rel in (
                        "manifest.json",
                        "sensor_stream/frames/cam0/000000.png",
                        "sensor_stream/ir_scans.jsonl",
                        "ground_truth/depth_gt/cam0/000000.f32",
                    ):
                        self.assertEqual(
                            (run1 / rel).read_bytes(),
                            (run2 / rel).read_bytes(),
                            msg=f"Non-deterministic output in {rel} for engine={eng}",
                        )

                    # 5. Firewall check: reconstruct CLI runs with ONLY sensor_stream copied in isolation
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
                    status = json.loads((model_out / "reconstruction_status.json").read_text())
                    self.assertEqual(status["engine"], eng)


if __name__ == "__main__":
    unittest.main()
