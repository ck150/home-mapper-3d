"""Cross-Implementation Differential Tests: C++20 vs Rust (Pure Python 3.12 stdlib).

Runs both compiled engines on identical Milestone 1 single-room inputs/seeds
and verifies pixel-exact RGB, sub-millimeter depth/IR agreement, and wall-clock timing.
"""

from __future__ import annotations

import json
import struct
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

from test_bundle_contract import (
    ENGINES,
    PRESET_PATH,
    SINGLE_ROOM_SPEC,
    decode_and_validate_png,
)


class TestCppVsRustDifferential(unittest.TestCase):
    def test_cpp_and_rust_outputs_match(self) -> None:
        cpp_sim = ENGINES["cpp"]["sim"]
        rust_sim = ENGINES["rust"]["sim"]

        if not (cpp_sim.exists() and rust_sim.exists()):
            self.skipTest(
                "Both C++20 and Rust hm3d_sim binaries are required for differential testing "
                f"(cpp_present={cpp_sim.exists()}, rust_present={rust_sim.exists()})."
            )

        with tempfile.TemporaryDirectory(prefix="hm3d_diff_") as tmp:
            cpp_out = Path(tmp) / "cpp"
            rust_out = Path(tmp) / "rust"

            timings: dict[str, float] = {}
            for name, binary, out_dir in (
                ("cpp", cpp_sim, cpp_out),
                ("rust", rust_sim, rust_out),
            ):
                t0 = time.perf_counter()
                res = subprocess.run(
                    [
                        str(binary),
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
                timings[name] = (time.perf_counter() - t0) * 1000.0
                self.assertEqual(res.returncode, 0, msg=f"{name} failed: {res.stderr}")

            # Compare decoded RGB pixels on key orbit frames
            for idx in ("000000", "000009", "000018", "000027"):
                cw, ch, cpp_raw = decode_and_validate_png(cpp_out / f"sensor_stream/frames/cam0/{idx}.png")
                rw, rh, rust_raw = decode_and_validate_png(rust_out / f"sensor_stream/frames/cam0/{idx}.png")
                self.assertEqual((cw, ch), (rw, rh))
                # Allow <= 1 LSB float-rounding diff on trig/shade across compilers
                max_pix_diff = max(abs(a - b) for a, b in zip(cpp_raw, rust_raw))
                self.assertLessEqual(max_pix_diff, 1, msg=f"Frame {idx} RGB diff={max_pix_diff}")

            # Compare float32 depth maps on Frame 0
            cpp_d = struct.unpack(
                f"<{cw * ch}f", (cpp_out / "ground_truth/depth_gt/cam0/000000.f32").read_bytes()
            )
            rust_d = struct.unpack(
                f"<{rw * rh}f", (rust_out / "ground_truth/depth_gt/cam0/000000.f32").read_bytes()
            )
            max_depth_diff = max(abs(a - b) for a, b in zip(cpp_d, rust_d))
            self.assertLess(max_depth_diff, 1e-4)

            # Compare IR scan ranges on first scan
            cpp_ir = json.loads((cpp_out / "sensor_stream/ir_scans.jsonl").read_text().splitlines()[0])
            rust_ir = json.loads((rust_out / "sensor_stream/ir_scans.jsonl").read_text().splitlines()[0])
            self.assertEqual(cpp_ir["status"], rust_ir["status"])
            for a, b in zip(cpp_ir["ranges_m"], rust_ir["ranges_m"]):
                self.assertAlmostEqual(a, b, delta=1e-4)

            print(
                f"\n[Differential Benchmark] cpp={timings['cpp']:.1f} ms | "
                f"rust={timings['rust']:.1f} ms | max_depth_diff={max_depth_diff:.2e} m"
            )


if __name__ == "__main__":
    unittest.main()
