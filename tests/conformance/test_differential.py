"""Cross-Implementation Differential Tests: C++20 vs Rust (Pure Python 3.12 stdlib).

Runs both compiled engines on identical inputs/seeds and verifies pixel-exact RGB,
sub-millimeter depth/IR agreement, and prints wall-clock comparison.
"""

from __future__ import annotations

import json
import struct
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

from test_bundle_contract import ENGINES, PRESET_PATH, SPEC_PATH, decode_and_validate_png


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
                timings[name] = (time.perf_counter() - t0) * 1000.0
                self.assertEqual(res.returncode, 0, msg=f"{name} failed: {res.stderr}")

            # Compare decoded RGB pixels
            cw, ch, cpp_raw = decode_and_validate_png(cpp_out / "sensor_stream/frames/cam0/000000.png")
            rw, rh, rust_raw = decode_and_validate_png(rust_out / "sensor_stream/frames/cam0/000000.png")
            self.assertEqual((cw, ch), (rw, rh))
            self.assertEqual(cpp_raw, rust_raw, msg="RGB frame mismatch between C++ and Rust engines")

            # Compare float32 depth maps
            cpp_d = struct.unpack(
                f"<{cw * ch}f", (cpp_out / "ground_truth/depth_gt/cam0/000000.f32").read_bytes()
            )
            rust_d = struct.unpack(
                f"<{rw * rh}f", (rust_out / "ground_truth/depth_gt/cam0/000000.f32").read_bytes()
            )
            max_depth_diff = max(abs(a - b) for a, b in zip(cpp_d, rust_d))
            self.assertLess(max_depth_diff, 1e-5)

            # Compare IR scan ranges
            cpp_ir = json.loads((cpp_out / "sensor_stream/ir_scans.jsonl").read_text().splitlines()[0])
            rust_ir = json.loads((rust_out / "sensor_stream/ir_scans.jsonl").read_text().splitlines()[0])
            self.assertEqual(cpp_ir["status"], rust_ir["status"])
            for a, b in zip(cpp_ir["ranges_m"], rust_ir["ranges_m"]):
                self.assertAlmostEqual(a, b, delta=1e-5)

            print(
                f"\n[Differential Benchmark] cpp={timings['cpp']:.2f} ms | "
                f"rust={timings['rust']:.2f} ms | max_depth_diff={max_depth_diff:.2e} m"
            )


if __name__ == "__main__":
    unittest.main()
