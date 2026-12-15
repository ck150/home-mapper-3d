#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace hm3d {

// Minimal, zero-dependency RFC 2083 lossless RGB PNG writer (stored deflate blocks).
bool write_png_rgb(
    const std::string& path,
    int width,
    int height,
    const std::vector<uint8_t>& rgb
);

bool write_depth_f32(
    const std::string& path,
    const std::vector<float>& depth_m
);

struct SimRunConfig {
    std::string spec_path;
    std::string preset_path;
    std::string out_dir;
    std::string renderer_name{"cpu_bvh_raytracer"};
    uint64_t seed{42};
    bool dry_run{false};
};

int run_simulation_scaffold(const SimRunConfig& cfg);

}  // namespace hm3d
