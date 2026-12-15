#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "hm3d/drone_link.hpp"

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
    bool autonomous{false};
    bool continuous_rgb{false};  // Capture RGB frame on every 10 Hz tick for smooth video playback
    int serve_port{0};  // > 0: serve live DroneLink TCP socket on 127.0.0.1:<port>
    WifiFaultConfig wifi;
};

int run_simulation_scaffold(const SimRunConfig& cfg);
int run_autonomous_simulation(const SimRunConfig& cfg);
int run_tcp_drone_server(const SimRunConfig& cfg);

}  // namespace hm3d
