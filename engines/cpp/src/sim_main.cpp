#include <cstdint>
#include <iostream>
#include <string>

#include "hm3d/io.hpp"

namespace {

void print_usage() {
    std::cerr << "Usage: hm3d_sim --spec <house_spec.json> --preset <sensor_preset.json> "
              << "--out <capture_dir> [--seed <uint64>] [--renderer <name>] [--dry-run] "
              << "[--autonomous] [--wifi-drop <0..1>] [--wifi-latency-ticks <N>] "
              << "[--wifi-blackout <start_s:dur_s>] [--serve-port <port>]\n";
}

}  // namespace

int main(int argc, char** argv) {
    hm3d::SimRunConfig cfg;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--spec" && i + 1 < argc) {
            cfg.spec_path = argv[++i];
        } else if (arg == "--preset" && i + 1 < argc) {
            cfg.preset_path = argv[++i];
        } else if (arg == "--out" && i + 1 < argc) {
            cfg.out_dir = argv[++i];
        } else if (arg == "--seed" && i + 1 < argc) {
            cfg.seed = std::stoull(argv[++i]);
        } else if (arg == "--renderer" && i + 1 < argc) {
            cfg.renderer_name = argv[++i];
        } else if (arg == "--dry-run") {
            cfg.dry_run = true;
        } else if (arg == "--autonomous") {
            cfg.autonomous = true;
        } else if (arg == "--continuous-rgb") {
            cfg.continuous_rgb = true;
        } else if (arg == "--wifi-drop" && i + 1 < argc) {
            cfg.wifi.drop_prob = std::stod(argv[++i]);
        } else if (arg == "--wifi-latency-ticks" && i + 1 < argc) {
            cfg.wifi.latency_ticks = std::stoi(argv[++i]);
        } else if (arg == "--wifi-blackout" && i + 1 < argc) {
            const std::string spec = argv[++i];
            const size_t colon = spec.find(':');
            if (colon == std::string::npos) {
                std::cerr << "Invalid --wifi-blackout format (expected start_s:dur_s)\n";
                return 1;
            }
            cfg.wifi.blackout_start_s = std::stod(spec.substr(0, colon));
            cfg.wifi.blackout_duration_s = std::stod(spec.substr(colon + 1));
        } else if (arg == "--serve-port" && i + 1 < argc) {
            cfg.serve_port = std::stoi(argv[++i]);
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else {
            std::cerr << "Unknown or incomplete argument: " << arg << "\n";
            print_usage();
            return 1;
        }
    }

    if (cfg.spec_path.empty() || cfg.preset_path.empty() ||
        (!cfg.dry_run && cfg.serve_port == 0 && cfg.out_dir.empty())) {
        print_usage();
        return 1;
    }

    return hm3d::run_simulation_scaffold(cfg);
}
