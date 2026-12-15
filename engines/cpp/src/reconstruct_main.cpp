#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

namespace fs = std::filesystem;

int main(int argc, char** argv) {
    std::string input_dir;
    std::string out_dir;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--input" && i + 1 < argc) {
            input_dir = argv[++i];
        } else if (arg == "--out" && i + 1 < argc) {
            out_dir = argv[++i];
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "Usage: hm3d_reconstruct --input <capture_dir/sensor_stream> --out <model_dir>\n";
            return 0;
        } else {
            std::cerr << "Unknown or incomplete argument: " << arg << "\n";
            return 1;
        }
    }

    if (input_dir.empty() || out_dir.empty()) {
        std::cerr << "Usage: hm3d_reconstruct --input <capture_dir/sensor_stream> --out <model_dir>\n";
        return 1;
    }

    const fs::path cal_path = fs::path(input_dir) / "calibration.json";
    if (!fs::exists(cal_path)) {
        std::cerr << "Error: calibration.json not found in sensor_stream: " << cal_path << "\n";
        return 2;
    }

    fs::create_directories(out_dir);
    std::ofstream status(fs::path(out_dir) / "reconstruction_status.json");
    status << "{\n"
           << "  \"schema_version\": \"0.1.0\",\n"
           << "  \"engine\": \"cpp\",\n"
           << "  \"status\": \"scaffold_placeholder\",\n"
           << "  \"note\": \"Milestone 2 classical 3D reconstruction not yet implemented.\"\n"
           << "}\n";
    return 0;
}
