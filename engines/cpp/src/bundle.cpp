#include "hm3d/io.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

#include "hm3d/bvh.hpp"
#include "hm3d/math.hpp"
#include "hm3d/renderer.hpp"

namespace fs = std::filesystem;

namespace hm3d {

namespace {

std::string read_text_file(const std::string& path) {
    std::ifstream ifs(path);
    std::ostringstream ss;
    ss << ifs.rdbuf();
    return ss.str();
}

bool write_text_file(const fs::path& path, const std::string& content) {
    std::ofstream ofs(path);
    if (!ofs) return false;
    ofs << content;
    return static_cast<bool>(ofs);
}

// Minimal deterministic reference room box (4m x 4m x 2.7m) used by the barebone scaffold
// until full parametric HouseSpec compilation is implemented in Milestone 1.
BvhScene build_scaffold_box_scene() {
    std::vector<Triangle> tris;
    auto add_quad = [&](Vec3 a, Vec3 b, Vec3 c, Vec3 d, Vec3 n, std::array<uint8_t, 3> rgb, uint32_t mat) {
        tris.push_back(Triangle{a, b, c, n, rgb, mat});
        tris.push_back(Triangle{a, c, d, n, rgb, mat});
    };
    // Floor Z=0
    add_quad({0, 0, 0}, {4, 0, 0}, {4, 4, 0}, {0, 4, 0}, {0, 0, 1}, {170, 145, 115}, 1);
    // Ceiling Z=2.7
    add_quad({0, 0, 2.7}, {0, 4, 2.7}, {4, 4, 2.7}, {4, 0, 2.7}, {0, 0, -1}, {235, 235, 235}, 2);
    // North wall Y=4
    add_quad({0, 4, 0}, {4, 4, 0}, {4, 4, 2.7}, {0, 4, 2.7}, {0, -1, 0}, {210, 215, 220}, 3);
    // South wall Y=0
    add_quad({4, 0, 0}, {0, 0, 0}, {0, 0, 2.7}, {4, 0, 2.7}, {0, 1, 0}, {210, 215, 220}, 3);
    // East wall X=4
    add_quad({4, 4, 0}, {4, 0, 0}, {4, 0, 2.7}, {4, 4, 2.7}, {-1, 0, 0}, {195, 205, 215}, 3);
    // West wall X=0
    add_quad({0, 0, 0}, {0, 4, 0}, {0, 4, 2.7}, {0, 0, 2.7}, {1, 0, 0}, {195, 205, 215}, 3);

    BvhScene scene;
    scene.build(std::move(tris));
    return scene;
}

std::string format_mat4_json(const Mat4& m) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6) << "[";
    for (size_t i = 0; i < 16; ++i) {
        if (i > 0) ss << ", ";
        ss << m.m[i];
    }
    ss << "]";
    return ss.str();
}

}  // namespace

int run_simulation_scaffold(const SimRunConfig& cfg) {
    if (!fs::exists(cfg.spec_path)) {
        std::cerr << "Error: house spec not found: " << cfg.spec_path << "\n";
        return 2;
    }
    if (!fs::exists(cfg.preset_path)) {
        std::cerr << "Error: sensor preset not found: " << cfg.preset_path << "\n";
        return 2;
    }

    std::unique_ptr<CameraRenderer> renderer;
    try {
        renderer = make_renderer(cfg.renderer_name);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 2;
    }

    if (cfg.dry_run) {
        std::cout << "Dry run OK (engine=cpp, renderer=" << renderer->name()
                  << ", seed=" << cfg.seed << ")\n";
        return 0;
    }

    const fs::path out(cfg.out_dir);
    const fs::path sensor_dir = out / "sensor_stream";
    const fs::path frames_dir = sensor_dir / "frames" / "cam0";
    const fs::path gt_dir = out / "ground_truth";
    const fs::path depth_dir = gt_dir / "depth_gt" / "cam0";

    fs::create_directories(frames_dir);
    fs::create_directories(depth_dir);

    const BvhScene scene = build_scaffold_box_scene();
    const CameraIntrinsics cam{160, 120, 75.0, 75.0, 80.0, 60.0};

    // Drone placed at (1.5, 2.0, 1.35) facing +X (East wall at X=4.0, exact distance 2.5m - 0.08m cam offset = 2.42m)
    Mat4 T_world_from_body = Mat4::identity();
    T_world_from_body.at(0, 3) = 1.5;
    T_world_from_body.at(1, 3) = 2.0;
    T_world_from_body.at(2, 3) = 1.35;
    const Mat4 T_body_from_cam = default_body_from_front_cam({0.08, 0.0, 0.02});
    const Mat4 T_world_from_cam = T_world_from_body * T_body_from_cam;

    const FrameOutput frame = renderer->render(scene, cam, T_world_from_cam);
    if (!write_png_rgb((frames_dir / "000000.png").string(), frame.width, frame.height, frame.rgb)) {
        std::cerr << "Error: failed to write PNG frame\n";
        return 3;
    }
    if (!write_depth_f32((depth_dir / "000000.f32").string(), frame.depth_m)) {
        std::cerr << "Error: failed to write depth f32\n";
        return 3;
    }

    // Fire 8-beam horizontal ring sample for scaffold verification (full 360-beam preset comes in M1)
    std::ostringstream ir_scan;
    ir_scan << std::fixed << std::setprecision(6)
            << "{\"seq\": 0, \"timestamp_s\": 0.0, \"sensor_id\": \"lidar_360\", \"ranges_m\": [";
    std::ostringstream ir_status;
    constexpr int kBeams = 8;
    const Vec3 lidar_origin = T_world_from_body.transform_point({0.0, 0.0, 0.06});
    constexpr double kPi = 3.14159265358979323846;
    for (int i = 0; i < kBeams; ++i) {
        const double ang = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(kBeams);
        const Vec3 dir_w = T_world_from_body.transform_dir({std::cos(ang), std::sin(ang), 0.0}).normalized();
        const auto hit = scene.intersect(Ray{lidar_origin, dir_w}, 0.12, 12.0);
        if (i > 0) {
            ir_scan << ", ";
            ir_status << ", ";
        }
        if (hit.has_value()) {
            ir_scan << hit->t;
            ir_status << "0";
        } else {
            ir_scan << "-1.0";
            ir_status << "1";
        }
    }
    ir_scan << "], \"status\": [" << ir_status.str() << "]}\n";
    write_text_file(sensor_dir / "ir_scans.jsonl", ir_scan.str());

    write_text_file(
        sensor_dir / "imu_telemetry.jsonl",
        "{\"seq\": 0, \"timestamp_s\": 0.0, \"accel_body_mps2\": [0.0, 0.0, 9.81], "
        "\"gyro_body_rps\": [0.0, 0.0, 0.0], \"attitude_rpy_rad\": [0.0, 0.0, 0.0], "
        "\"drifting_odom_world_m\": [1.5, 2.0, 1.35]}\n"
    );

    // Sensor calibration JSON
    std::ostringstream cal;
    cal << "{\n"
        << "  \"schema_version\": \"0.1.0\",\n"
        << "  \"cameras\": [\n"
        << "    {\n"
        << "      \"id\": \"cam0\",\n"
        << "      \"width\": " << cam.width << ",\n"
        << "      \"height\": " << cam.height << ",\n"
        << "      \"intrinsics\": {\"fx\": " << cam.fx << ", \"fy\": " << cam.fy
        << ", \"cx\": " << cam.cx << ", \"cy\": " << cam.cy << "},\n"
        << "      \"distortion\": {\"model\": \"brown_conrady\", \"k1\": 0.0, \"k2\": 0.0, \"p1\": 0.0, \"p2\": 0.0, \"k3\": 0.0},\n"
        << "      \"T_body_from_cam\": " << format_mat4_json(T_body_from_cam) << "\n"
        << "    }\n"
        << "  ],\n"
        << "  \"ir_sensors\": [\n"
        << "    {\n"
        << "      \"id\": \"lidar_360\",\n"
        << "      \"kind\": \"planar_lidar_2d\",\n"
        << "      \"rate_hz\": 10.0,\n"
        << "      \"min_range_m\": 0.12,\n"
        << "      \"max_range_m\": 12.0,\n"
        << "      \"range_noise_sigma_m\": 0.0,\n"
        << "      \"num_rays\": " << kBeams << "\n"
        << "    }\n"
        << "  ]\n"
        << "}\n";
    write_text_file(sensor_dir / "calibration.json", cal.str());

    // Ground truth files
    write_text_file(gt_dir / "house_spec.json", read_text_file(cfg.spec_path));
    write_text_file(gt_dir / "walls.json", "{\"schema_version\": \"0.1.0\", \"walls\": []}\n");
    write_text_file(gt_dir / "openings.json", "{\"schema_version\": \"0.1.0\", \"openings\": []}\n");
    write_text_file(
        gt_dir / "house_gt.ply",
        "ply\nformat ascii 1.0\nelement vertex 0\nproperty float x\nproperty float y\nproperty float z\n"
        "element face 0\nproperty list uchar int vertex_indices\nend_header\n"
    );

    std::ostringstream traj;
    traj << "{\"seq\": 0, \"timestamp_s\": 0.0, \"T_world_from_body\": "
         << format_mat4_json(T_world_from_body)
         << ", \"cameras\": {\"cam0\": {\"T_world_from_cam\": "
         << format_mat4_json(T_world_from_cam) << "}}}\n";
    write_text_file(gt_dir / "trajectory_gt.jsonl", traj.str());

    // Manifest
    std::ostringstream manifest;
    manifest << "{\n"
             << "  \"schema_version\": \"0.1.0\",\n"
             << "  \"engine\": \"cpp\",\n"
             << "  \"engine_version\": \"0.1.0\",\n"
             << "  \"renderer\": \"" << renderer->name() << "\",\n"
             << "  \"seed\": " << cfg.seed << ",\n"
             << "  \"coordinate_convention\": {\n"
             << "    \"world\": \"ENU_Z_UP_METERS\",\n"
             << "    \"body\": \"FLU_X_FORWARD_Z_UP\",\n"
             << "    \"camera\": \"OPENCV_X_RIGHT_Y_DOWN_Z_FORWARD\"\n"
             << "  },\n"
             << "  \"counts\": {\n"
             << "    \"frames\": 1,\n"
             << "    \"ir_scans\": 1,\n"
             << "    \"imu_samples\": 1\n"
             << "  }\n"
             << "}\n";
    write_text_file(out / "manifest.json", manifest.str());

    return 0;
}

}  // namespace hm3d
