#include "hm3d/io.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

#include "hm3d/bvh.hpp"
#include "hm3d/house.hpp"
#include "hm3d/math.hpp"
#include "hm3d/renderer.hpp"
#include "hm3d/rng.hpp"

namespace fs = std::filesystem;

namespace hm3d {

namespace {

constexpr double kPi = 3.14159265358979323846;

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

std::string format_vec3_json(const Vec3& v) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6)
       << "[" << v.x << ", " << v.y << ", " << v.z << "]";
    return ss.str();
}

std::string format_index_6(int seq) {
    std::ostringstream ss;
    ss << std::setw(6) << std::setfill('0') << seq;
    return ss.str();
}

std::string build_calibration_json(const SensorPreset& preset) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6);
    ss << "{\n  \"schema_version\": \"0.1.0\",\n  \"cameras\": [\n";
    for (size_t i = 0; i < preset.cameras.size(); ++i) {
        const auto& c = preset.cameras[i];
        const auto intr = c.intrinsics();
        ss << "    {\n"
           << "      \"id\": \"" << c.id << "\",\n"
           << "      \"width\": " << c.width << ",\n"
           << "      \"height\": " << c.height << ",\n"
           << "      \"rate_hz\": " << c.rate_hz << ",\n"
           << "      \"intrinsics\": {\"fx\": " << intr.fx << ", \"fy\": " << intr.fy
           << ", \"cx\": " << intr.cx << ", \"cy\": " << intr.cy << "},\n"
           << "      \"distortion\": {\"model\": \"brown_conrady\", \"k1\": " << c.distortion.k1
           << ", \"k2\": " << c.distortion.k2 << ", \"p1\": " << c.distortion.p1
           << ", \"p2\": " << c.distortion.p2 << ", \"k3\": " << c.distortion.k3 << "},\n"
           << "      \"T_body_from_cam\": " << format_mat4_json(c.T_body_from_cam) << "\n"
           << "    }" << (i + 1 < preset.cameras.size() ? "," : "") << "\n";
    }
    ss << "  ],\n  \"ir_sensors\": [\n";
    for (size_t i = 0; i < preset.ir_sensors.size(); ++i) {
        const auto& ir = preset.ir_sensors[i];
        ss << "    {\n"
           << "      \"id\": \"" << ir.id << "\",\n"
           << "      \"kind\": \"" << ir.kind << "\",\n"
           << "      \"rate_hz\": " << ir.rate_hz << ",\n"
           << "      \"min_range_m\": " << ir.min_range_m << ",\n"
           << "      \"max_range_m\": " << ir.max_range_m << ",\n"
           << "      \"range_noise_sigma_m\": " << ir.range_noise_sigma_m << ",\n"
           << "      \"rays\": [\n";
        for (size_t r = 0; r < ir.rays.size(); ++r) {
            ss << "        {\"origin_body\": " << format_vec3_json(ir.rays[r].origin_body)
               << ", \"dir_body\": " << format_vec3_json(ir.rays[r].dir_body) << "}"
               << (r + 1 < ir.rays.size() ? "," : "") << "\n";
        }
        ss << "      ]\n"
           << "    }" << (i + 1 < preset.ir_sensors.size() ? "," : "") << "\n";
    }
    ss << "  ],\n  \"imu\": {\n"
       << "    \"rate_hz\": " << preset.imu.rate_hz << ",\n"
       << "    \"accel_noise_sigma_mps2\": " << preset.imu.accel_noise_sigma_mps2 << ",\n"
       << "    \"gyro_noise_sigma_rps\": " << preset.imu.gyro_noise_sigma_rps << ",\n"
       << "    \"attitude_noise_sigma_rad\": " << preset.imu.attitude_noise_sigma_rad << ",\n"
       << "    \"odom_drift_rate_per_m\": " << preset.imu.odom_drift_rate_per_m << "\n"
       << "  }\n}\n";
    return ss.str();
}

std::string build_walls_gt_json(const CompiledHouse& compiled) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6);
    ss << "{\n  \"schema_version\": \"0.1.0\",\n  \"walls\": [\n";
    for (size_t i = 0; i < compiled.walls.size(); ++i) {
        const auto& w = compiled.walls[i];
        const double dx = w.end_xy_m[0] - w.start_xy_m[0];
        const double dy = w.end_xy_m[1] - w.start_xy_m[1];
        const double len = std::hypot(dx, dy);
        ss << "    {\n"
           << "      \"id\": \"" << w.id << "\",\n"
           << "      \"start_xy_m\": [" << w.start_xy_m[0] << ", " << w.start_xy_m[1] << "],\n"
           << "      \"end_xy_m\": [" << w.end_xy_m[0] << ", " << w.end_xy_m[1] << "],\n"
           << "      \"length_m\": " << len << ",\n"
           << "      \"thickness_m\": " << w.thickness_m << ",\n"
           << "      \"height_m\": " << w.height_m << ",\n"
           << "      \"material\": \"" << w.material << "\",\n"
           << "      \"color_rgb\": [" << static_cast<int>(w.color_rgb[0]) << ", "
           << static_cast<int>(w.color_rgb[1]) << ", " << static_cast<int>(w.color_rgb[2]) << "]\n"
           << "    }" << (i + 1 < compiled.walls.size() ? "," : "") << "\n";
    }
    ss << "  ]\n}\n";
    return ss.str();
}

std::string build_openings_gt_json(const CompiledHouse& compiled) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6);
    ss << "{\n  \"schema_version\": \"0.1.0\",\n  \"openings\": [\n";
    for (size_t i = 0; i < compiled.openings.size(); ++i) {
        const auto& o = compiled.openings[i];
        ss << "    {\n"
           << "      \"id\": \"" << o.spec.id << "\",\n"
           << "      \"wall_id\": \"" << o.spec.wall_id << "\",\n"
           << "      \"kind\": \"" << o.spec.kind << "\",\n"
           << "      \"material\": \"" << o.spec.material << "\",\n"
           << "      \"offset_m\": " << o.spec.offset_m << ",\n"
           << "      \"width_m\": " << o.spec.width_m << ",\n"
           << "      \"sill_height_m\": " << o.spec.sill_height_m << ",\n"
           << "      \"height_m\": " << o.spec.height_m << ",\n"
           << "      \"panel_thickness_m\": " << o.panel_thickness_m << ",\n"
           << "      \"color_rgb\": [" << static_cast<int>(o.spec.color_rgb[0]) << ", "
           << static_cast<int>(o.spec.color_rgb[1]) << ", " << static_cast<int>(o.spec.color_rgb[2]) << "],\n"
           << "      \"panel_center_world\": " << format_vec3_json(o.panel_center_world) << ",\n"
           << "      \"wall_normal\": " << format_vec3_json(o.wall_normal) << ",\n"
           << "      \"inner_corners_plus\": ["
           << format_vec3_json(o.inner_corners_plus[0]) << ", "
           << format_vec3_json(o.inner_corners_plus[1]) << ", "
           << format_vec3_json(o.inner_corners_plus[2]) << ", "
           << format_vec3_json(o.inner_corners_plus[3]) << "],\n"
           << "      \"inner_corners_minus\": ["
           << format_vec3_json(o.inner_corners_minus[0]) << ", "
           << format_vec3_json(o.inner_corners_minus[1]) << ", "
           << format_vec3_json(o.inner_corners_minus[2]) << ", "
           << format_vec3_json(o.inner_corners_minus[3]) << "]\n"
           << "    }" << (i + 1 < compiled.openings.size() ? "," : "") << "\n";
    }
    ss << "  ]\n}\n";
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
    HouseSpec house;
    SensorPreset preset;
    CompiledHouse compiled;
    std::vector<TrajectorySample> traj;

    try {
        renderer = make_renderer(cfg.renderer_name);
        house = load_house_spec(cfg.spec_path);
        preset = load_sensor_preset(cfg.preset_path);
        if (preset.cameras.empty()) {
            throw std::runtime_error("Sensor preset must contain at least one camera");
        }
        compiled = compile_house(house);
        traj = generate_trajectory(house, preset.cameras[0].rate_hz);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 2;
    }

    // Hard collision verification across entire flight path
    double min_clearance = 1e9;
    for (const auto& s : traj) {
        const Vec3 pos = s.T_world_from_body.transform_point({0.0, 0.0, 0.0});
        const double d = compute_min_clearance_m(compiled, pos);
        min_clearance = std::min(min_clearance, d);
        if (d < house.flight_path.drone_radius_m) {
            std::cerr << "Error: trajectory collision at seq=" << s.seq
                      << " clearance=" << d << "m < drone_radius="
                      << house.flight_path.drone_radius_m << "m\n";
            return 4;
        }
    }

    if (cfg.dry_run) {
        std::cout << "Dry run OK (engine=cpp, house=" << house.house_id
                  << ", preset=" << preset.preset_id
                  << ", frames=" << traj.size()
                  << ", min_clearance_m=" << std::fixed << std::setprecision(3) << min_clearance
                  << ", seed=" << cfg.seed << ")\n";
        return 0;
    }

    const fs::path out(cfg.out_dir);
    const fs::path sensor_dir = out / "sensor_stream";
    const fs::path gt_dir = out / "ground_truth";
    fs::create_directories(sensor_dir);
    fs::create_directories(gt_dir);
    for (const auto& c : preset.cameras) {
        fs::create_directories(sensor_dir / "frames" / c.id);
        fs::create_directories(gt_dir / "depth_gt" / c.id);
    }

    SplitMix64 ir_rng(cfg.seed ^ 0xA5A5A5A5A5A5A5A5ULL);
    SplitMix64 imu_rng(cfg.seed ^ 0x5A5A5A5A5A5A5A5AULL);

    std::ofstream ir_ofs(sensor_dir / "ir_scans.jsonl");
    std::ofstream imu_ofs(sensor_dir / "imu_telemetry.jsonl");
    std::ofstream traj_ofs(gt_dir / "trajectory_gt.jsonl");
    ir_ofs << std::fixed << std::setprecision(6);
    imu_ofs << std::fixed << std::setprecision(6);
    traj_ofs << std::fixed << std::setprecision(6);

    int total_ir_scans = 0;
    int total_imu_samples = 0;

    Vec3 odom_drift{0.0, 0.0, 0.0};
    Vec3 prev_pos = traj[0].T_world_from_body.transform_point({0.0, 0.0, 0.0});
    double prev_yaw = traj[0].yaw_rad;
    const double cam_dt = 1.0 / std::max(1e-3, preset.cameras[0].rate_hz);
    const int imu_substeps = std::max(1, static_cast<int>(std::round(preset.imu.rate_hz / preset.cameras[0].rate_hz)));

    for (const auto& sample : traj) {
        const std::string idx_str = format_index_6(sample.seq);
        const Vec3 body_pos = sample.T_world_from_body.transform_point({0.0, 0.0, 0.0});

        // 1. Render all cameras
        traj_ofs << "{\"seq\": " << sample.seq
                 << ", \"timestamp_s\": " << sample.timestamp_s
                 << ", \"T_world_from_body\": " << format_mat4_json(sample.T_world_from_body)
                 << ", \"cameras\": {";

        for (size_t ci = 0; ci < preset.cameras.size(); ++ci) {
            const auto& cam_preset = preset.cameras[ci];
            const Mat4 T_wc = sample.T_world_from_body * cam_preset.T_body_from_cam;
            const auto intr = cam_preset.intrinsics();
            RenderOptions ropts;
            ropts.lights = house.lights;
            ropts.texture_difficulty = house.texture_difficulty;
            ropts.pixel_noise_sigma = cam_preset.pixel_noise_sigma;
            ropts.frame_seed = cfg.seed ^ (static_cast<uint64_t>(sample.seq) * 1315423911ULL) ^ static_cast<uint64_t>(ci * 2654435761ULL);

            const FrameOutput frame = renderer->render(compiled.scene, intr, T_wc, ropts);
            const fs::path png_path = sensor_dir / "frames" / cam_preset.id / (idx_str + ".png");
            const fs::path depth_path = gt_dir / "depth_gt" / cam_preset.id / (idx_str + ".f32");
            if (!write_png_rgb(png_path.string(), frame.width, frame.height, frame.rgb)) {
                std::cerr << "Error: failed writing PNG " << png_path << "\n";
                return 3;
            }
            if (!write_depth_f32(depth_path.string(), frame.depth_m)) {
                std::cerr << "Error: failed writing depth " << depth_path << "\n";
                return 3;
            }

            if (ci > 0) traj_ofs << ", ";
            traj_ofs << "\"" << cam_preset.id << "\": {\"T_world_from_cam\": " << format_mat4_json(T_wc) << "}";
        }
        traj_ofs << "}}\n";

        // 2. Fire all configured IR distance sensors (generic ray-table execution)
        for (const auto& ir : preset.ir_sensors) {
            const double cos_grazing = std::cos(ir.grazing_dropout_deg * kPi / 180.0);
            ir_ofs << "{\"seq\": " << sample.seq
                   << ", \"timestamp_s\": " << sample.timestamp_s
                   << ", \"sensor_id\": \"" << ir.id << "\", \"ranges_m\": [";
            std::ostringstream st_ss;
            for (size_t ri = 0; ri < ir.rays.size(); ++ri) {
                const Vec3 orig_w = sample.T_world_from_body.transform_point(ir.rays[ri].origin_body);
                const Vec3 dir_w = sample.T_world_from_body.transform_dir(ir.rays[ri].dir_body).normalized();
                auto hit = compiled.scene.intersect(Ray{orig_w, dir_w}, ir.min_range_m, ir.max_range_m);

                double range_out = -1.0;
                int status_out = 1;  // out_of_range

                if (hit.has_value()) {
                    if (hit->material_id == kMatGlass && ir_rng.next_uniform() < ir.glass_passthrough_prob) {
                        // Glass pass-through: check if anything opaque is behind it within max range
                        const auto behind = compiled.scene.intersect(
                            Ray{orig_w, dir_w}, hit->t + 0.02, ir.max_range_m, kMatGlass
                        );
                        if (behind.has_value()) {
                            const double noisy = behind->t + ir_rng.next_normal() * ir.range_noise_sigma_m;
                            if (noisy >= ir.min_range_m && noisy <= ir.max_range_m) {
                                range_out = noisy;
                                status_out = 0;
                            } else {
                                range_out = -1.0;
                                status_out = 2;
                            }
                        } else {
                            range_out = -1.0;
                            status_out = 2;  // glass_passthrough
                        }
                    } else {
                        const double cos_inc = std::abs(Vec3::dot(dir_w, hit->normal.normalized()));
                        if (cos_inc < cos_grazing) {
                            range_out = -1.0;
                            status_out = 3;  // grazing_dropout
                        } else {
                            const double noisy = hit->t + ir_rng.next_normal() * ir.range_noise_sigma_m;
                            if (noisy >= ir.min_range_m && noisy <= ir.max_range_m) {
                                range_out = noisy;
                                status_out = 0;
                            } else {
                                range_out = -1.0;
                                status_out = 1;
                            }
                        }
                    }
                }

                if (ri > 0) {
                    ir_ofs << ", ";
                    st_ss << ", ";
                }
                ir_ofs << range_out;
                st_ss << status_out;
            }
            ir_ofs << "], \"status\": [" << st_ss.str() << "]}\n";
            ++total_ir_scans;
        }

        // 3. Synthesize noisy IMU + drifting odometry samples
        const double step_dist = (body_pos - prev_pos).norm();
        double dyaw = sample.yaw_rad - prev_yaw;
        while (dyaw > kPi) dyaw -= 2.0 * kPi;
        while (dyaw < -kPi) dyaw += 2.0 * kPi;
        const double yaw_rate = (sample.seq == 0) ? 0.0 : (dyaw / cam_dt);

        const int n_sub = (sample.seq + 1 < static_cast<int>(traj.size())) ? imu_substeps : 1;
        for (int sub = 0; sub < n_sub; ++sub) {
            const double t_imu = sample.timestamp_s + (cam_dt * static_cast<double>(sub)) / static_cast<double>(imu_substeps);
            const double sub_dist = step_dist / static_cast<double>(n_sub);
            const double drift_sigma = preset.imu.odom_drift_rate_per_m * sub_dist;
            odom_drift.x += imu_rng.next_normal() * drift_sigma;
            odom_drift.y += imu_rng.next_normal() * drift_sigma;
            odom_drift.z += imu_rng.next_normal() * (drift_sigma * 0.5);

            const double ax = imu_rng.next_normal() * preset.imu.accel_noise_sigma_mps2;
            const double ay = imu_rng.next_normal() * preset.imu.accel_noise_sigma_mps2;
            const double az = 9.81 + imu_rng.next_normal() * preset.imu.accel_noise_sigma_mps2;
            const double gx = imu_rng.next_normal() * preset.imu.gyro_noise_sigma_rps;
            const double gy = imu_rng.next_normal() * preset.imu.gyro_noise_sigma_rps;
            const double gz = yaw_rate + imu_rng.next_normal() * preset.imu.gyro_noise_sigma_rps;
            const double roll = imu_rng.next_normal() * preset.imu.attitude_noise_sigma_rad;
            const double pitch = imu_rng.next_normal() * preset.imu.attitude_noise_sigma_rad;
            const double yaw_noisy = sample.yaw_rad + imu_rng.next_normal() * preset.imu.attitude_noise_sigma_rad;
            const Vec3 odom = body_pos + odom_drift;

            imu_ofs << "{\"seq\": " << total_imu_samples
                    << ", \"timestamp_s\": " << t_imu
                    << ", \"accel_body_mps2\": [" << ax << ", " << ay << ", " << az << "]"
                    << ", \"gyro_body_rps\": [" << gx << ", " << gy << ", " << gz << "]"
                    << ", \"attitude_rpy_rad\": [" << roll << ", " << pitch << ", " << yaw_noisy << "]"
                    << ", \"drifting_odom_world_m\": [" << odom.x << ", " << odom.y << ", " << odom.z << "]}\n";
            ++total_imu_samples;
        }

        prev_pos = body_pos;
        prev_yaw = sample.yaw_rad;
    }

    // Write calibration, semantic GT, PLY mesh, and manifest
    write_text_file(sensor_dir / "calibration.json", build_calibration_json(preset));
    write_text_file(gt_dir / "house_spec.json", read_text_file(cfg.spec_path));
    write_text_file(gt_dir / "walls.json", build_walls_gt_json(compiled));
    write_text_file(gt_dir / "openings.json", build_openings_gt_json(compiled));
    if (!write_house_ply((gt_dir / "house_gt.ply").string(), compiled.scene.triangles())) {
        std::cerr << "Error: failed writing house_gt.ply\n";
        return 3;
    }

    std::ostringstream manifest;
    manifest << "{\n"
             << "  \"schema_version\": \"0.1.0\",\n"
             << "  \"engine\": \"cpp\",\n"
             << "  \"engine_version\": \"0.1.0\",\n"
             << "  \"renderer\": \"" << renderer->name() << "\",\n"
             << "  \"seed\": " << cfg.seed << ",\n"
             << "  \"house_id\": \"" << house.house_id << "\",\n"
             << "  \"preset_id\": \"" << preset.preset_id << "\",\n"
             << "  \"min_clearance_m\": " << std::fixed << std::setprecision(6) << min_clearance << ",\n"
             << "  \"coordinate_convention\": {\n"
             << "    \"world\": \"ENU_Z_UP_METERS\",\n"
             << "    \"body\": \"FLU_X_FORWARD_Z_UP\",\n"
             << "    \"camera\": \"OPENCV_X_RIGHT_Y_DOWN_Z_FORWARD\"\n"
             << "  },\n"
             << "  \"counts\": {\n"
             << "    \"frames\": " << traj.size() << ",\n"
             << "    \"ir_scans\": " << total_ir_scans << ",\n"
             << "    \"imu_samples\": " << total_imu_samples << "\n"
             << "  }\n"
             << "}\n";
    write_text_file(out / "manifest.json", manifest.str());

    return 0;
}

}  // namespace hm3d
