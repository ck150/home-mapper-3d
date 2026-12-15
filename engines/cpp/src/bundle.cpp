#include "hm3d/io.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

#include "hm3d/bvh.hpp"
#include "hm3d/drone_link.hpp"
#include "hm3d/house.hpp"
#include "hm3d/math.hpp"
#include "hm3d/pilot.hpp"
#include "hm3d/renderer.hpp"
#include "hm3d/rng.hpp"
#include "hm3d/sim_world.hpp"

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

std::string format_index_6(int seq) {
    std::ostringstream ss;
    ss << std::setw(6) << std::setfill('0') << seq;
    return ss.str();
}

void write_gt_common(
    const fs::path& gt_dir,
    const std::string& spec_path,
    const CompiledHouse& compiled
) {
    fs::create_directories(gt_dir);
    write_text_file(gt_dir / "house_spec.json", read_text_file(spec_path));
    write_text_file(gt_dir / "walls.json", serialize_walls_gt_json(compiled));
    write_text_file(gt_dir / "openings.json", serialize_openings_gt_json(compiled));
    write_house_ply((gt_dir / "house_gt.ply").string(), compiled.scene.triangles());
}

void write_sim_world_summary_json(const fs::path& path, const SimWorldSummary& s) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6)
       << "{\n"
       << "  \"total_ticks\": " << s.total_ticks << ",\n"
       << "  \"total_rgb_frames\": " << s.total_rgb_frames << ",\n"
       << "  \"min_wall_clearance_m\": " << s.min_wall_clearance_m << ",\n"
       << "  \"collision_count\": " << s.collision_count << ",\n"
       << "  \"safety_shield_activations\": " << s.safety_shield_activations << ",\n"
       << "  \"failsafe_hover_ticks\": " << s.failsafe_hover_ticks << ",\n"
       << "  \"failsafe_land_ticks\": " << s.failsafe_land_ticks << ",\n"
       << "  \"final_state\": \"" << flight_state_name(s.final_state) << "\",\n"
       << "  \"final_pos_world\": [" << s.final_pos_world.x << ", "
       << s.final_pos_world.y << ", " << s.final_pos_world.z << "]\n"
       << "}\n";
    write_text_file(path, ss.str());
}

}  // namespace

int run_simulation_scaffold(const SimRunConfig& cfg) {
    if (cfg.serve_port > 0) {
        return run_tcp_drone_server(cfg);
    }
    if (!fs::exists(cfg.spec_path)) {
        std::cerr << "Error: house spec not found: " << cfg.spec_path << "\n";
        return 2;
    }
    if (!fs::exists(cfg.preset_path)) {
        std::cerr << "Error: sensor preset not found: " << cfg.preset_path << "\n";
        return 2;
    }

    // Check if house spec explicitly requests autonomous mode
    try {
        const HouseSpec probe = load_house_spec(cfg.spec_path);
        if (cfg.autonomous || probe.flight_path.mode == "autonomous") {
            return run_autonomous_simulation(cfg);
        }
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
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

    double min_clearance = 1e9;
    for (const auto& s : traj) {
        const Vec3 pos = s.T_world_from_body.transform_point({0.0, 0.0, 0.0});
        const double d = compute_min_clearance_m(compiled, pos, true);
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
            ropts.frame_seed = cfg.seed ^ (static_cast<uint64_t>(sample.seq) * 1315423911ULL) ^
                               static_cast<uint64_t>(ci * 2654435761ULL);

            const FrameOutput frame = renderer->render(compiled.scene, intr, T_wc, ropts);
            const fs::path png_path = sensor_dir / "frames" / cam_preset.id / (idx_str + ".png");
            const fs::path depth_path = gt_dir / "depth_gt" / cam_preset.id / (idx_str + ".f32");
            if (!write_png_rgb(png_path.string(), frame.width, frame.height, frame.rgb)) {
                return 3;
            }
            if (!write_depth_f32(depth_path.string(), frame.depth_m)) {
                return 3;
            }
            if (ci > 0) traj_ofs << ", ";
            traj_ofs << "\"" << cam_preset.id << "\": {\"T_world_from_cam\": " << format_mat4_json(T_wc) << "}";
        }
        traj_ofs << "}}\n";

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
                int status_out = 1;
                if (hit.has_value()) {
                    if (hit->material_id == kMatGlass && ir_rng.next_uniform() < ir.glass_passthrough_prob) {
                        const auto behind = compiled.scene.intersect(
                            Ray{orig_w, dir_w}, hit->t + 0.02, ir.max_range_m, kMatGlass
                        );
                        if (behind.has_value()) {
                            const double noisy = behind->t + ir_rng.next_normal() * ir.range_noise_sigma_m;
                            if (noisy >= ir.min_range_m && noisy <= ir.max_range_m) {
                                range_out = noisy;
                                status_out = 0;
                            } else {
                                status_out = 2;
                            }
                        } else {
                            status_out = 2;
                        }
                    } else {
                        const double cos_inc = std::abs(Vec3::dot(dir_w, hit->normal.normalized()));
                        if (cos_inc < cos_grazing) {
                            status_out = 3;
                        } else {
                            const double noisy = hit->t + ir_rng.next_normal() * ir.range_noise_sigma_m;
                            if (noisy >= ir.min_range_m && noisy <= ir.max_range_m) {
                                range_out = noisy;
                                status_out = 0;
                            } else {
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

    write_text_file(sensor_dir / "calibration.json", serialize_calibration_json(preset));
    write_gt_common(gt_dir, cfg.spec_path, compiled);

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

int run_autonomous_simulation(const SimRunConfig& cfg) {
    HouseSpec house;
    SensorPreset preset;
    std::unique_ptr<CameraRenderer> renderer;
    try {
        house = load_house_spec(cfg.spec_path);
        preset = load_sensor_preset(cfg.preset_path);
        renderer = make_renderer(cfg.renderer_name);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 2;
    }

    SimWorld world(house, preset, std::move(renderer), cfg.seed);
    const std::string cal_json = serialize_calibration_json(preset);
    const PilotCalibration pilot_cal = parse_pilot_calibration_json(cal_json, house.flight_path.drone_radius_m);
    AutonomousPilot pilot(pilot_cal);

    if (!cfg.dry_run) {
        pilot.enable_bundle_recording(cfg.out_dir);
    }

    const fs::path out(cfg.out_dir);
    const fs::path gt_dir = out / "ground_truth";
    const fs::path depth_dir = gt_dir / "depth_gt" / preset.cameras[0].id;
    std::ofstream traj_ofs;
    if (!cfg.dry_run) {
        fs::create_directories(depth_dir);
        write_gt_common(gt_dir, cfg.spec_path, world.compiled_house());
        traj_ofs.open(gt_dir / "trajectory_gt.jsonl");
        traj_ofs << std::fixed << std::setprecision(6);
    }

    SplitMix64 wifi_rng(cfg.seed ^ 0x123456789ABCDEF0ULL);
    std::deque<std::optional<ControlSetpoint>> cmd_queue;
    for (int i = 0; i < std::max(0, cfg.wifi.latency_ticks); ++i) {
        cmd_queue.push_back(std::nullopt);
    }

    const int max_ticks = std::max(50, static_cast<int>(std::ceil(house.flight_path.max_flight_time_s * 10.0)));
    SensorPacket cur_sensor = world.sample_sensors(false);
    std::optional<VideoFramePacket> cur_video = std::nullopt;

    for (int tick = 0; tick < max_ticks; ++tick) {
        const double t_s = cur_sensor.timestamp_s;
        const bool in_blackout = (cfg.wifi.blackout_start_s >= 0.0) &&
                                 (t_s >= cfg.wifi.blackout_start_s) &&
                                 (t_s < cfg.wifi.blackout_start_s + cfg.wifi.blackout_duration_s);

        std::optional<ControlSetpoint> emitted_cmd = std::nullopt;
        if (!in_blackout) {
            ControlSetpoint cmd = pilot.on_telemetry(cur_sensor, cur_video);
            if (cfg.continuous_rgb) {
                cmd.capture_rgb = true;
            }
            if (wifi_rng.next_uniform() >= cfg.wifi.drop_prob) {
                emitted_cmd = cmd;
            }
        }

        cmd_queue.push_back(emitted_cmd);
        const std::optional<ControlSetpoint> delivered_cmd = cmd_queue.front();
        cmd_queue.pop_front();

        const auto step_res = world.step(delivered_cmd);
        cur_sensor = step_res.sensor;
        cur_video = step_res.video;

        if (!cfg.dry_run) {
            traj_ofs << "{\"seq\": " << step_res.gt.seq
                     << ", \"timestamp_s\": " << step_res.gt.timestamp_s
                     << ", \"flight_state\": \"" << flight_state_name(step_res.gt.flight_state) << "\""
                     << ", \"wall_clearance_m\": " << step_res.gt.wall_clearance_m
                     << ", \"has_rgb\": " << (step_res.gt.has_rgb ? "true" : "false")
                     << ", \"rgb_frame_index\": " << step_res.gt.rgb_frame_index
                     << ", \"T_world_from_body\": " << format_mat4_json(step_res.gt.T_world_from_body)
                     << ", \"cameras\": {\"cam0\": {\"T_world_from_cam\": "
                     << format_mat4_json(step_res.gt.T_world_from_cam0) << "}}}\n";
            if (step_res.gt.has_rgb && !step_res.gt.depth_m.empty()) {
                const fs::path dp = depth_dir / (format_index_6(step_res.gt.rgb_frame_index) + ".f32");
                write_depth_f32(dp.string(), step_res.gt.depth_m);
            }
        }

        if (pilot.is_mission_complete() || world.flight_state() == FlightState::Landed) {
            // Feed final landed packet once to pilot if link is up
            if (!in_blackout && !pilot.is_mission_complete()) {
                pilot.on_telemetry(cur_sensor, cur_video);
            }
            break;
        }
    }

    if (!cfg.dry_run) {
        pilot.finalize_recording();
        write_sim_world_summary_json(out / "sim_world_summary.json", world.summary());

        std::ostringstream manifest;
        manifest << "{\n"
                 << "  \"schema_version\": \"0.1.0\",\n"
                 << "  \"engine\": \"cpp\",\n"
                 << "  \"engine_version\": \"0.1.0\",\n"
                 << "  \"mode\": \"autonomous\",\n"
                 << "  \"renderer\": \"" << cfg.renderer_name << "\",\n"
                 << "  \"seed\": " << cfg.seed << ",\n"
                 << "  \"house_id\": \"" << house.house_id << "\",\n"
                 << "  \"preset_id\": \"" << preset.preset_id << "\",\n"
                 << "  \"min_clearance_m\": " << std::fixed << std::setprecision(6)
                 << world.summary().min_wall_clearance_m << ",\n"
                 << "  \"coordinate_convention\": {\n"
                 << "    \"world\": \"ENU_Z_UP_METERS\",\n"
                 << "    \"body\": \"FLU_X_FORWARD_Z_UP\",\n"
                 << "    \"camera\": \"OPENCV_X_RIGHT_Y_DOWN_Z_FORWARD\"\n"
                 << "  },\n"
                 << "  \"counts\": {\n"
                 << "    \"frames\": " << world.summary().total_rgb_frames << ",\n"
                 << "    \"ticks\": " << world.summary().total_ticks << "\n"
                 << "  }\n"
                 << "}\n";
        write_text_file(out / "manifest.json", manifest.str());
    }

    return 0;
}

int run_tcp_drone_server(const SimRunConfig& cfg) {
    HouseSpec house;
    SensorPreset preset;
    std::unique_ptr<CameraRenderer> renderer;
    try {
        house = load_house_spec(cfg.spec_path);
        preset = load_sensor_preset(cfg.preset_path);
        renderer = make_renderer(cfg.renderer_name);
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 2;
    }

    const int srv_fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (srv_fd < 0) {
        std::cerr << "Error: socket() failed\n";
        return 5;
    }
    int opt = 1;
    ::setsockopt(srv_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = ::htonl(INADDR_LOOPBACK);
    addr.sin_port = ::htons(static_cast<uint16_t>(cfg.serve_port));
    if (::bind(srv_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::cerr << "Error: bind() failed on port " << cfg.serve_port << "\n";
        ::close(srv_fd);
        return 5;
    }
    if (::listen(srv_fd, 1) < 0) {
        std::cerr << "Error: listen() failed\n";
        ::close(srv_fd);
        return 5;
    }

    std::cout << "DRONE_TCP_READY port=" << cfg.serve_port << std::endl;
    const int cli_fd = ::accept(srv_fd, nullptr, nullptr);
    ::close(srv_fd);
    if (cli_fd < 0) {
        std::cerr << "Error: accept() failed\n";
        return 5;
    }

    SimWorld world(house, preset, std::move(renderer), cfg.seed);
    const std::string cal_json = serialize_calibration_json(preset);
    if (!tcp_send_frame(cli_fd, 'C', cal_json.data(), static_cast<uint32_t>(cal_json.size()))) {
        ::close(cli_fd);
        return 5;
    }

    std::ofstream traj_ofs;
    fs::path depth_dir;
    if (!cfg.out_dir.empty()) {
        const fs::path gt_dir = fs::path(cfg.out_dir) / "ground_truth";
        depth_dir = gt_dir / "depth_gt" / preset.cameras[0].id;
        fs::create_directories(depth_dir);
        write_gt_common(gt_dir, cfg.spec_path, world.compiled_house());
        traj_ofs.open(gt_dir / "trajectory_gt.jsonl");
        traj_ofs << std::fixed << std::setprecision(6);
    }

    const int max_ticks = std::max(50, static_cast<int>(std::ceil(house.flight_path.max_flight_time_s * 10.0)));
    SensorPacket cur_sensor = world.sample_sensors(false);
    std::optional<VideoFramePacket> cur_video = std::nullopt;

    for (int tick = 0; tick < max_ticks; ++tick) {
        const std::string s_json = serialize_sensor_packet_json(cur_sensor);
        if (!tcp_send_frame(cli_fd, 'S', s_json.data(), static_cast<uint32_t>(s_json.size()))) {
            break;
        }
        if (cur_video.has_value() && !cur_video->rgb.empty()) {
            // Header: width(4), height(4), seq(8) + raw RGB bytes
            std::vector<uint8_t> vbuf(16 + cur_video->rgb.size());
            const uint32_t w = static_cast<uint32_t>(cur_video->width);
            const uint32_t h = static_cast<uint32_t>(cur_video->height);
            const uint64_t sq = cur_video->seq;
            std::memcpy(vbuf.data() + 0, &w, 4);
            std::memcpy(vbuf.data() + 4, &h, 4);
            std::memcpy(vbuf.data() + 8, &sq, 8);
            std::memcpy(vbuf.data() + 16, cur_video->rgb.data(), cur_video->rgb.size());
            if (!tcp_send_frame(cli_fd, 'V', vbuf.data(), static_cast<uint32_t>(vbuf.size()))) {
                break;
            }
        }

        uint8_t tag = 0;
        std::vector<uint8_t> payload;
        if (!tcp_recv_frame(cli_fd, tag, payload) || tag == 'E') {
            break;
        }
        if (tag != 'K') {
            break;
        }
        const std::string cmd_str(reinterpret_cast<const char*>(payload.data()), payload.size());
        const ControlSetpoint cmd = parse_control_setpoint_json(cmd_str);
        const auto step_res = world.step(cmd);
        cur_sensor = step_res.sensor;
        cur_video = step_res.video;

        if (!cfg.out_dir.empty()) {
            traj_ofs << "{\"seq\": " << step_res.gt.seq
                     << ", \"timestamp_s\": " << step_res.gt.timestamp_s
                     << ", \"flight_state\": \"" << flight_state_name(step_res.gt.flight_state) << "\""
                     << ", \"wall_clearance_m\": " << step_res.gt.wall_clearance_m
                     << ", \"has_rgb\": " << (step_res.gt.has_rgb ? "true" : "false")
                     << ", \"rgb_frame_index\": " << step_res.gt.rgb_frame_index
                     << ", \"T_world_from_body\": " << format_mat4_json(step_res.gt.T_world_from_body)
                     << ", \"cameras\": {\"cam0\": {\"T_world_from_cam\": "
                     << format_mat4_json(step_res.gt.T_world_from_cam0) << "}}}\n";
            if (step_res.gt.has_rgb && !step_res.gt.depth_m.empty()) {
                write_depth_f32((depth_dir / (format_index_6(step_res.gt.rgb_frame_index) + ".f32")).string(),
                                step_res.gt.depth_m);
            }
        }

        if (world.flight_state() == FlightState::Landed) {
            const std::string final_s = serialize_sensor_packet_json(cur_sensor);
            tcp_send_frame(cli_fd, 'S', final_s.data(), static_cast<uint32_t>(final_s.size()));
            tcp_send_frame(cli_fd, 'E', nullptr, 0);
            break;
        }
    }

    ::close(cli_fd);
    if (!cfg.out_dir.empty()) {
        write_sim_world_summary_json(fs::path(cfg.out_dir) / "sim_world_summary.json", world.summary());
    }
    return 0;
}

}  // namespace hm3d
