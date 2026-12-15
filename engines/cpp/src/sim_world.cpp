#include "hm3d/sim_world.hpp"

#include <algorithm>
#include <cmath>

namespace hm3d {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kFloorRestZ = 0.08;
constexpr int kWatchdogHoverTicks = 5;  // 0.5 s @ 10 Hz
constexpr int kWatchdogLandTicks = 20;  // 2.0 s @ 10 Hz

Mat4 body_pose_mat(const Vec3& pos, double yaw) {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    Mat4 m = Mat4::identity();
    m.m = {
         c, -s, 0.0, pos.x,
         s,  c, 0.0, pos.y,
        0.0, 0.0, 1.0, pos.z,
        0.0, 0.0, 0.0, 1.0
    };
    return m;
}

}  // namespace

SimWorld::SimWorld(
    const HouseSpec& house,
    const SensorPreset& preset,
    std::unique_ptr<CameraRenderer> renderer,
    uint64_t seed
)
    : house_(house),
      preset_(preset),
      compiled_(compile_house(house)),
      renderer_(std::move(renderer)),
      seed_(seed),
      ir_rng_(seed ^ 0xA5A5A5A5A5A5A5A5ULL),
      imu_rng_(seed ^ 0x5A5A5A5A5A5A5A5AULL) {
    const auto& sp = house_.flight_path.spawn_pose_xyz_yaw;
    pos_world_ = {sp[0], sp[1], sp[2]};
    yaw_rad_ = sp[3];
    flight_state_ = (pos_world_.z <= 0.15) ? FlightState::OnGround : FlightState::Airborne;
    summary_.final_state = flight_state_;
    summary_.final_pos_world = pos_world_;
    last_sensor_ = sample_sensors(false);
}

Mat4 SimWorld::T_world_from_body() const {
    return body_pose_mat(pos_world_, yaw_rad_);
}

SensorPacket SimWorld::sample_sensors(bool safety_shield_triggered) {
    SensorPacket pkt;
    pkt.seq = seq_;
    pkt.timestamp_s = timestamp_s_;
    pkt.flight_state = flight_state_;
    pkt.safety_shield_triggered = safety_shield_triggered;

    const Mat4 T_wb = T_world_from_body();

    // Synthesize all IR sensors (360-deg planar LiDAR + vertical ToF)
    for (const auto& ir : preset_.ir_sensors) {
        IrScanPacket scan;
        scan.sensor_id = ir.id;
        scan.ranges_m.reserve(ir.rays.size());
        scan.status.reserve(ir.rays.size());
        const double cos_grazing = std::cos(ir.grazing_dropout_deg * kPi / 180.0);

        for (const auto& rdef : ir.rays) {
            const Vec3 orig_w = T_wb.transform_point(rdef.origin_body);
            const Vec3 dir_w = T_wb.transform_dir(rdef.dir_body).normalized();
            const auto hit = compiled_.scene.intersect(Ray{orig_w, dir_w}, ir.min_range_m, ir.max_range_m);

            double range_out = -1.0;
            int status_out = 1;
            if (hit.has_value()) {
                if (hit->material_id == kMatGlass && ir_rng_.next_uniform() < ir.glass_passthrough_prob) {
                    const auto behind = compiled_.scene.intersect(
                        Ray{orig_w, dir_w}, hit->t + 0.02, ir.max_range_m, kMatGlass
                    );
                    if (behind.has_value()) {
                        const double noisy = behind->t + ir_rng_.next_normal() * ir.range_noise_sigma_m;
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
                        const double noisy = hit->t + ir_rng_.next_normal() * ir.range_noise_sigma_m;
                        if (noisy >= ir.min_range_m && noisy <= ir.max_range_m) {
                            range_out = noisy;
                            status_out = 0;
                        } else {
                            status_out = 1;
                        }
                    }
                }
            }
            scan.ranges_m.push_back(range_out);
            scan.status.push_back(status_out);
        }
        pkt.ir_scans.push_back(std::move(scan));
    }

    // IMU + noisy body velocity estimate (optical flow / VIO proxy)
    const double c = std::cos(yaw_rad_);
    const double s = std::sin(yaw_rad_);
    const double vx_body = c * vel_world_.x + s * vel_world_.y;
    const double vy_body = -s * vel_world_.x + c * vel_world_.y;

    pkt.accel_body_mps2 = {
        imu_rng_.next_normal() * preset_.imu.accel_noise_sigma_mps2,
        imu_rng_.next_normal() * preset_.imu.accel_noise_sigma_mps2,
        9.81 + imu_rng_.next_normal() * preset_.imu.accel_noise_sigma_mps2
    };
    pkt.gyro_body_rps = {
        imu_rng_.next_normal() * preset_.imu.gyro_noise_sigma_rps,
        imu_rng_.next_normal() * preset_.imu.gyro_noise_sigma_rps,
        yaw_rate_rps_ + imu_rng_.next_normal() * preset_.imu.gyro_noise_sigma_rps
    };
    pkt.attitude_rpy_rad = {
        imu_rng_.next_normal() * preset_.imu.attitude_noise_sigma_rad,
        imu_rng_.next_normal() * preset_.imu.attitude_noise_sigma_rad,
        yaw_rad_ + imu_rng_.next_normal() * preset_.imu.attitude_noise_sigma_rad
    };
    pkt.est_vel_body_mps = {
        vx_body + imu_rng_.next_normal() * 0.02,
        vy_body + imu_rng_.next_normal() * 0.02,
        vel_world_.z + imu_rng_.next_normal() * 0.015
    };
    return pkt;
}

VideoFramePacket SimWorld::render_camera_frame(std::vector<float>* out_depth_gt) {
    const auto& cam_preset = preset_.cameras[0];
    const Mat4 T_wc = T_world_from_body() * cam_preset.T_body_from_cam;
    const auto intr = cam_preset.intrinsics();
    RenderOptions ropts;
    ropts.lights = house_.lights;
    ropts.texture_difficulty = house_.texture_difficulty;
    ropts.pixel_noise_sigma = cam_preset.pixel_noise_sigma;
    ropts.frame_seed = seed_ ^ (seq_ * 1315423911ULL);

    const FrameOutput frame = renderer_->render(compiled_.scene, intr, T_wc, ropts);
    if (out_depth_gt) {
        *out_depth_gt = frame.depth_m;
    }

    VideoFramePacket pkt;
    pkt.seq = seq_;
    pkt.timestamp_s = timestamp_s_;
    pkt.camera_id = cam_preset.id;
    pkt.width = frame.width;
    pkt.height = frame.height;
    pkt.rgb = frame.rgb;
    return pkt;
}

SimWorld::StepResult SimWorld::step(const std::optional<ControlSetpoint>& cmd) {
    double cmd_vx_body = 0.0;
    double cmd_vy_body = 0.0;
    double cmd_vz = 0.0;
    double cmd_yaw_rate = 0.0;
    bool want_rgb = false;
    bool allow_ground_contact = false;

    // 1. Onboard Heartbeat Watchdog & Mode Machine
    if (cmd.has_value()) {
        ticks_since_valid_cmd_ = 0;
        want_rgb = cmd->capture_rgb;

        if (flight_state_ == FlightState::Landed) {
            cmd_vx_body = cmd_vy_body = cmd_vz = cmd_yaw_rate = 0.0;
            allow_ground_contact = true;
        } else if (cmd->mode_cmd == ModeCmd::Takeoff) {
            if (flight_state_ == FlightState::OnGround || flight_state_ == FlightState::Takeoff) {
                flight_state_ = FlightState::Takeoff;
            }
            cmd_vz = std::clamp(cmd->vz_world_mps > 0.0 ? cmd->vz_world_mps : 0.55, 0.1, 0.8);
            cmd_yaw_rate = std::clamp(cmd->yaw_rate_rps, -1.0, 1.0);
            if (pos_world_.z >= 0.45) {
                flight_state_ = FlightState::Airborne;
            }
        } else if (cmd->mode_cmd == ModeCmd::Land) {
            allow_ground_contact = true;
            cmd_vx_body = std::clamp(cmd->vx_body_mps, -0.25, 0.25);
            cmd_vy_body = std::clamp(cmd->vy_body_mps, -0.25, 0.25);
            cmd_vz = std::clamp(cmd->vz_world_mps < 0.0 ? cmd->vz_world_mps : -0.35, -0.5, -0.1);
            cmd_yaw_rate = 0.0;
        } else if (cmd->mode_cmd == ModeCmd::Velocity) {
            if (flight_state_ == FlightState::FailsafeHover || flight_state_ == FlightState::FailsafeLand ||
                flight_state_ == FlightState::Takeoff) {
                flight_state_ = FlightState::Airborne;
            }
            if (flight_state_ == FlightState::Airborne) {
                cmd_vx_body = std::clamp(cmd->vx_body_mps, -0.90, 0.90);
                cmd_vy_body = std::clamp(cmd->vy_body_mps, -0.90, 0.90);
                cmd_vz = std::clamp(cmd->vz_world_mps, -0.60, 0.60);
                cmd_yaw_rate = std::clamp(cmd->yaw_rate_rps, -1.20, 1.20);
            }
        } else {
            // Hold
            if (flight_state_ == FlightState::FailsafeHover || flight_state_ == FlightState::FailsafeLand) {
                flight_state_ = FlightState::Airborne;
            }
            cmd_yaw_rate = std::clamp(cmd->yaw_rate_rps, -1.20, 1.20);
        }
    } else {
        // Missing Wi-Fi packet -> Heartbeat Watchdog
        ++ticks_since_valid_cmd_;
        if (flight_state_ != FlightState::OnGround && flight_state_ != FlightState::Landed) {
            if (ticks_since_valid_cmd_ >= kWatchdogLandTicks) {
                flight_state_ = FlightState::FailsafeLand;
                ++summary_.failsafe_land_ticks;
                cmd_vx_body = 0.0;
                cmd_vy_body = 0.0;
                cmd_vz = -0.35;
                cmd_yaw_rate = 0.0;
                allow_ground_contact = true;
            } else if (ticks_since_valid_cmd_ >= kWatchdogHoverTicks) {
                flight_state_ = FlightState::FailsafeHover;
                ++summary_.failsafe_hover_ticks;
                cmd_vx_body = 0.0;
                cmd_vy_body = 0.0;
                cmd_vz = 0.0;
                cmd_yaw_rate = 0.0;
            } else {
                // Brief packet loss (< 0.5 s): damp existing velocity smoothly
                const double c = std::cos(yaw_rad_);
                const double s = std::sin(yaw_rad_);
                cmd_vx_body = (c * vel_world_.x + s * vel_world_.y) * 0.6;
                cmd_vy_body = (-s * vel_world_.x + c * vel_world_.y) * 0.6;
                cmd_vz = vel_world_.z * 0.5;
                cmd_yaw_rate = yaw_rate_rps_ * 0.5;
            }
        }
    }

    // 2. Raw-LiDAR Reflexive Safety Shield (always active regardless of Wi-Fi / companion)
    bool shield_triggered = false;
    const double safe_xy = house_.flight_path.drone_radius_m + 0.24;
    for (const auto& scan : last_sensor_.ir_scans) {
        if (scan.sensor_id == "lidar_360") {
            const size_t n = scan.ranges_m.size();
            for (size_t i = 0; i < n; ++i) {
                if (scan.status[i] != 0) continue;
                const double r = scan.ranges_m[i];
                if (r < safe_xy) {
                    const double ang = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(n);
                    const double bx = std::cos(ang);
                    const double by = std::sin(ang);
                    const double approach = cmd_vx_body * bx + cmd_vy_body * by;
                    if (approach > 0.0) {
                        cmd_vx_body -= approach * bx;
                        cmd_vy_body -= approach * by;
                        shield_triggered = true;
                    }
                    // Soft outward push if very close to wall
                    if (r < house_.flight_path.drone_radius_m + 0.14) {
                        const double push = (house_.flight_path.drone_radius_m + 0.14 - r) * 1.5;
                        cmd_vx_body -= push * bx;
                        cmd_vy_body -= push * by;
                        shield_triggered = true;
                    }
                }
            }
        } else if (scan.sensor_id == "tof_vertical" && scan.ranges_m.size() >= 2) {
            if (scan.status[1] == 0 && scan.ranges_m[1] < 0.32 && cmd_vz > 0.0) {
                cmd_vz = 0.0;
                shield_triggered = true;
            }
            if (!allow_ground_contact && flight_state_ == FlightState::Airborne &&
                scan.status[0] == 0 && scan.ranges_m[0] < 0.28 && cmd_vz < 0.0) {
                cmd_vz = 0.0;
                shield_triggered = true;
            }
        }
    }
    if (shield_triggered) {
        ++summary_.safety_shield_activations;
    }

    // 3. Integrate bounded kinematics
    const double c = std::cos(yaw_rad_);
    const double s = std::sin(yaw_rad_);
    const Vec3 target_vel_world{
        c * cmd_vx_body - s * cmd_vy_body,
        s * cmd_vx_body + c * cmd_vy_body,
        cmd_vz
    };
    const double max_dv = 1.8 * dt_;
    const Vec3 dv = target_vel_world - vel_world_;
    const double dv_norm = dv.norm();
    if (dv_norm > max_dv) {
        vel_world_ = vel_world_ + dv * (max_dv / dv_norm);
    } else {
        vel_world_ = target_vel_world;
    }
    yaw_rate_rps_ = std::clamp(cmd_yaw_rate, -1.2, 1.2);

    Vec3 next_pos = pos_world_ + vel_world_ * dt_;
    double next_yaw = yaw_rad_ + yaw_rate_rps_ * dt_;
    while (next_yaw > kPi) next_yaw -= 2.0 * kPi;
    while (next_yaw < -kPi) next_yaw += 2.0 * kPi;

    // Floor contact handling during ground/landing
    if (next_pos.z <= kFloorRestZ) {
        next_pos.z = kFloorRestZ;
        vel_world_ = {0.0, 0.0, 0.0};
        yaw_rate_rps_ = 0.0;
        if (allow_ground_contact && flight_state_ != FlightState::OnGround) {
            flight_state_ = FlightState::Landed;
        }
    }

    // Exact BVH wall/obstacle clearance check (exclude floor triangles when near ground)
    const bool check_floor = (flight_state_ == FlightState::Airborne && next_pos.z > 0.35);
    const double clearance = compute_min_clearance_m(compiled_, next_pos, check_floor);
    if (clearance < house_.flight_path.drone_radius_m) {
        // Physical bounce/stop + record collision
        ++summary_.collision_count;
        vel_world_ = {0.0, 0.0, 0.0};
        next_pos = pos_world_;
    }
    summary_.min_wall_clearance_m = std::min(summary_.min_wall_clearance_m, clearance);

    pos_world_ = next_pos;
    yaw_rad_ = next_yaw;
    ++seq_;
    timestamp_s_ = static_cast<double>(seq_) * dt_;

    // 4. Sample new sensors & optional RGB frame
    last_sensor_ = sample_sensors(shield_triggered);

    StepResult res;
    res.sensor = last_sensor_;
    res.gt.seq = seq_;
    res.gt.timestamp_s = timestamp_s_;
    res.gt.T_world_from_body = T_world_from_body();
    res.gt.T_world_from_cam0 = res.gt.T_world_from_body * preset_.cameras[0].T_body_from_cam;
    res.gt.wall_clearance_m = clearance;
    res.gt.flight_state = flight_state_;

    if (want_rgb) {
        res.video = render_camera_frame(&res.gt.depth_m);
        res.gt.has_rgb = true;
        res.gt.rgb_frame_index = rgb_frame_counter_++;
        ++summary_.total_rgb_frames;
    }

    summary_.total_ticks = seq_;
    summary_.final_state = flight_state_;
    summary_.final_pos_world = pos_world_;
    return res;
}

}  // namespace hm3d
