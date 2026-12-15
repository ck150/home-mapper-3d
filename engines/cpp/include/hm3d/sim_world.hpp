#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "hm3d/drone_link.hpp"
#include "hm3d/house.hpp"
#include "hm3d/math.hpp"
#include "hm3d/renderer.hpp"
#include "hm3d/rng.hpp"

namespace hm3d {

struct SimWorldGtRecord {
    uint64_t seq{0};
    double timestamp_s{0.0};
    Mat4 T_world_from_body;
    Mat4 T_world_from_cam0;
    bool has_rgb{false};
    int rgb_frame_index{-1};
    double wall_clearance_m{0.0};
    FlightState flight_state{FlightState::OnGround};
    std::vector<float> depth_m;
};

struct SimWorldSummary {
    uint64_t total_ticks{0};
    int total_rgb_frames{0};
    double min_wall_clearance_m{1e9};
    int collision_count{0};
    int safety_shield_activations{0};
    int failsafe_hover_ticks{0};
    int failsafe_land_ticks{0};
    FlightState final_state{FlightState::OnGround};
    Vec3 final_pos_world;
};

// Tier 1: Simulated Physical House + Drone Kinematics + Onboard Heartbeat Watchdog
// and Raw-LiDAR Reflexive Safety Shield.
// Strictly owns ground truth; exposes ONLY noisy SensorPacket (Ch A) and VideoFramePacket (Ch B).
class SimWorld {
public:
    SimWorld(
        const HouseSpec& house,
        const SensorPreset& preset,
        std::unique_ptr<CameraRenderer> renderer,
        uint64_t seed
    );

    // Emit initial sensor packet while resting on floor before first command.
    SensorPacket sample_sensors(bool safety_shield_triggered = false);

    // Render camera frame on demand (Channel B) and return both RGB packet and GT depth.
    VideoFramePacket render_camera_frame(std::vector<float>* out_depth_gt = nullptr);

    // Advance drone physics by dt = 1/10 s using an optional received setpoint.
    // std::nullopt models a dropped/missing Wi-Fi packet (triggers Heartbeat Watchdog).
    struct StepResult {
        SensorPacket sensor;
        std::optional<VideoFramePacket> video;
        SimWorldGtRecord gt;
    };
    StepResult step(const std::optional<ControlSetpoint>& cmd);

    const CompiledHouse& compiled_house() const { return compiled_; }
    const HouseSpec& house_spec() const { return house_; }
    const SensorPreset& sensor_preset() const { return preset_; }
    const SimWorldSummary& summary() const { return summary_; }
    FlightState flight_state() const { return flight_state_; }
    Vec3 pos_world() const { return pos_world_; }
    double yaw_rad() const { return yaw_rad_; }
    Mat4 T_world_from_body() const;

private:
    HouseSpec house_;
    SensorPreset preset_;
    CompiledHouse compiled_;
    std::unique_ptr<CameraRenderer> renderer_;
    uint64_t seed_{42};
    SplitMix64 ir_rng_;
    SplitMix64 imu_rng_;

    double dt_{0.1};
    uint64_t seq_{0};
    int rgb_frame_counter_{0};
    double timestamp_s_{0.0};

    Vec3 pos_world_{1.0, 1.0, 0.08};
    Vec3 vel_world_{0.0, 0.0, 0.0};
    double yaw_rad_{0.0};
    double yaw_rate_rps_{0.0};
    FlightState flight_state_{FlightState::OnGround};

    int ticks_since_valid_cmd_{0};
    SensorPacket last_sensor_;
    SimWorldSummary summary_;
};

}  // namespace hm3d
