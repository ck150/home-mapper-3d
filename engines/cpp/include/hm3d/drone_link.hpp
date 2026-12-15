#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "hm3d/math.hpp"

namespace hm3d {

enum class FlightState : int {
    OnGround = 0,
    Takeoff = 1,
    Airborne = 2,
    FailsafeHover = 3,
    FailsafeLand = 4,
    Landed = 5,
};

inline const char* flight_state_name(FlightState s) {
    switch (s) {
        case FlightState::OnGround: return "ON_GROUND";
        case FlightState::Takeoff: return "TAKEOFF";
        case FlightState::Airborne: return "AIRBORNE";
        case FlightState::FailsafeHover: return "FAILSAFE_HOVER";
        case FlightState::FailsafeLand: return "FAILSAFE_LAND";
        case FlightState::Landed: return "LANDED";
    }
    return "UNKNOWN";
}

enum class ModeCmd : int {
    Hold = 0,
    Takeoff = 1,
    Velocity = 2,
    Land = 3,
};

struct IrScanPacket {
    std::string sensor_id;
    std::vector<double> ranges_m;
    std::vector<int> status;  // 0=valid, 1=out_of_range, 2=glass_passthrough, 3=grazing
};

// Channel A: Priority Telemetry (Drone -> Pilot, 10 Hz)
struct SensorPacket {
    uint64_t seq{0};
    double timestamp_s{0.0};
    FlightState flight_state{FlightState::OnGround};
    std::vector<IrScanPacket> ir_scans;
    std::array<double, 3> accel_body_mps2{0.0, 0.0, 9.81};
    std::array<double, 3> gyro_body_rps{0.0, 0.0, 0.0};
    std::array<double, 3> attitude_rpy_rad{0.0, 0.0, 0.0};
    std::array<double, 3> est_vel_body_mps{0.0, 0.0, 0.0};
    bool safety_shield_triggered{false};
};

// Channel B: Synced Video Frame Stream (Drone -> Pilot)
struct VideoFramePacket {
    uint64_t seq{0};
    double timestamp_s{0.0};
    std::string camera_id{"cam0"};
    int width{0};
    int height{0};
    std::vector<uint8_t> rgb;
};

// Channel A: Control Setpoint & Heartbeat (Pilot -> Drone, 10 Hz)
struct ControlSetpoint {
    uint64_t heartbeat_seq{0};
    uint64_t ack_sensor_seq{0};
    ModeCmd mode_cmd{ModeCmd::Hold};
    double vx_body_mps{0.0};
    double vy_body_mps{0.0};
    double vz_world_mps{0.0};
    double yaw_rate_rps{0.0};
    bool capture_rgb{false};
};

struct WifiFaultConfig {
    double drop_prob{0.0};          // Probability [0,1) of dropping a command packet
    int latency_ticks{0};           // Round-trip command delay in 10 Hz ticks
    double blackout_start_s{-1.0};  // Forced full link blackout start time (< 0 disables)
    double blackout_duration_s{0.0};
};

// Wire-level serialization & POSIX TCP socket helpers (zero external deps)
std::string serialize_sensor_packet_json(const SensorPacket& pkt);
SensorPacket parse_sensor_packet_json(const std::string& json_text);

std::string serialize_control_setpoint_json(const ControlSetpoint& cmd);
ControlSetpoint parse_control_setpoint_json(const std::string& json_text);

bool tcp_send_frame(int fd, uint8_t tag, const void* payload, uint32_t len);
bool tcp_recv_frame(int fd, uint8_t& tag, std::vector<uint8_t>& payload);

}  // namespace hm3d
