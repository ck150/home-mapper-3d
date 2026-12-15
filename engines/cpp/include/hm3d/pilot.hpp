#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "hm3d/drone_link.hpp"

namespace hm3d {

// Hardware-only calibration received by the blind Pilot over DroneLink.
// Contains ZERO information about the house geometry.
struct PilotCameraCal {
    std::string id{"cam0"};
    int width{640};
    int height{480};
    double fx{293.0};
    double fy{293.0};
    double cx{320.0};
    double cy{240.0};
    double hfov_rad{1.658};  // ~95 deg
};

struct PilotIrCal {
    std::string id;
    double min_range_m{0.12};
    double max_range_m{12.0};
    std::vector<std::array<double, 3>> origins_body;
    std::vector<std::array<double, 3>> dirs_body;
};

struct PilotCalibration {
    double drone_radius_m{0.25};
    double nominal_speed_mps{0.65};
    std::string raw_calibration_json;
    PilotCameraCal camera;
    std::vector<PilotIrCal> ir_sensors;
};

PilotCalibration parse_pilot_calibration_json(
    const std::string& calibration_json,
    double drone_radius_m = 0.25
);

struct PilotPose2D {
    double x{0.0};
    double y{0.0};
    double z{0.08};
    double yaw{0.0};
};

struct PilotPoseTraceEntry {
    uint64_t seq{0};
    double timestamp_s{0.0};
    PilotPose2D est_pose;
    double visual_coverage_ratio{0.0};
    int active_frontiers{0};
    int active_viewpoints{0};
    std::string planner_state;
};

struct PilotSummary {
    bool mission_complete{false};
    uint64_t ticks_processed{0};
    int rgb_frames_received{0};
    double final_visual_coverage_ratio{0.0};
    int total_occupied_cells{0};
    int seen_occupied_cells{0};
    int topological_hubs{0};
    double estimated_ceiling_height_m{0.0};
    PilotPose2D final_est_pose;
    std::vector<PilotPoseTraceEntry> trace;
};

// Tier 2: 100% Blind Autonomous Indoor Exploration Pilot.
// Runs onboard or on a nearby companion machine over Wi-Fi/TCP.
// Strictly takes ONLY PilotCalibration + live SensorPacket (Ch A) + VideoFramePacket (Ch B).
class AutonomousPilot {
public:
    explicit AutonomousPilot(const PilotCalibration& cal);

    // Optional: configure output directory where the pilot records sensor_stream/
    // as packets arrive over DroneLink.
    void enable_bundle_recording(const std::string& out_dir);

    // Process incoming Channel A sensor packet and optional Channel B RGB video frame,
    // returning the next velocity/yaw ControlSetpoint.
    ControlSetpoint on_telemetry(
        const SensorPacket& sensor,
        const std::optional<VideoFramePacket>& video
    );

    bool is_mission_complete() const { return mission_complete_; }
    const PilotSummary& summary() const { return summary_; }
    PilotPose2D est_pose() const { return pose_; }

    // Write pilot_metrics.json & finalize recorded sensor_stream/
    bool finalize_recording();

    // Debug/visualization export of the pilot's self-built occupancy + visual coverage grid
    bool export_map_json(const std::string& path) const;

private:
    enum class PlannerState {
        Takeoff,
        InitialSweep,
        ExploreAndInspect,
        ReturnToHome,
        Landing,
        Done
    };

    struct Viewpoint {
        double x{0.0};
        double y{0.0};
        double yaw{0.0};
        bool is_frontier{false};
        int score{0};
    };

    static const char* planner_state_name(PlannerState s);

    // Grid coordinate helpers (Takeoff-Local frame centered at (0,0))
    bool world_to_grid(double x, double y, int& gx, int& gy) const;
    void grid_to_world(int gx, int gy, double& x, double& y) const;
    int cell_idx(int gx, int gy) const { return gy * grid_w_ + gx; }

    // Classical robotics subsystems
    void update_altitude_from_tof(const SensorPacket& sensor);
    void run_correlative_scan_match(const SensorPacket& sensor);
    void update_occupancy_grid(const SensorPacket& sensor);
    void rebuild_coarse_pyramid();
    void compute_esdf();
    void mark_visual_coverage_from_frame();

    std::vector<Viewpoint> extract_frontier_viewpoints() const;
    std::vector<Viewpoint> extract_visual_inspection_viewpoints() const;
    std::vector<Viewpoint> sequence_viewpoints_atsp(const std::vector<Viewpoint>& vps) const;
    std::vector<std::array<double, 2>> plan_esdf_astar(double gx_m, double gy_m) const;
    void record_topological_hub();

    void record_incoming_data(
        const SensorPacket& sensor,
        const std::optional<VideoFramePacket>& video
    );

    PilotCalibration cal_;
    double dt_{0.1};
    bool has_prev_sensor_{false};
    bool map_seeded_{false};
    uint64_t heartbeat_counter_{0};
    bool mission_complete_{false};
    PlannerState state_{PlannerState::Takeoff};

    // Takeoff-local estimated pose
    PilotPose2D pose_{0.0, 0.0, 0.08, 0.0};
    double est_room_height_m_{2.6};
    double target_cruise_z_{1.30};
    bool room_height_locked_{false};

    // 2D Occupancy Grid + Visual Wall Coverage + Coarse Pyramid + Exact ESDF
    static constexpr double kRes = 0.05;
    static constexpr int kGridSize = 280;  // 14m x 14m
    static constexpr int kCoarseFactor = 4;
    int grid_w_{kGridSize};
    int grid_h_{kGridSize};
    double origin_x_{-0.5 * kGridSize * kRes};
    double origin_y_{-0.5 * kGridSize * kRes};
    std::vector<float> log_odds_;
    std::vector<uint8_t> visual_seen_;
    std::vector<uint8_t> glass_suspect_;
    std::vector<float> coarse_max_;
    std::vector<float> esdf_m_;

    // Planning state
    double initial_sweep_accum_rad_{0.0};
    double last_yaw_for_sweep_{0.0};
    std::optional<Viewpoint> current_target_;
    std::vector<std::array<double, 2>> current_path_;
    int replan_cooldown_{0};
    int target_dwell_ticks_{0};
    int stuck_ticks_{0};
    PilotPose2D last_rgb_pose_{0.0, 0.0, 0.08, 0.0};
    bool has_captured_rgb_{false};
    std::vector<std::array<double, 2>> visited_hubs_;

    // Recording
    std::string record_out_dir_;
    int recorded_rgb_count_{0};
    std::string ir_jsonl_buf_;
    std::string imu_jsonl_buf_;

    PilotSummary summary_;
};

}  // namespace hm3d
