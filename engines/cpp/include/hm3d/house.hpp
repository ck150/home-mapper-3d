#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "hm3d/bvh.hpp"
#include "hm3d/math.hpp"
#include "hm3d/renderer.hpp"

namespace hm3d {

constexpr uint32_t kMatGeneric = 0;
constexpr uint32_t kMatWall = 1;
constexpr uint32_t kMatFloor = 2;
constexpr uint32_t kMatCeiling = 3;
constexpr uint32_t kMatWoodDoor = 4;
constexpr uint32_t kMatGlass = 5;
constexpr uint32_t kMatFrame = 6;
constexpr uint32_t kMatObstacle = 7;

struct RoomSpec {
    std::string id;
    std::string name;
    std::array<double, 4> bounds_xy_m{0, 0, 4, 4};  // min_x, min_y, max_x, max_y
    std::string floor_material{"wood_plank"};
};

struct WallSpec {
    std::string id;
    std::array<double, 2> start_xy_m{0, 0};
    std::array<double, 2> end_xy_m{4, 0};
    double thickness_m{0.16};
    double height_m{2.7};
    std::string material{"drywall"};
    std::array<uint8_t, 3> color_rgb{235, 232, 224};
};

struct OpeningSpec {
    std::string id;
    std::string wall_id;
    std::string kind{"doorway"};  // doorway | window
    double offset_m{0.0};
    double width_m{0.9};
    double sill_height_m{0.0};
    double height_m{2.1};
    std::string material{"open"};  // open | wood_door | glass
    std::array<uint8_t, 3> color_rgb{130, 82, 48};
};

struct ObstacleSpec {
    std::string id;
    std::string name;
    std::array<double, 2> center_xy_m{0, 0};
    std::array<double, 3> size_xyz_m{1, 1, 1};
    double yaw_rad{0.0};
    std::string material{"wood"};
    std::array<uint8_t, 3> color_rgb{150, 120, 95};
};

struct FlightPathSpec {
    std::string mode{"waypoints"};  // waypoints | orbit_inward | autonomous
    double drone_radius_m{0.25};
    double nominal_speed_mps{0.75};
    bool closed_loop{true};
    int num_frames{36};
    std::array<double, 4> spawn_pose_xyz_yaw{1.05, 1.05, 0.08, 0.35};
    double max_flight_time_s{60.0};
    std::array<double, 2> orbit_center_xy_m{2.5, 2.0};
    std::array<double, 2> orbit_radius_xy_m{1.15, 0.85};
    double base_height_m{1.35};
    double z_amplitude_m{0.18};
    double start_angle_rad{-1.5707963267948966};
    std::vector<Vec3> waypoints_xyz_m;
};

struct HouseSpec {
    std::string schema_version{"0.1.0"};
    std::string house_id;
    double ceiling_height_m{2.7};
    int texture_difficulty{1};
    std::array<uint8_t, 3> floor_color_rgb{186, 152, 114};
    std::array<uint8_t, 3> ceiling_color_rgb{242, 242, 238};
    std::vector<RoomSpec> rooms;
    std::vector<WallSpec> walls;
    std::vector<OpeningSpec> openings;
    std::vector<ObstacleSpec> obstacles;
    std::vector<PointLight> lights;
    FlightPathSpec flight_path;
};

struct CameraPreset {
    std::string id{"cam0"};
    int width{640};
    int height{480};
    double rate_hz{10.0};
    double hfov_deg{95.0};
    double pixel_noise_sigma{0.0};
    DistortionCoeffs distortion;
    Mat4 T_body_from_cam;

    CameraIntrinsics intrinsics() const;
};

struct IrRayDef {
    Vec3 origin_body;
    Vec3 dir_body;
};

struct IrSensorPreset {
    std::string id;
    std::string kind;
    double rate_hz{10.0};
    double min_range_m{0.1};
    double max_range_m{12.0};
    double range_noise_sigma_m{0.015};
    double grazing_dropout_deg{82.0};
    double glass_passthrough_prob{0.85};
    std::vector<IrRayDef> rays;
};

struct ImuPreset {
    double rate_hz{100.0};
    double accel_noise_sigma_mps2{0.05};
    double gyro_noise_sigma_rps{0.008};
    double attitude_noise_sigma_rad{0.015};
    double odom_drift_rate_per_m{0.02};
};

struct SensorPreset {
    std::string schema_version{"0.1.0"};
    std::string preset_id;
    std::vector<CameraPreset> cameras;
    std::vector<IrSensorPreset> ir_sensors;
    ImuPreset imu;
};

struct CompiledOpeningGt {
    OpeningSpec spec;
    Vec3 wall_start;
    Vec3 wall_tangent;
    Vec3 wall_normal;
    Vec3 panel_center_world;
    double wall_thickness_m{0.16};
    double panel_thickness_m{0.04};
    std::array<Vec3, 4> inner_corners_plus;   // corners on +normal face of opening
    std::array<Vec3, 4> inner_corners_minus;  // corners on -normal face of opening
};

struct CompiledHouse {
    BvhScene scene;
    std::vector<WallSpec> walls;
    std::vector<CompiledOpeningGt> openings;
    double min_x{0.0};
    double max_x{0.0};
    double min_y{0.0};
    double max_y{0.0};
    double ceiling_height_m{2.7};
};

struct TrajectorySample {
    int seq{0};
    double timestamp_s{0.0};
    Mat4 T_world_from_body;
    Vec3 velocity_world;
    double yaw_rad{0.0};
};

HouseSpec load_house_spec(const std::string& path);
SensorPreset load_sensor_preset(const std::string& path);
CompiledHouse compile_house(const HouseSpec& spec);
std::vector<TrajectorySample> generate_trajectory(const HouseSpec& spec, double rate_hz);
double compute_min_clearance_m(const CompiledHouse& compiled, const Vec3& pos_world, bool include_floor = true);
bool write_house_ply(const std::string& path, const std::vector<Triangle>& tris);
std::string serialize_calibration_json(const SensorPreset& preset);
std::string serialize_walls_gt_json(const CompiledHouse& compiled);
std::string serialize_openings_gt_json(const CompiledHouse& compiled);

}  // namespace hm3d
