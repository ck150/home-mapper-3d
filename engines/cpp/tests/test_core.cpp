#include <cmath>
#include <cstdlib>
#include <iostream>

#include "hm3d/bvh.hpp"
#include "hm3d/drone_link.hpp"
#include "hm3d/house.hpp"
#include "hm3d/json.hpp"
#include "hm3d/math.hpp"
#include "hm3d/pilot.hpp"
#include "hm3d/renderer.hpp"
#include "hm3d/sim_world.hpp"

using namespace hm3d;

namespace {

void expect(bool cond, const char* msg) {
    if (!cond) {
        std::cerr << "TEST FAILED: " << msg << "\n";
        std::exit(1);
    }
}

bool approx(double a, double b, double eps = 1e-6) {
    return std::abs(a - b) <= eps;
}

void test_se3_inverse_and_camera_frame() {
    Mat4 T_wb = Mat4::identity();
    T_wb.at(0, 3) = 2.0;
    T_wb.at(1, 3) = 3.5;
    T_wb.at(2, 3) = 1.2;

    const Mat4 T_bc = default_body_from_front_cam({0.1, 0.0, 0.0});
    const Mat4 T_wc = T_wb * T_bc;
    const Mat4 T_cw = T_wc.inverse_se3();

    const Vec3 p_world = T_wc.transform_point({0.0, 0.0, 3.0});
    expect(approx(p_world.x, 5.1), "world X mismatch");
    expect(approx(p_world.y, 3.5), "world Y mismatch");
    expect(approx(p_world.z, 1.2), "world Z mismatch");

    const Vec3 p_cam_back = T_cw.transform_point(p_world);
    expect(approx(p_cam_back.x, 0.0), "inverse cam X mismatch");
    expect(approx(p_cam_back.y, 0.0), "inverse cam Y mismatch");
    expect(approx(p_cam_back.z, 3.0), "inverse cam Z mismatch");
}

void test_brown_conrady_roundtrip() {
    CameraIntrinsics cam{640, 480, 293.2, 293.2, 320.0, 240.0, {-0.08, 0.015, 0.001, -0.001, 0.0}};
    const double test_pts[4][2] = {{0.0, 0.0}, {0.45, -0.32}, {-0.75, 0.50}, {0.82, 0.61}};
    for (const auto& pt : test_pts) {
        const auto d = cam.distort_normalized(pt[0], pt[1]);
        const auto u = cam.undistort_normalized(d[0], d[1]);
        expect(approx(u[0], pt[0], 1e-8), "Brown-Conrady X roundtrip failed");
        expect(approx(u[1], pt[1], 1e-8), "Brown-Conrady Y roundtrip failed");
    }
}

void test_json_parser() {
    const JsonValue v = parse_json(R"({"a": 1.5, "b": [true, false, null, "ok"], "c": {"x": -42}})");
    expect(approx(v.at("a").as_number(), 1.5), "json number");
    expect(v.at("b").as_array()[0].as_bool() == true, "json true");
    expect(v.at("b").as_array()[2].is_null(), "json null");
    expect(v.at("b").as_array()[3].as_string() == "ok", "json string");
    expect(v.at("c").at("x").as_int() == -42, "json nested int");
}

void test_bvh_and_renderer_exact_depth() {
    std::vector<Triangle> tris = {
        Triangle{{4.0, 0.0, 0.0}, {4.0, 4.0, 0.0}, {4.0, 4.0, 3.0}, {-1.0, 0.0, 0.0}, {200, 180, 160}, kMatWall},
        Triangle{{4.0, 0.0, 0.0}, {4.0, 4.0, 3.0}, {4.0, 0.0, 3.0}, {-1.0, 0.0, 0.0}, {200, 180, 160}, kMatWall},
    };
    BvhScene scene;
    scene.build(tris);

    Mat4 T_wb = Mat4::identity();
    T_wb.at(0, 3) = 1.0;
    T_wb.at(1, 3) = 2.0;
    T_wb.at(2, 3) = 1.5;
    const Mat4 T_wc = T_wb * default_body_from_front_cam({0.0, 0.0, 0.0});

    const auto renderer = make_renderer("cpu_bvh_raytracer");
    const CameraIntrinsics cam{32, 24, 20.0, 20.0, 16.0, 12.0, {}};
    const FrameOutput out1 = renderer->render(scene, cam, T_wc);
    const FrameOutput out2 = renderer->render(scene, cam, T_wc);

    expect(out1.rgb == out2.rgb, "non-deterministic render output");
    const size_t center = static_cast<size_t>(12) * 32 + 16;
    expect(approx(out1.depth_m[center], 3.0, 1e-4), "center depth mismatch");
}

void test_safety_shield_and_watchdog() {
    // Minimal 4x4x2.7 room
    HouseSpec h;
    h.house_id = "test_box";
    h.ceiling_height_m = 2.7;
    h.rooms.push_back(RoomSpec{"r0", "Box", {0, 0, 4, 4}, "wood_plank"});
    h.walls.push_back(WallSpec{"s", {0, 0}, {4, 0}, 0.16, 2.7, "drywall", {240, 230, 180}});
    h.walls.push_back(WallSpec{"n", {0, 4}, {4, 4}, 0.16, 2.7, "drywall", {240, 230, 180}});
    h.walls.push_back(WallSpec{"w", {0, 0}, {0, 4}, 0.16, 2.7, "drywall", {240, 230, 180}});
    h.walls.push_back(WallSpec{"e", {4, 0}, {4, 4}, 0.16, 2.7, "drywall", {240, 230, 180}});
    h.flight_path.drone_radius_m = 0.25;
    h.flight_path.spawn_pose_xyz_yaw = {2.0, 2.0, 1.35, 0.0};

    SensorPreset p;
    CameraPreset c;
    c.width = 64;
    c.height = 48;
    c.T_body_from_cam = default_body_from_front_cam();
    p.cameras.push_back(c);

    IrSensorPreset lidar;
    lidar.id = "lidar_360";
    lidar.kind = "planar_lidar_2d";
    lidar.range_noise_sigma_m = 0.0;
    for (int i = 0; i < 360; ++i) {
        const double a = (2.0 * 3.14159265358979323846 * i) / 360.0;
        lidar.rays.push_back({{0, 0, 0.06}, {std::cos(a), std::sin(a), 0.0}});
    }
    p.ir_sensors.push_back(lidar);

    IrSensorPreset tof;
    tof.id = "tof_vertical";
    tof.kind = "fixed_beams";
    tof.range_noise_sigma_m = 0.0;
    tof.rays.push_back({{0, 0, -0.04}, {0, 0, -1.0}});
    tof.rays.push_back({{0, 0, 0.08}, {0, 0, 1.0}});
    p.ir_sensors.push_back(tof);

    // 1. Raw-LiDAR Safety Shield blocks full-speed command straight into East wall
    {
        SimWorld world(h, p, make_renderer("cpu_bvh_raytracer"), 1);
        for (int t = 0; t < 60; ++t) {
            ControlSetpoint suicidal;
            suicidal.mode_cmd = ModeCmd::Velocity;
            suicidal.vx_body_mps = 0.90;
            world.step(suicidal);
        }
        expect(world.summary().collision_count == 0, "Safety shield failed to prevent wall collision");
        expect(world.summary().safety_shield_activations > 0, "Safety shield never triggered");
        expect(world.summary().min_wall_clearance_m >= 0.25, "Clearance violated drone radius");
    }

    // 2. Heartbeat Watchdog triggers FailsafeHover -> FailsafeLand -> Landed on link blackout
    {
        SimWorld world(h, p, make_renderer("cpu_bvh_raytracer"), 2);
        for (int t = 0; t < 80; ++t) {
            world.step(std::nullopt);
            if (world.flight_state() == FlightState::Landed) break;
        }
        expect(world.summary().failsafe_hover_ticks > 0, "Watchdog did not enter FAILSAFE_HOVER");
        expect(world.summary().failsafe_land_ticks > 0, "Watchdog did not enter FAILSAFE_LAND");
        expect(world.flight_state() == FlightState::Landed, "Watchdog did not safely land drone");
        expect(world.summary().collision_count == 0, "Watchdog landing collided");
    }
}

}  // namespace

int main() {
    test_se3_inverse_and_camera_frame();
    test_brown_conrady_roundtrip();
    test_json_parser();
    test_bvh_and_renderer_exact_depth();
    test_safety_shield_and_watchdog();
    std::cout << "All C++ core tests passed.\n";
    return 0;
}
