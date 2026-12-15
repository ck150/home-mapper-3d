#include <cmath>
#include <cstdlib>
#include <iostream>

#include "hm3d/bvh.hpp"
#include "hm3d/math.hpp"
#include "hm3d/renderer.hpp"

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

    // Point 3.0m directly in front of camera (+Z_cam) should be at X = 2.0 + 0.1 + 3.0 = 5.1 in World
    const Vec3 p_world = T_wc.transform_point({0.0, 0.0, 3.0});
    expect(approx(p_world.x, 5.1), "world X mismatch");
    expect(approx(p_world.y, 3.5), "world Y mismatch");
    expect(approx(p_world.z, 1.2), "world Z mismatch");

    const Vec3 p_cam_back = T_cw.transform_point(p_world);
    expect(approx(p_cam_back.x, 0.0), "inverse cam X mismatch");
    expect(approx(p_cam_back.y, 0.0), "inverse cam Y mismatch");
    expect(approx(p_cam_back.z, 3.0), "inverse cam Z mismatch");
}

void test_bvh_and_renderer_exact_depth() {
    // Wall plane at X = 4.0 spanning Y in [0, 4], Z in [0, 3]
    std::vector<Triangle> tris = {
        Triangle{{4.0, 0.0, 0.0}, {4.0, 4.0, 0.0}, {4.0, 4.0, 3.0}, {-1.0, 0.0, 0.0}, {200, 180, 160}, 1},
        Triangle{{4.0, 0.0, 0.0}, {4.0, 4.0, 3.0}, {4.0, 0.0, 3.0}, {-1.0, 0.0, 0.0}, {200, 180, 160}, 1},
    };
    BvhScene scene;
    scene.build(tris);

    Mat4 T_wb = Mat4::identity();
    T_wb.at(0, 3) = 1.0;
    T_wb.at(1, 3) = 2.0;
    T_wb.at(2, 3) = 1.5;
    const Mat4 T_wc = T_wb * default_body_from_front_cam({0.0, 0.0, 0.0});

    const auto renderer = make_renderer("cpu_bvh_raytracer");
    const CameraIntrinsics cam{32, 24, 20.0, 20.0, 16.0, 12.0};
    const FrameOutput out1 = renderer->render(scene, cam, T_wc);
    const FrameOutput out2 = renderer->render(scene, cam, T_wc);

    // Determinism check
    expect(out1.rgb == out2.rgb, "non-deterministic render output");

    // Center pixel linear Z-depth must equal exact wall distance 4.0 - 1.0 = 3.0 m
    const size_t center = static_cast<size_t>(12) * 32 + 16;
    expect(approx(out1.depth_m[center], 3.0, 1e-4), "center depth mismatch");
}

}  // namespace

int main() {
    test_se3_inverse_and_camera_frame();
    test_bvh_and_renderer_exact_depth();
    std::cout << "All C++ core tests passed.\n";
    return 0;
}
