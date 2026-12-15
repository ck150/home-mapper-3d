#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hm3d/bvh.hpp"
#include "hm3d/math.hpp"

namespace hm3d {

struct DistortionCoeffs {
    double k1{0.0};
    double k2{0.0};
    double p1{0.0};
    double p2{0.0};
    double k3{0.0};

    bool is_zero() const {
        return k1 == 0.0 && k2 == 0.0 && p1 == 0.0 && p2 == 0.0 && k3 == 0.0;
    }
};

struct PointLight {
    std::string id;
    Vec3 position;
    double intensity{1.0};
    std::array<double, 3> color_rgb{1.0, 1.0, 1.0};
};

struct CameraIntrinsics {
    int width{640};
    int height{480};
    double fx{300.0};
    double fy{300.0};
    double cx{320.0};
    double cy{240.0};
    DistortionCoeffs distortion{};

    // OpenCV forward projection with Brown-Conrady distortion:
    // normalized (x_n, y_n) -> distorted (x_d, y_d)
    std::array<double, 2> distort_normalized(double xn, double yn) const;

    // Exact iterative inverse of Brown-Conrady distortion for ray casting
    std::array<double, 2> undistort_normalized(double xd, double yd) const;

    // Project a 3D camera-frame point (Z > 0) to pixel coordinates (u, v)
    std::array<double, 2> project_cam_point(const Vec3& p_cam) const;
};

struct RenderOptions {
    std::vector<PointLight> lights;
    int texture_difficulty{1};
    double pixel_noise_sigma{0.0};
    uint64_t frame_seed{0};
};

struct FrameOutput {
    int width{0};
    int height{0};
    std::vector<uint8_t> rgb;    // width * height * 3 (RGB8)
    std::vector<float> depth_m;  // width * height (linear camera Z in meters; NaN if no hit)
};

// Extensible renderer interface:
// - Default backend: CpuBvhRaytracer (Option A)
// - Future drop-in backend: CpuScanlineRasterizer (Option B)
class CameraRenderer {
public:
    virtual ~CameraRenderer() = default;
    virtual std::string name() const = 0;
    virtual FrameOutput render(
        const BvhScene& scene,
        const CameraIntrinsics& intrinsics,
        const Mat4& T_world_from_cam,
        const RenderOptions& opts = RenderOptions{}
    ) const = 0;
};

class CpuBvhRaytracer final : public CameraRenderer {
public:
    std::string name() const override { return "cpu_bvh_raytracer"; }
    FrameOutput render(
        const BvhScene& scene,
        const CameraIntrinsics& intrinsics,
        const Mat4& T_world_from_cam,
        const RenderOptions& opts = RenderOptions{}
    ) const override;
};

std::unique_ptr<CameraRenderer> make_renderer(const std::string& backend_name);

}  // namespace hm3d
