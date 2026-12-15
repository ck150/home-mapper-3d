#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "hm3d/bvh.hpp"
#include "hm3d/math.hpp"

namespace hm3d {

struct CameraIntrinsics {
    int width{640};
    int height{480};
    double fx{300.0};
    double fy{300.0};
    double cx{320.0};
    double cy{240.0};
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
        const Mat4& T_world_from_cam
    ) const = 0;
};

class CpuBvhRaytracer final : public CameraRenderer {
public:
    std::string name() const override { return "cpu_bvh_raytracer"; }
    FrameOutput render(
        const BvhScene& scene,
        const CameraIntrinsics& intrinsics,
        const Mat4& T_world_from_cam
    ) const override;
};

std::unique_ptr<CameraRenderer> make_renderer(const std::string& backend_name);

}  // namespace hm3d
