#include "hm3d/renderer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace hm3d {

FrameOutput CpuBvhRaytracer::render(
    const BvhScene& scene,
    const CameraIntrinsics& intrinsics,
    const Mat4& T_world_from_cam
) const {
    FrameOutput out;
    out.width = intrinsics.width;
    out.height = intrinsics.height;
    const size_t num_pixels = static_cast<size_t>(intrinsics.width) * static_cast<size_t>(intrinsics.height);
    out.rgb.assign(num_pixels * 3, 24);
    out.depth_m.assign(num_pixels, std::numeric_limits<float>::quiet_NaN());

    const Vec3 cam_origin = T_world_from_cam.transform_point({0.0, 0.0, 0.0});
    const Vec3 key_light_dir = Vec3{0.35, 0.45, 0.82}.normalized();

    for (int v = 0; v < intrinsics.height; ++v) {
        for (int u = 0; u < intrinsics.width; ++u) {
            const double x_c = (static_cast<double>(u) + 0.5 - intrinsics.cx) / intrinsics.fx;
            const double y_c = (static_cast<double>(v) + 0.5 - intrinsics.cy) / intrinsics.fy;
            const Vec3 dir_cam = Vec3{x_c, y_c, 1.0}.normalized();
            const Vec3 dir_world = T_world_from_cam.transform_dir(dir_cam).normalized();

            const auto hit = scene.intersect(Ray{cam_origin, dir_world});
            const size_t idx = static_cast<size_t>(v) * static_cast<size_t>(intrinsics.width) + static_cast<size_t>(u);
            if (hit.has_value()) {
                // Linear camera Z-depth = hit.t * dir_cam.z (exact projection depth along optical axis)
                out.depth_m[idx] = static_cast<float>(hit->t * dir_cam.z);
                const double ndotl = std::abs(Vec3::dot(hit->normal.normalized(), key_light_dir));
                const double shade = std::clamp(0.28 + 0.72 * ndotl, 0.0, 1.0);
                out.rgb[idx * 3 + 0] = static_cast<uint8_t>(std::clamp(hit->albedo[0] * shade, 0.0, 255.0));
                out.rgb[idx * 3 + 1] = static_cast<uint8_t>(std::clamp(hit->albedo[1] * shade, 0.0, 255.0));
                out.rgb[idx * 3 + 2] = static_cast<uint8_t>(std::clamp(hit->albedo[2] * shade, 0.0, 255.0));
            }
        }
    }
    return out;
}

std::unique_ptr<CameraRenderer> make_renderer(const std::string& backend_name) {
    if (backend_name == "cpu_bvh_raytracer") {
        return std::make_unique<CpuBvhRaytracer>();
    }
    throw std::invalid_argument("Unsupported renderer backend: " + backend_name);
}

}  // namespace hm3d
