#include "hm3d/renderer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

#include "hm3d/house.hpp"
#include "hm3d/rng.hpp"

namespace hm3d {

std::array<double, 2> CameraIntrinsics::distort_normalized(double xn, double yn) const {
    if (distortion.is_zero()) {
        return {xn, yn};
    }
    const double r2 = xn * xn + yn * yn;
    const double r4 = r2 * r2;
    const double r6 = r4 * r2;
    const double radial = 1.0 + distortion.k1 * r2 + distortion.k2 * r4 + distortion.k3 * r6;
    const double xd = xn * radial + 2.0 * distortion.p1 * xn * yn + distortion.p2 * (r2 + 2.0 * xn * xn);
    const double yd = yn * radial + distortion.p1 * (r2 + 2.0 * yn * yn) + 2.0 * distortion.p2 * xn * yn;
    return {xd, yd};
}

std::array<double, 2> CameraIntrinsics::undistort_normalized(double xd, double yd) const {
    if (distortion.is_zero()) {
        return {xd, yd};
    }
    double xn = xd;
    double yn = yd;
    for (int iter = 0; iter < 10; ++iter) {
        const double r2 = xn * xn + yn * yn;
        const double r4 = r2 * r2;
        const double r6 = r4 * r2;
        const double radial = 1.0 + distortion.k1 * r2 + distortion.k2 * r4 + distortion.k3 * r6;
        const double dx = 2.0 * distortion.p1 * xn * yn + distortion.p2 * (r2 + 2.0 * xn * xn);
        const double dy = distortion.p1 * (r2 + 2.0 * yn * yn) + 2.0 * distortion.p2 * xn * yn;
        const double next_x = (xd - dx) / radial;
        const double next_y = (yd - dy) / radial;
        if (std::abs(next_x - xn) < 1e-11 && std::abs(next_y - yn) < 1e-11) {
            xn = next_x;
            yn = next_y;
            break;
        }
        xn = next_x;
        yn = next_y;
    }
    return {xn, yn};
}

std::array<double, 2> CameraIntrinsics::project_cam_point(const Vec3& p_cam) const {
    const double xn = p_cam.x / p_cam.z;
    const double yn = p_cam.y / p_cam.z;
    const auto d = distort_normalized(xn, yn);
    return {fx * d[0] + cx, fy * d[1] + cy};
}

namespace {

// Deterministic procedural surface modulation preserving faithful RGB colors
// while providing crisp classical CV texture cues.
std::array<double, 3> evaluate_surface_albedo(const Hit& hit, int texture_difficulty) {
    double r = static_cast<double>(hit.albedo[0]) / 255.0;
    double g = static_cast<double>(hit.albedo[1]) / 255.0;
    double b = static_cast<double>(hit.albedo[2]) / 255.0;

    const double px = hit.position.x;
    const double py = hit.position.y;
    const double pz = hit.position.z;

    if (hit.material_id == kMatWall) {
        // Subtle light baseboard near floor for natural architectural grounding
        if (pz < 0.09) {
            r = std::min(1.0, r * 0.96 + 0.04);
            g = std::min(1.0, g * 0.96 + 0.04);
            b = std::min(1.0, b * 0.96 + 0.05);
        } else {
            const double amp = (texture_difficulty == 0) ? 0.05 : (texture_difficulty == 1 ? 0.016 : 0.006);
            // Multi-octave fine plaster grain (avoids periodic diagonal banding)
            const double g1 = std::sin(px * 41.3 + py * 37.7 + pz * 29.1);
            const double g2 = std::cos(px * 73.1 - py * 67.3 + pz * 53.9);
            const double g3 = std::sin((px + py) * 113.7 - pz * 97.3);
            const double mod = 1.0 + amp * ((g1 + g2 + g3) / 3.0);
            r *= mod;
            g *= mod;
            b *= mod;
        }
    } else if (hit.material_id == kMatFloor) {
        // Subtle wood planks
        const double plank_y = std::fmod(std::abs(py), 0.18);
        const int row_idx = static_cast<int>(std::floor(py / 0.18));
        const double plank_x = std::fmod(std::abs(px + 0.45 * static_cast<double>(row_idx)), 1.10);
        double mod = 1.0 + 0.04 * std::sin(px * 12.0 + static_cast<double>(row_idx) * 2.1);
        if (plank_y < 0.006 || plank_x < 0.006) {
            mod *= 0.82;
        }
        r *= mod;
        g *= mod;
        b *= mod;
    } else if (hit.material_id == kMatWoodDoor) {
        // Vertical wood grain + subtle door panel relief
        const double grain = 1.0 + 0.05 * std::sin((px + py) * 45.0) * std::cos(pz * 6.0);
        r *= grain;
        g *= grain;
        b *= grain;
    } else if (hit.material_id == kMatGlass) {
        // Cool subtle neutral-grey window reflection gradient
        const double grad = 0.92 + 0.14 * std::clamp((pz - 0.90) / 1.30, 0.0, 1.0);
        r *= grad;
        g *= grad;
        b *= grad;
    }

    return {
        std::clamp(r, 0.0, 1.0),
        std::clamp(g, 0.0, 1.0),
        std::clamp(b, 0.0, 1.0),
    };
}

}  // namespace

FrameOutput CpuBvhRaytracer::render(
    const BvhScene& scene,
    const CameraIntrinsics& intrinsics,
    const Mat4& T_world_from_cam,
    const RenderOptions& opts
) const {
    FrameOutput out;
    out.width = intrinsics.width;
    out.height = intrinsics.height;
    const size_t num_pixels = static_cast<size_t>(intrinsics.width) * static_cast<size_t>(intrinsics.height);
    out.rgb.assign(num_pixels * 3, 24);
    out.depth_m.assign(num_pixels, std::numeric_limits<float>::quiet_NaN());

    const Vec3 cam_origin = T_world_from_cam.transform_point({0.0, 0.0, 0.0});
    std::vector<PointLight> lights = opts.lights;
    if (lights.empty()) {
        lights.push_back(PointLight{"default", {2.5, 2.0, 2.55}, 1.0, {1.0, 0.98, 0.95}});
    }

    auto render_rows = [&](int v_start, int v_end) {
        for (int v = v_start; v < v_end; ++v) {
            SplitMix64 row_rng(opts.frame_seed ^ (static_cast<uint64_t>(v) * 0x9E3779B97F4A7C15ULL));
            for (int u = 0; u < intrinsics.width; ++u) {
                const double xd = (static_cast<double>(u) + 0.5 - intrinsics.cx) / intrinsics.fx;
                const double yd = (static_cast<double>(v) + 0.5 - intrinsics.cy) / intrinsics.fy;
                const auto und = intrinsics.undistort_normalized(xd, yd);
                const Vec3 dir_cam = Vec3{und[0], und[1], 1.0}.normalized();
                const Vec3 dir_world = T_world_from_cam.transform_dir(dir_cam).normalized();

                const auto hit = scene.intersect(Ray{cam_origin, dir_world});
                const size_t idx = static_cast<size_t>(v) * static_cast<size_t>(intrinsics.width) + static_cast<size_t>(u);
                if (!hit.has_value()) {
                    continue;
                }

                // Linear camera Z-depth along optical axis
                out.depth_m[idx] = static_cast<float>(hit->t * dir_cam.z);

                Vec3 n = hit->normal.normalized();
                if (Vec3::dot(n, dir_world) > 0.0) {
                    n = n * -1.0;
                }

                const auto alb = evaluate_surface_albedo(*hit, opts.texture_difficulty);
                // Ceiling receives strong indirect upward room bounce in real interiors
                const double base_ambient = (hit->material_id == kMatCeiling) ? 0.72 : 0.46;
                double lr = base_ambient;
                double lg = base_ambient;
                double lb = base_ambient;

                for (const auto& light : lights) {
                    const Vec3 to_light = light.position - hit->position;
                    const double dist = to_light.norm();
                    if (dist < 1e-6) continue;
                    const Vec3 ldir = to_light / dist;
                    const double ndotl = std::max(0.0, Vec3::dot(n, ldir));
                    if (ndotl <= 0.0) continue;

                    // Shadow ray check against BVH
                    const Ray shadow_ray{hit->position + n * 1e-3, ldir};
                    const auto occ = scene.intersect(shadow_ray, 1e-4, dist - 1e-3);
                    const double vis = occ.has_value() ? 0.25 : 1.0;
                    const double atten = light.intensity / (1.0 + 0.045 * dist * dist);
                    const double contrib = vis * atten * ndotl * 0.72;
                    lr += contrib * light.color_rgb[0];
                    lg += contrib * light.color_rgb[1];
                    lb += contrib * light.color_rgb[2];
                }

                double rr = alb[0] * std::min(1.15, lr);
                double gg = alb[1] * std::min(1.15, lg);
                double bb = alb[2] * std::min(1.15, lb);

                if (opts.pixel_noise_sigma > 0.0) {
                    rr += row_rng.next_normal() * opts.pixel_noise_sigma;
                    gg += row_rng.next_normal() * opts.pixel_noise_sigma;
                    bb += row_rng.next_normal() * opts.pixel_noise_sigma;
                }

                out.rgb[idx * 3 + 0] = static_cast<uint8_t>(std::clamp(rr * 255.0, 0.0, 255.0));
                out.rgb[idx * 3 + 1] = static_cast<uint8_t>(std::clamp(gg * 255.0, 0.0, 255.0));
                out.rgb[idx * 3 + 2] = static_cast<uint8_t>(std::clamp(bb * 255.0, 0.0, 255.0));
            }
        }
    };

    const unsigned hw = std::max(1u, std::thread::hardware_concurrency());
    const unsigned num_threads = std::min<unsigned>(hw, static_cast<unsigned>(intrinsics.height));
    if (num_threads <= 1 || intrinsics.height < 32) {
        render_rows(0, intrinsics.height);
    } else {
        std::vector<std::thread> workers;
        workers.reserve(num_threads);
        for (unsigned t = 0; t < num_threads; ++t) {
            const int v0 = (intrinsics.height * static_cast<int>(t)) / static_cast<int>(num_threads);
            const int v1 = (intrinsics.height * static_cast<int>(t + 1)) / static_cast<int>(num_threads);
            workers.emplace_back(render_rows, v0, v1);
        }
        for (auto& w : workers) {
            w.join();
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
