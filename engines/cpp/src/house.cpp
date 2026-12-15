#include "hm3d/house.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

#include "hm3d/json.hpp"

namespace hm3d {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::array<uint8_t, 3> read_rgb(const JsonValue& arr, std::array<uint8_t, 3> fallback) {
    if (!arr.is_array() || arr.as_array().size() != 3) return fallback;
    const auto& a = arr.as_array();
    return {
        static_cast<uint8_t>(std::clamp(a[0].as_number(), 0.0, 255.0)),
        static_cast<uint8_t>(std::clamp(a[1].as_number(), 0.0, 255.0)),
        static_cast<uint8_t>(std::clamp(a[2].as_number(), 0.0, 255.0)),
    };
}

std::array<uint8_t, 3> scale_rgb(std::array<uint8_t, 3> rgb, double factor) {
    return {
        static_cast<uint8_t>(std::clamp(rgb[0] * factor, 0.0, 255.0)),
        static_cast<uint8_t>(std::clamp(rgb[1] * factor, 0.0, 255.0)),
        static_cast<uint8_t>(std::clamp(rgb[2] * factor, 0.0, 255.0)),
    };
}

void add_quad(
    std::vector<Triangle>& tris,
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    const Vec3& d,
    const Vec3& normal,
    std::array<uint8_t, 3> rgb,
    uint32_t mat_id
) {
    tris.push_back(Triangle{a, b, c, normal, rgb, mat_id});
    tris.push_back(Triangle{a, c, d, normal, rgb, mat_id});
}

// Add an axis-aligned box in local orthonormal frame (u_dir, v_dir, w_dir) centered at origin.
void add_local_box(
    std::vector<Triangle>& tris,
    const Vec3& origin,
    const Vec3& u_dir,
    const Vec3& v_dir,
    const Vec3& w_dir,
    double u0, double u1,
    double v0, double v1,
    double w0, double w1,
    std::array<uint8_t, 3> rgb,
    uint32_t mat_id
) {
    if (u1 - u0 <= 1e-6 || v1 - v0 <= 1e-6 || w1 - w0 <= 1e-6) return;
    auto pt = [&](double u, double v, double w) {
        return origin + u_dir * u + v_dir * v + w_dir * w;
    };
    const Vec3 p000 = pt(u0, v0, w0);
    const Vec3 p100 = pt(u1, v0, w0);
    const Vec3 p110 = pt(u1, v1, w0);
    const Vec3 p010 = pt(u0, v1, w0);
    const Vec3 p001 = pt(u0, v0, w1);
    const Vec3 p101 = pt(u1, v0, w1);
    const Vec3 p111 = pt(u1, v1, w1);
    const Vec3 p011 = pt(u0, v1, w1);

    // -v face
    add_quad(tris, p000, p100, p101, p001, v_dir * -1.0, rgb, mat_id);
    // +v face
    add_quad(tris, p110, p010, p011, p111, v_dir, rgb, mat_id);
    // -u face
    add_quad(tris, p010, p000, p001, p011, u_dir * -1.0, rgb, mat_id);
    // +u face
    add_quad(tris, p100, p110, p111, p101, u_dir, rgb, mat_id);
    // -w face
    add_quad(tris, p010, p110, p100, p000, w_dir * -1.0, rgb, mat_id);
    // +w face
    add_quad(tris, p001, p101, p111, p011, w_dir, rgb, mat_id);
}

// Exact squared distance from point P to triangle (A, B, C) (Ericson, Real-Time Collision Detection).
double point_triangle_dist_sq(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = p - a;
    const double d1 = Vec3::dot(ab, ap);
    const double d2 = Vec3::dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return Vec3::dot(ap, ap);

    const Vec3 bp = p - b;
    const double d3 = Vec3::dot(ab, bp);
    const double d4 = Vec3::dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return Vec3::dot(bp, bp);

    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double v = d1 / (d1 - d3);
        const Vec3 proj = a + ab * v;
        const Vec3 diff = p - proj;
        return Vec3::dot(diff, diff);
    }

    const Vec3 cp = p - c;
    const double d5 = Vec3::dot(ab, cp);
    const double d6 = Vec3::dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return Vec3::dot(cp, cp);

    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double w = d2 / (d2 - d6);
        const Vec3 proj = a + ac * w;
        const Vec3 diff = p - proj;
        return Vec3::dot(diff, diff);
    }

    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        const Vec3 proj = b + (c - b) * w;
        const Vec3 diff = p - proj;
        return Vec3::dot(diff, diff);
    }

    const double denom = 1.0 / (va + vb + vc);
    const double v = vb * denom;
    const double w = vc * denom;
    const Vec3 proj = a + ab * v + ac * w;
    const Vec3 diff = p - proj;
    return Vec3::dot(diff, diff);
}

Mat4 make_body_pose_from_pos_yaw(const Vec3& pos, double yaw_rad) {
    const double c = std::cos(yaw_rad);
    const double s = std::sin(yaw_rad);
    Mat4 m = Mat4::identity();
    m.m = {
         c, -s, 0.0, pos.x,
         s,  c, 0.0, pos.y,
        0.0, 0.0, 1.0, pos.z,
        0.0, 0.0, 0.0, 1.0
    };
    return m;
}

}  // namespace

CameraIntrinsics CameraPreset::intrinsics() const {
    const double half_rad = (hfov_deg * kPi / 180.0) * 0.5;
    const double f = (static_cast<double>(width) * 0.5) / std::tan(half_rad);
    return CameraIntrinsics{
        width,
        height,
        f,
        f,
        static_cast<double>(width) * 0.5,
        static_cast<double>(height) * 0.5,
        distortion,
    };
}

HouseSpec load_house_spec(const std::string& path) {
    const JsonValue root = parse_json_file(path);
    HouseSpec spec;
    spec.schema_version = root.at("schema_version").as_string();
    spec.house_id = root.at("house_id").as_string();
    spec.ceiling_height_m = root.at("ceiling_height_m").as_number();
    if (root.has("texture_difficulty")) {
        spec.texture_difficulty = root.at("texture_difficulty").as_int();
    }
    if (root.has("floor_color_rgb")) {
        spec.floor_color_rgb = read_rgb(root.at("floor_color_rgb"), spec.floor_color_rgb);
    }
    if (root.has("ceiling_color_rgb")) {
        spec.ceiling_color_rgb = read_rgb(root.at("ceiling_color_rgb"), spec.ceiling_color_rgb);
    }

    for (const auto& rj : root.at("rooms").as_array()) {
        RoomSpec r;
        r.id = rj.at("id").as_string();
        r.name = rj.at("name").as_string();
        const auto& b = rj.at("bounds_xy_m").as_array();
        r.bounds_xy_m = {b[0].as_number(), b[1].as_number(), b[2].as_number(), b[3].as_number()};
        r.floor_material = rj.at("floor_material").as_string();
        spec.rooms.push_back(std::move(r));
    }

    for (const auto& wj : root.at("walls").as_array()) {
        WallSpec w;
        w.id = wj.at("id").as_string();
        const auto& s = wj.at("start_xy_m").as_array();
        const auto& e = wj.at("end_xy_m").as_array();
        w.start_xy_m = {s[0].as_number(), s[1].as_number()};
        w.end_xy_m = {e[0].as_number(), e[1].as_number()};
        w.thickness_m = wj.at("thickness_m").as_number();
        w.height_m = wj.has("height_m") ? wj.at("height_m").as_number() : spec.ceiling_height_m;
        w.material = wj.at("material").as_string();
        if (wj.has("color_rgb")) {
            w.color_rgb = read_rgb(wj.at("color_rgb"), w.color_rgb);
        }
        spec.walls.push_back(std::move(w));
    }

    for (const auto& oj : root.at("openings").as_array()) {
        OpeningSpec o;
        o.id = oj.at("id").as_string();
        o.wall_id = oj.at("wall_id").as_string();
        o.kind = oj.at("kind").as_string();
        o.offset_m = oj.at("offset_m").as_number();
        o.width_m = oj.at("width_m").as_number();
        o.sill_height_m = oj.at("sill_height_m").as_number();
        o.height_m = oj.at("height_m").as_number();
        o.material = oj.has("material") ? oj.at("material").as_string() : "open";
        if (oj.has("color_rgb")) {
            o.color_rgb = read_rgb(oj.at("color_rgb"), o.color_rgb);
        } else if (o.material == "glass") {
            o.color_rgb = {148, 156, 166};
        }
        spec.openings.push_back(std::move(o));
    }

    if (root.has("obstacles")) {
        for (const auto& obj : root.at("obstacles").as_array()) {
            ObstacleSpec ob;
            ob.id = obj.at("id").as_string();
            ob.name = obj.at("name").as_string();
            const auto& c = obj.at("center_xy_m").as_array();
            const auto& sz = obj.at("size_xyz_m").as_array();
            ob.center_xy_m = {c[0].as_number(), c[1].as_number()};
            ob.size_xyz_m = {sz[0].as_number(), sz[1].as_number(), sz[2].as_number()};
            ob.yaw_rad = obj.at("yaw_rad").as_number();
            ob.material = obj.at("material").as_string();
            if (obj.has("color_rgb")) {
                ob.color_rgb = read_rgb(obj.at("color_rgb"), ob.color_rgb);
            }
            spec.obstacles.push_back(std::move(ob));
        }
    }

    if (root.has("lights")) {
        for (const auto& lj : root.at("lights").as_array()) {
            PointLight l;
            l.id = lj.at("id").as_string();
            const auto& p = lj.at("position_xyz_m").as_array();
            const auto& c = lj.at("color_rgb").as_array();
            l.position = {p[0].as_number(), p[1].as_number(), p[2].as_number()};
            l.intensity = lj.at("intensity").as_number();
            l.color_rgb = {c[0].as_number(), c[1].as_number(), c[2].as_number()};
            spec.lights.push_back(std::move(l));
        }
    }

    const auto& fp = root.at("flight_path");
    if (fp.has("mode")) spec.flight_path.mode = fp.at("mode").as_string();
    spec.flight_path.drone_radius_m = fp.at("drone_radius_m").as_number();
    spec.flight_path.nominal_speed_mps = fp.at("nominal_speed_mps").as_number();
    spec.flight_path.closed_loop = fp.at("closed_loop").as_bool();
    if (fp.has("num_frames")) spec.flight_path.num_frames = fp.at("num_frames").as_int();
    if (fp.has("spawn_pose_xyz_yaw")) {
        const auto& sp = fp.at("spawn_pose_xyz_yaw").as_array();
        spec.flight_path.spawn_pose_xyz_yaw = {
            sp[0].as_number(), sp[1].as_number(), sp[2].as_number(), sp[3].as_number()
        };
    }
    if (fp.has("max_flight_time_s")) {
        spec.flight_path.max_flight_time_s = fp.at("max_flight_time_s").as_number();
    }
    if (fp.has("orbit_center_xy_m")) {
        const auto& c = fp.at("orbit_center_xy_m").as_array();
        spec.flight_path.orbit_center_xy_m = {c[0].as_number(), c[1].as_number()};
    }
    if (fp.has("orbit_radius_xy_m")) {
        const auto& r = fp.at("orbit_radius_xy_m").as_array();
        spec.flight_path.orbit_radius_xy_m = {r[0].as_number(), r[1].as_number()};
    }
    if (fp.has("base_height_m")) spec.flight_path.base_height_m = fp.at("base_height_m").as_number();
    if (fp.has("z_amplitude_m")) spec.flight_path.z_amplitude_m = fp.at("z_amplitude_m").as_number();
    if (fp.has("start_angle_rad")) spec.flight_path.start_angle_rad = fp.at("start_angle_rad").as_number();
    if (fp.has("waypoints_xyz_m")) {
        for (const auto& wp : fp.at("waypoints_xyz_m").as_array()) {
            const auto& a = wp.as_array();
            spec.flight_path.waypoints_xyz_m.push_back({a[0].as_number(), a[1].as_number(), a[2].as_number()});
        }
    }

    return spec;
}

SensorPreset load_sensor_preset(const std::string& path) {
    const JsonValue root = parse_json_file(path);
    SensorPreset preset;
    preset.schema_version = root.at("schema_version").as_string();
    preset.preset_id = root.at("preset_id").as_string();

    for (const auto& cj : root.at("cameras").as_array()) {
        CameraPreset c;
        c.id = cj.at("id").as_string();
        c.width = cj.at("width").as_int();
        c.height = cj.at("height").as_int();
        c.rate_hz = cj.at("rate_hz").as_number();
        c.hfov_deg = cj.at("hfov_deg").as_number();
        if (cj.has("pixel_noise_sigma")) {
            c.pixel_noise_sigma = cj.at("pixel_noise_sigma").as_number();
        }
        const auto& dj = cj.at("distortion");
        c.distortion.k1 = dj.at("k1").as_number();
        c.distortion.k2 = dj.at("k2").as_number();
        c.distortion.p1 = dj.at("p1").as_number();
        c.distortion.p2 = dj.at("p2").as_number();
        c.distortion.k3 = dj.at("k3").as_number();
        const auto& tj = cj.at("T_body_from_cam").as_array();
        for (size_t i = 0; i < 16; ++i) {
            c.T_body_from_cam.m[i] = tj[i].as_number();
        }
        preset.cameras.push_back(std::move(c));
    }

    for (const auto& irj : root.at("ir_sensors").as_array()) {
        IrSensorPreset ir;
        ir.id = irj.at("id").as_string();
        ir.kind = irj.at("kind").as_string();
        ir.rate_hz = irj.at("rate_hz").as_number();
        ir.min_range_m = irj.at("min_range_m").as_number();
        ir.max_range_m = irj.at("max_range_m").as_number();
        ir.range_noise_sigma_m = irj.at("range_noise_sigma_m").as_number();
        if (irj.has("grazing_dropout_deg")) ir.grazing_dropout_deg = irj.at("grazing_dropout_deg").as_number();
        if (irj.has("glass_passthrough_prob")) ir.glass_passthrough_prob = irj.at("glass_passthrough_prob").as_number();

        const auto& pat = irj.at("ray_pattern");
        const std::string ptype = pat.at("type").as_string();
        if (ptype == "ring_360") {
            const auto& orig = pat.at("origin_body").as_array();
            const Vec3 o{orig[0].as_number(), orig[1].as_number(), orig[2].as_number()};
            const int n = pat.at("num_beams").as_int();
            const double elev_rad = (pat.has("elevation_deg") ? pat.at("elevation_deg").as_number() : 0.0) * kPi / 180.0;
            const double ce = std::cos(elev_rad);
            const double se = std::sin(elev_rad);
            for (int i = 0; i < n; ++i) {
                const double az = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(n);
                const Vec3 d = Vec3{ce * std::cos(az), ce * std::sin(az), se}.normalized();
                ir.rays.push_back(IrRayDef{o, d});
            }
        } else if (ptype == "explicit_rays") {
            for (const auto& rj : pat.at("rays").as_array()) {
                const auto& orig = rj.at("origin_body").as_array();
                const auto& dir = rj.at("dir_body").as_array();
                ir.rays.push_back(IrRayDef{
                    {orig[0].as_number(), orig[1].as_number(), orig[2].as_number()},
                    Vec3{dir[0].as_number(), dir[1].as_number(), dir[2].as_number()}.normalized()
                });
            }
        }
        preset.ir_sensors.push_back(std::move(ir));
    }

    const auto& imuj = root.at("imu");
    preset.imu.rate_hz = imuj.at("rate_hz").as_number();
    preset.imu.accel_noise_sigma_mps2 = imuj.at("accel_noise_sigma_mps2").as_number();
    preset.imu.gyro_noise_sigma_rps = imuj.at("gyro_noise_sigma_rps").as_number();
    preset.imu.attitude_noise_sigma_rad = imuj.at("attitude_noise_sigma_rad").as_number();
    preset.imu.odom_drift_rate_per_m = imuj.at("odom_drift_rate_per_m").as_number();

    return preset;
}

CompiledHouse compile_house(const HouseSpec& spec) {
    CompiledHouse out;
    out.walls = spec.walls;
    out.ceiling_height_m = spec.ceiling_height_m;
    out.min_x = std::numeric_limits<double>::infinity();
    out.min_y = std::numeric_limits<double>::infinity();
    out.max_x = -std::numeric_limits<double>::infinity();
    out.max_y = -std::numeric_limits<double>::infinity();

    std::vector<Triangle> tris;

    // 1. Floor & ceiling per room
    for (const auto& room : spec.rooms) {
        const double x0 = room.bounds_xy_m[0];
        const double y0 = room.bounds_xy_m[1];
        const double x1 = room.bounds_xy_m[2];
        const double y1 = room.bounds_xy_m[3];
        out.min_x = std::min(out.min_x, x0);
        out.min_y = std::min(out.min_y, y0);
        out.max_x = std::max(out.max_x, x1);
        out.max_y = std::max(out.max_y, y1);

        // Floor (Z=0, normal +Z)
        add_quad(
            tris,
            {x0, y0, 0.0}, {x1, y0, 0.0}, {x1, y1, 0.0}, {x0, y1, 0.0},
            {0.0, 0.0, 1.0}, spec.floor_color_rgb, kMatFloor
        );
        // Ceiling (Z=ceiling_height_m, normal -Z)
        add_quad(
            tris,
            {x0, y0, spec.ceiling_height_m}, {x0, y1, spec.ceiling_height_m},
            {x1, y1, spec.ceiling_height_m}, {x1, y0, spec.ceiling_height_m},
            {0.0, 0.0, -1.0}, spec.ceiling_color_rgb, kMatCeiling
        );
    }

    // 2. Walls with exact openings (doorways, closed doors, framed glass windows)
    for (const auto& wall : spec.walls) {
        const Vec3 start{wall.start_xy_m[0], wall.start_xy_m[1], 0.0};
        const Vec3 end{wall.end_xy_m[0], wall.end_xy_m[1], 0.0};
        const Vec3 delta = end - start;
        const double len = delta.norm();
        if (len <= 1e-6) {
            throw std::runtime_error("Degenerate zero-length wall: " + wall.id);
        }
        const Vec3 u_dir = delta / len;
        const Vec3 v_dir{-u_dir.y, u_dir.x, 0.0};
        const Vec3 w_dir{0.0, 0.0, 1.0};
        const double ht = wall.thickness_m * 0.5;
        const double H = wall.height_m;

        std::vector<OpeningSpec> ops;
        for (const auto& o : spec.openings) {
            if (o.wall_id == wall.id) {
                ops.push_back(o);
            }
        }
        std::sort(ops.begin(), ops.end(), [](const OpeningSpec& a, const OpeningSpec& b) {
            return a.offset_m < b.offset_m;
        });

        double cursor = 0.0;
        for (const auto& op : ops) {
            const double u0 = op.offset_m;
            const double u1 = op.offset_m + op.width_m;
            const double z0 = op.sill_height_m;
            const double z1 = op.sill_height_m + op.height_m;

            if (u0 < cursor - 1e-6 || u1 > len + 1e-6 || z0 < -1e-6 || z1 > H + 1e-6) {
                throw std::runtime_error("Opening out of wall bounds or overlapping: " + op.id);
            }

            // Solid wall segment before this opening
            if (u0 > cursor + 1e-5) {
                add_local_box(tris, start, u_dir, v_dir, w_dir, cursor, u0, -ht, ht, 0.0, H, wall.color_rgb, kMatWall);
            }
            // Wall below sill (for windows)
            if (z0 > 1e-5) {
                add_local_box(tris, start, u_dir, v_dir, w_dir, u0, u1, -ht, ht, 0.0, z0, wall.color_rgb, kMatWall);
            }
            // Wall header above opening
            if (H - z1 > 1e-5) {
                add_local_box(tris, start, u_dir, v_dir, w_dir, u0, u1, -ht, ht, z1, H, wall.color_rgb, kMatWall);
            }

            double panel_thickness = 0.0;
            if (op.material == "wood_door") {
                panel_thickness = 0.04;
                const double fw = std::min(0.05, op.width_m * 0.15);
                const auto frame_rgb = scale_rgb(op.color_rgb, 0.68);
                // Left, right, top jamb frame
                add_local_box(tris, start, u_dir, v_dir, w_dir, u0, u0 + fw, -ht, ht, z0, z1, frame_rgb, kMatFrame);
                add_local_box(tris, start, u_dir, v_dir, w_dir, u1 - fw, u1, -ht, ht, z0, z1, frame_rgb, kMatFrame);
                add_local_box(tris, start, u_dir, v_dir, w_dir, u0 + fw, u1 - fw, -ht, ht, z1 - fw, z1, frame_rgb, kMatFrame);
                // Recessed solid brown closed door panel
                add_local_box(
                    tris, start, u_dir, v_dir, w_dir,
                    u0 + fw, u1 - fw, -panel_thickness * 0.5, panel_thickness * 0.5,
                    z0, z1 - fw, op.color_rgb, kMatWoodDoor
                );
                // Door handle hardware on both faces
                const double hx = u1 - fw - 0.10;
                const double hz = z0 + 1.00;
                const std::array<uint8_t, 3> brass{184, 152, 88};
                add_local_box(
                    tris, start, u_dir, v_dir, w_dir,
                    hx - 0.02, hx + 0.02, -panel_thickness * 0.5 - 0.035, panel_thickness * 0.5 + 0.035,
                    hz - 0.06, hz + 0.06, brass, kMatFrame
                );
            } else if (op.material == "glass") {
                panel_thickness = 0.016;
                const double fw = std::min(0.05, std::min(op.width_m, op.height_m) * 0.15);
                const auto frame_rgb = scale_rgb(op.color_rgb, 0.62);
                // Outer 4-sided window frame
                add_local_box(tris, start, u_dir, v_dir, w_dir, u0, u0 + fw, -ht, ht, z0, z1, frame_rgb, kMatFrame);
                add_local_box(tris, start, u_dir, v_dir, w_dir, u1 - fw, u1, -ht, ht, z0, z1, frame_rgb, kMatFrame);
                add_local_box(tris, start, u_dir, v_dir, w_dir, u0 + fw, u1 - fw, -ht, ht, z0, z0 + fw, frame_rgb, kMatFrame);
                add_local_box(tris, start, u_dir, v_dir, w_dir, u0 + fw, u1 - fw, -ht, ht, z1 - fw, z1, frame_rgb, kMatFrame);
                // Central vertical & horizontal mullions (thin)
                const double umid = 0.5 * (u0 + u1);
                const double zmid = 0.5 * (z0 + z1);
                add_local_box(tris, start, u_dir, v_dir, w_dir, umid - 0.018, umid + 0.018, -0.022, 0.022, z0 + fw, z1 - fw, frame_rgb, kMatFrame);
                add_local_box(tris, start, u_dir, v_dir, w_dir, u0 + fw, u1 - fw, -0.022, 0.022, zmid - 0.018, zmid + 0.018, frame_rgb, kMatFrame);
                // Recessed grey glass pane
                add_local_box(
                    tris, start, u_dir, v_dir, w_dir,
                    u0 + fw, u1 - fw, -panel_thickness * 0.5, panel_thickness * 0.5,
                    z0 + fw, z1 - fw, op.color_rgb, kMatGlass
                );
            }

            CompiledOpeningGt gt;
            gt.spec = op;
            gt.wall_start = start;
            gt.wall_tangent = u_dir;
            gt.wall_normal = v_dir;
            gt.wall_thickness_m = wall.thickness_m;
            gt.panel_thickness_m = panel_thickness;
            gt.panel_center_world = start + u_dir * (0.5 * (u0 + u1)) + w_dir * (0.5 * (z0 + z1));
            auto pt_face = [&](double u, double v, double z) {
                return start + u_dir * u + v_dir * v + w_dir * z;
            };
            gt.inner_corners_plus = {
                pt_face(u0, ht, z0), pt_face(u1, ht, z0),
                pt_face(u1, ht, z1), pt_face(u0, ht, z1)
            };
            gt.inner_corners_minus = {
                pt_face(u0, -ht, z0), pt_face(u1, -ht, z0),
                pt_face(u1, -ht, z1), pt_face(u0, -ht, z1)
            };
            out.openings.push_back(std::move(gt));

            cursor = u1;
        }

        // Trailing solid wall segment
        if (len - cursor > 1e-5) {
            add_local_box(tris, start, u_dir, v_dir, w_dir, cursor, len, -ht, ht, 0.0, H, wall.color_rgb, kMatWall);
        }
    }

    // 3. Furniture / obstacles
    for (const auto& ob : spec.obstacles) {
        const double c = std::cos(ob.yaw_rad);
        const double s = std::sin(ob.yaw_rad);
        const Vec3 u_dir{c, s, 0.0};
        const Vec3 v_dir{-s, c, 0.0};
        const Vec3 w_dir{0.0, 0.0, 1.0};
        const Vec3 origin{ob.center_xy_m[0], ob.center_xy_m[1], 0.0};
        add_local_box(
            tris, origin, u_dir, v_dir, w_dir,
            -ob.size_xyz_m[0] * 0.5, ob.size_xyz_m[0] * 0.5,
            -ob.size_xyz_m[1] * 0.5, ob.size_xyz_m[1] * 0.5,
            0.0, ob.size_xyz_m[2],
            ob.color_rgb, kMatObstacle
        );
    }

    out.scene.build(std::move(tris));
    return out;
}

std::vector<TrajectorySample> generate_trajectory(const HouseSpec& spec, double rate_hz) {
    const auto& fp = spec.flight_path;
    std::vector<TrajectorySample> samples;
    const double dt = 1.0 / std::max(1e-3, rate_hz);

    if (fp.mode == "orbit_inward") {
        const int n = std::max(4, fp.num_frames);
        const double cx = fp.orbit_center_xy_m[0];
        const double cy = fp.orbit_center_xy_m[1];
        const double rx = fp.orbit_radius_xy_m[0];
        const double ry = fp.orbit_radius_xy_m[1];
        const double z0 = fp.base_height_m;
        const double za = fp.z_amplitude_m;
        const double a0 = fp.start_angle_rad;

        // Include closing sample (k = 0..n inclusive if closed_loop, or 0..n-1? Include k=n so exact loop closure!)
        const int total = fp.closed_loop ? (n + 1) : n;
        samples.reserve(static_cast<size_t>(total));

        for (int k = 0; k < total; ++k) {
            const double frac = static_cast<double>(k) / static_cast<double>(n);
            const double theta = a0 + 2.0 * kPi * frac;
            const double px = cx + rx * std::cos(theta);
            const double py = cy + ry * std::sin(theta);
            const double pz = z0 + za * std::sin(4.0 * kPi * frac);

            // Look inward across room center (cx, cy) toward the opposite wall!
            const double yaw = std::atan2(cy - py, cx - px);

            // Analytic derivative wrt time for velocity
            const double dtheta_dt = (2.0 * kPi) / (static_cast<double>(n) * dt);
            const Vec3 vel{
                -rx * std::sin(theta) * dtheta_dt,
                 ry * std::cos(theta) * dtheta_dt,
                 za * 4.0 * kPi * std::cos(4.0 * kPi * frac) / (static_cast<double>(n) * dt),
            };

            TrajectorySample s;
            s.seq = k;
            s.timestamp_s = static_cast<double>(k) * dt;
            s.T_world_from_body = make_body_pose_from_pos_yaw({px, py, pz}, yaw);
            s.velocity_world = vel;
            s.yaw_rad = yaw;
            samples.push_back(s);
        }
        return samples;
    }

    // Fallback: piecewise-linear waypoint sampling
    if (fp.waypoints_xyz_m.size() < 2) {
        throw std::runtime_error("Waypoint flight path requires at least 2 waypoints");
    }
    double total_len = 0.0;
    std::vector<double> cum_len = {0.0};
    for (size_t i = 1; i < fp.waypoints_xyz_m.size(); ++i) {
        total_len += (fp.waypoints_xyz_m[i] - fp.waypoints_xyz_m[i - 1]).norm();
        cum_len.push_back(total_len);
    }
    const double total_time = total_len / std::max(0.1, fp.nominal_speed_mps);
    const int steps = std::max(2, static_cast<int>(std::ceil(total_time * rate_hz)));
    samples.reserve(static_cast<size_t>(steps + 1));

    for (int k = 0; k <= steps; ++k) {
        const double dist = total_len * (static_cast<double>(k) / static_cast<double>(steps));
        size_t seg = 0;
        while (seg + 2 < cum_len.size() && cum_len[seg + 1] < dist) {
            ++seg;
        }
        const double seg_len = std::max(1e-9, cum_len[seg + 1] - cum_len[seg]);
        const double alpha = std::clamp((dist - cum_len[seg]) / seg_len, 0.0, 1.0);
        const Vec3 a = fp.waypoints_xyz_m[seg];
        const Vec3 b = fp.waypoints_xyz_m[seg + 1];
        const Vec3 pos = a + (b - a) * alpha;
        const Vec3 dir = (b - a).normalized();
        const double yaw = std::atan2(dir.y, dir.x);

        TrajectorySample s;
        s.seq = k;
        s.timestamp_s = static_cast<double>(k) * dt;
        s.T_world_from_body = make_body_pose_from_pos_yaw(pos, yaw);
        s.velocity_world = dir * fp.nominal_speed_mps;
        s.yaw_rad = yaw;
        samples.push_back(s);
    }
    return samples;
}

double compute_min_clearance_m(const CompiledHouse& compiled, const Vec3& pos_world, bool include_floor) {
    double min_d2 = std::numeric_limits<double>::infinity();
    for (const auto& tri : compiled.scene.triangles()) {
        if (!include_floor && tri.material_id == kMatFloor) {
            continue;
        }
        const double d2 = point_triangle_dist_sq(pos_world, tri.v0, tri.v1, tri.v2);
        if (d2 < min_d2) {
            min_d2 = d2;
        }
    }
    return std::sqrt(min_d2);
}

std::string serialize_calibration_json(const SensorPreset& preset) {
    auto fmt_mat4 = [](const Mat4& m) {
        std::ostringstream ss;
        ss << std::fixed << std::setprecision(6) << "[";
        for (size_t i = 0; i < 16; ++i) {
            if (i > 0) ss << ", ";
            ss << m.m[i];
        }
        ss << "]";
        return ss.str();
    };
    auto fmt_vec3 = [](const Vec3& v) {
        std::ostringstream ss;
        ss << std::fixed << std::setprecision(6)
           << "[" << v.x << ", " << v.y << ", " << v.z << "]";
        return ss.str();
    };
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6);
    ss << "{\n  \"schema_version\": \"0.1.0\",\n  \"cameras\": [\n";
    for (size_t i = 0; i < preset.cameras.size(); ++i) {
        const auto& c = preset.cameras[i];
        const auto intr = c.intrinsics();
        ss << "    {\n"
           << "      \"id\": \"" << c.id << "\",\n"
           << "      \"width\": " << c.width << ",\n"
           << "      \"height\": " << c.height << ",\n"
           << "      \"rate_hz\": " << c.rate_hz << ",\n"
           << "      \"intrinsics\": {\"fx\": " << intr.fx << ", \"fy\": " << intr.fy
           << ", \"cx\": " << intr.cx << ", \"cy\": " << intr.cy << "},\n"
           << "      \"distortion\": {\"model\": \"brown_conrady\", \"k1\": " << c.distortion.k1
           << ", \"k2\": " << c.distortion.k2 << ", \"p1\": " << c.distortion.p1
           << ", \"p2\": " << c.distortion.p2 << ", \"k3\": " << c.distortion.k3 << "},\n"
           << "      \"T_body_from_cam\": " << fmt_mat4(c.T_body_from_cam) << "\n"
           << "    }" << (i + 1 < preset.cameras.size() ? "," : "") << "\n";
    }
    ss << "  ],\n  \"ir_sensors\": [\n";
    for (size_t i = 0; i < preset.ir_sensors.size(); ++i) {
        const auto& ir = preset.ir_sensors[i];
        ss << "    {\n"
           << "      \"id\": \"" << ir.id << "\",\n"
           << "      \"kind\": \"" << ir.kind << "\",\n"
           << "      \"rate_hz\": " << ir.rate_hz << ",\n"
           << "      \"min_range_m\": " << ir.min_range_m << ",\n"
           << "      \"max_range_m\": " << ir.max_range_m << ",\n"
           << "      \"range_noise_sigma_m\": " << ir.range_noise_sigma_m << ",\n"
           << "      \"rays\": [\n";
        for (size_t r = 0; r < ir.rays.size(); ++r) {
            ss << "        {\"origin_body\": " << fmt_vec3(ir.rays[r].origin_body)
               << ", \"dir_body\": " << fmt_vec3(ir.rays[r].dir_body) << "}"
               << (r + 1 < ir.rays.size() ? "," : "") << "\n";
        }
        ss << "      ]\n"
           << "    }" << (i + 1 < preset.ir_sensors.size() ? "," : "") << "\n";
    }
    ss << "  ],\n  \"imu\": {\n"
       << "    \"rate_hz\": " << preset.imu.rate_hz << ",\n"
       << "    \"accel_noise_sigma_mps2\": " << preset.imu.accel_noise_sigma_mps2 << ",\n"
       << "    \"gyro_noise_sigma_rps\": " << preset.imu.gyro_noise_sigma_rps << ",\n"
       << "    \"attitude_noise_sigma_rad\": " << preset.imu.attitude_noise_sigma_rad << ",\n"
       << "    \"odom_drift_rate_per_m\": " << preset.imu.odom_drift_rate_per_m << "\n"
       << "  }\n}\n";
    return ss.str();
}

std::string serialize_walls_gt_json(const CompiledHouse& compiled) {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6);
    ss << "{\n  \"schema_version\": \"0.1.0\",\n  \"walls\": [\n";
    for (size_t i = 0; i < compiled.walls.size(); ++i) {
        const auto& w = compiled.walls[i];
        const double dx = w.end_xy_m[0] - w.start_xy_m[0];
        const double dy = w.end_xy_m[1] - w.start_xy_m[1];
        const double len = std::hypot(dx, dy);
        ss << "    {\n"
           << "      \"id\": \"" << w.id << "\",\n"
           << "      \"start_xy_m\": [" << w.start_xy_m[0] << ", " << w.start_xy_m[1] << "],\n"
           << "      \"end_xy_m\": [" << w.end_xy_m[0] << ", " << w.end_xy_m[1] << "],\n"
           << "      \"length_m\": " << len << ",\n"
           << "      \"thickness_m\": " << w.thickness_m << ",\n"
           << "      \"height_m\": " << w.height_m << ",\n"
           << "      \"material\": \"" << w.material << "\",\n"
           << "      \"color_rgb\": [" << static_cast<int>(w.color_rgb[0]) << ", "
           << static_cast<int>(w.color_rgb[1]) << ", " << static_cast<int>(w.color_rgb[2]) << "]\n"
           << "    }" << (i + 1 < compiled.walls.size() ? "," : "") << "\n";
    }
    ss << "  ]\n}\n";
    return ss.str();
}

std::string serialize_openings_gt_json(const CompiledHouse& compiled) {
    auto fmt_vec3 = [](const Vec3& v) {
        std::ostringstream ss;
        ss << std::fixed << std::setprecision(6)
           << "[" << v.x << ", " << v.y << ", " << v.z << "]";
        return ss.str();
    };
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(6);
    ss << "{\n  \"schema_version\": \"0.1.0\",\n  \"openings\": [\n";
    for (size_t i = 0; i < compiled.openings.size(); ++i) {
        const auto& o = compiled.openings[i];
        ss << "    {\n"
           << "      \"id\": \"" << o.spec.id << "\",\n"
           << "      \"wall_id\": \"" << o.spec.wall_id << "\",\n"
           << "      \"kind\": \"" << o.spec.kind << "\",\n"
           << "      \"material\": \"" << o.spec.material << "\",\n"
           << "      \"offset_m\": " << o.spec.offset_m << ",\n"
           << "      \"width_m\": " << o.spec.width_m << ",\n"
           << "      \"sill_height_m\": " << o.spec.sill_height_m << ",\n"
           << "      \"height_m\": " << o.spec.height_m << ",\n"
           << "      \"panel_thickness_m\": " << o.panel_thickness_m << ",\n"
           << "      \"color_rgb\": [" << static_cast<int>(o.spec.color_rgb[0]) << ", "
           << static_cast<int>(o.spec.color_rgb[1]) << ", " << static_cast<int>(o.spec.color_rgb[2]) << "],\n"
           << "      \"panel_center_world\": " << fmt_vec3(o.panel_center_world) << ",\n"
           << "      \"wall_normal\": " << fmt_vec3(o.wall_normal) << ",\n"
           << "      \"inner_corners_plus\": ["
           << fmt_vec3(o.inner_corners_plus[0]) << ", "
           << fmt_vec3(o.inner_corners_plus[1]) << ", "
           << fmt_vec3(o.inner_corners_plus[2]) << ", "
           << fmt_vec3(o.inner_corners_plus[3]) << "],\n"
           << "      \"inner_corners_minus\": ["
           << fmt_vec3(o.inner_corners_minus[0]) << ", "
           << fmt_vec3(o.inner_corners_minus[1]) << ", "
           << fmt_vec3(o.inner_corners_minus[2]) << ", "
           << fmt_vec3(o.inner_corners_minus[3]) << "]\n"
           << "    }" << (i + 1 < compiled.openings.size() ? "," : "") << "\n";
    }
    ss << "  ]\n}\n";
    return ss.str();
}

bool write_house_ply(const std::string& path, const std::vector<Triangle>& tris) {
    std::ofstream ofs(path);
    if (!ofs) return false;
    const size_t n_verts = tris.size() * 3;
    const size_t n_faces = tris.size();
    ofs << "ply\n"
        << "format ascii 1.0\n"
        << "element vertex " << n_verts << "\n"
        << "property float x\n"
        << "property float y\n"
        << "property float z\n"
        << "property uchar red\n"
        << "property uchar green\n"
        << "property uchar blue\n"
        << "element face " << n_faces << "\n"
        << "property list uchar int vertex_indices\n"
        << "end_header\n";
    ofs << std::fixed << std::setprecision(6);
    for (const auto& t : tris) {
        const Vec3 vs[3] = {t.v0, t.v1, t.v2};
        for (int i = 0; i < 3; ++i) {
            ofs << vs[i].x << " " << vs[i].y << " " << vs[i].z << " "
                << static_cast<int>(t.albedo[0]) << " "
                << static_cast<int>(t.albedo[1]) << " "
                << static_cast<int>(t.albedo[2]) << "\n";
        }
    }
    for (size_t i = 0; i < n_faces; ++i) {
        const size_t base = i * 3;
        ofs << "3 " << base << " " << (base + 1) << " " << (base + 2) << "\n";
    }
    return static_cast<bool>(ofs);
}

}  // namespace hm3d
