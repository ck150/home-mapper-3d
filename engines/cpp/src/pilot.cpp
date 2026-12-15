#include "hm3d/pilot.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <queue>
#include <sstream>

#include "hm3d/io.hpp"
#include "hm3d/json.hpp"

namespace fs = std::filesystem;

namespace hm3d {

namespace {

constexpr double kPi = 3.14159265358979323846;

double wrap_angle(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

// Felzenszwalb & Huttenlocher exact O(n) 1D squared Euclidean distance transform
void dt_1d(const std::vector<float>& f, int n, std::vector<float>& d) {
    std::vector<int> v(static_cast<size_t>(n));
    std::vector<float> z(static_cast<size_t>(n + 1));
    int k = 0;
    v[0] = 0;
    z[0] = -std::numeric_limits<float>::infinity();
    z[1] = std::numeric_limits<float>::infinity();

    for (int q = 1; q < n; ++q) {
        float s = 0.0f;
        while (true) {
            const int vk = v[static_cast<size_t>(k)];
            s = ((f[static_cast<size_t>(q)] + static_cast<float>(q * q)) -
                 (f[static_cast<size_t>(vk)] + static_cast<float>(vk * vk))) /
                static_cast<float>(2 * q - 2 * vk);
            if (s <= z[static_cast<size_t>(k)]) {
                --k;
                if (k < 0) {
                    k = 0;
                    break;
                }
            } else {
                break;
            }
        }
        ++k;
        v[static_cast<size_t>(k)] = q;
        z[static_cast<size_t>(k)] = s;
        z[static_cast<size_t>(k + 1)] = std::numeric_limits<float>::infinity();
    }

    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[static_cast<size_t>(k + 1)] < static_cast<float>(q)) {
            ++k;
        }
        const int vk = v[static_cast<size_t>(k)];
        const float diff = static_cast<float>(q - vk);
        d[static_cast<size_t>(q)] = diff * diff + f[static_cast<size_t>(vk)];
    }
}

}  // namespace

PilotCalibration parse_pilot_calibration_json(const std::string& calibration_json, double drone_radius_m) {
    const JsonValue root = parse_json(calibration_json);
    PilotCalibration cal;
    cal.drone_radius_m = drone_radius_m;
    cal.raw_calibration_json = calibration_json;

    if (root.has("cameras") && !root.at("cameras").as_array().empty()) {
        const auto& c = root.at("cameras").as_array()[0];
        cal.camera.id = c.at("id").as_string();
        cal.camera.width = c.at("width").as_int();
        cal.camera.height = c.at("height").as_int();
        const auto& intr = c.at("intrinsics");
        cal.camera.fx = intr.at("fx").as_number();
        cal.camera.fy = intr.at("fy").as_number();
        cal.camera.cx = intr.at("cx").as_number();
        cal.camera.cy = intr.at("cy").as_number();
        cal.camera.hfov_rad = 2.0 * std::atan((static_cast<double>(cal.camera.width) * 0.5) / cal.camera.fx);
    }

    if (root.has("ir_sensors")) {
        for (const auto& irj : root.at("ir_sensors").as_array()) {
            PilotIrCal ir;
            ir.id = irj.at("id").as_string();
            ir.min_range_m = irj.at("min_range_m").as_number();
            ir.max_range_m = irj.at("max_range_m").as_number();
            if (irj.has("rays")) {
                for (const auto& rj : irj.at("rays").as_array()) {
                    const auto& o = rj.at("origin_body").as_array();
                    const auto& d = rj.at("dir_body").as_array();
                    ir.origins_body.push_back({o[0].as_number(), o[1].as_number(), o[2].as_number()});
                    ir.dirs_body.push_back({d[0].as_number(), d[1].as_number(), d[2].as_number()});
                }
            }
            cal.ir_sensors.push_back(std::move(ir));
        }
    }
    return cal;
}

const char* AutonomousPilot::planner_state_name(PlannerState s) {
    switch (s) {
        case PlannerState::Takeoff: return "TAKEOFF";
        case PlannerState::InitialSweep: return "INITIAL_SWEEP";
        case PlannerState::ExploreAndInspect: return "EXPLORE_AND_INSPECT";
        case PlannerState::ReturnToHome: return "RETURN_TO_HOME";
        case PlannerState::Landing: return "LANDING";
        case PlannerState::Done: return "DONE";
    }
    return "UNKNOWN";
}

AutonomousPilot::AutonomousPilot(const PilotCalibration& cal)
    : cal_(cal),
      log_odds_(static_cast<size_t>(grid_w_ * grid_h_), 0.0f),
      visual_seen_(static_cast<size_t>(grid_w_ * grid_h_), 0),
      glass_suspect_(static_cast<size_t>(grid_w_ * grid_h_), 0),
      coarse_max_(static_cast<size_t>((grid_w_ / kCoarseFactor) * (grid_h_ / kCoarseFactor)), 0.0f),
      esdf_m_(static_cast<size_t>(grid_w_ * grid_h_), 10.0f) {}

void AutonomousPilot::enable_bundle_recording(const std::string& out_dir) {
    record_out_dir_ = out_dir;
    const fs::path sensor_dir = fs::path(out_dir) / "sensor_stream";
    fs::create_directories(sensor_dir / "frames" / cal_.camera.id);
    std::ofstream cal_ofs(sensor_dir / "calibration.json");
    cal_ofs << cal_.raw_calibration_json;
}

bool AutonomousPilot::world_to_grid(double x, double y, int& gx, int& gy) const {
    gx = static_cast<int>(std::floor((x - origin_x_) / kRes));
    gy = static_cast<int>(std::floor((y - origin_y_) / kRes));
    return gx >= 0 && gx < grid_w_ && gy >= 0 && gy < grid_h_;
}

void AutonomousPilot::grid_to_world(int gx, int gy, double& x, double& y) const {
    x = origin_x_ + (static_cast<double>(gx) + 0.5) * kRes;
    y = origin_y_ + (static_cast<double>(gy) + 0.5) * kRes;
}

void AutonomousPilot::update_altitude_from_tof(const SensorPacket& sensor) {
    for (const auto& s : sensor.ir_scans) {
        if (s.sensor_id == "tof_vertical" && s.ranges_m.size() >= 2) {
            const bool ok_down = (s.status[0] == 0);
            const bool ok_up = (s.status[1] == 0);
            if (ok_down && ok_up) {
                const double span = s.ranges_m[0] + s.ranges_m[1] + 0.12;
                if (!room_height_locked_) {
                    est_room_height_m_ = span;
                    room_height_locked_ = true;
                } else if (span > est_room_height_m_ - 0.12) {
                    // Track true unobstructed floor-to-ceiling span smoothly
                    est_room_height_m_ = 0.85 * est_room_height_m_ + 0.15 * span;
                }
                target_cruise_z_ = std::clamp(0.50 * est_room_height_m_, 1.0, 1.55);

                // Ceiling-referenced altitude when flying over low furniture
                if (span < est_room_height_m_ - 0.15) {
                    pose_.z = est_room_height_m_ - s.ranges_m[1] - 0.08;
                } else {
                    pose_.z = s.ranges_m[0] + 0.04;
                }
            } else if (ok_down) {
                pose_.z = s.ranges_m[0] + 0.04;
            } else if (ok_up && room_height_locked_) {
                pose_.z = est_room_height_m_ - s.ranges_m[1] - 0.08;
            }
            summary_.estimated_ceiling_height_m = est_room_height_m_;
            break;
        }
    }
}

void AutonomousPilot::rebuild_coarse_pyramid() {
    const int cw = grid_w_ / kCoarseFactor;
    const int ch = grid_h_ / kCoarseFactor;
    for (int cy = 0; cy < ch; ++cy) {
        for (int cx = 0; cx < cw; ++cx) {
            float m = -4.0f;
            for (int dy = 0; dy < kCoarseFactor; ++dy) {
                const int gy = cy * kCoarseFactor + dy;
                for (int dx = 0; dx < kCoarseFactor; ++dx) {
                    const int gx = cx * kCoarseFactor + dx;
                    const float v = log_odds_[static_cast<size_t>(cell_idx(gx, gy))];
                    if (v > m) m = v;
                }
            }
            coarse_max_[static_cast<size_t>(cy * cw + cx)] = std::max(0.0f, m);
        }
    }
}

void AutonomousPilot::run_correlative_scan_match(const SensorPacket& sensor) {
    // 1. Predict pose using IMU gyro & body velocity estimate
    const double c = std::cos(pose_.yaw);
    const double s = std::sin(pose_.yaw);
    const double vx_w = c * sensor.est_vel_body_mps[0] - s * sensor.est_vel_body_mps[1];
    const double vy_w = s * sensor.est_vel_body_mps[0] + c * sensor.est_vel_body_mps[1];
    const double pred_x = pose_.x + vx_w * dt_;
    const double pred_y = pose_.y + vy_w * dt_;
    const double pred_yaw = wrap_angle(pose_.yaw + sensor.gyro_body_rps[2] * dt_);

    if (!map_seeded_) {
        pose_.x = pred_x;
        pose_.y = pred_y;
        pose_.yaw = pred_yaw;
        return;
    }

    // Collect decimated valid lidar endpoints in body frame (every 3rd beam => ~120 pts)
    const IrScanPacket* lidar = nullptr;
    for (const auto& sc : sensor.ir_scans) {
        if (sc.sensor_id == "lidar_360") {
            lidar = &sc;
            break;
        }
    }
    if (!lidar || lidar->ranges_m.empty()) {
        pose_.x = pred_x;
        pose_.y = pred_y;
        pose_.yaw = pred_yaw;
        return;
    }

    std::vector<std::array<double, 2>> pts;
    const size_t n = lidar->ranges_m.size();
    pts.reserve(n / 3 + 1);
    for (size_t i = 0; i < n; i += 3) {
        if (lidar->status[i] != 0) continue;
        const double r = lidar->ranges_m[i];
        const double ang = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(n);
        pts.push_back({r * std::cos(ang), r * std::sin(ang)});
    }
    if (pts.size() < 12) {
        pose_.x = pred_x;
        pose_.y = pred_y;
        pose_.yaw = pred_yaw;
        return;
    }

    rebuild_coarse_pyramid();
    const int cw = grid_w_ / kCoarseFactor;
    const int ch = grid_h_ / kCoarseFactor;

    auto eval_fine = [&](double tx, double ty, double tyaw) -> double {
        const double ct = std::cos(tyaw);
        const double st = std::sin(tyaw);
        double score = 0.0;
        for (const auto& p : pts) {
            const double wx = tx + ct * p[0] - st * p[1];
            const double wy = ty + st * p[0] + ct * p[1];
            int gx = 0, gy = 0;
            if (world_to_grid(wx, wy, gx, gy)) {
                const float lo = log_odds_[static_cast<size_t>(cell_idx(gx, gy))];
                if (lo > 0.0f) score += static_cast<double>(lo);
            }
        }
        // Soft motion prior prevents drifting along symmetric corridors
        const double dx = tx - pred_x;
        const double dy = ty - pred_y;
        const double dth = wrap_angle(tyaw - pred_yaw);
        score -= 18.0 * (dx * dx + dy * dy) + 12.0 * (dth * dth);
        return score;
    };

    double best_x = pred_x;
    double best_y = pred_y;
    double best_yaw = pred_yaw;
    double best_score = eval_fine(pred_x, pred_y, pred_yaw);

    // Multi-resolution Olson (2009) branch-and-bound over [-0.20, +0.20] m and [-5 deg, +5 deg]
    const double coarse_step = kRes * kCoarseFactor;  // 0.20 m
    for (int ay = -5; ay <= 5; ++ay) {
        const double tyaw = wrap_angle(pred_yaw + static_cast<double>(ay) * (1.0 * kPi / 180.0));
        const double ct = std::cos(tyaw);
        const double st = std::sin(tyaw);

        // Pre-rotate scan points for this yaw hypothesis
        std::vector<std::array<double, 2>> rot(pts.size());
        for (size_t i = 0; i < pts.size(); ++i) {
            rot[i] = {ct * pts[i][0] - st * pts[i][1], st * pts[i][0] + ct * pts[i][1]};
        }

        for (int cy_off = -1; cy_off <= 1; ++cy_off) {
            for (int cx_off = -1; cx_off <= 1; ++cx_off) {
                const double bx = pred_x + static_cast<double>(cx_off) * coarse_step;
                const double by = pred_y + static_cast<double>(cy_off) * coarse_step;

                // Coarse upper bound check
                double upper = 0.0;
                for (const auto& rp : rot) {
                    const int cgx = static_cast<int>(std::floor((bx + rp[0] - origin_x_) / coarse_step));
                    const int cgy = static_cast<int>(std::floor((by + rp[1] - origin_y_) / coarse_step));
                    if (cgx >= 0 && cgx < cw && cgy >= 0 && cgy < ch) {
                        upper += static_cast<double>(coarse_max_[static_cast<size_t>(cgy * cw + cgx)]);
                    }
                }
                if (upper <= best_score) {
                    continue;  // Prune entire coarse block
                }

                // Evaluate fine 4x4 cells inside this coarse block
                for (int fy = -1; fy <= 2; ++fy) {
                    for (int fx = -1; fx <= 2; ++fx) {
                        const double tx = bx + static_cast<double>(fx) * kRes;
                        const double ty = by + static_cast<double>(fy) * kRes;
                        const double sc = eval_fine(tx, ty, tyaw);
                        if (sc > best_score) {
                            best_score = sc;
                            best_x = tx;
                            best_y = ty;
                            best_yaw = tyaw;
                        }
                    }
                }
            }
        }
    }

    // Sub-cell fine polish (1.5 cm, 0.25 deg)
    const double cx0 = best_x;
    const double cy0 = best_y;
    const double cyaw0 = best_yaw;
    for (int dth = -2; dth <= 2; ++dth) {
        const double tyaw = wrap_angle(cyaw0 + static_cast<double>(dth) * (0.25 * kPi / 180.0));
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                const double tx = cx0 + static_cast<double>(dx) * 0.015;
                const double ty = cy0 + static_cast<double>(dy) * 0.015;
                const double sc = eval_fine(tx, ty, tyaw);
                if (sc > best_score) {
                    best_score = sc;
                    best_x = tx;
                    best_y = ty;
                    best_yaw = tyaw;
                }
            }
        }
    }

    pose_.x = best_x;
    pose_.y = best_y;
    pose_.yaw = best_yaw;
}

void AutonomousPilot::update_occupancy_grid(const SensorPacket& sensor) {
    const IrScanPacket* lidar = nullptr;
    for (const auto& sc : sensor.ir_scans) {
        if (sc.sensor_id == "lidar_360") {
            lidar = &sc;
            break;
        }
    }
    if (!lidar) return;

    int x0 = 0, y0 = 0;
    if (!world_to_grid(pose_.x, pose_.y, x0, y0)) return;

    const size_t n = lidar->ranges_m.size();
    for (size_t i = 0; i < n; ++i) {
        const int st = lidar->status[i];
        const double ang = pose_.yaw + (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(n);

        // Glass pass-through (status == 2): NEVER carve free space!
        // Mark slight glass suspicion only; prevents drone flying into glass windows.
        if (st == 2) {
            continue;
        }
        if (st != 0) {
            continue;
        }

        const double r = lidar->ranges_m[i];
        const double hx = pose_.x + r * std::cos(ang);
        const double hy = pose_.y + r * std::sin(ang);
        int x1 = 0, y1 = 0;
        if (!world_to_grid(hx, hy, x1, y1)) continue;

        // Bresenham ray from (x0, y0) to (x1, y1)
        int dx = std::abs(x1 - x0);
        int dy = std::abs(y1 - y0);
        int sx = (x0 < x1) ? 1 : -1;
        int sy = (y0 < y1) ? 1 : -1;
        int err = dx - dy;
        int cx = x0;
        int cy = y0;

        while (!(cx == x1 && cy == y1)) {
            const size_t idx = static_cast<size_t>(cell_idx(cx, cy));
            log_odds_[idx] = std::max(-4.0f, log_odds_[idx] - 0.45f);
            const int e2 = 2 * err;
            if (e2 > -dy) {
                err -= dy;
                cx += sx;
            }
            if (e2 < dx) {
                err += dx;
                cy += sy;
            }
        }
        const size_t hit_idx = static_cast<size_t>(cell_idx(x1, y1));
        log_odds_[hit_idx] = std::min(6.0f, log_odds_[hit_idx] + 1.35f);
    }

    // Also detect narrow glass gaps between two occupied collinear wall cells:
    // keep glass_suspect_ clean (occupied cells already block paths; non-carved glass stays unknown/blocked).
    map_seeded_ = true;
}

void AutonomousPilot::compute_esdf() {
    constexpr float kInf = 1e9f;
    std::vector<float> tmp(static_cast<size_t>(grid_w_ * grid_h_), kInf);

    // 1D pass along X
    std::vector<float> f_row(static_cast<size_t>(grid_w_));
    std::vector<float> d_row(static_cast<size_t>(grid_w_));
    for (int y = 0; y < grid_h_; ++y) {
        for (int x = 0; x < grid_w_; ++x) {
            const size_t idx = static_cast<size_t>(cell_idx(x, y));
            const bool occ = (log_odds_[idx] > 0.65f) || (glass_suspect_[idx] > 0);
            f_row[static_cast<size_t>(x)] = occ ? 0.0f : kInf;
        }
        dt_1d(f_row, grid_w_, d_row);
        for (int x = 0; x < grid_w_; ++x) {
            tmp[static_cast<size_t>(cell_idx(x, y))] = d_row[static_cast<size_t>(x)];
        }
    }

    // 1D pass along Y
    std::vector<float> f_col(static_cast<size_t>(grid_h_));
    std::vector<float> d_col(static_cast<size_t>(grid_h_));
    for (int x = 0; x < grid_w_; ++x) {
        for (int y = 0; y < grid_h_; ++y) {
            f_col[static_cast<size_t>(y)] = tmp[static_cast<size_t>(cell_idx(x, y))];
        }
        dt_1d(f_col, grid_h_, d_col);
        for (int y = 0; y < grid_h_; ++y) {
            esdf_m_[static_cast<size_t>(cell_idx(x, y))] =
                std::sqrt(std::max(0.0f, d_col[static_cast<size_t>(y)])) * static_cast<float>(kRes);
        }
    }
}

void AutonomousPilot::mark_visual_coverage_from_frame() {
    // Raycast across camera horizontal FoV inside the pilot's self-built occupancy grid
    // to mark occupied wall cells observed within clean high-detail RGB range [0.85 m, 3.6 m].
    const double half_fov = cal_.camera.hfov_rad * 0.47;
    constexpr int kRays = 111;
    constexpr double kStep = 0.03;

    for (int i = 0; i < kRays; ++i) {
        const double frac = (static_cast<double>(i) / static_cast<double>(kRays - 1)) * 2.0 - 1.0;
        const double ang = pose_.yaw + frac * half_fov;
        const double ca = std::cos(ang);
        const double sa = std::sin(ang);

        for (double dist = 0.20; dist <= 4.2; dist += kStep) {
            const double wx = pose_.x + ca * dist;
            const double wy = pose_.y + sa * dist;
            int gx = 0, gy = 0;
            if (!world_to_grid(wx, wy, gx, gy)) break;
            const size_t idx = static_cast<size_t>(cell_idx(gx, gy));
            if (log_odds_[idx] > 0.65f) {
                if (dist >= 0.80 && dist <= 3.85) {
                    // Mark hit cell + +/-2 cells (10 cm wall-band thickness covers noisy LiDAR double-cells)
                    for (int dy = -2; dy <= 2; ++dy) {
                        for (int dx = -2; dx <= 2; ++dx) {
                            const int nx = gx + dx;
                            const int ny = gy + dy;
                            if (nx >= 0 && nx < grid_w_ && ny >= 0 && ny < grid_h_) {
                                const size_t nidx = static_cast<size_t>(cell_idx(nx, ny));
                                if (log_odds_[nidx] > 0.65f) {
                                    visual_seen_[nidx] = 1;
                                }
                            }
                        }
                    }
                }
                break;  // Occluded behind this wall
            }
        }
    }
}

std::vector<AutonomousPilot::Viewpoint> AutonomousPilot::extract_frontier_viewpoints() const {
    const float safe_r = static_cast<float>(cal_.drone_radius_m + 0.28);
    std::vector<uint8_t> is_frontier(static_cast<size_t>(grid_w_ * grid_h_), 0);

    for (int y = 2; y < grid_h_ - 2; ++y) {
        for (int x = 2; x < grid_w_ - 2; ++x) {
            const size_t idx = static_cast<size_t>(cell_idx(x, y));
            if (log_odds_[idx] >= -0.4f) continue;  // Must be confident FREE
            if (esdf_m_[idx] < safe_r) continue;    // Must be traversable C-space

            bool adj_unknown = false;
            const int dirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
            for (const auto& d : dirs) {
                const float nlo = log_odds_[static_cast<size_t>(cell_idx(x + d[0], y + d[1]))];
                if (std::abs(nlo) < 0.25f) {
                    adj_unknown = true;
                    break;
                }
            }
            if (adj_unknown) {
                is_frontier[idx] = 1;
            }
        }
    }

    // BFS cluster frontiers (FUEL Frontier Information Structure)
    std::vector<uint8_t> visited(static_cast<size_t>(grid_w_ * grid_h_), 0);
    std::vector<Viewpoint> out;
    for (int y = 2; y < grid_h_ - 2; ++y) {
        for (int x = 2; x < grid_w_ - 2; ++x) {
            const size_t start_idx = static_cast<size_t>(cell_idx(x, y));
            if (!is_frontier[start_idx] || visited[start_idx]) continue;

            std::queue<std::array<int, 2>> q;
            q.push({x, y});
            visited[start_idx] = 1;
            std::vector<std::array<int, 2>> cluster;

            while (!q.empty()) {
                const auto cur = q.front();
                q.pop();
                cluster.push_back(cur);
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        const int nx = cur[0] + dx;
                        const int ny = cur[1] + dy;
                        if (nx < 2 || nx >= grid_w_ - 2 || ny < 2 || ny >= grid_h_ - 2) continue;
                        const size_t nidx = static_cast<size_t>(cell_idx(nx, ny));
                        if (is_frontier[nidx] && !visited[nidx]) {
                            visited[nidx] = 1;
                            q.push({nx, ny});
                        }
                    }
                }
            }

            if (cluster.size() < 7) continue;  // Reject tiny noise specks & narrow slits

            double sx = 0.0, sy = 0.0;
            for (const auto& c : cluster) {
                double wx = 0.0, wy = 0.0;
                grid_to_world(c[0], c[1], wx, wy);
                sx += wx;
                sy += wy;
            }
            sx /= static_cast<double>(cluster.size());
            sy /= static_cast<double>(cluster.size());
            out.push_back(Viewpoint{
                sx, sy, std::atan2(sy - pose_.y, sx - pose_.x), true, static_cast<int>(cluster.size())
            });
        }
    }
    return out;
}

std::vector<AutonomousPilot::Viewpoint> AutonomousPilot::extract_visual_inspection_viewpoints() const {
    const float standoff_min_esdf = static_cast<float>(cal_.drone_radius_m + 0.35);
    std::vector<uint8_t> visited(static_cast<size_t>(grid_w_ * grid_h_), 0);
    std::vector<Viewpoint> out;

    for (int y = 2; y < grid_h_ - 2; ++y) {
        for (int x = 2; x < grid_w_ - 2; ++x) {
            const size_t start_idx = static_cast<size_t>(cell_idx(x, y));
            if (log_odds_[start_idx] <= 0.65f || visual_seen_[start_idx] || visited[start_idx]) {
                continue;
            }

            std::queue<std::array<int, 2>> q;
            q.push({x, y});
            visited[start_idx] = 1;
            std::vector<std::array<int, 2>> cluster;

            while (!q.empty() && cluster.size() < 24) {
                const auto cur = q.front();
                q.pop();
                cluster.push_back(cur);
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        const int nx = cur[0] + dx;
                        const int ny = cur[1] + dy;
                        if (nx < 2 || nx >= grid_w_ - 2 || ny < 2 || ny >= grid_h_ - 2) continue;
                        const size_t nidx = static_cast<size_t>(cell_idx(nx, ny));
                        if (log_odds_[nidx] > 0.65f && !visual_seen_[nidx] && !visited[nidx]) {
                            visited[nidx] = 1;
                            q.push({nx, ny});
                        }
                    }
                }
            }

            if (cluster.size() < 2) continue;

            double wx = 0.0, wy = 0.0;
            for (const auto& c : cluster) {
                double cx = 0.0, cy = 0.0;
                grid_to_world(c[0], c[1], cx, cy);
                wx += cx;
                wy += cy;
            }
            wx /= static_cast<double>(cluster.size());
            wy /= static_cast<double>(cluster.size());

            // Estimate inward normal pointing toward nearby FREE space with highest ESDF
            int cgx = 0, cgy = 0;
            if (!world_to_grid(wx, wy, cgx, cgy)) continue;
            double best_nx = 0.0, best_ny = 0.0;
            float best_free_esdf = -1.0f;
            for (int dy = -8; dy <= 8; ++dy) {
                for (int dx = -8; dx <= 8; ++dx) {
                    if (dx == 0 && dy == 0) continue;
                    const int nx = cgx + dx;
                    const int ny = cgy + dy;
                    if (nx < 0 || nx >= grid_w_ || ny < 0 || ny >= grid_h_) continue;
                    const size_t nidx = static_cast<size_t>(cell_idx(nx, ny));
                    if (log_odds_[nidx] < -0.4f && esdf_m_[nidx] > best_free_esdf) {
                        best_free_esdf = esdf_m_[nidx];
                        best_nx = static_cast<double>(dx);
                        best_ny = static_cast<double>(dy);
                    }
                }
            }
            const double nlen = std::hypot(best_nx, best_ny);
            if (nlen < 1e-6) continue;
            const double base_ang = std::atan2(best_ny, best_nx);

            // Search standoff distances and slight off-normal angles (handles corners cleanly)
            const double dists[5] = {2.1, 1.7, 2.5, 1.4, 2.9};
            const double ang_offs[5] = {0.0, 0.35, -0.35, 0.70, -0.70};
            bool found = false;
            double vx = 0.0, vy = 0.0;
            for (double d : dists) {
                for (double ao : ang_offs) {
                    const double ang = base_ang + ao;
                    const double cand_x = wx + std::cos(ang) * d;
                    const double cand_y = wy + std::sin(ang) * d;
                    int vgx = 0, vgy = 0;
                    if (!world_to_grid(cand_x, cand_y, vgx, vgy)) continue;
                    const size_t vidx = static_cast<size_t>(cell_idx(vgx, vgy));
                    if (log_odds_[vidx] < -0.4f && esdf_m_[vidx] >= standoff_min_esdf) {
                        bool blocked = false;
                        const int steps = static_cast<int>(d / 0.05);
                        for (int s = 1; s < steps - 3; ++s) {
                            const double frac = static_cast<double>(s) / static_cast<double>(steps);
                            int sgx = 0, sgy = 0;
                            if (world_to_grid(cand_x + (wx - cand_x) * frac, cand_y + (wy - cand_y) * frac, sgx, sgy)) {
                                if (log_odds_[static_cast<size_t>(cell_idx(sgx, sgy))] > 0.65f) {
                                    blocked = true;
                                    break;
                                }
                            }
                        }
                        if (!blocked) {
                            vx = cand_x;
                            vy = cand_y;
                            found = true;
                            break;
                        }
                    }
                }
                if (found) break;
            }
            if (found) {
                out.push_back(Viewpoint{
                    vx, vy, std::atan2(wy - vy, wx - vx), false, static_cast<int>(cluster.size())
                });
            }
        }
    }
    return out;
}

std::vector<AutonomousPilot::Viewpoint> AutonomousPilot::sequence_viewpoints_atsp(
    const std::vector<Viewpoint>& vps
) const {
    if (vps.size() <= 1) return vps;

    // Limit to top 10 highest-value viewpoints for exact Held-Karp ATSP DP (instant on CPU!)
    std::vector<Viewpoint> pool = vps;
    if (pool.size() > 10) {
        std::sort(pool.begin(), pool.end(), [](const Viewpoint& a, const Viewpoint& b) {
            if (a.is_frontier != b.is_frontier) return a.is_frontier > b.is_frontier;
            return a.score > b.score;
        });
        pool.resize(10);
    }

    const int n = static_cast<int>(pool.size());
    auto move_cost = [](double x0, double y0, double yaw0, const Viewpoint& dst) {
        const double dist = std::hypot(dst.x - x0, dst.y - y0);
        const double dyaw = std::abs(wrap_angle(dst.yaw - yaw0));
        return dist / 0.65 + dyaw / 0.90;
    };

    const int full_mask = (1 << n) - 1;
    const double kInf = 1e18;
    std::vector<std::vector<double>> dp(static_cast<size_t>(1 << n), std::vector<double>(static_cast<size_t>(n), kInf));
    std::vector<std::vector<int>> parent(static_cast<size_t>(1 << n), std::vector<int>(static_cast<size_t>(n), -1));

    for (int i = 0; i < n; ++i) {
        dp[static_cast<size_t>(1 << i)][static_cast<size_t>(i)] =
            move_cost(pose_.x, pose_.y, pose_.yaw, pool[static_cast<size_t>(i)]);
    }

    for (int mask = 1; mask <= full_mask; ++mask) {
        for (int last = 0; last < n; ++last) {
            if (!(mask & (1 << last))) continue;
            const double cur_cost = dp[static_cast<size_t>(mask)][static_cast<size_t>(last)];
            if (cur_cost >= kInf * 0.5) continue;
            const auto& u = pool[static_cast<size_t>(last)];
            for (int nxt = 0; nxt < n; ++nxt) {
                if (mask & (1 << nxt)) continue;
                const int nmask = mask | (1 << nxt);
                const double cand = cur_cost + move_cost(u.x, u.y, u.yaw, pool[static_cast<size_t>(nxt)]);
                if (cand < dp[static_cast<size_t>(nmask)][static_cast<size_t>(nxt)]) {
                    dp[static_cast<size_t>(nmask)][static_cast<size_t>(nxt)] = cand;
                    parent[static_cast<size_t>(nmask)][static_cast<size_t>(nxt)] = last;
                }
            }
        }
    }

    int best_last = 0;
    double best_total = kInf;
    for (int i = 0; i < n; ++i) {
        if (dp[static_cast<size_t>(full_mask)][static_cast<size_t>(i)] < best_total) {
            best_total = dp[static_cast<size_t>(full_mask)][static_cast<size_t>(i)];
            best_last = i;
        }
    }

    std::vector<int> order;
    int mask = full_mask;
    int cur = best_last;
    while (cur != -1) {
        order.push_back(cur);
        const int prev = parent[static_cast<size_t>(mask)][static_cast<size_t>(cur)];
        mask ^= (1 << cur);
        cur = prev;
    }
    std::reverse(order.begin(), order.end());

    std::vector<Viewpoint> sorted;
    sorted.reserve(order.size());
    for (int idx : order) {
        sorted.push_back(pool[static_cast<size_t>(idx)]);
    }
    return sorted;
}

std::vector<std::array<double, 2>> AutonomousPilot::plan_esdf_astar(double gx_m, double gy_m) const {
    int sx = 0, sy = 0, ex = 0, ey = 0;
    if (!world_to_grid(pose_.x, pose_.y, sx, sy) || !world_to_grid(gx_m, gy_m, ex, ey)) {
        return {};
    }

    const float min_clear = static_cast<float>(cal_.drone_radius_m + 0.16);
    const int total = grid_w_ * grid_h_;
    std::vector<float> g_score(static_cast<size_t>(total), 1e9f);
    std::vector<int> came_from(static_cast<size_t>(total), -1);

    struct PQNode {
        float f;
        int idx;
        bool operator>(const PQNode& o) const { return f > o.f; }
    };
    std::priority_queue<PQNode, std::vector<PQNode>, std::greater<PQNode>> open;

    const int start_idx = cell_idx(sx, sy);
    const int goal_idx = cell_idx(ex, ey);
    g_score[static_cast<size_t>(start_idx)] = 0.0f;
    open.push({static_cast<float>(std::hypot(ex - sx, ey - sy)), start_idx});

    const int dirs[8][2] = {{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}};
    const float costs[8] = {1.0f,1.0f,1.0f,1.0f,1.4142f,1.4142f,1.4142f,1.4142f};

    bool found = false;
    while (!open.empty()) {
        const auto cur = open.top();
        open.pop();
        if (cur.idx == goal_idx) {
            found = true;
            break;
        }
        const int cx = cur.idx % grid_w_;
        const int cy = cur.idx / grid_w_;

        for (int d = 0; d < 8; ++d) {
            const int nx = cx + dirs[d][0];
            const int ny = cy + dirs[d][1];
            if (nx < 1 || nx >= grid_w_ - 1 || ny < 1 || ny >= grid_h_ - 1) continue;
            const int nidx = cell_idx(nx, ny);
            const float lo = log_odds_[static_cast<size_t>(nidx)];
            const float esdf = esdf_m_[static_cast<size_t>(nidx)];

            // Never traverse occupied or unknown cells; respect drone clearance
            if (lo > -0.25f) continue;
            if (esdf < min_clear && nidx != goal_idx && nidx != start_idx) continue;

            // ESDF clearance penalty keeps drone centered through doorways & away from walls
            const float margin = std::max(0.05f, esdf - static_cast<float>(cal_.drone_radius_m));
            const float esdf_penalty = 0.65f / margin;
            const float ng = g_score[static_cast<size_t>(cur.idx)] + costs[d] + esdf_penalty;
            if (ng < g_score[static_cast<size_t>(nidx)]) {
                g_score[static_cast<size_t>(nidx)] = ng;
                came_from[static_cast<size_t>(nidx)] = cur.idx;
                const float h = static_cast<float>(std::hypot(ex - nx, ey - ny));
                open.push({ng + h, nidx});
            }
        }
    }

    if (!found) return {};
    std::vector<std::array<double, 2>> path;
    int cur = goal_idx;
    while (cur != -1) {
        double wx = 0.0, wy = 0.0;
        grid_to_world(cur % grid_w_, cur / grid_w_, wx, wy);
        path.push_back({wx, wy});
        cur = came_from[static_cast<size_t>(cur)];
    }
    std::reverse(path.begin(), path.end());
    return path;
}

void AutonomousPilot::record_topological_hub() {
    for (const auto& h : visited_hubs_) {
        if (std::hypot(pose_.x - h[0], pose_.y - h[1]) < 1.2) {
            return;
        }
    }
    visited_hubs_.push_back({pose_.x, pose_.y});
    summary_.topological_hubs = static_cast<int>(visited_hubs_.size());
}

void AutonomousPilot::record_incoming_data(
    const SensorPacket& sensor,
    const std::optional<VideoFramePacket>& video
) {
    if (record_out_dir_.empty()) return;

    std::ostringstream ir_ss;
    ir_ss << std::fixed << std::setprecision(6);
    for (const auto& s : sensor.ir_scans) {
        ir_ss << "{\"seq\": " << sensor.seq
              << ", \"timestamp_s\": " << sensor.timestamp_s
              << ", \"sensor_id\": \"" << s.sensor_id << "\", \"ranges_m\": [";
        for (size_t i = 0; i < s.ranges_m.size(); ++i) {
            if (i > 0) ir_ss << ", ";
            ir_ss << s.ranges_m[i];
        }
        ir_ss << "], \"status\": [";
        for (size_t i = 0; i < s.status.size(); ++i) {
            if (i > 0) ir_ss << ", ";
            ir_ss << s.status[i];
        }
        ir_ss << "]}\n";
    }
    ir_jsonl_buf_ += ir_ss.str();

    std::ostringstream imu_ss;
    imu_ss << std::fixed << std::setprecision(6)
           << "{\"seq\": " << sensor.seq
           << ", \"timestamp_s\": " << sensor.timestamp_s
           << ", \"accel_body_mps2\": [" << sensor.accel_body_mps2[0] << ", "
           << sensor.accel_body_mps2[1] << ", " << sensor.accel_body_mps2[2] << "]"
           << ", \"gyro_body_rps\": [" << sensor.gyro_body_rps[0] << ", "
           << sensor.gyro_body_rps[1] << ", " << sensor.gyro_body_rps[2] << "]"
           << ", \"attitude_rpy_rad\": [" << sensor.attitude_rpy_rad[0] << ", "
           << sensor.attitude_rpy_rad[1] << ", " << sensor.attitude_rpy_rad[2] << "]"
           << ", \"drifting_odom_world_m\": [" << pose_.x << ", " << pose_.y << ", " << pose_.z << "]}\n";
    imu_jsonl_buf_ += imu_ss.str();

    if (video.has_value() && !video->rgb.empty()) {
        std::ostringstream fn;
        fn << std::setw(6) << std::setfill('0') << recorded_rgb_count_ << ".png";
        const fs::path p = fs::path(record_out_dir_) / "sensor_stream" / "frames" / video->camera_id / fn.str();
        write_png_rgb(p.string(), video->width, video->height, video->rgb);
        ++recorded_rgb_count_;
    }
}

ControlSetpoint AutonomousPilot::on_telemetry(
    const SensorPacket& sensor,
    const std::optional<VideoFramePacket>& video
) {
    ++summary_.ticks_processed;

    // 1. Online perception & SLAM update (100% blind)
    update_altitude_from_tof(sensor);
    if (has_prev_sensor_) {
        run_correlative_scan_match(sensor);
    }
    if (state_ != PlannerState::Landing && state_ != PlannerState::Done) {
        update_occupancy_grid(sensor);
        compute_esdf();
    }

    if (video.has_value() && !video->rgb.empty()) {
        ++summary_.rgb_frames_received;
        mark_visual_coverage_from_frame();
        last_rgb_pose_ = pose_;
        has_captured_rgb_ = true;
    }
    record_incoming_data(sensor, video);
    has_prev_sensor_ = true;

    // Compute live wall visual coverage metric on self-built occupancy grid
    int occ_total = 0;
    int occ_seen = 0;
    for (size_t i = 0; i < log_odds_.size(); ++i) {
        if (log_odds_[i] > 0.65f) {
            ++occ_total;
            if (visual_seen_[i]) ++occ_seen;
        }
    }
    const double vis_cov = (occ_total > 0) ? (static_cast<double>(occ_seen) / static_cast<double>(occ_total)) : 0.0;
    summary_.total_occupied_cells = occ_total;
    summary_.seen_occupied_cells = occ_seen;
    summary_.final_visual_coverage_ratio = vis_cov;
    summary_.final_est_pose = pose_;

    // 2. Hierarchical State Machine & Motion Control
    ControlSetpoint cmd;
    cmd.heartbeat_seq = ++heartbeat_counter_;
    cmd.ack_sensor_seq = sensor.seq;

    int active_frontiers = 0;
    int active_vps = 0;

    if (state_ == PlannerState::Takeoff) {
        cmd.mode_cmd = ModeCmd::Takeoff;
        cmd.vz_world_mps = std::clamp((target_cruise_z_ - pose_.z) * 1.4, 0.25, 0.60);
        cmd.capture_rgb = (pose_.z > 0.8 && !has_captured_rgb_);
        if (pose_.z >= target_cruise_z_ - 0.08 && sensor.flight_state == FlightState::Airborne) {
            state_ = PlannerState::InitialSweep;
            initial_sweep_accum_rad_ = 0.0;
            last_yaw_for_sweep_ = pose_.yaw;
            record_topological_hub();
        }
    } else if (state_ == PlannerState::InitialSweep) {
        // Gentle initial 360-degree orientation check while moving slightly toward room interior
        // (avoids pure rotation and establishes clean initial visual + LiDAR map!)
        cmd.mode_cmd = ModeCmd::Velocity;
        cmd.vz_world_mps = std::clamp((target_cruise_z_ - pose_.z) * 1.5, -0.35, 0.35);

        // Move gently toward higher ESDF interior (away from spawn corner walls)
        int gx = 0, gy = 0;
        double move_wx = 0.0, move_wy = 0.0;
        if (world_to_grid(pose_.x, pose_.y, gx, gy) && esdf_m_[static_cast<size_t>(cell_idx(gx, gy))] < 1.35f) {
            float best_e = esdf_m_[static_cast<size_t>(cell_idx(gx, gy))];
            for (int dy = -6; dy <= 6; ++dy) {
                for (int dx = -6; dx <= 6; ++dx) {
                    const int nx = gx + dx;
                    const int ny = gy + dy;
                    if (nx < 0 || nx >= grid_w_ || ny < 0 || ny >= grid_h_) continue;
                    const float e = esdf_m_[static_cast<size_t>(cell_idx(nx, ny))];
                    if (e > best_e) {
                        best_e = e;
                        move_wx = static_cast<double>(dx);
                        move_wy = static_cast<double>(dy);
                    }
                }
            }
            const double mlen = std::hypot(move_wx, move_wy);
            if (mlen > 1e-6) {
                const double vx_w = 0.35 * (move_wx / mlen);
                const double vy_w = 0.35 * (move_wy / mlen);
                const double c = std::cos(pose_.yaw);
                const double s = std::sin(pose_.yaw);
                cmd.vx_body_mps = c * vx_w + s * vy_w;
                cmd.vy_body_mps = -s * vx_w + c * vy_w;
            }
        }

        cmd.yaw_rate_rps = 0.85;
        const double dyaw = std::abs(wrap_angle(pose_.yaw - last_yaw_for_sweep_));
        initial_sweep_accum_rad_ += dyaw;
        last_yaw_for_sweep_ = pose_.yaw;

        const double yaw_since_rgb = std::abs(wrap_angle(pose_.yaw - last_rgb_pose_.yaw));
        const double dist_since_rgb = std::hypot(pose_.x - last_rgb_pose_.x, pose_.y - last_rgb_pose_.y);
        cmd.capture_rgb = !has_captured_rgb_ || yaw_since_rgb >= (20.0 * kPi / 180.0) || dist_since_rgb >= 0.30;

        if (initial_sweep_accum_rad_ >= 2.0 * kPi * 0.92) {
            state_ = PlannerState::ExploreAndInspect;
            replan_cooldown_ = 0;
        }
    } else if (state_ == PlannerState::ExploreAndInspect) {
        cmd.mode_cmd = ModeCmd::Velocity;
        cmd.vz_world_mps = std::clamp((target_cruise_z_ - pose_.z) * 1.5, -0.35, 0.35);
        record_topological_hub();

        const auto frontiers = extract_frontier_viewpoints();
        const auto inspect_vps = extract_visual_inspection_viewpoints();
        active_frontiers = static_cast<int>(frontiers.size());
        active_vps = static_cast<int>(inspect_vps.size());

        std::vector<Viewpoint> combined = frontiers;
        if (vis_cov < 0.97) {
            combined.insert(combined.end(), inspect_vps.begin(), inspect_vps.end());
        }

        // Check completion condition
        if (frontiers.empty() && (vis_cov >= 0.96 || inspect_vps.empty())) {
            state_ = PlannerState::ReturnToHome;
            current_target_.reset();
            current_path_ = plan_esdf_astar(0.0, 0.0);
        } else {
            if (!current_target_.has_value() || replan_cooldown_ <= 0) {
                const auto tour = sequence_viewpoints_atsp(combined);
                current_target_.reset();
                current_path_.clear();
                for (const auto& vp : tour) {
                    auto path = plan_esdf_astar(vp.x, vp.y);
                    if (!path.empty()) {
                        current_target_ = vp;
                        current_path_ = std::move(path);
                        replan_cooldown_ = 8;
                        target_dwell_ticks_ = 0;
                        break;
                    }
                }
                if (!current_target_.has_value()) {
                    // No reachable remaining targets -> return home cleanly
                    state_ = PlannerState::ReturnToHome;
                    current_path_ = plan_esdf_astar(0.0, 0.0);
                }
            } else {
                --replan_cooldown_;
            }

            if (current_target_.has_value()) {
                const double dist_to_goal = std::hypot(current_target_->x - pose_.x, current_target_->y - pose_.y);
                const double yaw_err = wrap_angle(current_target_->yaw - pose_.yaw);

                if (dist_to_goal < 0.22) {
                    // Align smoothly with inspection target yaw and capture RGB frame
                    cmd.yaw_rate_rps = std::clamp(yaw_err * 2.2, -0.95, 0.95);
                    if (std::abs(yaw_err) < (14.0 * kPi / 180.0)) {
                        cmd.capture_rgb = true;
                        ++target_dwell_ticks_;
                        if (target_dwell_ticks_ >= 2) {
                            current_target_.reset();
                            replan_cooldown_ = 0;
                        }
                    }
                } else {
                    // Follow ESDF-weighted A* path lookahead
                    std::array<double, 2> look = {current_target_->x, current_target_->y};
                    for (const auto& pt : current_path_) {
                        if (std::hypot(pt[0] - pose_.x, pt[1] - pose_.y) >= 0.40) {
                            look = pt;
                            break;
                        }
                    }
                    const double dx = look[0] - pose_.x;
                    const double dy = look[1] - pose_.y;
                    const double d = std::max(1e-6, std::hypot(dx, dy));
                    const double speed = std::min(cal_.nominal_speed_mps, std::max(0.25, dist_to_goal * 0.85));
                    const double vx_w = (dx / d) * speed;
                    const double vy_w = (dy / d) * speed;
                    const double c = std::cos(pose_.yaw);
                    const double s = std::sin(pose_.yaw);
                    cmd.vx_body_mps = c * vx_w + s * vy_w;
                    cmd.vy_body_mps = -s * vx_w + c * vy_w;
                    cmd.yaw_rate_rps = std::clamp(yaw_err * 1.8, -0.90, 0.90);

                    const double dist_since_rgb = std::hypot(pose_.x - last_rgb_pose_.x, pose_.y - last_rgb_pose_.y);
                    const double yaw_since_rgb = std::abs(wrap_angle(pose_.yaw - last_rgb_pose_.yaw));
                    cmd.capture_rgb = dist_since_rgb >= 0.32 || yaw_since_rgb >= (20.0 * kPi / 180.0);
                }

                if (sensor.safety_shield_triggered) {
                    ++stuck_ticks_;
                    if (stuck_ticks_ > 10) {
                        current_target_.reset();
                        replan_cooldown_ = 0;
                        stuck_ticks_ = 0;
                    }
                } else {
                    stuck_ticks_ = 0;
                }
            }
        }
    } else if (state_ == PlannerState::ReturnToHome) {
        cmd.mode_cmd = ModeCmd::Velocity;
        cmd.vz_world_mps = std::clamp((target_cruise_z_ - pose_.z) * 1.5, -0.35, 0.35);
        const double dist_home = std::hypot(pose_.x, pose_.y);
        if (dist_home < 0.22) {
            state_ = PlannerState::Landing;
            cmd.mode_cmd = ModeCmd::Land;
            cmd.vz_world_mps = -0.35;
        } else {
            if (current_path_.empty() || replan_cooldown_ <= 0) {
                current_path_ = plan_esdf_astar(0.0, 0.0);
                replan_cooldown_ = 10;
            } else {
                --replan_cooldown_;
            }
            std::array<double, 2> look = {0.0, 0.0};
            for (const auto& pt : current_path_) {
                if (std::hypot(pt[0] - pose_.x, pt[1] - pose_.y) >= 0.38) {
                    look = pt;
                    break;
                }
            }
            const double dx = look[0] - pose_.x;
            const double dy = look[1] - pose_.y;
            const double d = std::max(1e-6, std::hypot(dx, dy));
            const double speed = std::min(cal_.nominal_speed_mps, std::max(0.22, dist_home * 0.9));
            const double vx_w = (dx / d) * speed;
            const double vy_w = (dy / d) * speed;
            const double c = std::cos(pose_.yaw);
            const double s = std::sin(pose_.yaw);
            cmd.vx_body_mps = c * vx_w + s * vy_w;
            cmd.vy_body_mps = -s * vx_w + c * vy_w;
            const double yaw_to_home = wrap_angle(std::atan2(-pose_.y, -pose_.x) - pose_.yaw);
            cmd.yaw_rate_rps = std::clamp(yaw_to_home * 1.5, -0.85, 0.85);
            const double dist_since_rgb = std::hypot(pose_.x - last_rgb_pose_.x, pose_.y - last_rgb_pose_.y);
            cmd.capture_rgb = dist_since_rgb >= 0.45;
        }
    } else if (state_ == PlannerState::Landing) {
        cmd.mode_cmd = ModeCmd::Land;
        cmd.vz_world_mps = -0.38;
        if (sensor.flight_state == FlightState::Landed) {
            state_ = PlannerState::Done;
            mission_complete_ = true;
            summary_.mission_complete = true;
        }
    } else {
        cmd.mode_cmd = ModeCmd::Hold;
        mission_complete_ = true;
        summary_.mission_complete = true;
    }

    summary_.trace.push_back(PilotPoseTraceEntry{
        sensor.seq,
        sensor.timestamp_s,
        pose_,
        vis_cov,
        active_frontiers,
        active_vps,
        planner_state_name(state_)
    });

    return cmd;
}

bool AutonomousPilot::finalize_recording() {
    if (record_out_dir_.empty()) return true;
    const fs::path sensor_dir = fs::path(record_out_dir_) / "sensor_stream";
    {
        std::ofstream ir_ofs(sensor_dir / "ir_scans.jsonl");
        ir_ofs << ir_jsonl_buf_;
    }
    {
        std::ofstream imu_ofs(sensor_dir / "imu_telemetry.jsonl");
        imu_ofs << imu_jsonl_buf_;
    }

    std::ofstream m_ofs(fs::path(record_out_dir_) / "pilot_metrics.json");
    if (!m_ofs) return false;
    m_ofs << std::fixed << std::setprecision(6)
          << "{\n"
          << "  \"schema_version\": \"0.1.0\",\n"
          << "  \"engine\": \"cpp\",\n"
          << "  \"mission_complete\": " << (summary_.mission_complete ? "true" : "false") << ",\n"
          << "  \"ticks_processed\": " << summary_.ticks_processed << ",\n"
          << "  \"rgb_frames_received\": " << summary_.rgb_frames_received << ",\n"
          << "  \"final_visual_coverage_ratio\": " << summary_.final_visual_coverage_ratio << ",\n"
          << "  \"total_occupied_cells\": " << summary_.total_occupied_cells << ",\n"
          << "  \"seen_occupied_cells\": " << summary_.seen_occupied_cells << ",\n"
          << "  \"topological_hubs\": " << summary_.topological_hubs << ",\n"
          << "  \"estimated_ceiling_height_m\": " << summary_.estimated_ceiling_height_m << ",\n"
          << "  \"final_est_pose\": [" << summary_.final_est_pose.x << ", "
          << summary_.final_est_pose.y << ", " << summary_.final_est_pose.z << ", "
          << summary_.final_est_pose.yaw << "]\n"
          << "}\n";

    // Also export pilot's online trajectory & self-built occupancy map for inspection/visualization
    std::ofstream t_ofs(fs::path(record_out_dir_) / "pilot_trajectory.jsonl");
    t_ofs << std::fixed << std::setprecision(6);
    for (const auto& e : summary_.trace) {
        t_ofs << "{\"seq\": " << e.seq
              << ", \"timestamp_s\": " << e.timestamp_s
              << ", \"x\": " << e.est_pose.x
              << ", \"y\": " << e.est_pose.y
              << ", \"z\": " << e.est_pose.z
              << ", \"yaw\": " << e.est_pose.yaw
              << ", \"visual_coverage\": " << e.visual_coverage_ratio
              << ", \"frontiers\": " << e.active_frontiers
              << ", \"viewpoints\": " << e.active_viewpoints
              << ", \"state\": \"" << e.planner_state << "\"}\n";
    }
    export_map_json((fs::path(record_out_dir_) / "pilot_map.json").string());
    return true;
}

bool AutonomousPilot::export_map_json(const std::string& path) const {
    std::ofstream ofs(path);
    if (!ofs) return false;
    // Compact bounding box of non-unknown cells for fast JSON visualization
    int min_x = grid_w_, max_x = -1, min_y = grid_h_, max_y = -1;
    for (int y = 0; y < grid_h_; ++y) {
        for (int x = 0; x < grid_w_; ++x) {
            if (std::abs(log_odds_[static_cast<size_t>(cell_idx(x, y))]) > 0.1f) {
                min_x = std::min(min_x, x);
                max_x = std::max(max_x, x);
                min_y = std::min(min_y, y);
                max_y = std::max(max_y, y);
            }
        }
    }
    if (max_x < min_x) {
        min_x = max_x = grid_w_ / 2;
        min_y = max_y = grid_h_ / 2;
    }

    const int bw = max_x - min_x + 1;
    const int bh = max_y - min_y + 1;
    ofs << std::fixed << std::setprecision(4)
        << "{\"resolution_m\": " << kRes
        << ", \"origin_x\": " << (origin_x_ + min_x * kRes)
        << ", \"origin_y\": " << (origin_y_ + min_y * kRes)
        << ", \"width\": " << bw
        << ", \"height\": " << bh
        << ", \"cells\": [";
    // Encoded state per cell: 0=unknown, 1=free, 2=occupied_unseen, 3=occupied_seen
    bool first = true;
    for (int y = min_y; y <= max_y; ++y) {
        for (int x = min_x; x <= max_x; ++x) {
            if (!first) ofs << ",";
            first = false;
            const size_t idx = static_cast<size_t>(cell_idx(x, y));
            int code = 0;
            if (log_odds_[idx] > 0.65f) {
                code = visual_seen_[idx] ? 3 : 2;
            } else if (log_odds_[idx] < -0.35f) {
                code = 1;
            }
            ofs << code;
        }
    }
    ofs << "]}\n";
    return true;
}

}  // namespace hm3d
