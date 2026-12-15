use std::cmp::Ordering;
use std::collections::{BinaryHeap, VecDeque};
use std::f64::consts::PI;
use std::fs;
use std::path::Path;

use crate::drone_link::{ControlSetpoint, FlightState, IrScanPacket, ModeCmd, SensorPacket, VideoFramePacket};
use crate::io::write_png_rgb;
use crate::json::parse_json;

const RES: f64 = 0.05;
const GRID_SIZE: usize = 280;
const COARSE_FACTOR: usize = 4;

fn wrap_angle(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

fn dt_1d(f: &[f32], d: &mut [f32]) {
    let n = f.len();
    let mut v = vec![0usize; n];
    let mut z = vec![0.0f32; n + 1];
    let mut k = 0usize;
    v[0] = 0;
    z[0] = f32::NEG_INFINITY;
    z[1] = f32::INFINITY;

    for q in 1..n {
        let mut s;
        loop {
            let vk = v[k];
            s = ((f[q] + (q * q) as f32) - (f[vk] + (vk * vk) as f32))
                / (2 * (q as isize - vk as isize)) as f32;
            if s <= z[k] {
                if k == 0 {
                    break;
                }
                k -= 1;
            } else {
                break;
            }
        }
        k += 1;
        v[k] = q;
        z[k] = s;
        z[k + 1] = f32::INFINITY;
    }

    k = 0;
    for q in 0..n {
        while z[k + 1] < q as f32 {
            k += 1;
        }
        let vk = v[k];
        let diff = (q as f32) - (vk as f32);
        d[q] = diff * diff + f[vk];
    }
}

#[derive(Debug, Clone)]
pub struct PilotCameraCal {
    pub id: String,
    pub width: usize,
    pub height: usize,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub hfov_rad: f64,
}

#[derive(Debug, Clone)]
pub struct PilotCalibration {
    pub drone_radius_m: f64,
    pub nominal_speed_mps: f64,
    pub raw_calibration_json: String,
    pub camera: PilotCameraCal,
}

pub fn parse_pilot_calibration_json(
    calibration_json: &str,
    drone_radius_m: f64,
) -> Result<PilotCalibration, String> {
    let root = parse_json(calibration_json)?;
    let mut camera = PilotCameraCal {
        id: "cam0".to_string(),
        width: 640,
        height: 480,
        fx: 293.0,
        fy: 293.0,
        cx: 320.0,
        cy: 240.0,
        hfov_rad: 1.658,
    };
    if root.has("cameras") {
        let cams = root.get("cameras")?.as_array();
        if !cams.is_empty() {
            let c = &cams[0];
            camera.id = c.get("id")?.as_str().to_string();
            camera.width = c.get("width")?.as_int() as usize;
            camera.height = c.get("height")?.as_int() as usize;
            let intr = c.get("intrinsics")?;
            camera.fx = intr.get("fx")?.as_number();
            camera.fy = intr.get("fy")?.as_number();
            camera.cx = intr.get("cx")?.as_number();
            camera.cy = intr.get("cy")?.as_number();
            camera.hfov_rad = 2.0 * ((camera.width as f64 * 0.5) / camera.fx).atan();
        }
    }
    Ok(PilotCalibration {
        drone_radius_m,
        nominal_speed_mps: 0.65,
        raw_calibration_json: calibration_json.to_string(),
        camera,
    })
}

#[derive(Debug, Clone, Copy)]
pub struct PilotPose2D {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
}

pub struct PilotPoseTraceEntry {
    pub seq: u64,
    pub timestamp_s: f64,
    pub est_pose: PilotPose2D,
    pub visual_coverage_ratio: f64,
    pub active_frontiers: usize,
    pub active_viewpoints: usize,
    pub planner_state: &'static str,
}

pub struct PilotSummary {
    pub mission_complete: bool,
    pub ticks_processed: u64,
    pub rgb_frames_received: i32,
    pub final_visual_coverage_ratio: f64,
    pub total_occupied_cells: i32,
    pub seen_occupied_cells: i32,
    pub topological_hubs: i32,
    pub estimated_ceiling_height_m: f64,
    pub final_est_pose: PilotPose2D,
    pub trace: Vec<PilotPoseTraceEntry>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PlannerState {
    Takeoff,
    InitialSweep,
    ExploreAndInspect,
    ReturnToHome,
    Landing,
    Done,
}

impl PlannerState {
    fn name(self) -> &'static str {
        match self {
            PlannerState::Takeoff => "TAKEOFF",
            PlannerState::InitialSweep => "INITIAL_SWEEP",
            PlannerState::ExploreAndInspect => "EXPLORE_AND_INSPECT",
            PlannerState::ReturnToHome => "RETURN_TO_HOME",
            PlannerState::Landing => "LANDING",
            PlannerState::Done => "DONE",
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Viewpoint {
    x: f64,
    y: f64,
    yaw: f64,
    is_frontier: bool,
    score: usize,
}

#[derive(Copy, Clone)]
struct AStarNode {
    f: f32,
    idx: usize,
}

impl PartialEq for AStarNode {
    fn eq(&self, other: &Self) -> bool {
        self.f.to_bits() == other.f.to_bits() && self.idx == other.idx
    }
}
impl Eq for AStarNode {}
impl PartialOrd for AStarNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for AStarNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other.f.total_cmp(&self.f)
    }
}

pub struct AutonomousPilot {
    cal: PilotCalibration,
    dt: f64,
    has_prev_sensor: bool,
    map_seeded: bool,
    heartbeat_counter: u64,
    mission_complete: bool,
    state: PlannerState,
    pose: PilotPose2D,
    est_room_height_m: f64,
    target_cruise_z: f64,
    room_height_locked: bool,
    grid_w: usize,
    grid_h: usize,
    origin_x: f64,
    origin_y: f64,
    log_odds: Vec<f32>,
    visual_seen: Vec<u8>,
    glass_suspect: Vec<u8>,
    coarse_max: Vec<f32>,
    esdf_m: Vec<f32>,
    initial_sweep_accum_rad: f64,
    last_yaw_for_sweep: f64,
    current_target: Option<Viewpoint>,
    current_path: Vec<[f64; 2]>,
    replan_cooldown: i32,
    target_dwell_ticks: i32,
    stuck_ticks: i32,
    last_rgb_pose: PilotPose2D,
    has_captured_rgb: bool,
    visited_hubs: Vec<[f64; 2]>,
    record_out_dir: String,
    recorded_rgb_count: usize,
    ir_jsonl_buf: String,
    imu_jsonl_buf: String,
    summary: PilotSummary,
}

impl AutonomousPilot {
    pub fn new(cal: PilotCalibration) -> Self {
        let total = GRID_SIZE * GRID_SIZE;
        let coarse_total = (GRID_SIZE / COARSE_FACTOR) * (GRID_SIZE / COARSE_FACTOR);
        let init_pose = PilotPose2D {
            x: 0.0,
            y: 0.0,
            z: 0.08,
            yaw: 0.0,
        };
        Self {
            cal,
            dt: 0.1,
            has_prev_sensor: false,
            map_seeded: false,
            heartbeat_counter: 0,
            mission_complete: false,
            state: PlannerState::Takeoff,
            pose: init_pose,
            est_room_height_m: 2.6,
            target_cruise_z: 1.30,
            room_height_locked: false,
            grid_w: GRID_SIZE,
            grid_h: GRID_SIZE,
            origin_x: -0.5 * (GRID_SIZE as f64) * RES,
            origin_y: -0.5 * (GRID_SIZE as f64) * RES,
            log_odds: vec![0.0f32; total],
            visual_seen: vec![0u8; total],
            glass_suspect: vec![0u8; total],
            coarse_max: vec![0.0f32; coarse_total],
            esdf_m: vec![10.0f32; total],
            initial_sweep_accum_rad: 0.0,
            last_yaw_for_sweep: 0.0,
            current_target: None,
            current_path: Vec::new(),
            replan_cooldown: 0,
            target_dwell_ticks: 0,
            stuck_ticks: 0,
            last_rgb_pose: init_pose,
            has_captured_rgb: false,
            visited_hubs: Vec::new(),
            record_out_dir: String::new(),
            recorded_rgb_count: 0,
            ir_jsonl_buf: String::new(),
            imu_jsonl_buf: String::new(),
            summary: PilotSummary {
                mission_complete: false,
                ticks_processed: 0,
                rgb_frames_received: 0,
                final_visual_coverage_ratio: 0.0,
                total_occupied_cells: 0,
                seen_occupied_cells: 0,
                topological_hubs: 0,
                estimated_ceiling_height_m: 0.0,
                final_est_pose: init_pose,
                trace: Vec::new(),
            },
        }
    }

    pub fn enable_bundle_recording(&mut self, out_dir: &str) {
        self.record_out_dir = out_dir.to_string();
        let sensor_dir = Path::new(out_dir).join("sensor_stream");
        let _ = fs::create_dir_all(sensor_dir.join("frames").join(&self.cal.camera.id));
        let _ = fs::write(
            sensor_dir.join("calibration.json"),
            &self.cal.raw_calibration_json,
        );
    }

    pub fn is_mission_complete(&self) -> bool {
        self.mission_complete
    }

    pub fn summary(&self) -> &PilotSummary {
        &self.summary
    }

    fn cell_idx(&self, gx: usize, gy: usize) -> usize {
        gy * self.grid_w + gx
    }

    fn world_to_grid(&self, x: f64, y: f64) -> Option<(usize, usize)> {
        let gx = ((x - self.origin_x) / RES).floor() as isize;
        let gy = ((y - self.origin_y) / RES).floor() as isize;
        if gx >= 0 && gx < self.grid_w as isize && gy >= 0 && gy < self.grid_h as isize {
            Some((gx as usize, gy as usize))
        } else {
            None
        }
    }

    fn grid_to_world(&self, gx: usize, gy: usize) -> (f64, f64) {
        (
            self.origin_x + (gx as f64 + 0.5) * RES,
            self.origin_y + (gy as f64 + 0.5) * RES,
        )
    }

    fn update_altitude_from_tof(&mut self, sensor: &SensorPacket) {
        for s in &sensor.ir_scans {
            if s.sensor_id == "tof_vertical" && s.ranges_m.len() >= 2 {
                let ok_down = s.status[0] == 0;
                let ok_up = s.status[1] == 0;
                if ok_down && ok_up {
                    let span = s.ranges_m[0] + s.ranges_m[1] + 0.12;
                    if !self.room_height_locked {
                        self.est_room_height_m = span;
                        self.room_height_locked = true;
                    } else if span > self.est_room_height_m - 0.12 {
                        self.est_room_height_m = 0.85 * self.est_room_height_m + 0.15 * span;
                    }
                    self.target_cruise_z = (0.50 * self.est_room_height_m).clamp(1.0, 1.55);
                    if span < self.est_room_height_m - 0.15 {
                        self.pose.z = self.est_room_height_m - s.ranges_m[1] - 0.08;
                    } else {
                        self.pose.z = s.ranges_m[0] + 0.04;
                    }
                } else if ok_down {
                    self.pose.z = s.ranges_m[0] + 0.04;
                } else if ok_up && self.room_height_locked {
                    self.pose.z = self.est_room_height_m - s.ranges_m[1] - 0.08;
                }
                self.summary.estimated_ceiling_height_m = self.est_room_height_m;
                break;
            }
        }
    }

    fn rebuild_coarse_pyramid(&mut self) {
        let cw = self.grid_w / COARSE_FACTOR;
        let ch = self.grid_h / COARSE_FACTOR;
        for cy in 0..ch {
            for cx in 0..cw {
                let mut m = -4.0f32;
                for dy in 0..COARSE_FACTOR {
                    let gy = cy * COARSE_FACTOR + dy;
                    for dx in 0..COARSE_FACTOR {
                        let gx = cx * COARSE_FACTOR + dx;
                        let v = self.log_odds[self.cell_idx(gx, gy)];
                        if v > m {
                            m = v;
                        }
                    }
                }
                self.coarse_max[cy * cw + cx] = m.max(0.0);
            }
        }
    }

    fn run_correlative_scan_match(&mut self, sensor: &SensorPacket) {
        let c = self.pose.yaw.cos();
        let s = self.pose.yaw.sin();
        let vx_w = c * sensor.est_vel_body_mps[0] - s * sensor.est_vel_body_mps[1];
        let vy_w = s * sensor.est_vel_body_mps[0] + c * sensor.est_vel_body_mps[1];
        let pred_x = self.pose.x + vx_w * self.dt;
        let pred_y = self.pose.y + vy_w * self.dt;
        let pred_yaw = wrap_angle(self.pose.yaw + sensor.gyro_body_rps[2] * self.dt);

        if !self.map_seeded {
            self.pose.x = pred_x;
            self.pose.y = pred_y;
            self.pose.yaw = pred_yaw;
            return;
        }

        let lidar: Option<&IrScanPacket> = sensor.ir_scans.iter().find(|sc| sc.sensor_id == "lidar_360");
        let lidar = match lidar {
            Some(l) if !l.ranges_m.is_empty() => l,
            _ => {
                self.pose.x = pred_x;
                self.pose.y = pred_y;
                self.pose.yaw = pred_yaw;
                return;
            }
        };

        let n = lidar.ranges_m.len();
        let mut pts = Vec::with_capacity(n / 3 + 1);
        for i in (0..n).step_by(3) {
            if lidar.status[i] != 0 {
                continue;
            }
            let r = lidar.ranges_m[i];
            let ang = (2.0 * PI * (i as f64)) / (n as f64);
            pts.push([r * ang.cos(), r * ang.sin()]);
        }
        if pts.len() < 12 {
            self.pose.x = pred_x;
            self.pose.y = pred_y;
            self.pose.yaw = pred_yaw;
            return;
        }

        self.rebuild_coarse_pyramid();
        let cw = self.grid_w / COARSE_FACTOR;
        let ch = self.grid_h / COARSE_FACTOR;

        let eval_fine = |tx: f64, ty: f64, tyaw: f64, log_odds: &[f32]| -> f64 {
            let ct = tyaw.cos();
            let st = tyaw.sin();
            let mut score = 0.0;
            for p in &pts {
                let wx = tx + ct * p[0] - st * p[1];
                let wy = ty + st * p[0] + ct * p[1];
                let gx = ((wx - self.origin_x) / RES).floor() as isize;
                let gy = ((wy - self.origin_y) / RES).floor() as isize;
                if gx >= 0 && gx < self.grid_w as isize && gy >= 0 && gy < self.grid_h as isize {
                    let lo = log_odds[(gy as usize) * self.grid_w + (gx as usize)];
                    if lo > 0.0 {
                        score += lo as f64;
                    }
                }
            }
            let dx = tx - pred_x;
            let dy = ty - pred_y;
            let dth = wrap_angle(tyaw - pred_yaw);
            score - 18.0 * (dx * dx + dy * dy) - 12.0 * (dth * dth)
        };

        let mut best_x = pred_x;
        let mut best_y = pred_y;
        let mut best_yaw = pred_yaw;
        let mut best_score = eval_fine(pred_x, pred_y, pred_yaw, &self.log_odds);

        let coarse_step = RES * (COARSE_FACTOR as f64);
        for ay in -5..=5 {
            let tyaw = wrap_angle(pred_yaw + (ay as f64) * (PI / 180.0));
            let ct = tyaw.cos();
            let st = tyaw.sin();
            let rot: Vec<[f64; 2]> = pts
                .iter()
                .map(|p| [ct * p[0] - st * p[1], st * p[0] + ct * p[1]])
                .collect();

            for cy_off in -1..=1 {
                for cx_off in -1..=1 {
                    let bx = pred_x + (cx_off as f64) * coarse_step;
                    let by = pred_y + (cy_off as f64) * coarse_step;
                    let mut upper = 0.0;
                    for rp in &rot {
                        let cgx = ((bx + rp[0] - self.origin_x) / coarse_step).floor() as isize;
                        let cgy = ((by + rp[1] - self.origin_y) / coarse_step).floor() as isize;
                        if cgx >= 0 && cgx < cw as isize && cgy >= 0 && cgy < ch as isize {
                            upper += self.coarse_max[(cgy as usize) * cw + (cgx as usize)] as f64;
                        }
                    }
                    if upper <= best_score {
                        continue;
                    }
                    for fy in -1..=2 {
                        for fx in -1..=2 {
                            let tx = bx + (fx as f64) * RES;
                            let ty = by + (fy as f64) * RES;
                            let sc = eval_fine(tx, ty, tyaw, &self.log_odds);
                            if sc > best_score {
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

        let (cx0, cy0, cyaw0) = (best_x, best_y, best_yaw);
        for dth in -2..=2 {
            let tyaw = wrap_angle(cyaw0 + (dth as f64) * (0.25 * PI / 180.0));
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let tx = cx0 + (dx as f64) * 0.015;
                    let ty = cy0 + (dy as f64) * 0.015;
                    let sc = eval_fine(tx, ty, tyaw, &self.log_odds);
                    if sc > best_score {
                        best_score = sc;
                        best_x = tx;
                        best_y = ty;
                        best_yaw = tyaw;
                    }
                }
            }
        }

        self.pose.x = best_x;
        self.pose.y = best_y;
        self.pose.yaw = best_yaw;
    }

    fn update_occupancy_grid(&mut self, sensor: &SensorPacket) {
        let lidar = match sensor.ir_scans.iter().find(|sc| sc.sensor_id == "lidar_360") {
            Some(l) => l,
            None => return,
        };
        let (x0, y0) = match self.world_to_grid(self.pose.x, self.pose.y) {
            Some(p) => (p.0 as isize, p.1 as isize),
            None => return,
        };

        let n = lidar.ranges_m.len();
        for i in 0..n {
            if lidar.status[i] != 0 {
                continue;
            }
            let r = lidar.ranges_m[i];
            let ang = self.pose.yaw + (2.0 * PI * (i as f64)) / (n as f64);
            let hx = self.pose.x + r * ang.cos();
            let hy = self.pose.y + r * ang.sin();
            let (x1, y1) = match self.world_to_grid(hx, hy) {
                Some(p) => (p.0 as isize, p.1 as isize),
                None => continue,
            };

            let dx = (x1 - x0).abs();
            let dy = (y1 - y0).abs();
            let sx = if x0 < x1 { 1 } else { -1 };
            let sy = if y0 < y1 { 1 } else { -1 };
            let mut err = dx - dy;
            let mut cx = x0;
            let mut cy = y0;

            while !(cx == x1 && cy == y1) {
                let idx = self.cell_idx(cx as usize, cy as usize);
                self.log_odds[idx] = (self.log_odds[idx] - 0.45).max(-4.0);
                let e2 = 2 * err;
                if e2 > -dy {
                    err -= dy;
                    cx += sx;
                }
                if e2 < dx {
                    err += dx;
                    cy += sy;
                }
            }
            let hit_idx = self.cell_idx(x1 as usize, y1 as usize);
            self.log_odds[hit_idx] = (self.log_odds[hit_idx] + 1.35).min(6.0);
        }
        self.map_seeded = true;
    }

    fn compute_esdf(&mut self) {
        const INF: f32 = 1e9;
        let mut tmp = vec![INF; self.grid_w * self.grid_h];
        let mut f_row = vec![0.0f32; self.grid_w];
        let mut d_row = vec![0.0f32; self.grid_w];

        for y in 0..self.grid_h {
            for x in 0..self.grid_w {
                let idx = self.cell_idx(x, y);
                f_row[x] = if self.log_odds[idx] > 0.65 || self.glass_suspect[idx] > 0 {
                    0.0
                } else {
                    INF
                };
            }
            dt_1d(&f_row, &mut d_row);
            for x in 0..self.grid_w {
                tmp[self.cell_idx(x, y)] = d_row[x];
            }
        }

        let mut f_col = vec![0.0f32; self.grid_h];
        let mut d_col = vec![0.0f32; self.grid_h];
        for x in 0..self.grid_w {
            for y in 0..self.grid_h {
                f_col[y] = tmp[self.cell_idx(x, y)];
            }
            dt_1d(&f_col, &mut d_col);
            for y in 0..self.grid_h {
                let idx = self.cell_idx(x, y);
                self.esdf_m[idx] = d_col[y].max(0.0).sqrt() * (RES as f32);
            }
        }
    }

    fn mark_visual_coverage_from_frame(&mut self) {
        let half_fov = self.cal.camera.hfov_rad * 0.47;
        let num_rays = 111usize;
        let step = 0.03;

        for i in 0..num_rays {
            let frac = ((i as f64) / ((num_rays - 1) as f64)) * 2.0 - 1.0;
            let ang = self.pose.yaw + frac * half_fov;
            let ca = ang.cos();
            let sa = ang.sin();
            let mut dist = 0.20;
            while dist <= 4.2 {
                let wx = self.pose.x + ca * dist;
                let wy = self.pose.y + sa * dist;
                let (gx, gy) = match self.world_to_grid(wx, wy) {
                    Some(p) => p,
                    None => break,
                };
                let idx = self.cell_idx(gx, gy);
                if self.log_odds[idx] > 0.65 {
                    if (0.80..=3.85).contains(&dist) {
                        for dy in -2isize..=2 {
                            for dx in -2isize..=2 {
                                let nx = gx as isize + dx;
                                let ny = gy as isize + dy;
                                if nx >= 0
                                    && nx < self.grid_w as isize
                                    && ny >= 0
                                    && ny < self.grid_h as isize
                                {
                                    let nidx = self.cell_idx(nx as usize, ny as usize);
                                    if self.log_odds[nidx] > 0.65 {
                                        self.visual_seen[nidx] = 1;
                                    }
                                }
                            }
                        }
                    }
                    break;
                }
                dist += step;
            }
        }
    }

    fn extract_frontier_viewpoints(&self) -> Vec<Viewpoint> {
        let safe_r = (self.cal.drone_radius_m + 0.28) as f32;
        let mut is_frontier = vec![0u8; self.grid_w * self.grid_h];
        let dirs = [(1isize, 0isize), (-1, 0), (0, 1), (0, -1)];

        for y in 2..(self.grid_h - 2) {
            for x in 2..(self.grid_w - 2) {
                let idx = self.cell_idx(x, y);
                if self.log_odds[idx] >= -0.4 || self.esdf_m[idx] < safe_r {
                    continue;
                }
                for &(dx, dy) in &dirs {
                    let nidx = self.cell_idx((x as isize + dx) as usize, (y as isize + dy) as usize);
                    if self.log_odds[nidx].abs() < 0.25 {
                        is_frontier[idx] = 1;
                        break;
                    }
                }
            }
        }

        let mut visited = vec![0u8; self.grid_w * self.grid_h];
        let mut out = Vec::new();
        for y in 2..(self.grid_h - 2) {
            for x in 2..(self.grid_w - 2) {
                let sidx = self.cell_idx(x, y);
                if is_frontier[sidx] == 0 || visited[sidx] != 0 {
                    continue;
                }
                let mut q = VecDeque::new();
                q.push_back((x, y));
                visited[sidx] = 1;
                let mut cluster = Vec::new();
                while let Some((cx, cy)) = q.pop_front() {
                    cluster.push((cx, cy));
                    for dy in -1isize..=1 {
                        for dx in -1isize..=1 {
                            if dx == 0 && dy == 0 {
                                continue;
                            }
                            let nx = (cx as isize + dx) as usize;
                            let ny = (cy as isize + dy) as usize;
                            if nx < 2 || nx >= self.grid_w - 2 || ny < 2 || ny >= self.grid_h - 2 {
                                continue;
                            }
                            let nidx = self.cell_idx(nx, ny);
                            if is_frontier[nidx] != 0 && visited[nidx] == 0 {
                                visited[nidx] = 1;
                                q.push_back((nx, ny));
                            }
                        }
                    }
                }
                if cluster.len() < 7 {
                    continue;
                }
                let (mut sx, mut sy) = (0.0, 0.0);
                for &(cx, cy) in &cluster {
                    let (wx, wy) = self.grid_to_world(cx, cy);
                    sx += wx;
                    sy += wy;
                }
                sx /= cluster.len() as f64;
                sy /= cluster.len() as f64;
                out.push(Viewpoint {
                    x: sx,
                    y: sy,
                    yaw: (sy - self.pose.y).atan2(sx - self.pose.x),
                    is_frontier: true,
                    score: cluster.len(),
                });
            }
        }
        out
    }

    fn extract_visual_inspection_viewpoints(&self) -> Vec<Viewpoint> {
        let standoff_min_esdf = (self.cal.drone_radius_m + 0.35) as f32;
        let mut visited = vec![0u8; self.grid_w * self.grid_h];
        let mut out = Vec::new();

        for y in 2..(self.grid_h - 2) {
            for x in 2..(self.grid_w - 2) {
                let sidx = self.cell_idx(x, y);
                if self.log_odds[sidx] <= 0.65 || self.visual_seen[sidx] != 0 || visited[sidx] != 0 {
                    continue;
                }
                let mut q = VecDeque::new();
                q.push_back((x, y));
                visited[sidx] = 1;
                let mut cluster = Vec::new();
                while let Some((cx, cy)) = q.pop_front() {
                    if cluster.len() >= 24 {
                        break;
                    }
                    cluster.push((cx, cy));
                    for dy in -1isize..=1 {
                        for dx in -1isize..=1 {
                            if dx == 0 && dy == 0 {
                                continue;
                            }
                            let nx = (cx as isize + dx) as usize;
                            let ny = (cy as isize + dy) as usize;
                            if nx < 2 || nx >= self.grid_w - 2 || ny < 2 || ny >= self.grid_h - 2 {
                                continue;
                            }
                            let nidx = self.cell_idx(nx, ny);
                            if self.log_odds[nidx] > 0.65
                                && self.visual_seen[nidx] == 0
                                && visited[nidx] == 0
                            {
                                visited[nidx] = 1;
                                q.push_back((nx, ny));
                            }
                        }
                    }
                }
                if cluster.len() < 2 {
                    continue;
                }
                let (mut wx, mut wy) = (0.0, 0.0);
                for &(cx, cy) in &cluster {
                    let (tx, ty) = self.grid_to_world(cx, cy);
                    wx += tx;
                    wy += ty;
                }
                wx /= cluster.len() as f64;
                wy /= cluster.len() as f64;

                let (cgx, cgy) = match self.world_to_grid(wx, wy) {
                    Some(p) => p,
                    None => continue,
                };
                let (mut best_nx, mut best_ny) = (0.0, 0.0);
                let mut best_free_esdf = -1.0f32;
                for dy in -8isize..=8 {
                    for dx in -8isize..=8 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        let nx = cgx as isize + dx;
                        let ny = cgy as isize + dy;
                        if nx < 0
                            || nx >= self.grid_w as isize
                            || ny < 0
                            || ny >= self.grid_h as isize
                        {
                            continue;
                        }
                        let nidx = self.cell_idx(nx as usize, ny as usize);
                        if self.log_odds[nidx] < -0.4 && self.esdf_m[nidx] > best_free_esdf {
                            best_free_esdf = self.esdf_m[nidx];
                            best_nx = dx as f64;
                            best_ny = dy as f64;
                        }
                    }
                }
                if best_nx.hypot(best_ny) < 1e-6 {
                    continue;
                }
                let base_ang = best_ny.atan2(best_nx);
                let dists = [2.1, 1.7, 2.5, 1.4, 2.9];
                let ang_offs = [0.0, 0.35, -0.35, 0.70, -0.70];
                let mut found = None;
                'search: for &d in &dists {
                    for &ao in &ang_offs {
                        let ang = base_ang + ao;
                        let cand_x = wx + ang.cos() * d;
                        let cand_y = wy + ang.sin() * d;
                        let (vgx, vgy) = match self.world_to_grid(cand_x, cand_y) {
                            Some(p) => p,
                            None => continue,
                        };
                        let vidx = self.cell_idx(vgx, vgy);
                        if self.log_odds[vidx] < -0.4 && self.esdf_m[vidx] >= standoff_min_esdf {
                            let mut blocked = false;
                            let steps = (d / 0.05) as usize;
                            for s in 1..steps.saturating_sub(3) {
                                let frac = (s as f64) / (steps as f64);
                                if let Some((sgx, sgy)) = self.world_to_grid(
                                    cand_x + (wx - cand_x) * frac,
                                    cand_y + (wy - cand_y) * frac,
                                ) {
                                    if self.log_odds[self.cell_idx(sgx, sgy)] > 0.65 {
                                        blocked = true;
                                        break;
                                    }
                                }
                            }
                            if !blocked {
                                found = Some((cand_x, cand_y));
                                break 'search;
                            }
                        }
                    }
                }
                if let Some((vx, vy)) = found {
                    out.push(Viewpoint {
                        x: vx,
                        y: vy,
                        yaw: (wy - vy).atan2(wx - vx),
                        is_frontier: false,
                        score: cluster.len(),
                    });
                }
            }
        }
        out
    }

    fn sequence_viewpoints_atsp(&self, vps: &[Viewpoint]) -> Vec<Viewpoint> {
        if vps.len() <= 1 {
            return vps.to_vec();
        }
        let mut pool = vps.to_vec();
        if pool.len() > 10 {
            pool.sort_by(|a, b| {
                b.is_frontier
                    .cmp(&a.is_frontier)
                    .then_with(|| b.score.cmp(&a.score))
            });
            pool.truncate(10);
        }
        let n = pool.len();
        let move_cost = |x0: f64, y0: f64, yaw0: f64, dst: &Viewpoint| -> f64 {
            let dist = (dst.x - x0).hypot(dst.y - y0);
            let dyaw = wrap_angle(dst.yaw - yaw0).abs();
            dist / 0.65 + dyaw / 0.90
        };

        let full_mask = (1usize << n) - 1;
        let inf = 1e18;
        let mut dp = vec![vec![inf; n]; 1usize << n];
        let mut parent = vec![vec![None; n]; 1usize << n];
        for i in 0..n {
            dp[1usize << i][i] = move_cost(self.pose.x, self.pose.y, self.pose.yaw, &pool[i]);
        }
        for mask in 1..=full_mask {
            for last in 0..n {
                if (mask & (1usize << last)) == 0 {
                    continue;
                }
                let cur = dp[mask][last];
                if cur >= inf * 0.5 {
                    continue;
                }
                let u = &pool[last];
                for nxt in 0..n {
                    if (mask & (1usize << nxt)) != 0 {
                        continue;
                    }
                    let nmask = mask | (1usize << nxt);
                    let cand = cur + move_cost(u.x, u.y, u.yaw, &pool[nxt]);
                    if cand < dp[nmask][nxt] {
                        dp[nmask][nxt] = cand;
                        parent[nmask][nxt] = Some(last);
                    }
                }
            }
        }
        let mut best_last = 0;
        let mut best_total = inf;
        for i in 0..n {
            if dp[full_mask][i] < best_total {
                best_total = dp[full_mask][i];
                best_last = i;
            }
        }
        let mut order = Vec::new();
        let mut mask = full_mask;
        let mut cur = Some(best_last);
        while let Some(c) = cur {
            order.push(c);
            let prev = parent[mask][c];
            mask ^= 1usize << c;
            cur = prev;
        }
        order.reverse();
        order.into_iter().map(|i| pool[i]).collect()
    }

    fn plan_esdf_astar(&self, gx_m: f64, gy_m: f64) -> Vec<[f64; 2]> {
        let (sx, sy) = match self.world_to_grid(self.pose.x, self.pose.y) {
            Some(p) => p,
            None => return Vec::new(),
        };
        let (ex, ey) = match self.world_to_grid(gx_m, gy_m) {
            Some(p) => p,
            None => return Vec::new(),
        };
        let min_clear = (self.cal.drone_radius_m + 0.16) as f32;
        let total = self.grid_w * self.grid_h;
        let mut g_score = vec![1e9f32; total];
        let mut came_from = vec![None; total];
        let mut open = BinaryHeap::new();

        let start_idx = self.cell_idx(sx, sy);
        let goal_idx = self.cell_idx(ex, ey);
        g_score[start_idx] = 0.0;
        open.push(AStarNode {
            f: ((ex as f32 - sx as f32).hypot(ey as f32 - sy as f32)),
            idx: start_idx,
        });

        let dirs = [
            (1isize, 0isize, 1.0f32),
            (-1, 0, 1.0),
            (0, 1, 1.0),
            (0, -1, 1.0),
            (1, 1, 1.4142),
            (1, -1, 1.4142),
            (-1, 1, 1.4142),
            (-1, -1, 1.4142),
        ];

        let mut found = false;
        while let Some(cur) = open.pop() {
            if cur.idx == goal_idx {
                found = true;
                break;
            }
            let cx = cur.idx % self.grid_w;
            let cy = cur.idx / self.grid_w;
            for &(dx, dy, step_cost) in &dirs {
                let nx = cx as isize + dx;
                let ny = cy as isize + dy;
                if nx < 1 || nx >= (self.grid_w - 1) as isize || ny < 1 || ny >= (self.grid_h - 1) as isize {
                    continue;
                }
                let nidx = self.cell_idx(nx as usize, ny as usize);
                if self.log_odds[nidx] > -0.25 {
                    continue;
                }
                let esdf = self.esdf_m[nidx];
                if esdf < min_clear && nidx != goal_idx && nidx != start_idx {
                    continue;
                }
                let margin = (esdf - self.cal.drone_radius_m as f32).max(0.05);
                let ng = g_score[cur.idx] + step_cost + 0.65 / margin;
                if ng < g_score[nidx] {
                    g_score[nidx] = ng;
                    came_from[nidx] = Some(cur.idx);
                    let h = ((ex as f32 - nx as f32).hypot(ey as f32 - ny as f32));
                    open.push(AStarNode { f: ng + h, idx: nidx });
                }
            }
        }
        if !found {
            return Vec::new();
        }
        let mut path = Vec::new();
        let mut cur = Some(goal_idx);
        while let Some(c) = cur {
            let (wx, wy) = self.grid_to_world(c % self.grid_w, c / self.grid_w);
            path.push([wx, wy]);
            cur = came_from[c];
        }
        path.reverse();
        path
    }

    fn record_topological_hub(&mut self) {
        for h in &self.visited_hubs {
            if (self.pose.x - h[0]).hypot(self.pose.y - h[1]) < 1.2 {
                return;
            }
        }
        self.visited_hubs.push([self.pose.x, self.pose.y]);
        self.summary.topological_hubs = self.visited_hubs.len() as i32;
    }

    fn record_incoming_data(
        &mut self,
        sensor: &SensorPacket,
        video: Option<&VideoFramePacket>,
    ) {
        if self.record_out_dir.is_empty() {
            return;
        }
        for s in &sensor.ir_scans {
            let rs: Vec<String> = s.ranges_m.iter().map(|v| format!("{:.6}", v)).collect();
            let st: Vec<String> = s.status.iter().map(|v| v.to_string()).collect();
            self.ir_jsonl_buf.push_str(&format!(
                "{{\"seq\": {}, \"timestamp_s\": {:.6}, \"sensor_id\": \"{}\", \"ranges_m\": [{}], \"status\": [{}]}}\n",
                sensor.seq, sensor.timestamp_s, s.sensor_id, rs.join(", "), st.join(", ")
            ));
        }
        self.imu_jsonl_buf.push_str(&format!(
            "{{\"seq\": {}, \"timestamp_s\": {:.6}, \"accel_body_mps2\": [{:.6}, {:.6}, {:.6}], \"gyro_body_rps\": [{:.6}, {:.6}, {:.6}], \"attitude_rpy_rad\": [{:.6}, {:.6}, {:.6}], \"drifting_odom_world_m\": [{:.6}, {:.6}, {:.6}]}}\n",
            sensor.seq, sensor.timestamp_s,
            sensor.accel_body_mps2[0], sensor.accel_body_mps2[1], sensor.accel_body_mps2[2],
            sensor.gyro_body_rps[0], sensor.gyro_body_rps[1], sensor.gyro_body_rps[2],
            sensor.attitude_rpy_rad[0], sensor.attitude_rpy_rad[1], sensor.attitude_rpy_rad[2],
            self.pose.x, self.pose.y, self.pose.z
        ));
        if let Some(vp) = video {
            if !vp.rgb.is_empty() {
                let p = Path::new(&self.record_out_dir)
                    .join("sensor_stream")
                    .join("frames")
                    .join(&vp.camera_id)
                    .join(format!("{:06}.png", self.recorded_rgb_count));
                let _ = write_png_rgb(&p, vp.width, vp.height, &vp.rgb);
                self.recorded_rgb_count += 1;
            }
        }
    }

    pub fn on_telemetry(
        &mut self,
        sensor: &SensorPacket,
        video: Option<&VideoFramePacket>,
    ) -> ControlSetpoint {
        self.summary.ticks_processed += 1;

        self.update_altitude_from_tof(sensor);
        if self.has_prev_sensor {
            self.run_correlative_scan_match(sensor);
        }
        if !matches!(self.state, PlannerState::Landing | PlannerState::Done) {
            self.update_occupancy_grid(sensor);
            self.compute_esdf();
        }
        if let Some(vp) = video {
            if !vp.rgb.is_empty() {
                self.summary.rgb_frames_received += 1;
                self.mark_visual_coverage_from_frame();
                self.last_rgb_pose = self.pose;
                self.has_captured_rgb = true;
            }
        }
        self.record_incoming_data(sensor, video);
        self.has_prev_sensor = true;

        let mut occ_total = 0i32;
        let mut occ_seen = 0i32;
        for i in 0..self.log_odds.len() {
            if self.log_odds[i] > 0.65 {
                occ_total += 1;
                if self.visual_seen[i] != 0 {
                    occ_seen += 1;
                }
            }
        }
        let vis_cov = if occ_total > 0 {
            (occ_seen as f64) / (occ_total as f64)
        } else {
            0.0
        };
        self.summary.total_occupied_cells = occ_total;
        self.summary.seen_occupied_cells = occ_seen;
        self.summary.final_visual_coverage_ratio = vis_cov;
        self.summary.final_est_pose = self.pose;

        self.heartbeat_counter += 1;
        let mut cmd = ControlSetpoint {
            heartbeat_seq: self.heartbeat_counter,
            ack_sensor_seq: sensor.seq,
            mode_cmd: ModeCmd::Hold,
            vx_body_mps: 0.0,
            vy_body_mps: 0.0,
            vz_world_mps: 0.0,
            yaw_rate_rps: 0.0,
            capture_rgb: false,
        };

        let mut active_frontiers = 0usize;
        let mut active_vps = 0usize;

        match self.state {
            PlannerState::Takeoff => {
                cmd.mode_cmd = ModeCmd::Takeoff;
                cmd.vz_world_mps = ((self.target_cruise_z - self.pose.z) * 1.4).clamp(0.25, 0.60);
                cmd.capture_rgb = self.pose.z > 0.8 && !self.has_captured_rgb;
                if self.pose.z >= self.target_cruise_z - 0.08
                    && sensor.flight_state == FlightState::Airborne
                {
                    self.state = PlannerState::InitialSweep;
                    self.initial_sweep_accum_rad = 0.0;
                    self.last_yaw_for_sweep = self.pose.yaw;
                    self.record_topological_hub();
                }
            }
            PlannerState::InitialSweep => {
                cmd.mode_cmd = ModeCmd::Velocity;
                cmd.vz_world_mps = ((self.target_cruise_z - self.pose.z) * 1.5).clamp(-0.35, 0.35);

                if let Some((gx, gy)) = self.world_to_grid(self.pose.x, self.pose.y) {
                    if self.esdf_m[self.cell_idx(gx, gy)] < 1.35 {
                        let mut best_e = self.esdf_m[self.cell_idx(gx, gy)];
                        let (mut move_wx, mut move_wy) = (0.0, 0.0);
                        for dy in -6isize..=6 {
                            for dx in -6isize..=6 {
                                let nx = gx as isize + dx;
                                let ny = gy as isize + dy;
                                if nx < 0
                                    || nx >= self.grid_w as isize
                                    || ny < 0
                                    || ny >= self.grid_h as isize
                                {
                                    continue;
                                }
                                let e = self.esdf_m[self.cell_idx(nx as usize, ny as usize)];
                                if e > best_e {
                                    best_e = e;
                                    move_wx = dx as f64;
                                    move_wy = dy as f64;
                                }
                            }
                        }
                        let mlen = move_wx.hypot(move_wy);
                        if mlen > 1e-6 {
                            let vx_w = 0.35 * (move_wx / mlen);
                            let vy_w = 0.35 * (move_wy / mlen);
                            let c = self.pose.yaw.cos();
                            let s = self.pose.yaw.sin();
                            cmd.vx_body_mps = c * vx_w + s * vy_w;
                            cmd.vy_body_mps = -s * vx_w + c * vy_w;
                        }
                    }
                }
                cmd.yaw_rate_rps = 0.85;
                self.initial_sweep_accum_rad += wrap_angle(self.pose.yaw - self.last_yaw_for_sweep).abs();
                self.last_yaw_for_sweep = self.pose.yaw;
                let yaw_since = wrap_angle(self.pose.yaw - self.last_rgb_pose.yaw).abs();
                let dist_since = (self.pose.x - self.last_rgb_pose.x).hypot(self.pose.y - self.last_rgb_pose.y);
                cmd.capture_rgb = !self.has_captured_rgb || yaw_since >= 20.0 * PI / 180.0 || dist_since >= 0.30;

                if self.initial_sweep_accum_rad >= 2.0 * PI * 0.92 {
                    self.state = PlannerState::ExploreAndInspect;
                    self.replan_cooldown = 0;
                }
            }
            PlannerState::ExploreAndInspect => {
                cmd.mode_cmd = ModeCmd::Velocity;
                cmd.vz_world_mps = ((self.target_cruise_z - self.pose.z) * 1.5).clamp(-0.35, 0.35);
                self.record_topological_hub();

                let frontiers = self.extract_frontier_viewpoints();
                let inspect_vps = self.extract_visual_inspection_viewpoints();
                active_frontiers = frontiers.len();
                active_vps = inspect_vps.len();

                let mut combined = frontiers.clone();
                if vis_cov < 0.97 {
                    combined.extend_from_slice(&inspect_vps);
                }

                if frontiers.is_empty() && (vis_cov >= 0.96 || inspect_vps.is_empty()) {
                    self.state = PlannerState::ReturnToHome;
                    self.current_target = None;
                    self.current_path = self.plan_esdf_astar(0.0, 0.0);
                } else {
                    if self.current_target.is_none() || self.replan_cooldown <= 0 {
                        let tour = self.sequence_viewpoints_atsp(&combined);
                        self.current_target = None;
                        self.current_path.clear();
                        for vp in tour {
                            let path = self.plan_esdf_astar(vp.x, vp.y);
                            if !path.is_empty() {
                                self.current_target = Some(vp);
                                self.current_path = path;
                                self.replan_cooldown = 8;
                                self.target_dwell_ticks = 0;
                                break;
                            }
                        }
                        if self.current_target.is_none() {
                            self.state = PlannerState::ReturnToHome;
                            self.current_path = self.plan_esdf_astar(0.0, 0.0);
                        }
                    } else {
                        self.replan_cooldown -= 1;
                    }

                    if let Some(target) = self.current_target {
                        let dist_goal = (target.x - self.pose.x).hypot(target.y - self.pose.y);
                        let yaw_err = wrap_angle(target.yaw - self.pose.yaw);
                        if dist_goal < 0.22 {
                            cmd.yaw_rate_rps = (yaw_err * 2.2).clamp(-0.95, 0.95);
                            if yaw_err.abs() < 14.0 * PI / 180.0 {
                                cmd.capture_rgb = true;
                                self.target_dwell_ticks += 1;
                                if self.target_dwell_ticks >= 2 {
                                    self.current_target = None;
                                    self.replan_cooldown = 0;
                                }
                            }
                        } else {
                            let mut look = [target.x, target.y];
                            for &pt in &self.current_path {
                                if (pt[0] - self.pose.x).hypot(pt[1] - self.pose.y) >= 0.40 {
                                    look = pt;
                                    break;
                                }
                            }
                            let dx = look[0] - self.pose.x;
                            let dy = look[1] - self.pose.y;
                            let d = dx.hypot(dy).max(1e-6);
                            let speed = (dist_goal * 0.85).max(0.25).min(self.cal.nominal_speed_mps);
                            let vx_w = (dx / d) * speed;
                            let vy_w = (dy / d) * speed;
                            let c = self.pose.yaw.cos();
                            let s = self.pose.yaw.sin();
                            cmd.vx_body_mps = c * vx_w + s * vy_w;
                            cmd.vy_body_mps = -s * vx_w + c * vy_w;
                            cmd.yaw_rate_rps = (yaw_err * 1.8).clamp(-0.90, 0.90);

                            let dist_since = (self.pose.x - self.last_rgb_pose.x).hypot(self.pose.y - self.last_rgb_pose.y);
                            let yaw_since = wrap_angle(self.pose.yaw - self.last_rgb_pose.yaw).abs();
                            cmd.capture_rgb = dist_since >= 0.32 || yaw_since >= 20.0 * PI / 180.0;
                        }

                        if sensor.safety_shield_triggered {
                            self.stuck_ticks += 1;
                            if self.stuck_ticks > 10 {
                                self.current_target = None;
                                self.replan_cooldown = 0;
                                self.stuck_ticks = 0;
                            }
                        } else {
                            self.stuck_ticks = 0;
                        }
                    }
                }
            }
            PlannerState::ReturnToHome => {
                cmd.mode_cmd = ModeCmd::Velocity;
                cmd.vz_world_mps = ((self.target_cruise_z - self.pose.z) * 1.5).clamp(-0.35, 0.35);
                let dist_home = self.pose.x.hypot(self.pose.y);
                if dist_home < 0.22 {
                    self.state = PlannerState::Landing;
                    cmd.mode_cmd = ModeCmd::Land;
                    cmd.vz_world_mps = -0.35;
                } else {
                    if self.current_path.is_empty() || self.replan_cooldown <= 0 {
                        self.current_path = self.plan_esdf_astar(0.0, 0.0);
                        self.replan_cooldown = 10;
                    } else {
                        self.replan_cooldown -= 1;
                    }
                    let mut look = [0.0, 0.0];
                    for &pt in &self.current_path {
                        if (pt[0] - self.pose.x).hypot(pt[1] - self.pose.y) >= 0.38 {
                            look = pt;
                            break;
                        }
                    }
                    let dx = look[0] - self.pose.x;
                    let dy = look[1] - self.pose.y;
                    let d = dx.hypot(dy).max(1e-6);
                    let speed = (dist_home * 0.9).max(0.22).min(self.cal.nominal_speed_mps);
                    let vx_w = (dx / d) * speed;
                    let vy_w = (dy / d) * speed;
                    let c = self.pose.yaw.cos();
                    let s = self.pose.yaw.sin();
                    cmd.vx_body_mps = c * vx_w + s * vy_w;
                    cmd.vy_body_mps = -s * vx_w + c * vy_w;
                    let yaw_home = wrap_angle((-self.pose.y).atan2(-self.pose.x) - self.pose.yaw);
                    cmd.yaw_rate_rps = (yaw_home * 1.5).clamp(-0.85, 0.85);
                    let dist_since = (self.pose.x - self.last_rgb_pose.x).hypot(self.pose.y - self.last_rgb_pose.y);
                    cmd.capture_rgb = dist_since >= 0.45;
                }
            }
            PlannerState::Landing => {
                cmd.mode_cmd = ModeCmd::Land;
                cmd.vz_world_mps = -0.38;
                if sensor.flight_state == FlightState::Landed {
                    self.state = PlannerState::Done;
                    self.mission_complete = true;
                    self.summary.mission_complete = true;
                }
            }
            PlannerState::Done => {
                cmd.mode_cmd = ModeCmd::Hold;
                self.mission_complete = true;
                self.summary.mission_complete = true;
            }
        }

        self.summary.trace.push(PilotPoseTraceEntry {
            seq: sensor.seq,
            timestamp_s: sensor.timestamp_s,
            est_pose: self.pose,
            visual_coverage_ratio: vis_cov,
            active_frontiers,
            active_viewpoints: active_vps,
            planner_state: self.state.name(),
        });

        cmd
    }

    pub fn finalize_recording(&self) -> Result<(), String> {
        if self.record_out_dir.is_empty() {
            return Ok(());
        }
        let out = Path::new(&self.record_out_dir);
        let sensor_dir = out.join("sensor_stream");
        let _ = fs::write(sensor_dir.join("ir_scans.jsonl"), &self.ir_jsonl_buf);
        let _ = fs::write(sensor_dir.join("imu_telemetry.jsonl"), &self.imu_jsonl_buf);

        let metrics = format!(
            "{{\n  \"schema_version\": \"0.1.0\",\n  \"engine\": \"rust\",\n  \"mission_complete\": {},\n  \"ticks_processed\": {},\n  \"rgb_frames_received\": {},\n  \"final_visual_coverage_ratio\": {:.6},\n  \"total_occupied_cells\": {},\n  \"seen_occupied_cells\": {},\n  \"topological_hubs\": {},\n  \"estimated_ceiling_height_m\": {:.6},\n  \"final_est_pose\": [{:.6}, {:.6}, {:.6}, {:.6}]\n}}\n",
            if self.summary.mission_complete { "true" } else { "false" },
            self.summary.ticks_processed,
            self.summary.rgb_frames_received,
            self.summary.final_visual_coverage_ratio,
            self.summary.total_occupied_cells,
            self.summary.seen_occupied_cells,
            self.summary.topological_hubs,
            self.summary.estimated_ceiling_height_m,
            self.summary.final_est_pose.x,
            self.summary.final_est_pose.y,
            self.summary.final_est_pose.z,
            self.summary.final_est_pose.yaw
        );
        fs::write(out.join("pilot_metrics.json"), metrics).map_err(|e| e.to_string())?;

        let mut traj = String::new();
        for e in &self.summary.trace {
            traj.push_str(&format!(
                "{{\"seq\": {}, \"timestamp_s\": {:.6}, \"x\": {:.6}, \"y\": {:.6}, \"z\": {:.6}, \"yaw\": {:.6}, \"visual_coverage\": {:.6}, \"frontiers\": {}, \"viewpoints\": {}, \"state\": \"{}\"}}\n",
                e.seq, e.timestamp_s, e.est_pose.x, e.est_pose.y, e.est_pose.z, e.est_pose.yaw,
                e.visual_coverage_ratio, e.active_frontiers, e.active_viewpoints, e.planner_state
            ));
        }
        let _ = fs::write(out.join("pilot_trajectory.jsonl"), traj);
        Ok(())
    }
}
