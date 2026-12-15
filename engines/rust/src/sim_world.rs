use std::f64::consts::PI;

use crate::bvh::Ray;
use crate::drone_link::{ControlSetpoint, FlightState, IrScanPacket, ModeCmd, SensorPacket, VideoFramePacket};
use crate::house::{
    compile_house, compute_min_clearance_filtered_m, CompiledHouse, HouseSpec, SensorPreset,
    MAT_GLASS,
};
use crate::math::{Mat4, Vec3};
use crate::renderer::{CameraRenderer, RenderOptions};
use crate::rng::SplitMix64;

const FLOOR_REST_Z: f64 = 0.08;
const WATCHDOG_HOVER_TICKS: i32 = 5;
const WATCHDOG_LAND_TICKS: i32 = 20;

fn body_pose_mat(pos: Vec3, yaw: f64) -> Mat4 {
    let c = yaw.cos();
    let s = yaw.sin();
    Mat4 {
        m: [
            c, -s, 0.0, pos.x,
            s,  c, 0.0, pos.y,
            0.0, 0.0, 1.0, pos.z,
            0.0, 0.0, 0.0, 1.0,
        ],
    }
}

pub struct SimWorldGtRecord {
    pub seq: u64,
    pub timestamp_s: f64,
    pub t_world_from_body: Mat4,
    pub t_world_from_cam0: Mat4,
    pub has_rgb: bool,
    pub rgb_frame_index: i32,
    pub wall_clearance_m: f64,
    pub flight_state: FlightState,
    pub depth_m: Vec<f32>,
}

pub struct SimWorldSummary {
    pub total_ticks: u64,
    pub total_rgb_frames: i32,
    pub min_wall_clearance_m: f64,
    pub collision_count: i32,
    pub safety_shield_activations: i32,
    pub failsafe_hover_ticks: i32,
    pub failsafe_land_ticks: i32,
    pub final_state: FlightState,
    pub final_pos_world: Vec3,
}

pub struct StepResult {
    pub sensor: SensorPacket,
    pub video: Option<VideoFramePacket>,
    pub gt: SimWorldGtRecord,
}

pub struct SimWorld {
    house: HouseSpec,
    preset: SensorPreset,
    compiled: CompiledHouse,
    renderer: Box<dyn CameraRenderer>,
    seed: u64,
    ir_rng: SplitMix64,
    imu_rng: SplitMix64,
    dt: f64,
    seq: u64,
    rgb_frame_counter: i32,
    timestamp_s: f64,
    pos_world: Vec3,
    vel_world: Vec3,
    yaw_rad: f64,
    yaw_rate_rps: f64,
    flight_state: FlightState,
    ticks_since_valid_cmd: i32,
    last_sensor: SensorPacket,
    summary: SimWorldSummary,
}

impl SimWorld {
    pub fn new(
        house: HouseSpec,
        preset: SensorPreset,
        renderer: Box<dyn CameraRenderer>,
        seed: u64,
    ) -> Result<Self, String> {
        let compiled = compile_house(&house)?;
        let sp = house.flight_path.spawn_pose_xyz_yaw;
        let pos_world = Vec3::new(sp[0], sp[1], sp[2]);
        let flight_state = if pos_world.z <= 0.15 {
            FlightState::OnGround
        } else {
            FlightState::Airborne
        };
        let mut world = Self {
            house,
            preset,
            compiled,
            renderer,
            seed,
            ir_rng: SplitMix64::new(seed ^ 0xA5A5_A5A5_A5A5_A5A5),
            imu_rng: SplitMix64::new(seed ^ 0x5A5A_5A5A_5A5A_5A5A),
            dt: 0.1,
            seq: 0,
            rgb_frame_counter: 0,
            timestamp_s: 0.0,
            pos_world,
            vel_world: Vec3::new(0.0, 0.0, 0.0),
            yaw_rad: sp[3],
            yaw_rate_rps: 0.0,
            flight_state,
            ticks_since_valid_cmd: 0,
            last_sensor: SensorPacket {
                seq: 0,
                timestamp_s: 0.0,
                flight_state,
                ir_scans: Vec::new(),
                accel_body_mps2: [0.0, 0.0, 9.81],
                gyro_body_rps: [0.0, 0.0, 0.0],
                attitude_rpy_rad: [0.0, 0.0, 0.0],
                est_vel_body_mps: [0.0, 0.0, 0.0],
                safety_shield_triggered: false,
            },
            summary: SimWorldSummary {
                total_ticks: 0,
                total_rgb_frames: 0,
                min_wall_clearance_m: 1e9,
                collision_count: 0,
                safety_shield_activations: 0,
                failsafe_hover_ticks: 0,
                failsafe_land_ticks: 0,
                final_state: flight_state,
                final_pos_world: pos_world,
            },
        };
        world.last_sensor = world.sample_sensors(false);
        Ok(world)
    }

    pub fn compiled_house(&self) -> &CompiledHouse {
        &self.compiled
    }

    pub fn summary(&self) -> &SimWorldSummary {
        &self.summary
    }

    pub fn flight_state(&self) -> FlightState {
        self.flight_state
    }

    pub fn t_world_from_body(&self) -> Mat4 {
        body_pose_mat(self.pos_world, self.yaw_rad)
    }

    pub fn sample_sensors(&mut self, safety_shield_triggered: bool) -> SensorPacket {
        let t_wb = self.t_world_from_body();
        let mut ir_scans = Vec::with_capacity(self.preset.ir_sensors.len());

        for ir in &self.preset.ir_sensors {
            let mut ranges_m = Vec::with_capacity(ir.rays.len());
            let mut status = Vec::with_capacity(ir.rays.len());
            let cos_grazing = (ir.grazing_dropout_deg * PI / 180.0).cos();

            for rdef in &ir.rays {
                let orig_w = t_wb.transform_point(rdef.origin_body);
                let dir_w = t_wb.transform_dir(rdef.dir_body).normalized();
                let hit = self.compiled.scene.intersect(
                    &Ray {
                        origin: orig_w,
                        dir: dir_w,
                    },
                    ir.min_range_m,
                    ir.max_range_m,
                );
                let mut range_out = -1.0;
                let mut status_out = 1i32;
                if let Some(h) = hit {
                    if h.material_id == MAT_GLASS
                        && self.ir_rng.next_uniform() < ir.glass_passthrough_prob
                    {
                        if let Some(behind) = self.compiled.scene.intersect_skip_material(
                            &Ray {
                                origin: orig_w,
                                dir: dir_w,
                            },
                            h.t + 0.02,
                            ir.max_range_m,
                            MAT_GLASS,
                        ) {
                            let noisy = behind.t + self.ir_rng.next_normal() * ir.range_noise_sigma_m;
                            if noisy >= ir.min_range_m && noisy <= ir.max_range_m {
                                range_out = noisy;
                                status_out = 0;
                            } else {
                                status_out = 2;
                            }
                        } else {
                            status_out = 2;
                        }
                    } else {
                        let cos_inc = Vec3::dot(dir_w, h.normal.normalized()).abs();
                        if cos_inc < cos_grazing {
                            status_out = 3;
                        } else {
                            let noisy = h.t + self.ir_rng.next_normal() * ir.range_noise_sigma_m;
                            if noisy >= ir.min_range_m && noisy <= ir.max_range_m {
                                range_out = noisy;
                                status_out = 0;
                            } else {
                                status_out = 1;
                            }
                        }
                    }
                }
                ranges_m.push(range_out);
                status.push(status_out);
            }
            ir_scans.push(IrScanPacket {
                sensor_id: ir.id.clone(),
                ranges_m,
                status,
            });
        }

        let c = self.yaw_rad.cos();
        let s = self.yaw_rad.sin();
        let vx_body = c * self.vel_world.x + s * self.vel_world.y;
        let vy_body = -s * self.vel_world.x + c * self.vel_world.y;

        SensorPacket {
            seq: self.seq,
            timestamp_s: self.timestamp_s,
            flight_state: self.flight_state,
            ir_scans,
            accel_body_mps2: [
                self.imu_rng.next_normal() * self.preset.imu.accel_noise_sigma_mps2,
                self.imu_rng.next_normal() * self.preset.imu.accel_noise_sigma_mps2,
                9.81 + self.imu_rng.next_normal() * self.preset.imu.accel_noise_sigma_mps2,
            ],
            gyro_body_rps: [
                self.imu_rng.next_normal() * self.preset.imu.gyro_noise_sigma_rps,
                self.imu_rng.next_normal() * self.preset.imu.gyro_noise_sigma_rps,
                self.yaw_rate_rps + self.imu_rng.next_normal() * self.preset.imu.gyro_noise_sigma_rps,
            ],
            attitude_rpy_rad: [
                self.imu_rng.next_normal() * self.preset.imu.attitude_noise_sigma_rad,
                self.imu_rng.next_normal() * self.preset.imu.attitude_noise_sigma_rad,
                self.yaw_rad + self.imu_rng.next_normal() * self.preset.imu.attitude_noise_sigma_rad,
            ],
            est_vel_body_mps: [
                vx_body + self.imu_rng.next_normal() * 0.02,
                vy_body + self.imu_rng.next_normal() * 0.02,
                self.vel_world.z + self.imu_rng.next_normal() * 0.015,
            ],
            safety_shield_triggered,
        }
    }

    pub fn render_camera_frame(&self) -> (VideoFramePacket, Vec<f32>) {
        let cam_preset = &self.preset.cameras[0];
        let t_wc = self.t_world_from_body().mul(&cam_preset.t_body_from_cam);
        let intr = cam_preset.intrinsics();
        let ropts = RenderOptions {
            lights: self.house.lights.clone(),
            texture_difficulty: self.house.texture_difficulty,
            pixel_noise_sigma: cam_preset.pixel_noise_sigma,
            frame_seed: self.seed ^ self.seq.wrapping_mul(1_315_423_911),
        };
        let frame = self.renderer.render(&self.compiled.scene, &intr, &t_wc, &ropts);
        (
            VideoFramePacket {
                seq: self.seq,
                timestamp_s: self.timestamp_s,
                camera_id: cam_preset.id.clone(),
                width: frame.width,
                height: frame.height,
                rgb: frame.rgb,
            },
            frame.depth_m,
        )
    }

    pub fn step(&mut self, cmd: Option<ControlSetpoint>) -> StepResult {
        let mut cmd_vx_body = 0.0;
        let mut cmd_vy_body = 0.0;
        let mut cmd_vz = 0.0;
        let mut cmd_yaw_rate = 0.0;
        let mut want_rgb = false;
        let mut allow_ground_contact = false;

        if let Some(c) = cmd {
            self.ticks_since_valid_cmd = 0;
            want_rgb = c.capture_rgb;

            if self.flight_state == FlightState::Landed {
                allow_ground_contact = true;
            } else if c.mode_cmd == ModeCmd::Takeoff {
                if self.flight_state == FlightState::OnGround || self.flight_state == FlightState::Takeoff {
                    self.flight_state = FlightState::Takeoff;
                }
                cmd_vz = (if c.vz_world_mps > 0.0 { c.vz_world_mps } else { 0.55 }).clamp(0.1, 0.8);
                cmd_yaw_rate = c.yaw_rate_rps.clamp(-1.0, 1.0);
                if self.pos_world.z >= 0.45 {
                    self.flight_state = FlightState::Airborne;
                }
            } else if c.mode_cmd == ModeCmd::Land {
                allow_ground_contact = true;
                cmd_vx_body = c.vx_body_mps.clamp(-0.25, 0.25);
                cmd_vy_body = c.vy_body_mps.clamp(-0.25, 0.25);
                cmd_vz = (if c.vz_world_mps < 0.0 { c.vz_world_mps } else { -0.35 }).clamp(-0.5, -0.1);
            } else if c.mode_cmd == ModeCmd::Velocity {
                if matches!(
                    self.flight_state,
                    FlightState::FailsafeHover | FlightState::FailsafeLand | FlightState::Takeoff
                ) {
                    self.flight_state = FlightState::Airborne;
                }
                if self.flight_state == FlightState::Airborne {
                    cmd_vx_body = c.vx_body_mps.clamp(-0.90, 0.90);
                    cmd_vy_body = c.vy_body_mps.clamp(-0.90, 0.90);
                    cmd_vz = c.vz_world_mps.clamp(-0.60, 0.60);
                    cmd_yaw_rate = c.yaw_rate_rps.clamp(-1.20, 1.20);
                }
            } else {
                if matches!(self.flight_state, FlightState::FailsafeHover | FlightState::FailsafeLand) {
                    self.flight_state = FlightState::Airborne;
                }
                cmd_yaw_rate = c.yaw_rate_rps.clamp(-1.20, 1.20);
            }
        } else {
            self.ticks_since_valid_cmd += 1;
            if !matches!(self.flight_state, FlightState::OnGround | FlightState::Landed) {
                if self.ticks_since_valid_cmd >= WATCHDOG_LAND_TICKS {
                    self.flight_state = FlightState::FailsafeLand;
                    self.summary.failsafe_land_ticks += 1;
                    cmd_vz = -0.35;
                    allow_ground_contact = true;
                } else if self.ticks_since_valid_cmd >= WATCHDOG_HOVER_TICKS {
                    self.flight_state = FlightState::FailsafeHover;
                    self.summary.failsafe_hover_ticks += 1;
                } else {
                    let c = self.yaw_rad.cos();
                    let s = self.yaw_rad.sin();
                    cmd_vx_body = (c * self.vel_world.x + s * self.vel_world.y) * 0.6;
                    cmd_vy_body = (-s * self.vel_world.x + c * self.vel_world.y) * 0.6;
                    cmd_vz = self.vel_world.z * 0.5;
                    cmd_yaw_rate = self.yaw_rate_rps * 0.5;
                }
            }
        }

        // Raw-LiDAR Reflexive Safety Shield
        let mut shield_triggered = false;
        let safe_xy = self.house.flight_path.drone_radius_m + 0.24;
        for scan in &self.last_sensor.ir_scans {
            if scan.sensor_id == "lidar_360" {
                let n = scan.ranges_m.len();
                for i in 0..n {
                    if scan.status[i] != 0 {
                        continue;
                    }
                    let r = scan.ranges_m[i];
                    if r < safe_xy {
                        let ang = (2.0 * PI * (i as f64)) / (n as f64);
                        let bx = ang.cos();
                        let by = ang.sin();
                        let approach = cmd_vx_body * bx + cmd_vy_body * by;
                        if approach > 0.0 {
                            cmd_vx_body -= approach * bx;
                            cmd_vy_body -= approach * by;
                            shield_triggered = true;
                        }
                        if r < self.house.flight_path.drone_radius_m + 0.14 {
                            let push = (self.house.flight_path.drone_radius_m + 0.14 - r) * 1.5;
                            cmd_vx_body -= push * bx;
                            cmd_vy_body -= push * by;
                            shield_triggered = true;
                        }
                    }
                }
            } else if scan.sensor_id == "tof_vertical" && scan.ranges_m.len() >= 2 {
                if scan.status[1] == 0 && scan.ranges_m[1] < 0.32 && cmd_vz > 0.0 {
                    cmd_vz = 0.0;
                    shield_triggered = true;
                }
                if !allow_ground_contact
                    && self.flight_state == FlightState::Airborne
                    && scan.status[0] == 0
                    && scan.ranges_m[0] < 0.28
                    && cmd_vz < 0.0
                {
                    cmd_vz = 0.0;
                    shield_triggered = true;
                }
            }
        }
        if shield_triggered {
            self.summary.safety_shield_activations += 1;
        }

        let c = self.yaw_rad.cos();
        let s = self.yaw_rad.sin();
        let target_vel_world = Vec3::new(
            c * cmd_vx_body - s * cmd_vy_body,
            s * cmd_vx_body + c * cmd_vy_body,
            cmd_vz,
        );
        let max_dv = 1.8 * self.dt;
        let dv = target_vel_world - self.vel_world;
        let dv_norm = dv.norm();
        if dv_norm > max_dv {
            self.vel_world = self.vel_world + dv * (max_dv / dv_norm);
        } else {
            self.vel_world = target_vel_world;
        }
        self.yaw_rate_rps = cmd_yaw_rate.clamp(-1.2, 1.2);

        let mut next_pos = self.pos_world + self.vel_world * self.dt;
        let mut next_yaw = self.yaw_rad + self.yaw_rate_rps * self.dt;
        while next_yaw > PI {
            next_yaw -= 2.0 * PI;
        }
        while next_yaw < -PI {
            next_yaw += 2.0 * PI;
        }

        if next_pos.z <= FLOOR_REST_Z {
            next_pos.z = FLOOR_REST_Z;
            self.vel_world = Vec3::new(0.0, 0.0, 0.0);
            self.yaw_rate_rps = 0.0;
            if allow_ground_contact && self.flight_state != FlightState::OnGround {
                self.flight_state = FlightState::Landed;
            }
        }

        let check_floor = self.flight_state == FlightState::Airborne && next_pos.z > 0.35;
        let clearance = compute_min_clearance_filtered_m(&self.compiled, next_pos, check_floor);
        if clearance < self.house.flight_path.drone_radius_m {
            self.summary.collision_count += 1;
            self.vel_world = Vec3::new(0.0, 0.0, 0.0);
            next_pos = self.pos_world;
        }
        self.summary.min_wall_clearance_m = self.summary.min_wall_clearance_m.min(clearance);

        self.pos_world = next_pos;
        self.yaw_rad = next_yaw;
        self.seq += 1;
        self.timestamp_s = (self.seq as f64) * self.dt;

        self.last_sensor = self.sample_sensors(shield_triggered);
        let t_wb = self.t_world_from_body();
        let t_wc0 = t_wb.mul(&self.preset.cameras[0].t_body_from_cam);

        let mut video = None;
        let mut depth_m = Vec::new();
        let mut has_rgb = false;
        let mut rgb_idx = -1i32;
        if want_rgb {
            let (vp, dm) = self.render_camera_frame();
            video = Some(vp);
            depth_m = dm;
            has_rgb = true;
            rgb_idx = self.rgb_frame_counter;
            self.rgb_frame_counter += 1;
            self.summary.total_rgb_frames += 1;
        }

        self.summary.total_ticks = self.seq;
        self.summary.final_state = self.flight_state;
        self.summary.final_pos_world = self.pos_world;

        StepResult {
            sensor: self.last_sensor.clone(),
            video,
            gt: SimWorldGtRecord {
                seq: self.seq,
                timestamp_s: self.timestamp_s,
                t_world_from_body: t_wb,
                t_world_from_cam0: t_wc0,
                has_rgb,
                rgb_frame_index: rgb_idx,
                wall_clearance_m: clearance,
                flight_state: self.flight_state,
                depth_m,
            },
        }
    }
}
