use std::collections::VecDeque;
use std::f64::consts::PI;
use std::fs;
use std::net::TcpListener;
use std::path::Path;

use crate::bvh::Ray;
use crate::drone_link::{
    parse_control_setpoint_json, serialize_sensor_packet_json, tcp_recv_frame, tcp_send_frame,
    ControlSetpoint, FlightState, WifiFaultConfig,
};
use crate::house::{
    compile_house, compute_min_clearance_m, generate_trajectory, load_house_spec,
    load_sensor_preset, write_house_ply, CompiledHouse, SensorPreset, MAT_GLASS,
};
use crate::math::{Mat4, Vec3};
use crate::pilot::{parse_pilot_calibration_json, AutonomousPilot};
use crate::renderer::{make_renderer, RenderOptions};
use crate::rng::SplitMix64;
use crate::sim_world::{SimWorld, SimWorldSummary};

fn append_be32(buf: &mut Vec<u8>, v: u32) {
    buf.extend_from_slice(&v.to_be_bytes());
}

fn crc32(data: &[u8]) -> u32 {
    let mut c: u32 = 0xFFFF_FFFF;
    for &byte in data {
        c ^= byte as u32;
        for _ in 0..8 {
            c = if (c & 1) != 0 {
                0xEDB8_8320 ^ (c >> 1)
            } else {
                c >> 1
            };
        }
    }
    c ^ 0xFFFF_FFFF
}

fn adler32(data: &[u8]) -> u32 {
    let mut s1: u32 = 1;
    let mut s2: u32 = 0;
    for &byte in data {
        s1 = (s1 + byte as u32) % 65521;
        s2 = (s2 + s1) % 65521;
    }
    (s2 << 16) | s1
}

fn append_chunk(out: &mut Vec<u8>, chunk_type: &[u8; 4], payload: &[u8]) {
    append_be32(out, payload.len() as u32);
    let type_offset = out.len();
    out.extend_from_slice(chunk_type);
    out.extend_from_slice(payload);
    let crc = crc32(&out[type_offset..]);
    append_be32(out, crc);
}

/// Minimal, zero-dependency RFC 2083 lossless RGB PNG writer (stored deflate blocks).
pub fn write_png_rgb(path: &Path, width: usize, height: usize, rgb: &[u8]) -> Result<(), String> {
    if width == 0 || height == 0 || rgb.len() != width * height * 3 {
        return Err("Invalid RGB buffer dimensions".to_string());
    }
    let row_bytes = width * 3;
    let mut raw = Vec::with_capacity(height * (row_bytes + 1));
    for y in 0..height {
        raw.push(0u8);
        let start = y * row_bytes;
        raw.extend_from_slice(&rgb[start..start + row_bytes]);
    }

    let mut zlib = Vec::new();
    zlib.push(0x78);
    zlib.push(0x01);
    let mut pos = 0usize;
    while pos < raw.len() {
        let chunk = (raw.len() - pos).min(65535);
        let last = pos + chunk == raw.len();
        zlib.push(if last { 0x01 } else { 0x00 });
        let len = chunk as u16;
        let nlen = !len;
        zlib.extend_from_slice(&len.to_le_bytes());
        zlib.extend_from_slice(&nlen.to_le_bytes());
        zlib.extend_from_slice(&raw[pos..pos + chunk]);
        pos += chunk;
    }
    append_be32(&mut zlib, adler32(&raw));

    let mut png: Vec<u8> = vec![0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];
    let mut ihdr = Vec::with_capacity(13);
    append_be32(&mut ihdr, width as u32);
    append_be32(&mut ihdr, height as u32);
    ihdr.extend_from_slice(&[8, 2, 0, 0, 0]);
    append_chunk(&mut png, b"IHDR", &ihdr);
    append_chunk(&mut png, b"IDAT", &zlib);
    append_chunk(&mut png, b"IEND", &[]);

    fs::write(path, png).map_err(|e| format!("Failed writing PNG {}: {}", path.display(), e))
}

pub fn write_depth_f32(path: &Path, depth_m: &[f32]) -> Result<(), String> {
    let mut bytes = Vec::with_capacity(depth_m.len() * 4);
    for &val in depth_m {
        bytes.extend_from_slice(&val.to_le_bytes());
    }
    fs::write(path, bytes).map_err(|e| format!("Failed writing depth {}: {}", path.display(), e))
}

pub struct SimRunConfig {
    pub spec_path: String,
    pub preset_path: String,
    pub out_dir: String,
    pub renderer_name: String,
    pub seed: u64,
    pub dry_run: bool,
    pub autonomous: bool,
    pub continuous_rgb: bool,
    pub serve_port: u16,
    pub wifi: WifiFaultConfig,
}

fn format_mat4_json(m: &Mat4) -> String {
    let parts: Vec<String> = m.m.iter().map(|v| format!("{:.6}", v)).collect();
    format!("[{}]", parts.join(", "))
}

fn format_vec3_json(v: Vec3) -> String {
    format!("[{:.6}, {:.6}, {:.6}]", v.x, v.y, v.z)
}

fn build_calibration_json(preset: &SensorPreset) -> String {
    let mut s = String::from("{\n  \"schema_version\": \"0.1.0\",\n  \"cameras\": [\n");
    for (i, c) in preset.cameras.iter().enumerate() {
        let intr = c.intrinsics();
        let comma = if i + 1 < preset.cameras.len() { "," } else { "" };
        s.push_str(&format!(
            "    {{\n      \"id\": \"{}\",\n      \"width\": {},\n      \"height\": {},\n      \"rate_hz\": {:.6},\n      \"intrinsics\": {{\"fx\": {:.6}, \"fy\": {:.6}, \"cx\": {:.6}, \"cy\": {:.6}}},\n      \"distortion\": {{\"model\": \"brown_conrady\", \"k1\": {:.6}, \"k2\": {:.6}, \"p1\": {:.6}, \"p2\": {:.6}, \"k3\": {:.6}}},\n      \"T_body_from_cam\": {}\n    }}{}\n",
            c.id, c.width, c.height, c.rate_hz, intr.fx, intr.fy, intr.cx, intr.cy,
            c.distortion.k1, c.distortion.k2, c.distortion.p1, c.distortion.p2, c.distortion.k3,
            format_mat4_json(&c.t_body_from_cam), comma
        ));
    }
    s.push_str("  ],\n  \"ir_sensors\": [\n");
    for (i, ir) in preset.ir_sensors.iter().enumerate() {
        let comma = if i + 1 < preset.ir_sensors.len() { "," } else { "" };
        s.push_str(&format!(
            "    {{\n      \"id\": \"{}\",\n      \"kind\": \"{}\",\n      \"rate_hz\": {:.6},\n      \"min_range_m\": {:.6},\n      \"max_range_m\": {:.6},\n      \"range_noise_sigma_m\": {:.6},\n      \"rays\": [\n",
            ir.id, ir.kind, ir.rate_hz, ir.min_range_m, ir.max_range_m, ir.range_noise_sigma_m
        ));
        for (r, ray) in ir.rays.iter().enumerate() {
            let rcomma = if r + 1 < ir.rays.len() { "," } else { "" };
            s.push_str(&format!(
                "        {{\"origin_body\": {}, \"dir_body\": {}}}{}\n",
                format_vec3_json(ray.origin_body),
                format_vec3_json(ray.dir_body),
                rcomma
            ));
        }
        s.push_str(&format!("      ]\n    }}{}\n", comma));
    }
    s.push_str(&format!(
        "  ],\n  \"imu\": {{\n    \"rate_hz\": {:.6},\n    \"accel_noise_sigma_mps2\": {:.6},\n    \"gyro_noise_sigma_rps\": {:.6},\n    \"attitude_noise_sigma_rad\": {:.6},\n    \"odom_drift_rate_per_m\": {:.6}\n  }}\n}}\n",
        preset.imu.rate_hz,
        preset.imu.accel_noise_sigma_mps2,
        preset.imu.gyro_noise_sigma_rps,
        preset.imu.attitude_noise_sigma_rad,
        preset.imu.odom_drift_rate_per_m
    ));
    s
}

fn build_walls_gt_json(compiled: &CompiledHouse) -> String {
    let mut s = String::from("{\n  \"schema_version\": \"0.1.0\",\n  \"walls\": [\n");
    for (i, w) in compiled.walls.iter().enumerate() {
        let len = (w.end_xy_m[0] - w.start_xy_m[0]).hypot(w.end_xy_m[1] - w.start_xy_m[1]);
        let comma = if i + 1 < compiled.walls.len() { "," } else { "" };
        s.push_str(&format!(
            "    {{\n      \"id\": \"{}\",\n      \"start_xy_m\": [{:.6}, {:.6}],\n      \"end_xy_m\": [{:.6}, {:.6}],\n      \"length_m\": {:.6},\n      \"thickness_m\": {:.6},\n      \"height_m\": {:.6},\n      \"material\": \"{}\",\n      \"color_rgb\": [{}, {}, {}]\n    }}{}\n",
            w.id, w.start_xy_m[0], w.start_xy_m[1], w.end_xy_m[0], w.end_xy_m[1],
            len, w.thickness_m, w.height_m, w.material,
            w.color_rgb[0], w.color_rgb[1], w.color_rgb[2], comma
        ));
    }
    s.push_str("  ]\n}\n");
    s
}

fn build_openings_gt_json(compiled: &CompiledHouse) -> String {
    let mut s = String::from("{\n  \"schema_version\": \"0.1.0\",\n  \"openings\": [\n");
    for (i, o) in compiled.openings.iter().enumerate() {
        let comma = if i + 1 < compiled.openings.len() { "," } else { "" };
        s.push_str(&format!(
            "    {{\n      \"id\": \"{}\",\n      \"wall_id\": \"{}\",\n      \"kind\": \"{}\",\n      \"material\": \"{}\",\n      \"offset_m\": {:.6},\n      \"width_m\": {:.6},\n      \"sill_height_m\": {:.6},\n      \"height_m\": {:.6},\n      \"panel_thickness_m\": {:.6},\n      \"color_rgb\": [{}, {}, {}],\n      \"panel_center_world\": {},\n      \"wall_normal\": {},\n      \"inner_corners_plus\": [{}, {}, {}, {}],\n      \"inner_corners_minus\": [{}, {}, {}, {}]\n    }}{}\n",
            o.spec.id, o.spec.wall_id, o.spec.kind, o.spec.material,
            o.spec.offset_m, o.spec.width_m, o.spec.sill_height_m, o.spec.height_m,
            o.panel_thickness_m, o.spec.color_rgb[0], o.spec.color_rgb[1], o.spec.color_rgb[2],
            format_vec3_json(o.panel_center_world),
            format_vec3_json(o.wall_normal),
            format_vec3_json(o.inner_corners_plus[0]),
            format_vec3_json(o.inner_corners_plus[1]),
            format_vec3_json(o.inner_corners_plus[2]),
            format_vec3_json(o.inner_corners_plus[3]),
            format_vec3_json(o.inner_corners_minus[0]),
            format_vec3_json(o.inner_corners_minus[1]),
            format_vec3_json(o.inner_corners_minus[2]),
            format_vec3_json(o.inner_corners_minus[3]),
            comma
        ));
    }
    s.push_str("  ]\n}\n");
    s
}

fn write_sim_world_summary_json(path: &Path, s: &SimWorldSummary) {
    let txt = format!(
        "{{\n  \"total_ticks\": {},\n  \"total_rgb_frames\": {},\n  \"min_wall_clearance_m\": {:.6},\n  \"collision_count\": {},\n  \"safety_shield_activations\": {},\n  \"failsafe_hover_ticks\": {},\n  \"failsafe_land_ticks\": {},\n  \"final_state\": \"{}\",\n  \"final_pos_world\": [{:.6}, {:.6}, {:.6}]\n}}\n",
        s.total_ticks,
        s.total_rgb_frames,
        s.min_wall_clearance_m,
        s.collision_count,
        s.safety_shield_activations,
        s.failsafe_hover_ticks,
        s.failsafe_land_ticks,
        s.final_state.name(),
        s.final_pos_world.x,
        s.final_pos_world.y,
        s.final_pos_world.z
    );
    let _ = fs::write(path, txt);
}

pub fn run_autonomous_simulation(cfg: &SimRunConfig) -> i32 {
    let house = match load_house_spec(&cfg.spec_path) {
        Ok(h) => h,
        Err(e) => {
            eprintln!("Error: {}", e);
            return 2;
        }
    };
    let preset = match load_sensor_preset(&cfg.preset_path) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("Error: {}", e);
            return 2;
        }
    };
    let renderer = match make_renderer(&cfg.renderer_name) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("Error: {}", e);
            return 2;
        }
    };
    let cal_json = build_calibration_json(&preset);
    let pilot_cal = match parse_pilot_calibration_json(&cal_json, house.flight_path.drone_radius_m) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("Error: {}", e);
            return 2;
        }
    };
    let max_ticks = ((house.flight_path.max_flight_time_s * 10.0).ceil() as usize).max(50);
    let house_id = house.house_id.clone();
    let preset_id = preset.preset_id.clone();
    let cam0_id = preset.cameras[0].id.clone();

    let mut world = match SimWorld::new(house, preset, renderer, cfg.seed) {
        Ok(w) => w,
        Err(e) => {
            eprintln!("Error: {}", e);
            return 2;
        }
    };
    let mut pilot = AutonomousPilot::new(pilot_cal);
    if !cfg.dry_run {
        pilot.enable_bundle_recording(&cfg.out_dir);
    }

    let out = Path::new(&cfg.out_dir);
    let gt_dir = out.join("ground_truth");
    let depth_dir = gt_dir.join("depth_gt").join(&cam0_id);
    if !cfg.dry_run {
        let _ = fs::create_dir_all(&depth_dir);
        if let Ok(sc) = fs::read_to_string(&cfg.spec_path) {
            let _ = fs::write(gt_dir.join("house_spec.json"), sc);
        }
        let _ = fs::write(gt_dir.join("walls.json"), build_walls_gt_json(world.compiled_house()));
        let _ = fs::write(gt_dir.join("openings.json"), build_openings_gt_json(world.compiled_house()));
        let _ = write_house_ply(&gt_dir.join("house_gt.ply"), world.compiled_house().scene.triangles());
    }

    let mut wifi_rng = SplitMix64::new(cfg.seed ^ 0x1234_5678_9ABC_DEF0);
    let mut cmd_queue: VecDeque<Option<ControlSetpoint>> = VecDeque::new();
    for _ in 0..cfg.wifi.latency_ticks {
        cmd_queue.push_back(None);
    }

    let mut cur_sensor = world.sample_sensors(false);
    let mut cur_video = None;
    let mut traj_buf = String::new();

    for _ in 0..max_ticks {
        let t_s = cur_sensor.timestamp_s;
        let in_blackout = cfg.wifi.blackout_start_s >= 0.0
            && t_s >= cfg.wifi.blackout_start_s
            && t_s < cfg.wifi.blackout_start_s + cfg.wifi.blackout_duration_s;

        let mut emitted = None;
        if !in_blackout {
            let mut cmd = pilot.on_telemetry(&cur_sensor, cur_video.as_ref());
            if cfg.continuous_rgb {
                cmd.capture_rgb = true;
            }
            if wifi_rng.next_uniform() >= cfg.wifi.drop_prob {
                emitted = Some(cmd);
            }
        }
        cmd_queue.push_back(emitted);
        let delivered = cmd_queue.pop_front().flatten();

        let step_res = world.step(delivered);
        cur_sensor = step_res.sensor;
        cur_video = step_res.video;

        if !cfg.dry_run {
            traj_buf.push_str(&format!(
                "{{\"seq\": {}, \"timestamp_s\": {:.6}, \"flight_state\": \"{}\", \"wall_clearance_m\": {:.6}, \"has_rgb\": {}, \"rgb_frame_index\": {}, \"T_world_from_body\": {}, \"cameras\": {{\"cam0\": {{\"T_world_from_cam\": {}}}}}}}\n",
                step_res.gt.seq,
                step_res.gt.timestamp_s,
                step_res.gt.flight_state.name(),
                step_res.gt.wall_clearance_m,
                if step_res.gt.has_rgb { "true" } else { "false" },
                step_res.gt.rgb_frame_index,
                format_mat4_json(&step_res.gt.t_world_from_body),
                format_mat4_json(&step_res.gt.t_world_from_cam0)
            ));
            if step_res.gt.has_rgb && !step_res.gt.depth_m.is_empty() {
                let dp = depth_dir.join(format!("{:06}.f32", step_res.gt.rgb_frame_index));
                let _ = write_depth_f32(&dp, &step_res.gt.depth_m);
            }
        }

        if pilot.is_mission_complete() || world.flight_state() == FlightState::Landed {
            if !in_blackout && !pilot.is_mission_complete() {
                pilot.on_telemetry(&cur_sensor, cur_video.as_ref());
            }
            break;
        }
    }

    if !cfg.dry_run {
        let _ = fs::write(gt_dir.join("trajectory_gt.jsonl"), traj_buf);
        let _ = pilot.finalize_recording();
        write_sim_world_summary_json(&out.join("sim_world_summary.json"), world.summary());
        let manifest = format!(
            "{{\n  \"schema_version\": \"0.1.0\",\n  \"engine\": \"rust\",\n  \"engine_version\": \"0.1.0\",\n  \"mode\": \"autonomous\",\n  \"renderer\": \"{}\",\n  \"seed\": {},\n  \"house_id\": \"{}\",\n  \"preset_id\": \"{}\",\n  \"min_clearance_m\": {:.6},\n  \"coordinate_convention\": {{\n    \"world\": \"ENU_Z_UP_METERS\",\n    \"body\": \"FLU_X_FORWARD_Z_UP\",\n    \"camera\": \"OPENCV_X_RIGHT_Y_DOWN_Z_FORWARD\"\n  }},\n  \"counts\": {{\n    \"frames\": {},\n    \"ticks\": {}\n  }}\n}}\n",
            cfg.renderer_name,
            cfg.seed,
            house_id,
            preset_id,
            world.summary().min_wall_clearance_m,
            world.summary().total_rgb_frames,
            world.summary().total_ticks
        );
        let _ = fs::write(out.join("manifest.json"), manifest);
    }
    0
}

pub fn run_tcp_drone_server(cfg: &SimRunConfig) -> i32 {
    let house = match load_house_spec(&cfg.spec_path) {
        Ok(h) => h,
        Err(e) => {
            eprintln!("Error: {}", e);
            return 2;
        }
    };
    let preset = match load_sensor_preset(&cfg.preset_path) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("Error: {}", e);
            return 2;
        }
    };
    let renderer = match make_renderer(&cfg.renderer_name) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("Error: {}", e);
            return 2;
        }
    };
    let listener = match TcpListener::bind(format!("127.0.0.1:{}", cfg.serve_port)) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("Error binding port {}: {}", cfg.serve_port, e);
            return 5;
        }
    };
    println!("DRONE_TCP_READY port={}", cfg.serve_port);
    let (mut stream, _) = match listener.accept() {
        Ok(pair) => pair,
        Err(e) => {
            eprintln!("Error accepting connection: {}", e);
            return 5;
        }
    };

    let cal_json = build_calibration_json(&preset);
    if tcp_send_frame(&mut stream, b'C', cal_json.as_bytes()).is_err() {
        return 5;
    }

    let max_ticks = ((house.flight_path.max_flight_time_s * 10.0).ceil() as usize).max(50);
    let cam0_id = preset.cameras[0].id.clone();
    let mut world = match SimWorld::new(house, preset, renderer, cfg.seed) {
        Ok(w) => w,
        Err(e) => {
            eprintln!("Error: {}", e);
            return 2;
        }
    };

    let mut cur_sensor = world.sample_sensors(false);
    let mut cur_video = None;
    let mut traj_buf = String::new();
    let depth_dir = Path::new(&cfg.out_dir).join("ground_truth").join("depth_gt").join(&cam0_id);
    if !cfg.out_dir.is_empty() {
        let gt_dir = Path::new(&cfg.out_dir).join("ground_truth");
        let _ = fs::create_dir_all(&depth_dir);
        if let Ok(sc) = fs::read_to_string(&cfg.spec_path) {
            let _ = fs::write(gt_dir.join("house_spec.json"), sc);
        }
        let _ = fs::write(gt_dir.join("walls.json"), build_walls_gt_json(world.compiled_house()));
        let _ = fs::write(gt_dir.join("openings.json"), build_openings_gt_json(world.compiled_house()));
        let _ = write_house_ply(&gt_dir.join("house_gt.ply"), world.compiled_house().scene.triangles());
    }

    for _ in 0..max_ticks {
        let s_json = serialize_sensor_packet_json(&cur_sensor);
        if tcp_send_frame(&mut stream, b'S', s_json.as_bytes()).is_err() {
            break;
        }
        if let Some(vp) = &cur_video {
            if !vp.rgb.is_empty() {
                let mut vbuf = Vec::with_capacity(16 + vp.rgb.len());
                vbuf.extend_from_slice(&(vp.width as u32).to_le_bytes());
                vbuf.extend_from_slice(&(vp.height as u32).to_le_bytes());
                vbuf.extend_from_slice(&vp.seq.to_le_bytes());
                vbuf.extend_from_slice(&vp.rgb);
                if tcp_send_frame(&mut stream, b'V', &vbuf).is_err() {
                    break;
                }
            }
        }
        let (tag, payload) = match tcp_recv_frame(&mut stream) {
            Ok(f) => f,
            Err(_) => break,
        };
        if tag != b'K' {
            break;
        }
        let cmd_str = String::from_utf8_lossy(&payload);
        let cmd = match parse_control_setpoint_json(&cmd_str) {
            Ok(c) => c,
            Err(_) => break,
        };
        let step_res = world.step(Some(cmd));
        cur_sensor = step_res.sensor;
        cur_video = step_res.video;

        if !cfg.out_dir.is_empty() {
            traj_buf.push_str(&format!(
                "{{\"seq\": {}, \"timestamp_s\": {:.6}, \"flight_state\": \"{}\", \"wall_clearance_m\": {:.6}, \"has_rgb\": {}, \"rgb_frame_index\": {}, \"T_world_from_body\": {}, \"cameras\": {{\"cam0\": {{\"T_world_from_cam\": {}}}}}}}\n",
                step_res.gt.seq, step_res.gt.timestamp_s, step_res.gt.flight_state.name(),
                step_res.gt.wall_clearance_m,
                if step_res.gt.has_rgb { "true" } else { "false" },
                step_res.gt.rgb_frame_index,
                format_mat4_json(&step_res.gt.t_world_from_body),
                format_mat4_json(&step_res.gt.t_world_from_cam0)
            ));
            if step_res.gt.has_rgb && !step_res.gt.depth_m.is_empty() {
                let _ = write_depth_f32(
                    &depth_dir.join(format!("{:06}.f32", step_res.gt.rgb_frame_index)),
                    &step_res.gt.depth_m,
                );
            }
        }
        if world.flight_state() == FlightState::Landed {
            let final_s = serialize_sensor_packet_json(&cur_sensor);
            let _ = tcp_send_frame(&mut stream, b'S', final_s.as_bytes());
            let _ = tcp_send_frame(&mut stream, b'E', &[]);
            break;
        }
    }

    if !cfg.out_dir.is_empty() {
        let _ = fs::write(Path::new(&cfg.out_dir).join("ground_truth").join("trajectory_gt.jsonl"), traj_buf);
        write_sim_world_summary_json(&Path::new(&cfg.out_dir).join("sim_world_summary.json"), world.summary());
    }
    0
}

pub fn run_simulation_scaffold(cfg: &SimRunConfig) -> i32 {
    if cfg.serve_port > 0 {
        return run_tcp_drone_server(cfg);
    }
    if !Path::new(&cfg.spec_path).exists() {
        eprintln!("Error: house spec not found: {}", cfg.spec_path);
        return 2;
    }
    if !Path::new(&cfg.preset_path).exists() {
        eprintln!("Error: sensor preset not found: {}", cfg.preset_path);
        return 2;
    }
    if let Ok(probe) = load_house_spec(&cfg.spec_path) {
        if cfg.autonomous || probe.flight_path.mode == "autonomous" {
            return run_autonomous_simulation(cfg);
        }
    }

    let renderer = match make_renderer(&cfg.renderer_name) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("Error: {}", e);
            return 2;
        }
    };
    let house = match load_house_spec(&cfg.spec_path) {
        Ok(h) => h,
        Err(e) => {
            eprintln!("Error loading house spec: {}", e);
            return 2;
        }
    };
    let preset = match load_sensor_preset(&cfg.preset_path) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("Error loading sensor preset: {}", e);
            return 2;
        }
    };
    if preset.cameras.is_empty() {
        eprintln!("Error: sensor preset must contain at least one camera");
        return 2;
    }
    let compiled = match compile_house(&house) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("Error compiling house: {}", e);
            return 2;
        }
    };
    let traj = match generate_trajectory(&house, preset.cameras[0].rate_hz) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("Error generating trajectory: {}", e);
            return 2;
        }
    };

    let mut min_clearance = f64::INFINITY;
    for s in &traj {
        let pos = s.t_world_from_body.transform_point(Vec3::new(0.0, 0.0, 0.0));
        let d = compute_min_clearance_m(&compiled, pos);
        min_clearance = min_clearance.min(d);
        if d < house.flight_path.drone_radius_m {
            eprintln!(
                "Error: trajectory collision at seq={} clearance={:.4}m < drone_radius={:.4}m",
                s.seq, d, house.flight_path.drone_radius_m
            );
            return 4;
        }
    }

    if cfg.dry_run {
        println!(
            "Dry run OK (engine=rust, house={}, preset={}, frames={}, min_clearance_m={:.3}, seed={})",
            house.house_id,
            preset.preset_id,
            traj.len(),
            min_clearance,
            cfg.seed
        );
        return 0;
    }

    let out = Path::new(&cfg.out_dir);
    let sensor_dir = out.join("sensor_stream");
    let gt_dir = out.join("ground_truth");
    if let Err(e) = fs::create_dir_all(&sensor_dir).and_then(|_| fs::create_dir_all(&gt_dir)) {
        eprintln!("Error creating output directories: {}", e);
        return 3;
    }
    for c in &preset.cameras {
        if let Err(e) = fs::create_dir_all(sensor_dir.join("frames").join(&c.id))
            .and_then(|_| fs::create_dir_all(gt_dir.join("depth_gt").join(&c.id)))
        {
            eprintln!("Error creating camera output dirs: {}", e);
            return 3;
        }
    }

    let mut ir_rng = SplitMix64::new(cfg.seed ^ 0xA5A5_A5A5_A5A5_A5A5);
    let mut imu_rng = SplitMix64::new(cfg.seed ^ 0x5A5A_5A5A_5A5A_5A5A);

    let mut ir_buf = String::new();
    let mut imu_buf = String::new();
    let mut traj_buf = String::new();

    let mut total_ir_scans = 0usize;
    let mut total_imu_samples = 0usize;

    let mut odom_drift = Vec3::new(0.0, 0.0, 0.0);
    let mut prev_pos = traj[0]
        .t_world_from_body
        .transform_point(Vec3::new(0.0, 0.0, 0.0));
    let mut prev_yaw = traj[0].yaw_rad;
    let cam_dt = 1.0 / preset.cameras[0].rate_hz.max(1e-3);
    let imu_substeps = (preset.imu.rate_hz / preset.cameras[0].rate_hz)
        .round()
        .max(1.0) as usize;

    for sample in &traj {
        let idx_str = format!("{:06}", sample.seq);
        let body_pos = sample
            .t_world_from_body
            .transform_point(Vec3::new(0.0, 0.0, 0.0));

        traj_buf.push_str(&format!(
            "{{\"seq\": {}, \"timestamp_s\": {:.6}, \"T_world_from_body\": {}, \"cameras\": {{",
            sample.seq,
            sample.timestamp_s,
            format_mat4_json(&sample.t_world_from_body)
        ));

        for (ci, cam_preset) in preset.cameras.iter().enumerate() {
            let t_wc = sample.t_world_from_body.mul(&cam_preset.t_body_from_cam);
            let intr = cam_preset.intrinsics();
            let ropts = RenderOptions {
                lights: house.lights.clone(),
                texture_difficulty: house.texture_difficulty,
                pixel_noise_sigma: cam_preset.pixel_noise_sigma,
                frame_seed: cfg.seed
                    ^ ((sample.seq as u64).wrapping_mul(1_315_423_911))
                    ^ ((ci as u64).wrapping_mul(2_654_435_761)),
            };
            let frame = renderer.render(&compiled.scene, &intr, &t_wc, &ropts);
            let png_path = sensor_dir
                .join("frames")
                .join(&cam_preset.id)
                .join(format!("{}.png", idx_str));
            let depth_path = gt_dir
                .join("depth_gt")
                .join(&cam_preset.id)
                .join(format!("{}.f32", idx_str));
            if let Err(e) = write_png_rgb(&png_path, frame.width, frame.height, &frame.rgb) {
                eprintln!("Error: {}", e);
                return 3;
            }
            if let Err(e) = write_depth_f32(&depth_path, &frame.depth_m) {
                eprintln!("Error: {}", e);
                return 3;
            }
            if ci > 0 {
                traj_buf.push_str(", ");
            }
            traj_buf.push_str(&format!(
                "\"{}\": {{\"T_world_from_cam\": {}}}",
                cam_preset.id,
                format_mat4_json(&t_wc)
            ));
        }
        traj_buf.push_str("}}\n");

        for ir in &preset.ir_sensors {
            let cos_grazing = (ir.grazing_dropout_deg * PI / 180.0).cos();
            let mut ranges = Vec::with_capacity(ir.rays.len());
            let mut statuses = Vec::with_capacity(ir.rays.len());

            for ray_def in &ir.rays {
                let orig_w = sample.t_world_from_body.transform_point(ray_def.origin_body);
                let dir_w = sample
                    .t_world_from_body
                    .transform_dir(ray_def.dir_body)
                    .normalized();
                let hit = compiled.scene.intersect(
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
                        && ir_rng.next_uniform() < ir.glass_passthrough_prob
                    {
                        if let Some(behind) = compiled.scene.intersect_skip_material(
                            &Ray {
                                origin: orig_w,
                                dir: dir_w,
                            },
                            h.t + 0.02,
                            ir.max_range_m,
                            MAT_GLASS,
                        ) {
                            let noisy = behind.t + ir_rng.next_normal() * ir.range_noise_sigma_m;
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
                            let noisy = h.t + ir_rng.next_normal() * ir.range_noise_sigma_m;
                            if noisy >= ir.min_range_m && noisy <= ir.max_range_m {
                                range_out = noisy;
                                status_out = 0;
                            } else {
                                status_out = 1;
                            }
                        }
                    }
                }
                ranges.push(format!("{:.6}", range_out));
                statuses.push(status_out.to_string());
            }
            ir_buf.push_str(&format!(
                "{{\"seq\": {}, \"timestamp_s\": {:.6}, \"sensor_id\": \"{}\", \"ranges_m\": [{}], \"status\": [{}]}}\n",
                sample.seq,
                sample.timestamp_s,
                ir.id,
                ranges.join(", "),
                statuses.join(", ")
            ));
            total_ir_scans += 1;
        }

        let step_dist = (body_pos - prev_pos).norm();
        let mut dyaw = sample.yaw_rad - prev_yaw;
        while dyaw > PI {
            dyaw -= 2.0 * PI;
        }
        while dyaw < -PI {
            dyaw += 2.0 * PI;
        }
        let yaw_rate = if sample.seq == 0 { 0.0 } else { dyaw / cam_dt };
        let n_sub = if sample.seq + 1 < traj.len() {
            imu_substeps
        } else {
            1
        };

        for sub in 0..n_sub {
            let t_imu = sample.timestamp_s + (cam_dt * (sub as f64)) / (imu_substeps as f64);
            let sub_dist = step_dist / (n_sub as f64);
            let drift_sigma = preset.imu.odom_drift_rate_per_m * sub_dist;
            odom_drift.x += imu_rng.next_normal() * drift_sigma;
            odom_drift.y += imu_rng.next_normal() * drift_sigma;
            odom_drift.z += imu_rng.next_normal() * (drift_sigma * 0.5);

            let ax = imu_rng.next_normal() * preset.imu.accel_noise_sigma_mps2;
            let ay = imu_rng.next_normal() * preset.imu.accel_noise_sigma_mps2;
            let az = 9.81 + imu_rng.next_normal() * preset.imu.accel_noise_sigma_mps2;
            let gx = imu_rng.next_normal() * preset.imu.gyro_noise_sigma_rps;
            let gy = imu_rng.next_normal() * preset.imu.gyro_noise_sigma_rps;
            let gz = yaw_rate + imu_rng.next_normal() * preset.imu.gyro_noise_sigma_rps;
            let roll = imu_rng.next_normal() * preset.imu.attitude_noise_sigma_rad;
            let pitch = imu_rng.next_normal() * preset.imu.attitude_noise_sigma_rad;
            let yaw_noisy =
                sample.yaw_rad + imu_rng.next_normal() * preset.imu.attitude_noise_sigma_rad;
            let odom = body_pos + odom_drift;

            imu_buf.push_str(&format!(
                "{{\"seq\": {}, \"timestamp_s\": {:.6}, \"accel_body_mps2\": [{:.6}, {:.6}, {:.6}], \"gyro_body_rps\": [{:.6}, {:.6}, {:.6}], \"attitude_rpy_rad\": [{:.6}, {:.6}, {:.6}], \"drifting_odom_world_m\": [{:.6}, {:.6}, {:.6}]}}\n",
                total_imu_samples, t_imu, ax, ay, az, gx, gy, gz, roll, pitch, yaw_noisy,
                odom.x, odom.y, odom.z
            ));
            total_imu_samples += 1;
        }

        prev_pos = body_pos;
        prev_yaw = sample.yaw_rad;
    }

    let _ = fs::write(sensor_dir.join("ir_scans.jsonl"), ir_buf);
    let _ = fs::write(sensor_dir.join("imu_telemetry.jsonl"), imu_buf);
    let _ = fs::write(gt_dir.join("trajectory_gt.jsonl"), traj_buf);
    let _ = fs::write(sensor_dir.join("calibration.json"), build_calibration_json(&preset));
    if let Ok(spec_copy) = fs::read_to_string(&cfg.spec_path) {
        let _ = fs::write(gt_dir.join("house_spec.json"), spec_copy);
    }
    let _ = fs::write(gt_dir.join("walls.json"), build_walls_gt_json(&compiled));
    let _ = fs::write(gt_dir.join("openings.json"), build_openings_gt_json(&compiled));
    if let Err(e) = write_house_ply(&gt_dir.join("house_gt.ply"), compiled.scene.triangles()) {
        eprintln!("Error: {}", e);
        return 3;
    }

    let manifest = format!(
        "{{\n  \"schema_version\": \"0.1.0\",\n  \"engine\": \"rust\",\n  \"engine_version\": \"0.1.0\",\n  \"renderer\": \"{}\",\n  \"seed\": {},\n  \"house_id\": \"{}\",\n  \"preset_id\": \"{}\",\n  \"min_clearance_m\": {:.6},\n  \"coordinate_convention\": {{\n    \"world\": \"ENU_Z_UP_METERS\",\n    \"body\": \"FLU_X_FORWARD_Z_UP\",\n    \"camera\": \"OPENCV_X_RIGHT_Y_DOWN_Z_FORWARD\"\n  }},\n  \"counts\": {{\n    \"frames\": {},\n    \"ir_scans\": {},\n    \"imu_samples\": {}\n  }}\n}}\n",
        renderer.name(),
        cfg.seed,
        house.house_id,
        preset.preset_id,
        min_clearance,
        traj.len(),
        total_ir_scans,
        total_imu_samples
    );
    let _ = fs::write(out.join("manifest.json"), manifest);

    0
}
