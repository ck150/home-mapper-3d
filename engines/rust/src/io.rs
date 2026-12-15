use std::f64::consts::PI;
use std::fs;
use std::path::Path;

use crate::bvh::{BvhScene, Ray, Triangle};
use crate::math::{default_body_from_front_cam, Mat4, Vec3};
use crate::renderer::{make_renderer, CameraIntrinsics};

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
}

fn build_scaffold_box_scene() -> BvhScene {
    let mut tris = Vec::new();
    let mut add_quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3, n: Vec3, rgb: [u8; 3], mat: u32| {
        tris.push(Triangle {
            v0: a,
            v1: b,
            v2: c,
            normal: n,
            albedo: rgb,
            material_id: mat,
        });
        tris.push(Triangle {
            v0: a,
            v1: c,
            v2: d,
            normal: n,
            albedo: rgb,
            material_id: mat,
        });
    };
    add_quad(
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(4.0, 4.0, 0.0),
        Vec3::new(0.0, 4.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
        [170, 145, 115],
        1,
    );
    add_quad(
        Vec3::new(0.0, 0.0, 2.7),
        Vec3::new(0.0, 4.0, 2.7),
        Vec3::new(4.0, 4.0, 2.7),
        Vec3::new(4.0, 0.0, 2.7),
        Vec3::new(0.0, 0.0, -1.0),
        [235, 235, 235],
        2,
    );
    add_quad(
        Vec3::new(0.0, 4.0, 0.0),
        Vec3::new(4.0, 4.0, 0.0),
        Vec3::new(4.0, 4.0, 2.7),
        Vec3::new(0.0, 4.0, 2.7),
        Vec3::new(0.0, -1.0, 0.0),
        [210, 215, 220],
        3,
    );
    add_quad(
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 2.7),
        Vec3::new(4.0, 0.0, 2.7),
        Vec3::new(0.0, 1.0, 0.0),
        [210, 215, 220],
        3,
    );
    add_quad(
        Vec3::new(4.0, 4.0, 0.0),
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(4.0, 0.0, 2.7),
        Vec3::new(4.0, 4.0, 2.7),
        Vec3::new(-1.0, 0.0, 0.0),
        [195, 205, 215],
        3,
    );
    add_quad(
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.0, 4.0, 0.0),
        Vec3::new(0.0, 4.0, 2.7),
        Vec3::new(0.0, 0.0, 2.7),
        Vec3::new(1.0, 0.0, 0.0),
        [195, 205, 215],
        3,
    );
    BvhScene::build(tris)
}

fn format_mat4_json(m: &Mat4) -> String {
    let parts: Vec<String> = m.m.iter().map(|v| format!("{:.6}", v)).collect();
    format!("[{}]", parts.join(", "))
}

pub fn run_simulation_scaffold(cfg: &SimRunConfig) -> i32 {
    if !Path::new(&cfg.spec_path).exists() {
        eprintln!("Error: house spec not found: {}", cfg.spec_path);
        return 2;
    }
    if !Path::new(&cfg.preset_path).exists() {
        eprintln!("Error: sensor preset not found: {}", cfg.preset_path);
        return 2;
    }

    let renderer = match make_renderer(&cfg.renderer_name) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("Error: {}", e);
            return 2;
        }
    };

    if cfg.dry_run {
        println!(
            "Dry run OK (engine=rust, renderer={}, seed={})",
            renderer.name(),
            cfg.seed
        );
        return 0;
    }

    let out = Path::new(&cfg.out_dir);
    let sensor_dir = out.join("sensor_stream");
    let frames_dir = sensor_dir.join("frames").join("cam0");
    let gt_dir = out.join("ground_truth");
    let depth_dir = gt_dir.join("depth_gt").join("cam0");

    if let Err(e) = fs::create_dir_all(&frames_dir).and_then(|_| fs::create_dir_all(&depth_dir)) {
        eprintln!("Error creating output directories: {}", e);
        return 3;
    }

    let scene = build_scaffold_box_scene();
    let cam = CameraIntrinsics {
        width: 160,
        height: 120,
        fx: 75.0,
        fy: 75.0,
        cx: 80.0,
        cy: 60.0,
    };

    let mut t_world_from_body = Mat4::identity();
    t_world_from_body.set(0, 3, 1.5);
    t_world_from_body.set(1, 3, 2.0);
    t_world_from_body.set(2, 3, 1.35);
    let t_body_from_cam = default_body_from_front_cam(Vec3::new(0.08, 0.0, 0.02));
    let t_world_from_cam = t_world_from_body.mul(&t_body_from_cam);

    let frame = renderer.render(&scene, &cam, &t_world_from_cam);
    if let Err(e) = write_png_rgb(
        &frames_dir.join("000000.png"),
        frame.width,
        frame.height,
        &frame.rgb,
    ) {
        eprintln!("Error: {}", e);
        return 3;
    }
    if let Err(e) = write_depth_f32(&depth_dir.join("000000.f32"), &frame.depth_m) {
        eprintln!("Error: {}", e);
        return 3;
    }

    let num_beams = 8usize;
    let lidar_origin = t_world_from_body.transform_point(Vec3::new(0.0, 0.0, 0.06));
    let mut ranges = Vec::with_capacity(num_beams);
    let mut statuses = Vec::with_capacity(num_beams);
    for i in 0..num_beams {
        let ang = (2.0 * PI * (i as f64)) / (num_beams as f64);
        let dir_w = t_world_from_body
            .transform_dir(Vec3::new(ang.cos(), ang.sin(), 0.0))
            .normalized();
        if let Some(hit) = scene.intersect(
            &Ray {
                origin: lidar_origin,
                dir: dir_w,
            },
            0.12,
            12.0,
        ) {
            ranges.push(format!("{:.6}", hit.t));
            statuses.push("0");
        } else {
            ranges.push("-1.0".to_string());
            statuses.push("1");
        }
    }

    let ir_line = format!(
        "{{\"seq\": 0, \"timestamp_s\": 0.0, \"sensor_id\": \"lidar_360\", \"ranges_m\": [{}], \"status\": [{}]}}\n",
        ranges.join(", "),
        statuses.join(", ")
    );
    let _ = fs::write(sensor_dir.join("ir_scans.jsonl"), ir_line);

    let imu_line = "{\"seq\": 0, \"timestamp_s\": 0.0, \"accel_body_mps2\": [0.0, 0.0, 9.81], \"gyro_body_rps\": [0.0, 0.0, 0.0], \"attitude_rpy_rad\": [0.0, 0.0, 0.0], \"drifting_odom_world_m\": [1.5, 2.0, 1.35]}\n";
    let _ = fs::write(sensor_dir.join("imu_telemetry.jsonl"), imu_line);

    let cal = format!(
        "{{\n  \"schema_version\": \"0.1.0\",\n  \"cameras\": [\n    {{\n      \"id\": \"cam0\",\n      \"width\": {},\n      \"height\": {},\n      \"intrinsics\": {{\"fx\": {}, \"fy\": {}, \"cx\": {}, \"cy\": {}}},\n      \"distortion\": {{\"model\": \"brown_conrady\", \"k1\": 0.0, \"k2\": 0.0, \"p1\": 0.0, \"p2\": 0.0, \"k3\": 0.0}},\n      \"T_body_from_cam\": {}\n    }}\n  ],\n  \"ir_sensors\": [\n    {{\n      \"id\": \"lidar_360\",\n      \"kind\": \"planar_lidar_2d\",\n      \"rate_hz\": 10.0,\n      \"min_range_m\": 0.12,\n      \"max_range_m\": 12.0,\n      \"range_noise_sigma_m\": 0.0,\n      \"num_rays\": {}\n    }}\n  ]\n}}\n",
        cam.width,
        cam.height,
        cam.fx,
        cam.fy,
        cam.cx,
        cam.cy,
        format_mat4_json(&t_body_from_cam),
        num_beams
    );
    let _ = fs::write(sensor_dir.join("calibration.json"), cal);

    if let Ok(spec_copy) = fs::read_to_string(&cfg.spec_path) {
        let _ = fs::write(gt_dir.join("house_spec.json"), spec_copy);
    }
    let _ = fs::write(
        gt_dir.join("walls.json"),
        "{\"schema_version\": \"0.1.0\", \"walls\": []}\n",
    );
    let _ = fs::write(
        gt_dir.join("openings.json"),
        "{\"schema_version\": \"0.1.0\", \"openings\": []}\n",
    );
    let _ = fs::write(
        gt_dir.join("house_gt.ply"),
        "ply\nformat ascii 1.0\nelement vertex 0\nproperty float x\nproperty float y\nproperty float z\nelement face 0\nproperty list uchar int vertex_indices\nend_header\n",
    );

    let traj = format!(
        "{{\"seq\": 0, \"timestamp_s\": 0.0, \"T_world_from_body\": {}, \"cameras\": {{\"cam0\": {{\"T_world_from_cam\": {}}}}}}}\n",
        format_mat4_json(&t_world_from_body),
        format_mat4_json(&t_world_from_cam)
    );
    let _ = fs::write(gt_dir.join("trajectory_gt.jsonl"), traj);

    let manifest = format!(
        "{{\n  \"schema_version\": \"0.1.0\",\n  \"engine\": \"rust\",\n  \"engine_version\": \"0.1.0\",\n  \"renderer\": \"{}\",\n  \"seed\": {},\n  \"coordinate_convention\": {{\n    \"world\": \"ENU_Z_UP_METERS\",\n    \"body\": \"FLU_X_FORWARD_Z_UP\",\n    \"camera\": \"OPENCV_X_RIGHT_Y_DOWN_Z_FORWARD\"\n  }},\n  \"counts\": {{\n    \"frames\": 1,\n    \"ir_scans\": 1,\n    \"imu_samples\": 1\n  }}\n}}\n",
        renderer.name(),
        cfg.seed
    );
    let _ = fs::write(out.join("manifest.json"), manifest);

    0
}
