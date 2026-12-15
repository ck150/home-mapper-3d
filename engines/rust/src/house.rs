use std::f64::consts::PI;
use std::fs;
use std::path::Path;

use crate::bvh::{BvhScene, Triangle};
use crate::json::{parse_json_file, JsonValue};
use crate::math::{Mat4, Vec3};
use crate::renderer::{CameraIntrinsics, DistortionCoeffs, PointLight};

pub const MAT_GENERIC: u32 = 0;
pub const MAT_WALL: u32 = 1;
pub const MAT_FLOOR: u32 = 2;
pub const MAT_CEILING: u32 = 3;
pub const MAT_WOOD_DOOR: u32 = 4;
pub const MAT_GLASS: u32 = 5;
pub const MAT_FRAME: u32 = 6;
pub const MAT_OBSTACLE: u32 = 7;

#[derive(Debug, Clone)]
pub struct RoomSpec {
    pub id: String,
    pub name: String,
    pub bounds_xy_m: [f64; 4],
    pub floor_material: String,
}

#[derive(Debug, Clone)]
pub struct WallSpec {
    pub id: String,
    pub start_xy_m: [f64; 2],
    pub end_xy_m: [f64; 2],
    pub thickness_m: f64,
    pub height_m: f64,
    pub material: String,
    pub color_rgb: [u8; 3],
}

#[derive(Debug, Clone)]
pub struct OpeningSpec {
    pub id: String,
    pub wall_id: String,
    pub kind: String,
    pub offset_m: f64,
    pub width_m: f64,
    pub sill_height_m: f64,
    pub height_m: f64,
    pub material: String,
    pub color_rgb: [u8; 3],
}

#[derive(Debug, Clone)]
pub struct ObstacleSpec {
    pub id: String,
    pub name: String,
    pub center_xy_m: [f64; 2],
    pub size_xyz_m: [f64; 3],
    pub yaw_rad: f64,
    pub material: String,
    pub color_rgb: [u8; 3],
}

#[derive(Debug, Clone)]
pub struct FlightPathSpec {
    pub mode: String,
    pub drone_radius_m: f64,
    pub nominal_speed_mps: f64,
    pub closed_loop: bool,
    pub num_frames: usize,
    pub spawn_pose_xyz_yaw: [f64; 4],
    pub max_flight_time_s: f64,
    pub orbit_center_xy_m: [f64; 2],
    pub orbit_radius_xy_m: [f64; 2],
    pub base_height_m: f64,
    pub z_amplitude_m: f64,
    pub start_angle_rad: f64,
    pub waypoints_xyz_m: Vec<Vec3>,
}

#[derive(Debug, Clone)]
pub struct HouseSpec {
    pub schema_version: String,
    pub house_id: String,
    pub ceiling_height_m: f64,
    pub texture_difficulty: i32,
    pub floor_color_rgb: [u8; 3],
    pub ceiling_color_rgb: [u8; 3],
    pub rooms: Vec<RoomSpec>,
    pub walls: Vec<WallSpec>,
    pub openings: Vec<OpeningSpec>,
    pub obstacles: Vec<ObstacleSpec>,
    pub lights: Vec<PointLight>,
    pub flight_path: FlightPathSpec,
}

#[derive(Debug, Clone)]
pub struct CameraPreset {
    pub id: String,
    pub width: usize,
    pub height: usize,
    pub rate_hz: f64,
    pub hfov_deg: f64,
    pub pixel_noise_sigma: f64,
    pub distortion: DistortionCoeffs,
    pub t_body_from_cam: Mat4,
}

impl CameraPreset {
    pub fn intrinsics(&self) -> CameraIntrinsics {
        let half_rad = (self.hfov_deg * PI / 180.0) * 0.5;
        let f = (self.width as f64 * 0.5) / half_rad.tan();
        CameraIntrinsics {
            width: self.width,
            height: self.height,
            fx: f,
            fy: f,
            cx: self.width as f64 * 0.5,
            cy: self.height as f64 * 0.5,
            distortion: self.distortion,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct IrRayDef {
    pub origin_body: Vec3,
    pub dir_body: Vec3,
}

#[derive(Debug, Clone)]
pub struct IrSensorPreset {
    pub id: String,
    pub kind: String,
    pub rate_hz: f64,
    pub min_range_m: f64,
    pub max_range_m: f64,
    pub range_noise_sigma_m: f64,
    pub grazing_dropout_deg: f64,
    pub glass_passthrough_prob: f64,
    pub rays: Vec<IrRayDef>,
}

#[derive(Debug, Clone, Copy)]
pub struct ImuPreset {
    pub rate_hz: f64,
    pub accel_noise_sigma_mps2: f64,
    pub gyro_noise_sigma_rps: f64,
    pub attitude_noise_sigma_rad: f64,
    pub odom_drift_rate_per_m: f64,
}

#[derive(Debug, Clone)]
pub struct SensorPreset {
    pub schema_version: String,
    pub preset_id: String,
    pub cameras: Vec<CameraPreset>,
    pub ir_sensors: Vec<IrSensorPreset>,
    pub imu: ImuPreset,
}

#[derive(Debug, Clone)]
pub struct CompiledOpeningGt {
    pub spec: OpeningSpec,
    pub wall_normal: Vec3,
    pub panel_center_world: Vec3,
    pub panel_thickness_m: f64,
    pub inner_corners_plus: [Vec3; 4],
    pub inner_corners_minus: [Vec3; 4],
}

pub struct CompiledHouse {
    pub scene: BvhScene,
    pub walls: Vec<WallSpec>,
    pub openings: Vec<CompiledOpeningGt>,
    pub ceiling_height_m: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct TrajectorySample {
    pub seq: usize,
    pub timestamp_s: f64,
    pub t_world_from_body: Mat4,
    pub yaw_rad: f64,
}

fn read_rgb(val: &JsonValue, fallback: [u8; 3]) -> [u8; 3] {
    if let JsonValue::Array(a) = val {
        if a.len() == 3 {
            return [
                a[0].as_number().clamp(0.0, 255.0) as u8,
                a[1].as_number().clamp(0.0, 255.0) as u8,
                a[2].as_number().clamp(0.0, 255.0) as u8,
            ];
        }
    }
    fallback
}

fn scale_rgb(rgb: [u8; 3], factor: f64) -> [u8; 3] {
    [
        ((rgb[0] as f64) * factor).clamp(0.0, 255.0) as u8,
        ((rgb[1] as f64) * factor).clamp(0.0, 255.0) as u8,
        ((rgb[2] as f64) * factor).clamp(0.0, 255.0) as u8,
    ]
}

fn add_quad(
    tris: &mut Vec<Triangle>,
    a: Vec3,
    b: Vec3,
    c: Vec3,
    d: Vec3,
    normal: Vec3,
    rgb: [u8; 3],
    mat_id: u32,
) {
    tris.push(Triangle {
        v0: a,
        v1: b,
        v2: c,
        normal,
        albedo: rgb,
        material_id: mat_id,
    });
    tris.push(Triangle {
        v0: a,
        v1: c,
        v2: d,
        normal,
        albedo: rgb,
        material_id: mat_id,
    });
}

#[allow(clippy::too_many_arguments)]
fn add_local_box(
    tris: &mut Vec<Triangle>,
    origin: Vec3,
    u_dir: Vec3,
    v_dir: Vec3,
    w_dir: Vec3,
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
    w0: f64,
    w1: f64,
    rgb: [u8; 3],
    mat_id: u32,
) {
    if u1 - u0 <= 1e-6 || v1 - v0 <= 1e-6 || w1 - w0 <= 1e-6 {
        return;
    }
    let pt = |u: f64, v: f64, w: f64| origin + u_dir * u + v_dir * v + w_dir * w;
    let p000 = pt(u0, v0, w0);
    let p100 = pt(u1, v0, w0);
    let p110 = pt(u1, v1, w0);
    let p010 = pt(u0, v1, w0);
    let p001 = pt(u0, v0, w1);
    let p101 = pt(u1, v0, w1);
    let p111 = pt(u1, v1, w1);
    let p011 = pt(u0, v1, w1);

    add_quad(tris, p000, p100, p101, p001, v_dir * -1.0, rgb, mat_id);
    add_quad(tris, p110, p010, p011, p111, v_dir, rgb, mat_id);
    add_quad(tris, p010, p000, p001, p011, u_dir * -1.0, rgb, mat_id);
    add_quad(tris, p100, p110, p111, p101, u_dir, rgb, mat_id);
    add_quad(tris, p010, p110, p100, p000, w_dir * -1.0, rgb, mat_id);
    add_quad(tris, p001, p101, p111, p011, w_dir, rgb, mat_id);
}

fn point_triangle_dist_sq(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = Vec3::dot(ab, ap);
    let d2 = Vec3::dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return Vec3::dot(ap, ap);
    }

    let bp = p - b;
    let d3 = Vec3::dot(ab, bp);
    let d4 = Vec3::dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return Vec3::dot(bp, bp);
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        let diff = p - (a + ab * v);
        return Vec3::dot(diff, diff);
    }

    let cp = p - c;
    let d5 = Vec3::dot(ab, cp);
    let d6 = Vec3::dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return Vec3::dot(cp, cp);
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        let diff = p - (a + ac * w);
        return Vec3::dot(diff, diff);
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let diff = p - (b + (c - b) * w);
        return Vec3::dot(diff, diff);
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let diff = p - (a + ab * v + ac * w);
    Vec3::dot(diff, diff)
}

fn make_body_pose_from_pos_yaw(pos: Vec3, yaw_rad: f64) -> Mat4 {
    let c = yaw_rad.cos();
    let s = yaw_rad.sin();
    Mat4 {
        m: [
            c, -s, 0.0, pos.x,
            s,  c, 0.0, pos.y,
            0.0, 0.0, 1.0, pos.z,
            0.0, 0.0, 0.0, 1.0,
        ],
    }
}

pub fn load_house_spec(path: &str) -> Result<HouseSpec, String> {
    let root = parse_json_file(path)?;
    let ceiling_height_m = root.get("ceiling_height_m")?.as_number();
    let texture_difficulty = if root.has("texture_difficulty") {
        root.get("texture_difficulty")?.as_int()
    } else {
        1
    };
    let floor_color_rgb = if root.has("floor_color_rgb") {
        read_rgb(root.get("floor_color_rgb")?, [186, 152, 114])
    } else {
        [186, 152, 114]
    };
    let ceiling_color_rgb = if root.has("ceiling_color_rgb") {
        read_rgb(root.get("ceiling_color_rgb")?, [242, 242, 238])
    } else {
        [242, 242, 238]
    };

    let mut rooms = Vec::new();
    for rj in root.get("rooms")?.as_array() {
        let b = rj.get("bounds_xy_m")?.as_array();
        rooms.push(RoomSpec {
            id: rj.get("id")?.as_str().to_string(),
            name: rj.get("name")?.as_str().to_string(),
            bounds_xy_m: [
                b[0].as_number(),
                b[1].as_number(),
                b[2].as_number(),
                b[3].as_number(),
            ],
            floor_material: rj.get("floor_material")?.as_str().to_string(),
        });
    }

    let mut walls = Vec::new();
    for wj in root.get("walls")?.as_array() {
        let s = wj.get("start_xy_m")?.as_array();
        let e = wj.get("end_xy_m")?.as_array();
        let color_rgb = if wj.has("color_rgb") {
            read_rgb(wj.get("color_rgb")?, [235, 232, 224])
        } else {
            [235, 232, 224]
        };
        walls.push(WallSpec {
            id: wj.get("id")?.as_str().to_string(),
            start_xy_m: [s[0].as_number(), s[1].as_number()],
            end_xy_m: [e[0].as_number(), e[1].as_number()],
            thickness_m: wj.get("thickness_m")?.as_number(),
            height_m: if wj.has("height_m") {
                wj.get("height_m")?.as_number()
            } else {
                ceiling_height_m
            },
            material: wj.get("material")?.as_str().to_string(),
            color_rgb,
        });
    }

    let mut openings = Vec::new();
    for oj in root.get("openings")?.as_array() {
        let mat = if oj.has("material") {
            oj.get("material")?.as_str().to_string()
        } else {
            "open".to_string()
        };
        let fallback_rgb = if mat == "glass" {
            [148, 156, 166]
        } else {
            [130, 82, 48]
        };
        let color_rgb = if oj.has("color_rgb") {
            read_rgb(oj.get("color_rgb")?, fallback_rgb)
        } else {
            fallback_rgb
        };
        openings.push(OpeningSpec {
            id: oj.get("id")?.as_str().to_string(),
            wall_id: oj.get("wall_id")?.as_str().to_string(),
            kind: oj.get("kind")?.as_str().to_string(),
            offset_m: oj.get("offset_m")?.as_number(),
            width_m: oj.get("width_m")?.as_number(),
            sill_height_m: oj.get("sill_height_m")?.as_number(),
            height_m: oj.get("height_m")?.as_number(),
            material: mat,
            color_rgb,
        });
    }

    let mut obstacles = Vec::new();
    if root.has("obstacles") {
        for obj in root.get("obstacles")?.as_array() {
            let c = obj.get("center_xy_m")?.as_array();
            let sz = obj.get("size_xyz_m")?.as_array();
            let color_rgb = if obj.has("color_rgb") {
                read_rgb(obj.get("color_rgb")?, [150, 120, 95])
            } else {
                [150, 120, 95]
            };
            obstacles.push(ObstacleSpec {
                id: obj.get("id")?.as_str().to_string(),
                name: obj.get("name")?.as_str().to_string(),
                center_xy_m: [c[0].as_number(), c[1].as_number()],
                size_xyz_m: [sz[0].as_number(), sz[1].as_number(), sz[2].as_number()],
                yaw_rad: obj.get("yaw_rad")?.as_number(),
                material: obj.get("material")?.as_str().to_string(),
                color_rgb,
            });
        }
    }

    let mut lights = Vec::new();
    if root.has("lights") {
        for lj in root.get("lights")?.as_array() {
            let p = lj.get("position_xyz_m")?.as_array();
            let c = lj.get("color_rgb")?.as_array();
            lights.push(PointLight {
                id: lj.get("id")?.as_str().to_string(),
                position: Vec3::new(p[0].as_number(), p[1].as_number(), p[2].as_number()),
                intensity: lj.get("intensity")?.as_number(),
                color_rgb: [c[0].as_number(), c[1].as_number(), c[2].as_number()],
            });
        }
    }

    let fp = root.get("flight_path")?;
    let mut waypoints = Vec::new();
    if fp.has("waypoints_xyz_m") {
        for wp in fp.get("waypoints_xyz_m")?.as_array() {
            let a = wp.as_array();
            waypoints.push(Vec3::new(
                a[0].as_number(),
                a[1].as_number(),
                a[2].as_number(),
            ));
        }
    }
    let orbit_center_xy_m = if fp.has("orbit_center_xy_m") {
        let a = fp.get("orbit_center_xy_m")?.as_array();
        [a[0].as_number(), a[1].as_number()]
    } else {
        [2.5, 2.0]
    };
    let orbit_radius_xy_m = if fp.has("orbit_radius_xy_m") {
        let a = fp.get("orbit_radius_xy_m")?.as_array();
        [a[0].as_number(), a[1].as_number()]
    } else {
        [1.15, 0.85]
    };

    let spawn_pose_xyz_yaw = if fp.has("spawn_pose_xyz_yaw") {
        let sp = fp.get("spawn_pose_xyz_yaw")?.as_array();
        [
            sp[0].as_number(),
            sp[1].as_number(),
            sp[2].as_number(),
            sp[3].as_number(),
        ]
    } else {
        [1.05, 1.05, 0.08, 0.35]
    };
    let max_flight_time_s = if fp.has("max_flight_time_s") {
        fp.get("max_flight_time_s")?.as_number()
    } else {
        60.0
    };

    let flight_path = FlightPathSpec {
        mode: if fp.has("mode") {
            fp.get("mode")?.as_str().to_string()
        } else {
            "waypoints".to_string()
        },
        drone_radius_m: fp.get("drone_radius_m")?.as_number(),
        nominal_speed_mps: fp.get("nominal_speed_mps")?.as_number(),
        closed_loop: fp.get("closed_loop")?.as_bool(),
        num_frames: if fp.has("num_frames") {
            fp.get("num_frames")?.as_int().max(2) as usize
        } else {
            36
        },
        spawn_pose_xyz_yaw,
        max_flight_time_s,
        orbit_center_xy_m,
        orbit_radius_xy_m,
        base_height_m: if fp.has("base_height_m") {
            fp.get("base_height_m")?.as_number()
        } else {
            1.35
        },
        z_amplitude_m: if fp.has("z_amplitude_m") {
            fp.get("z_amplitude_m")?.as_number()
        } else {
            0.18
        },
        start_angle_rad: if fp.has("start_angle_rad") {
            fp.get("start_angle_rad")?.as_number()
        } else {
            -PI * 0.5
        },
        waypoints_xyz_m: waypoints,
    };

    Ok(HouseSpec {
        schema_version: root.get("schema_version")?.as_str().to_string(),
        house_id: root.get("house_id")?.as_str().to_string(),
        ceiling_height_m,
        texture_difficulty,
        floor_color_rgb,
        ceiling_color_rgb,
        rooms,
        walls,
        openings,
        obstacles,
        lights,
        flight_path,
    })
}

pub fn load_sensor_preset(path: &str) -> Result<SensorPreset, String> {
    let root = parse_json_file(path)?;
    let mut cameras = Vec::new();
    for cj in root.get("cameras")?.as_array() {
        let dj = cj.get("distortion")?;
        let tj = cj.get("T_body_from_cam")?.as_array();
        let mut mat = Mat4::identity();
        for (i, item) in tj.iter().take(16).enumerate() {
            mat.m[i] = item.as_number();
        }
        cameras.push(CameraPreset {
            id: cj.get("id")?.as_str().to_string(),
            width: cj.get("width")?.as_int() as usize,
            height: cj.get("height")?.as_int() as usize,
            rate_hz: cj.get("rate_hz")?.as_number(),
            hfov_deg: cj.get("hfov_deg")?.as_number(),
            pixel_noise_sigma: if cj.has("pixel_noise_sigma") {
                cj.get("pixel_noise_sigma")?.as_number()
            } else {
                0.0
            },
            distortion: DistortionCoeffs {
                k1: dj.get("k1")?.as_number(),
                k2: dj.get("k2")?.as_number(),
                p1: dj.get("p1")?.as_number(),
                p2: dj.get("p2")?.as_number(),
                k3: dj.get("k3")?.as_number(),
            },
            t_body_from_cam: mat,
        });
    }

    let mut ir_sensors = Vec::new();
    for irj in root.get("ir_sensors")?.as_array() {
        let pat = irj.get("ray_pattern")?;
        let ptype = pat.get("type")?.as_str();
        let mut rays = Vec::new();
        if ptype == "ring_360" {
            let orig = pat.get("origin_body")?.as_array();
            let o = Vec3::new(orig[0].as_number(), orig[1].as_number(), orig[2].as_number());
            let n = pat.get("num_beams")?.as_int() as usize;
            let elev_rad = if pat.has("elevation_deg") {
                pat.get("elevation_deg")?.as_number() * PI / 180.0
            } else {
                0.0
            };
            let ce = elev_rad.cos();
            let se = elev_rad.sin();
            for i in 0..n {
                let az = (2.0 * PI * (i as f64)) / (n as f64);
                let d = Vec3::new(ce * az.cos(), ce * az.sin(), se).normalized();
                rays.push(IrRayDef {
                    origin_body: o,
                    dir_body: d,
                });
            }
        } else if ptype == "explicit_rays" {
            for rj in pat.get("rays")?.as_array() {
                let orig = rj.get("origin_body")?.as_array();
                let dir = rj.get("dir_body")?.as_array();
                rays.push(IrRayDef {
                    origin_body: Vec3::new(
                        orig[0].as_number(),
                        orig[1].as_number(),
                        orig[2].as_number(),
                    ),
                    dir_body: Vec3::new(
                        dir[0].as_number(),
                        dir[1].as_number(),
                        dir[2].as_number(),
                    )
                    .normalized(),
                });
            }
        }

        ir_sensors.push(IrSensorPreset {
            id: irj.get("id")?.as_str().to_string(),
            kind: irj.get("kind")?.as_str().to_string(),
            rate_hz: irj.get("rate_hz")?.as_number(),
            min_range_m: irj.get("min_range_m")?.as_number(),
            max_range_m: irj.get("max_range_m")?.as_number(),
            range_noise_sigma_m: irj.get("range_noise_sigma_m")?.as_number(),
            grazing_dropout_deg: if irj.has("grazing_dropout_deg") {
                irj.get("grazing_dropout_deg")?.as_number()
            } else {
                82.0
            },
            glass_passthrough_prob: if irj.has("glass_passthrough_prob") {
                irj.get("glass_passthrough_prob")?.as_number()
            } else {
                0.85
            },
            rays,
        });
    }

    let imuj = root.get("imu")?;
    let imu = ImuPreset {
        rate_hz: imuj.get("rate_hz")?.as_number(),
        accel_noise_sigma_mps2: imuj.get("accel_noise_sigma_mps2")?.as_number(),
        gyro_noise_sigma_rps: imuj.get("gyro_noise_sigma_rps")?.as_number(),
        attitude_noise_sigma_rad: imuj.get("attitude_noise_sigma_rad")?.as_number(),
        odom_drift_rate_per_m: imuj.get("odom_drift_rate_per_m")?.as_number(),
    };

    Ok(SensorPreset {
        schema_version: root.get("schema_version")?.as_str().to_string(),
        preset_id: root.get("preset_id")?.as_str().to_string(),
        cameras,
        ir_sensors,
        imu,
    })
}

pub fn compile_house(spec: &HouseSpec) -> Result<CompiledHouse, String> {
    let mut tris = Vec::new();
    let mut compiled_openings = Vec::new();

    for room in &spec.rooms {
        let [x0, y0, x1, y1] = room.bounds_xy_m;
        add_quad(
            &mut tris,
            Vec3::new(x0, y0, 0.0),
            Vec3::new(x1, y0, 0.0),
            Vec3::new(x1, y1, 0.0),
            Vec3::new(x0, y1, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            spec.floor_color_rgb,
            MAT_FLOOR,
        );
        add_quad(
            &mut tris,
            Vec3::new(x0, y0, spec.ceiling_height_m),
            Vec3::new(x0, y1, spec.ceiling_height_m),
            Vec3::new(x1, y1, spec.ceiling_height_m),
            Vec3::new(x1, y0, spec.ceiling_height_m),
            Vec3::new(0.0, 0.0, -1.0),
            spec.ceiling_color_rgb,
            MAT_CEILING,
        );
    }

    for wall in &spec.walls {
        let start = Vec3::new(wall.start_xy_m[0], wall.start_xy_m[1], 0.0);
        let end = Vec3::new(wall.end_xy_m[0], wall.end_xy_m[1], 0.0);
        let delta = end - start;
        let len = delta.norm();
        if len <= 1e-6 {
            return Err(format!("Degenerate zero-length wall: {}", wall.id));
        }
        let u_dir = delta / len;
        let v_dir = Vec3::new(-u_dir.y, u_dir.x, 0.0);
        let w_dir = Vec3::new(0.0, 0.0, 1.0);
        let ht = wall.thickness_m * 0.5;
        let h = wall.height_m;

        let mut ops: Vec<&OpeningSpec> = spec
            .openings
            .iter()
            .filter(|o| o.wall_id == wall.id)
            .collect();
        ops.sort_by(|a, b| a.offset_m.total_cmp(&b.offset_m));

        let mut cursor = 0.0;
        for op in ops {
            let u0 = op.offset_m;
            let u1 = op.offset_m + op.width_m;
            let z0 = op.sill_height_m;
            let z1 = op.sill_height_m + op.height_m;

            if u0 < cursor - 1e-6 || u1 > len + 1e-6 || z0 < -1e-6 || z1 > h + 1e-6 {
                return Err(format!("Opening out of wall bounds or overlapping: {}", op.id));
            }

            if u0 > cursor + 1e-5 {
                add_local_box(
                    &mut tris, start, u_dir, v_dir, w_dir, cursor, u0, -ht, ht, 0.0, h,
                    wall.color_rgb, MAT_WALL,
                );
            }
            if z0 > 1e-5 {
                add_local_box(
                    &mut tris, start, u_dir, v_dir, w_dir, u0, u1, -ht, ht, 0.0, z0,
                    wall.color_rgb, MAT_WALL,
                );
            }
            if h - z1 > 1e-5 {
                add_local_box(
                    &mut tris, start, u_dir, v_dir, w_dir, u0, u1, -ht, ht, z1, h,
                    wall.color_rgb, MAT_WALL,
                );
            }

            let mut panel_thickness = 0.0;
            if op.material == "wood_door" {
                panel_thickness = 0.04;
                let fw = (op.width_m * 0.15).min(0.05);
                let frame_rgb = scale_rgb(op.color_rgb, 0.68);
                add_local_box(&mut tris, start, u_dir, v_dir, w_dir, u0, u0 + fw, -ht, ht, z0, z1, frame_rgb, MAT_FRAME);
                add_local_box(&mut tris, start, u_dir, v_dir, w_dir, u1 - fw, u1, -ht, ht, z0, z1, frame_rgb, MAT_FRAME);
                add_local_box(&mut tris, start, u_dir, v_dir, w_dir, u0 + fw, u1 - fw, -ht, ht, z1 - fw, z1, frame_rgb, MAT_FRAME);
                add_local_box(
                    &mut tris, start, u_dir, v_dir, w_dir,
                    u0 + fw, u1 - fw, -panel_thickness * 0.5, panel_thickness * 0.5,
                    z0, z1 - fw, op.color_rgb, MAT_WOOD_DOOR,
                );
                let hx = u1 - fw - 0.10;
                let hz = z0 + 1.00;
                let brass = [184, 152, 88];
                add_local_box(
                    &mut tris, start, u_dir, v_dir, w_dir,
                    hx - 0.02, hx + 0.02, -panel_thickness * 0.5 - 0.035, panel_thickness * 0.5 + 0.035,
                    hz - 0.06, hz + 0.06, brass, MAT_FRAME,
                );
            } else if op.material == "glass" {
                panel_thickness = 0.016;
                let fw = (op.width_m.min(op.height_m) * 0.15).min(0.05);
                let frame_rgb = scale_rgb(op.color_rgb, 0.62);
                add_local_box(&mut tris, start, u_dir, v_dir, w_dir, u0, u0 + fw, -ht, ht, z0, z1, frame_rgb, MAT_FRAME);
                add_local_box(&mut tris, start, u_dir, v_dir, w_dir, u1 - fw, u1, -ht, ht, z0, z1, frame_rgb, MAT_FRAME);
                add_local_box(&mut tris, start, u_dir, v_dir, w_dir, u0 + fw, u1 - fw, -ht, ht, z0, z0 + fw, frame_rgb, MAT_FRAME);
                add_local_box(&mut tris, start, u_dir, v_dir, w_dir, u0 + fw, u1 - fw, -ht, ht, z1 - fw, z1, frame_rgb, MAT_FRAME);
                let umid = 0.5 * (u0 + u1);
                let zmid = 0.5 * (z0 + z1);
                add_local_box(&mut tris, start, u_dir, v_dir, w_dir, umid - 0.018, umid + 0.018, -0.022, 0.022, z0 + fw, z1 - fw, frame_rgb, MAT_FRAME);
                add_local_box(&mut tris, start, u_dir, v_dir, w_dir, u0 + fw, u1 - fw, -0.022, 0.022, zmid - 0.018, zmid + 0.018, frame_rgb, MAT_FRAME);
                add_local_box(
                    &mut tris, start, u_dir, v_dir, w_dir,
                    u0 + fw, u1 - fw, -panel_thickness * 0.5, panel_thickness * 0.5,
                    z0 + fw, z1 - fw, op.color_rgb, MAT_GLASS,
                );
            }

            let pt_face = |u: f64, v: f64, z: f64| start + u_dir * u + v_dir * v + w_dir * z;
            compiled_openings.push(CompiledOpeningGt {
                spec: op.clone(),
                wall_normal: v_dir,
                panel_center_world: start + u_dir * (0.5 * (u0 + u1)) + w_dir * (0.5 * (z0 + z1)),
                panel_thickness_m: panel_thickness,
                inner_corners_plus: [
                    pt_face(u0, ht, z0),
                    pt_face(u1, ht, z0),
                    pt_face(u1, ht, z1),
                    pt_face(u0, ht, z1),
                ],
                inner_corners_minus: [
                    pt_face(u0, -ht, z0),
                    pt_face(u1, -ht, z0),
                    pt_face(u1, -ht, z1),
                    pt_face(u0, -ht, z1),
                ],
            });
            cursor = u1;
        }

        if len - cursor > 1e-5 {
            add_local_box(
                &mut tris, start, u_dir, v_dir, w_dir, cursor, len, -ht, ht, 0.0, h,
                wall.color_rgb, MAT_WALL,
            );
        }
    }

    for ob in &spec.obstacles {
        let c = ob.yaw_rad.cos();
        let s = ob.yaw_rad.sin();
        let u_dir = Vec3::new(c, s, 0.0);
        let v_dir = Vec3::new(-s, c, 0.0);
        let w_dir = Vec3::new(0.0, 0.0, 1.0);
        let origin = Vec3::new(ob.center_xy_m[0], ob.center_xy_m[1], 0.0);
        add_local_box(
            &mut tris,
            origin,
            u_dir,
            v_dir,
            w_dir,
            -ob.size_xyz_m[0] * 0.5,
            ob.size_xyz_m[0] * 0.5,
            -ob.size_xyz_m[1] * 0.5,
            ob.size_xyz_m[1] * 0.5,
            0.0,
            ob.size_xyz_m[2],
            ob.color_rgb,
            MAT_OBSTACLE,
        );
    }

    Ok(CompiledHouse {
        scene: BvhScene::build(tris),
        walls: spec.walls.clone(),
        openings: compiled_openings,
        ceiling_height_m: spec.ceiling_height_m,
    })
}

pub fn generate_trajectory(spec: &HouseSpec, rate_hz: f64) -> Result<Vec<TrajectorySample>, String> {
    let fp = &spec.flight_path;
    let dt = 1.0 / rate_hz.max(1e-3);

    if fp.mode == "orbit_inward" {
        let n = fp.num_frames.max(4);
        let cx = fp.orbit_center_xy_m[0];
        let cy = fp.orbit_center_xy_m[1];
        let rx = fp.orbit_radius_xy_m[0];
        let ry = fp.orbit_radius_xy_m[1];
        let z0 = fp.base_height_m;
        let za = fp.z_amplitude_m;
        let a0 = fp.start_angle_rad;

        let total = if fp.closed_loop { n + 1 } else { n };
        let mut samples = Vec::with_capacity(total);
        for k in 0..total {
            let frac = (k as f64) / (n as f64);
            let theta = a0 + 2.0 * PI * frac;
            let px = cx + rx * theta.cos();
            let py = cy + ry * theta.sin();
            let pz = z0 + za * (4.0 * PI * frac).sin();
            let yaw = (cy - py).atan2(cx - px);
            samples.push(TrajectorySample {
                seq: k,
                timestamp_s: (k as f64) * dt,
                t_world_from_body: make_body_pose_from_pos_yaw(Vec3::new(px, py, pz), yaw),
                yaw_rad: yaw,
            });
        }
        return Ok(samples);
    }

    if fp.waypoints_xyz_m.len() < 2 {
        return Err("Waypoint flight path requires at least 2 waypoints".to_string());
    }
    let mut total_len = 0.0;
    let mut cum_len = vec![0.0];
    for i in 1..fp.waypoints_xyz_m.len() {
        total_len += (fp.waypoints_xyz_m[i] - fp.waypoints_xyz_m[i - 1]).norm();
        cum_len.push(total_len);
    }
    let total_time = total_len / fp.nominal_speed_mps.max(0.1);
    let steps = (total_time * rate_hz).ceil().max(2.0) as usize;
    let mut samples = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let dist = total_len * ((k as f64) / (steps as f64));
        let mut seg = 0usize;
        while seg + 2 < cum_len.len() && cum_len[seg + 1] < dist {
            seg += 1;
        }
        let seg_len = (cum_len[seg + 1] - cum_len[seg]).max(1e-9);
        let alpha = ((dist - cum_len[seg]) / seg_len).clamp(0.0, 1.0);
        let a = fp.waypoints_xyz_m[seg];
        let b = fp.waypoints_xyz_m[seg + 1];
        let pos = a + (b - a) * alpha;
        let dir = (b - a).normalized();
        let yaw = dir.y.atan2(dir.x);
        samples.push(TrajectorySample {
            seq: k,
            timestamp_s: (k as f64) * dt,
            t_world_from_body: make_body_pose_from_pos_yaw(pos, yaw),
            yaw_rad: yaw,
        });
    }
    Ok(samples)
}

pub fn compute_min_clearance_m(compiled: &CompiledHouse, pos_world: Vec3) -> f64 {
    compute_min_clearance_filtered_m(compiled, pos_world, true)
}

pub fn compute_min_clearance_filtered_m(
    compiled: &CompiledHouse,
    pos_world: Vec3,
    include_floor: bool,
) -> f64 {
    let mut min_d2 = f64::INFINITY;
    for tri in compiled.scene.triangles() {
        if !include_floor && tri.material_id == MAT_FLOOR {
            continue;
        }
        let d2 = point_triangle_dist_sq(pos_world, tri.v0, tri.v1, tri.v2);
        if d2 < min_d2 {
            min_d2 = d2;
        }
    }
    min_d2.sqrt()
}

pub fn write_house_ply(path: &Path, tris: &[Triangle]) -> Result<(), String> {
    let mut out = String::new();
    out.push_str(&format!(
        "ply\nformat ascii 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nelement face {}\nproperty list uchar int vertex_indices\nend_header\n",
        tris.len() * 3,
        tris.len()
    ));
    for t in tris {
        for v in [t.v0, t.v1, t.v2] {
            out.push_str(&format!(
                "{:.6} {:.6} {:.6} {} {} {}\n",
                v.x, v.y, v.z, t.albedo[0], t.albedo[1], t.albedo[2]
            ));
        }
    }
    for i in 0..tris.len() {
        let base = i * 3;
        out.push_str(&format!("3 {} {} {}\n", base, base + 1, base + 2));
    }
    fs::write(path, out).map_err(|e| format!("Failed writing PLY {}: {}", path.display(), e))
}
