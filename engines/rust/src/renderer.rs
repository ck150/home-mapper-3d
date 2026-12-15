use crate::bvh::{BvhScene, Hit, Ray};
use crate::house::{MAT_CEILING, MAT_FLOOR, MAT_GLASS, MAT_WALL, MAT_WOOD_DOOR};
use crate::math::{Mat4, Vec3};
use crate::rng::SplitMix64;

#[derive(Debug, Clone, Copy, Default)]
pub struct DistortionCoeffs {
    pub k1: f64,
    pub k2: f64,
    pub p1: f64,
    pub p2: f64,
    pub k3: f64,
}

impl DistortionCoeffs {
    pub fn is_zero(&self) -> bool {
        self.k1 == 0.0 && self.k2 == 0.0 && self.p1 == 0.0 && self.p2 == 0.0 && self.k3 == 0.0
    }
}

#[derive(Debug, Clone)]
pub struct PointLight {
    pub id: String,
    pub position: Vec3,
    pub intensity: f64,
    pub color_rgb: [f64; 3],
}

#[derive(Debug, Clone, Copy)]
pub struct CameraIntrinsics {
    pub width: usize,
    pub height: usize,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub distortion: DistortionCoeffs,
}

impl CameraIntrinsics {
    pub fn distort_normalized(&self, xn: f64, yn: f64) -> [f64; 2] {
        if self.distortion.is_zero() {
            return [xn, yn];
        }
        let r2 = xn * xn + yn * yn;
        let r4 = r2 * r2;
        let r6 = r4 * r2;
        let radial = 1.0 + self.distortion.k1 * r2 + self.distortion.k2 * r4 + self.distortion.k3 * r6;
        let xd = xn * radial
            + 2.0 * self.distortion.p1 * xn * yn
            + self.distortion.p2 * (r2 + 2.0 * xn * xn);
        let yd = yn * radial
            + self.distortion.p1 * (r2 + 2.0 * yn * yn)
            + 2.0 * self.distortion.p2 * xn * yn;
        [xd, yd]
    }

    pub fn undistort_normalized(&self, xd: f64, yd: f64) -> [f64; 2] {
        if self.distortion.is_zero() {
            return [xd, yd];
        }
        let mut xn = xd;
        let mut yn = yd;
        for _ in 0..10 {
            let r2 = xn * xn + yn * yn;
            let r4 = r2 * r2;
            let r6 = r4 * r2;
            let radial =
                1.0 + self.distortion.k1 * r2 + self.distortion.k2 * r4 + self.distortion.k3 * r6;
            let dx = 2.0 * self.distortion.p1 * xn * yn + self.distortion.p2 * (r2 + 2.0 * xn * xn);
            let dy = self.distortion.p1 * (r2 + 2.0 * yn * yn) + 2.0 * self.distortion.p2 * xn * yn;
            let next_x = (xd - dx) / radial;
            let next_y = (yd - dy) / radial;
            if (next_x - xn).abs() < 1e-11 && (next_y - yn).abs() < 1e-11 {
                xn = next_x;
                yn = next_y;
                break;
            }
            xn = next_x;
            yn = next_y;
        }
        [xn, yn]
    }

    pub fn project_cam_point(&self, p_cam: Vec3) -> [f64; 2] {
        let xn = p_cam.x / p_cam.z;
        let yn = p_cam.y / p_cam.z;
        let d = self.distort_normalized(xn, yn);
        [self.fx * d[0] + self.cx, self.fy * d[1] + self.cy]
    }
}

#[derive(Debug, Clone)]
pub struct RenderOptions {
    pub lights: Vec<PointLight>,
    pub texture_difficulty: i32,
    pub pixel_noise_sigma: f64,
    pub frame_seed: u64,
}

impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            lights: Vec::new(),
            texture_difficulty: 1,
            pixel_noise_sigma: 0.0,
            frame_seed: 0,
        }
    }
}

pub struct FrameOutput {
    pub width: usize,
    pub height: usize,
    pub rgb: Vec<u8>,
    pub depth_m: Vec<f32>,
}

/// Extensible renderer trait:
/// - Default backend: CpuBvhRaytracer (Option A)
/// - Future drop-in backend: CpuScanlineRasterizer (Option B)
pub trait CameraRenderer {
    fn name(&self) -> &'static str;
    fn render(
        &self,
        scene: &BvhScene,
        intrinsics: &CameraIntrinsics,
        t_world_from_cam: &Mat4,
        opts: &RenderOptions,
    ) -> FrameOutput;
}

fn evaluate_surface_albedo(hit: &Hit, texture_difficulty: i32) -> [f64; 3] {
    let mut r = (hit.albedo[0] as f64) / 255.0;
    let mut g = (hit.albedo[1] as f64) / 255.0;
    let mut b = (hit.albedo[2] as f64) / 255.0;

    let px = hit.position.x;
    let py = hit.position.y;
    let pz = hit.position.z;

    if hit.material_id == MAT_WALL {
        if pz < 0.09 {
            r = (r * 0.96 + 0.04).min(1.0);
            g = (g * 0.96 + 0.04).min(1.0);
            b = (b * 0.96 + 0.05).min(1.0);
        } else {
            let amp = if texture_difficulty == 0 {
                0.05
            } else if texture_difficulty == 1 {
                0.016
            } else {
                0.006
            };
            let g1 = (px * 41.3 + py * 37.7 + pz * 29.1).sin();
            let g2 = (px * 73.1 - py * 67.3 + pz * 53.9).cos();
            let g3 = ((px + py) * 113.7 - pz * 97.3).sin();
            let m = 1.0 + amp * ((g1 + g2 + g3) / 3.0);
            r *= m;
            g *= m;
            b *= m;
        }
    } else if hit.material_id == MAT_FLOOR {
        let plank_y = py.abs() % 0.18;
        let row_idx = (py / 0.18).floor() as i32;
        let plank_x = (px + 0.45 * (row_idx as f64)).abs() % 1.10;
        let mut m = 1.0 + 0.04 * (px * 12.0 + (row_idx as f64) * 2.1).sin();
        if plank_y < 0.006 || plank_x < 0.006 {
            m *= 0.82;
        }
        r *= m;
        g *= m;
        b *= m;
    } else if hit.material_id == MAT_WOOD_DOOR {
        let grain = 1.0 + 0.05 * ((px + py) * 45.0).sin() * (pz * 6.0).cos();
        r *= grain;
        g *= grain;
        b *= grain;
    } else if hit.material_id == MAT_GLASS {
        let grad = 0.92 + 0.14 * ((pz - 0.90) / 1.30).clamp(0.0, 1.0);
        r *= grad;
        g *= grad;
        b *= grad;
    }

    [r.clamp(0.0, 1.0), g.clamp(0.0, 1.0), b.clamp(0.0, 1.0)]
}

pub struct CpuBvhRaytracer;

impl CameraRenderer for CpuBvhRaytracer {
    fn name(&self) -> &'static str {
        "cpu_bvh_raytracer"
    }

    fn render(
        &self,
        scene: &BvhScene,
        intrinsics: &CameraIntrinsics,
        t_world_from_cam: &Mat4,
        opts: &RenderOptions,
    ) -> FrameOutput {
        let num_pixels = intrinsics.width * intrinsics.height;
        let mut rgb = vec![24u8; num_pixels * 3];
        let mut depth_m = vec![f32::NAN; num_pixels];

        let cam_origin = t_world_from_cam.transform_point(Vec3::new(0.0, 0.0, 0.0));
        let default_lights = vec![PointLight {
            id: "default".to_string(),
            position: Vec3::new(2.5, 2.0, 2.55),
            intensity: 1.0,
            color_rgb: [1.0, 0.98, 0.95],
        }];
        let lights: &[PointLight] = if opts.lights.is_empty() {
            &default_lights
        } else {
            &opts.lights
        };

        let render_row = |v: usize, row_rgb: &mut [u8], row_depth: &mut [f32]| {
            let mut row_rng =
                SplitMix64::new(opts.frame_seed ^ ((v as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)));
            for u in 0..intrinsics.width {
                let xd = (u as f64 + 0.5 - intrinsics.cx) / intrinsics.fx;
                let yd = (v as f64 + 0.5 - intrinsics.cy) / intrinsics.fy;
                let und = intrinsics.undistort_normalized(xd, yd);
                let dir_cam = Vec3::new(und[0], und[1], 1.0).normalized();
                let dir_world = t_world_from_cam.transform_dir(dir_cam).normalized();

                let hit = match scene.intersect(
                    &Ray {
                        origin: cam_origin,
                        dir: dir_world,
                    },
                    1e-5,
                    1e6,
                ) {
                    Some(h) => h,
                    None => continue,
                };

                row_depth[u] = (hit.t * dir_cam.z) as f32;

                let mut n = hit.normal.normalized();
                if Vec3::dot(n, dir_world) > 0.0 {
                    n = n * -1.0;
                }

                let alb = evaluate_surface_albedo(&hit, opts.texture_difficulty);
                let base_ambient = if hit.material_id == MAT_CEILING {
                    0.72
                } else {
                    0.46
                };
                let mut lr = base_ambient;
                let mut lg = base_ambient;
                let mut lb = base_ambient;

                for light in lights {
                    let to_light = light.position - hit.position;
                    let dist = to_light.norm();
                    if dist < 1e-6 {
                        continue;
                    }
                    let ldir = to_light / dist;
                    let ndotl = Vec3::dot(n, ldir).max(0.0);
                    if ndotl <= 0.0 {
                        continue;
                    }
                    let shadow_ray = Ray {
                        origin: hit.position + n * 1e-3,
                        dir: ldir,
                    };
                    let vis = if scene.intersect(&shadow_ray, 1e-4, dist - 1e-3).is_some() {
                        0.25
                    } else {
                        1.0
                    };
                    let atten = light.intensity / (1.0 + 0.045 * dist * dist);
                    let contrib = vis * atten * ndotl * 0.72;
                    lr += contrib * light.color_rgb[0];
                    lg += contrib * light.color_rgb[1];
                    lb += contrib * light.color_rgb[2];
                }

                let mut rr = alb[0] * lr.min(1.15);
                let mut gg = alb[1] * lg.min(1.15);
                let mut bb = alb[2] * lb.min(1.15);

                if opts.pixel_noise_sigma > 0.0 {
                    rr += row_rng.next_normal() * opts.pixel_noise_sigma;
                    gg += row_rng.next_normal() * opts.pixel_noise_sigma;
                    bb += row_rng.next_normal() * opts.pixel_noise_sigma;
                }

                row_rgb[u * 3] = (rr * 255.0).clamp(0.0, 255.0) as u8;
                row_rgb[u * 3 + 1] = (gg * 255.0).clamp(0.0, 255.0) as u8;
                row_rgb[u * 3 + 2] = (bb * 255.0).clamp(0.0, 255.0) as u8;
            }
        };

        let num_threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .min(intrinsics.height.max(1));

        if num_threads <= 1 || intrinsics.height < 32 {
            for v in 0..intrinsics.height {
                let r_start = v * intrinsics.width * 3;
                let d_start = v * intrinsics.width;
                render_row(
                    v,
                    &mut rgb[r_start..r_start + intrinsics.width * 3],
                    &mut depth_m[d_start..d_start + intrinsics.width],
                );
            }
        } else {
            let rows_per_chunk = intrinsics.height.div_ceil(num_threads);
            let rgb_chunk_len = rows_per_chunk * intrinsics.width * 3;
            let depth_chunk_len = rows_per_chunk * intrinsics.width;
            std::thread::scope(|s| {
                for (chunk_idx, (rgb_chunk, depth_chunk)) in rgb
                    .chunks_mut(rgb_chunk_len)
                    .zip(depth_m.chunks_mut(depth_chunk_len))
                    .enumerate()
                {
                    let v_base = chunk_idx * rows_per_chunk;
                    let w = intrinsics.width;
                    s.spawn(move || {
                        let local_rows = depth_chunk.len() / w;
                        for lv in 0..local_rows {
                            render_row(
                                v_base + lv,
                                &mut rgb_chunk[lv * w * 3..(lv + 1) * w * 3],
                                &mut depth_chunk[lv * w..(lv + 1) * w],
                            );
                        }
                    });
                }
            });
        }

        FrameOutput {
            width: intrinsics.width,
            height: intrinsics.height,
            rgb,
            depth_m,
        }
    }
}

pub fn make_renderer(backend_name: &str) -> Result<Box<dyn CameraRenderer>, String> {
    match backend_name {
        "cpu_bvh_raytracer" => Ok(Box::new(CpuBvhRaytracer)),
        other => Err(format!("Unsupported renderer backend: {}", other)),
    }
}
