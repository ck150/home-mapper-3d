use crate::bvh::{BvhScene, Ray};
use crate::math::{Mat4, Vec3};

#[derive(Debug, Clone, Copy)]
pub struct CameraIntrinsics {
    pub width: usize,
    pub height: usize,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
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
    ) -> FrameOutput;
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
    ) -> FrameOutput {
        let num_pixels = intrinsics.width * intrinsics.height;
        let mut rgb = vec![24u8; num_pixels * 3];
        let mut depth_m = vec![f32::NAN; num_pixels];

        let cam_origin = t_world_from_cam.transform_point(Vec3::new(0.0, 0.0, 0.0));
        let key_light_dir = Vec3::new(0.35, 0.45, 0.82).normalized();

        for v in 0..intrinsics.height {
            for u in 0..intrinsics.width {
                let x_c = (u as f64 + 0.5 - intrinsics.cx) / intrinsics.fx;
                let y_c = (v as f64 + 0.5 - intrinsics.cy) / intrinsics.fy;
                let dir_cam = Vec3::new(x_c, y_c, 1.0).normalized();
                let dir_world = t_world_from_cam.transform_dir(dir_cam).normalized();

                let idx = v * intrinsics.width + u;
                if let Some(hit) = scene.intersect(
                    &Ray {
                        origin: cam_origin,
                        dir: dir_world,
                    },
                    1e-5,
                    1e6,
                ) {
                    depth_m[idx] = (hit.t * dir_cam.z) as f32;
                    let ndotl = Vec3::dot(hit.normal.normalized(), key_light_dir).abs();
                    let shade = (0.28 + 0.72 * ndotl).clamp(0.0, 1.0);
                    rgb[idx * 3] = ((hit.albedo[0] as f64) * shade).clamp(0.0, 255.0) as u8;
                    rgb[idx * 3 + 1] = ((hit.albedo[1] as f64) * shade).clamp(0.0, 255.0) as u8;
                    rgb[idx * 3 + 2] = ((hit.albedo[2] as f64) * shade).clamp(0.0, 255.0) as u8;
                }
            }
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
