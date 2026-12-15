pub mod bvh;
pub mod io;
pub mod math;
pub mod renderer;

#[cfg(test)]
mod tests {
    use crate::bvh::{BvhScene, Triangle};
    use crate::math::{default_body_from_front_cam, Mat4, Vec3};
    use crate::renderer::{make_renderer, CameraIntrinsics};

    fn approx(a: f64, b: f64, eps: f64) -> bool {
        (a - b).abs() <= eps
    }

    #[test]
    fn se3_inverse_and_camera_frame() {
        let mut t_wb = Mat4::identity();
        t_wb.set(0, 3, 2.0);
        t_wb.set(1, 3, 3.5);
        t_wb.set(2, 3, 1.2);

        let t_bc = default_body_from_front_cam(Vec3::new(0.1, 0.0, 0.0));
        let t_wc = t_wb.mul(&t_bc);
        let t_cw = t_wc.inverse_se3();

        let p_world = t_wc.transform_point(Vec3::new(0.0, 0.0, 3.0));
        assert!(approx(p_world.x, 5.1, 1e-6));
        assert!(approx(p_world.y, 3.5, 1e-6));
        assert!(approx(p_world.z, 1.2, 1e-6));

        let p_cam_back = t_cw.transform_point(p_world);
        assert!(approx(p_cam_back.x, 0.0, 1e-6));
        assert!(approx(p_cam_back.y, 0.0, 1e-6));
        assert!(approx(p_cam_back.z, 3.0, 1e-6));
    }

    #[test]
    fn bvh_and_renderer_exact_depth() {
        let tris = vec![
            Triangle {
                v0: Vec3::new(4.0, 0.0, 0.0),
                v1: Vec3::new(4.0, 4.0, 0.0),
                v2: Vec3::new(4.0, 4.0, 3.0),
                normal: Vec3::new(-1.0, 0.0, 0.0),
                albedo: [200, 180, 160],
                material_id: 1,
            },
            Triangle {
                v0: Vec3::new(4.0, 0.0, 0.0),
                v1: Vec3::new(4.0, 4.0, 3.0),
                v2: Vec3::new(4.0, 0.0, 3.0),
                normal: Vec3::new(-1.0, 0.0, 0.0),
                albedo: [200, 180, 160],
                material_id: 1,
            },
        ];
        let scene = BvhScene::build(tris);

        let mut t_wb = Mat4::identity();
        t_wb.set(0, 3, 1.0);
        t_wb.set(1, 3, 2.0);
        t_wb.set(2, 3, 1.5);
        let t_wc = t_wb.mul(&default_body_from_front_cam(Vec3::new(0.0, 0.0, 0.0)));

        let renderer = make_renderer("cpu_bvh_raytracer").expect("valid renderer");
        let cam = CameraIntrinsics {
            width: 32,
            height: 24,
            fx: 20.0,
            fy: 20.0,
            cx: 16.0,
            cy: 12.0,
        };
        let out1 = renderer.render(&scene, &cam, &t_wc);
        let out2 = renderer.render(&scene, &cam, &t_wc);

        assert_eq!(out1.rgb, out2.rgb);
        let center = 12 * 32 + 16;
        assert!(approx(out1.depth_m[center] as f64, 3.0, 1e-4));
    }
}
