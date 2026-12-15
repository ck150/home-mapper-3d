pub mod bvh;
pub mod drone_link;
pub mod house;
pub mod io;
pub mod json;
pub mod math;
pub mod pilot;
pub mod renderer;
pub mod rng;
pub mod sim_world;

#[cfg(test)]
mod tests {
    use crate::bvh::{BvhScene, Triangle};
    use crate::house::MAT_WALL;
    use crate::json::parse_json;
    use crate::math::{default_body_from_front_cam, Mat4, Vec3};
    use crate::renderer::{make_renderer, CameraIntrinsics, DistortionCoeffs, RenderOptions};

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
    fn brown_conrady_roundtrip() {
        let cam = CameraIntrinsics {
            width: 640,
            height: 480,
            fx: 293.2,
            fy: 293.2,
            cx: 320.0,
            cy: 240.0,
            distortion: DistortionCoeffs {
                k1: -0.08,
                k2: 0.015,
                p1: 0.001,
                p2: -0.001,
                k3: 0.0,
            },
        };
        for [x, y] in [[0.0, 0.0], [0.45, -0.32], [-0.75, 0.50], [0.82, 0.61]] {
            let d = cam.distort_normalized(x, y);
            let u = cam.undistort_normalized(d[0], d[1]);
            assert!(approx(u[0], x, 1e-8));
            assert!(approx(u[1], y, 1e-8));
        }
    }

    #[test]
    fn json_parser_basic() {
        let v = parse_json(r#"{"a": 1.5, "b": [true, false, null, "ok"], "c": {"x": -42}}"#)
            .expect("valid json");
        assert!(approx(v.get("a").unwrap().as_number(), 1.5, 1e-9));
        assert!(v.get("b").unwrap().as_array()[0].as_bool());
        assert!(v.get("b").unwrap().as_array()[2].is_null());
        assert_eq!(v.get("b").unwrap().as_array()[3].as_str(), "ok");
        assert_eq!(v.get("c").unwrap().get("x").unwrap().as_int(), -42);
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
                material_id: MAT_WALL,
            },
            Triangle {
                v0: Vec3::new(4.0, 0.0, 0.0),
                v1: Vec3::new(4.0, 4.0, 3.0),
                v2: Vec3::new(4.0, 0.0, 3.0),
                normal: Vec3::new(-1.0, 0.0, 0.0),
                albedo: [200, 180, 160],
                material_id: MAT_WALL,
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
            distortion: DistortionCoeffs::default(),
        };
        let opts = RenderOptions::default();
        let out1 = renderer.render(&scene, &cam, &t_wc, &opts);
        let out2 = renderer.render(&scene, &cam, &t_wc, &opts);

        assert_eq!(out1.rgb, out2.rgb);
        let center = 12 * 32 + 16;
        assert!(approx(out1.depth_m[center] as f64, 3.0, 1e-4));
    }
}
