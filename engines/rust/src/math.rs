use std::ops::{Add, Div, Mul, Sub};

#[derive(Debug, Clone, Copy, Default)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    pub fn dot(a: Vec3, b: Vec3) -> f64 {
        a.x * b.x + a.y * b.y + a.z * b.z
    }

    pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
        Vec3::new(
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x,
        )
    }

    pub fn norm(self) -> f64 {
        Self::dot(self, self).sqrt()
    }

    pub fn normalized(self) -> Vec3 {
        let n = self.norm();
        if n > 1e-12 {
            self / n
        } else {
            Vec3::new(0.0, 0.0, 0.0)
        }
    }
}

impl Add for Vec3 {
    type Output = Vec3;
    fn add(self, rhs: Vec3) -> Vec3 {
        Vec3::new(self.x + rhs.x, self.y + rhs.y, self.z + rhs.z)
    }
}

impl Sub for Vec3 {
    type Output = Vec3;
    fn sub(self, rhs: Vec3) -> Vec3 {
        Vec3::new(self.x - rhs.x, self.y - rhs.y, self.z - rhs.z)
    }
}

impl Mul<f64> for Vec3 {
    type Output = Vec3;
    fn mul(self, s: f64) -> Vec3 {
        Vec3::new(self.x * s, self.y * s, self.z * s)
    }
}

impl Div<f64> for Vec3 {
    type Output = Vec3;
    fn div(self, s: f64) -> Vec3 {
        Vec3::new(self.x / s, self.y / s, self.z / s)
    }
}

/// Row-major 4x4 rigid SE(3) matrix: T_A_from_B
#[derive(Debug, Clone, Copy)]
pub struct Mat4 {
    pub m: [f64; 16],
}

impl Mat4 {
    pub const fn identity() -> Self {
        Self {
            m: [
                1.0, 0.0, 0.0, 0.0,
                0.0, 1.0, 0.0, 0.0,
                0.0, 0.0, 1.0, 0.0,
                0.0, 0.0, 0.0, 1.0,
            ],
        }
    }

    pub fn at(&self, r: usize, c: usize) -> f64 {
        self.m[r * 4 + c]
    }

    pub fn set(&mut self, r: usize, c: usize, val: f64) {
        self.m[r * 4 + c] = val;
    }

    pub fn transform_point(&self, p: Vec3) -> Vec3 {
        Vec3::new(
            self.at(0, 0) * p.x + self.at(0, 1) * p.y + self.at(0, 2) * p.z + self.at(0, 3),
            self.at(1, 0) * p.x + self.at(1, 1) * p.y + self.at(1, 2) * p.z + self.at(1, 3),
            self.at(2, 0) * p.x + self.at(2, 1) * p.y + self.at(2, 2) * p.z + self.at(2, 3),
        )
    }

    pub fn transform_dir(&self, d: Vec3) -> Vec3 {
        Vec3::new(
            self.at(0, 0) * d.x + self.at(0, 1) * d.y + self.at(0, 2) * d.z,
            self.at(1, 0) * d.x + self.at(1, 1) * d.y + self.at(1, 2) * d.z,
            self.at(2, 0) * d.x + self.at(2, 1) * d.y + self.at(2, 2) * d.z,
        )
    }

    pub fn mul(&self, b: &Mat4) -> Mat4 {
        let mut out = Mat4::identity();
        for r in 0..4 {
            for c in 0..4 {
                let mut sum = 0.0;
                for k in 0..4 {
                    sum += self.at(r, k) * b.at(k, c);
                }
                out.set(r, c, sum);
            }
        }
        out
    }

    pub fn inverse_se3(&self) -> Mat4 {
        let mut inv = Mat4::identity();
        for r in 0..3 {
            for c in 0..3 {
                inv.set(r, c, self.at(c, r));
            }
        }
        let t = Vec3::new(self.at(0, 3), self.at(1, 3), self.at(2, 3));
        let rt = inv.transform_dir(t);
        inv.set(0, 3, -rt.x);
        inv.set(1, 3, -rt.y);
        inv.set(2, 3, -rt.z);
        inv
    }
}

/// Standard front camera mount: OpenCV Camera (+X right, +Y down, +Z forward)
/// in Drone Body FLU (+X forward, +Y left, +Z up).
pub fn default_body_from_front_cam(offset_body: Vec3) -> Mat4 {
    Mat4 {
        m: [
             0.0,  0.0, 1.0, offset_body.x,
            -1.0,  0.0, 0.0, offset_body.y,
             0.0, -1.0, 0.0, offset_body.z,
             0.0,  0.0, 0.0, 1.0,
        ],
    }
}
