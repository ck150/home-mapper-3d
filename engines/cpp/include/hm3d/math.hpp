#pragma once

#include <array>
#include <cmath>

namespace hm3d {

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};

    constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    constexpr Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }

    static constexpr double dot(const Vec3& a, const Vec3& b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    static constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
        return {
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x,
        };
    }

    double norm() const { return std::sqrt(dot(*this, *this)); }

    Vec3 normalized() const {
        const double n = norm();
        return n > 1e-12 ? (*this / n) : Vec3{0.0, 0.0, 0.0};
    }
};

// Row-major 4x4 rigid SE(3) matrix: T_A_from_B
struct Mat4 {
    std::array<double, 16> m{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0
    };

    static Mat4 identity() { return Mat4{}; }

    double& at(int r, int c) { return m[static_cast<size_t>(r * 4 + c)]; }
    double at(int r, int c) const { return m[static_cast<size_t>(r * 4 + c)]; }

    Vec3 transform_point(const Vec3& p) const {
        return {
            at(0, 0) * p.x + at(0, 1) * p.y + at(0, 2) * p.z + at(0, 3),
            at(1, 0) * p.x + at(1, 1) * p.y + at(1, 2) * p.z + at(1, 3),
            at(2, 0) * p.x + at(2, 1) * p.y + at(2, 2) * p.z + at(2, 3),
        };
    }

    Vec3 transform_dir(const Vec3& d) const {
        return {
            at(0, 0) * d.x + at(0, 1) * d.y + at(0, 2) * d.z,
            at(1, 0) * d.x + at(1, 1) * d.y + at(1, 2) * d.z,
            at(2, 0) * d.x + at(2, 1) * d.y + at(2, 2) * d.z,
        };
    }

    Mat4 operator*(const Mat4& b) const {
        Mat4 out;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                double sum = 0.0;
                for (int k = 0; k < 4; ++k) {
                    sum += at(r, k) * b.at(k, c);
                }
                out.at(r, c) = sum;
            }
        }
        return out;
    }

    // Exact inverse for rigid SE(3) transforms: [R^T, -R^T * t]
    Mat4 inverse_se3() const {
        Mat4 inv = Mat4::identity();
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                inv.at(r, c) = at(c, r);
            }
        }
        const Vec3 t{at(0, 3), at(1, 3), at(2, 3)};
        const Vec3 rt = inv.transform_dir(t);
        inv.at(0, 3) = -rt.x;
        inv.at(1, 3) = -rt.y;
        inv.at(2, 3) = -rt.z;
        return inv;
    }
};

// Standard front camera mount: Camera (+X right, +Y down, +Z forward)
// expressed in Drone Body FLU (+X forward, +Y left, +Z up).
inline Mat4 default_body_from_front_cam(const Vec3& offset_body = {0.08, 0.0, 0.02}) {
    Mat4 t = Mat4::identity();
    t.m = {
         0.0,  0.0, 1.0, offset_body.x,
        -1.0,  0.0, 0.0, offset_body.y,
         0.0, -1.0, 0.0, offset_body.z,
         0.0,  0.0, 0.0, 1.0
    };
    return t;
}

}  // namespace hm3d
