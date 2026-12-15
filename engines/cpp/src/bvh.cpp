#include "hm3d/bvh.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace hm3d {

void Aabb::expand(const Vec3& p) {
    min_pt.x = std::min(min_pt.x, p.x);
    min_pt.y = std::min(min_pt.y, p.y);
    min_pt.z = std::min(min_pt.z, p.z);
    max_pt.x = std::max(max_pt.x, p.x);
    max_pt.y = std::max(max_pt.y, p.y);
    max_pt.z = std::max(max_pt.z, p.z);
}

bool Aabb::intersects(const Ray& ray, double t_min, double t_max) const {
    const double origin[3] = {ray.origin.x, ray.origin.y, ray.origin.z};
    const double dir[3] = {ray.dir.x, ray.dir.y, ray.dir.z};
    const double bmin[3] = {min_pt.x, min_pt.y, min_pt.z};
    const double bmax[3] = {max_pt.x, max_pt.y, max_pt.z};

    for (int axis = 0; axis < 3; ++axis) {
        if (std::abs(dir[axis]) < 1e-12) {
            if (origin[axis] < bmin[axis] || origin[axis] > bmax[axis]) {
                return false;
            }
            continue;
        }
        const double inv_d = 1.0 / dir[axis];
        double t0 = (bmin[axis] - origin[axis]) * inv_d;
        double t1 = (bmax[axis] - origin[axis]) * inv_d;
        if (inv_d < 0.0) {
            std::swap(t0, t1);
        }
        t_min = std::max(t_min, t0);
        t_max = std::min(t_max, t1);
        if (t_max < t_min) {
            return false;
        }
    }
    return true;
}

namespace {

std::optional<double> intersect_triangle(const Triangle& tri, const Ray& ray, double t_min, double t_max) {
    constexpr double kEps = 1e-9;
    const Vec3 e1 = tri.v1 - tri.v0;
    const Vec3 e2 = tri.v2 - tri.v0;
    const Vec3 pvec = Vec3::cross(ray.dir, e2);
    const double det = Vec3::dot(e1, pvec);
    if (std::abs(det) < kEps) {
        return std::nullopt;
    }
    const double inv_det = 1.0 / det;
    const Vec3 tvec = ray.origin - tri.v0;
    const double u = Vec3::dot(tvec, pvec) * inv_det;
    if (u < 0.0 || u > 1.0) {
        return std::nullopt;
    }
    const Vec3 qvec = Vec3::cross(tvec, e1);
    const double v = Vec3::dot(ray.dir, qvec) * inv_det;
    if (v < 0.0 || (u + v) > 1.0) {
        return std::nullopt;
    }
    const double t = Vec3::dot(e2, qvec) * inv_det;
    if (t < t_min || t > t_max) {
        return std::nullopt;
    }
    return t;
}

Vec3 triangle_centroid(const Triangle& tri) {
    return (tri.v0 + tri.v1 + tri.v2) / 3.0;
}

}  // namespace

void BvhScene::build(std::vector<Triangle> triangles) {
    triangles_ = std::move(triangles);
    tri_indices_.resize(triangles_.size());
    std::iota(tri_indices_.begin(), tri_indices_.end(), 0);
    nodes_.clear();
    if (!triangles_.empty()) {
        nodes_.reserve(triangles_.size() * 2);
        build_node(tri_indices_, 0, tri_indices_.size());
    }
}

int BvhScene::build_node(std::vector<size_t>& indices, size_t start, size_t end) {
    const int node_idx = static_cast<int>(nodes_.size());
    nodes_.push_back(Node{});

    Aabb bounds;
    Aabb centroid_bounds;
    for (size_t i = start; i < end; ++i) {
        const Triangle& tri = triangles_[indices[i]];
        bounds.expand(tri.v0);
        bounds.expand(tri.v1);
        bounds.expand(tri.v2);
        centroid_bounds.expand(triangle_centroid(tri));
    }
    nodes_[static_cast<size_t>(node_idx)].bounds = bounds;

    const size_t count = end - start;
    if (count <= 4) {
        nodes_[static_cast<size_t>(node_idx)].start = start;
        nodes_[static_cast<size_t>(node_idx)].count = count;
        return node_idx;
    }

    const Vec3 extent = centroid_bounds.max_pt - centroid_bounds.min_pt;
    int axis = 0;
    if (extent.y > extent.x && extent.y >= extent.z) {
        axis = 1;
    } else if (extent.z > extent.x && extent.z > extent.y) {
        axis = 2;
    }

    const size_t mid = start + count / 2;
    std::nth_element(
        indices.begin() + static_cast<std::ptrdiff_t>(start),
        indices.begin() + static_cast<std::ptrdiff_t>(mid),
        indices.begin() + static_cast<std::ptrdiff_t>(end),
        [&](size_t a, size_t b) {
            const Vec3 ca = triangle_centroid(triangles_[a]);
            const Vec3 cb = triangle_centroid(triangles_[b]);
            if (axis == 0) return ca.x < cb.x;
            if (axis == 1) return ca.y < cb.y;
            return ca.z < cb.z;
        }
    );

    const int left = build_node(indices, start, mid);
    const int right = build_node(indices, mid, end);
    nodes_[static_cast<size_t>(node_idx)].left = left;
    nodes_[static_cast<size_t>(node_idx)].right = right;
    return node_idx;
}

std::optional<Hit> BvhScene::intersect(
    const Ray& ray,
    double t_min,
    double t_max,
    uint32_t skip_material_id
) const {
    if (nodes_.empty()) {
        return std::nullopt;
    }
    double closest_t = t_max;
    std::optional<Hit> best;
    intersect_node(0, ray, t_min, skip_material_id, closest_t, best);
    return best;
}

void BvhScene::intersect_node(
    int node_idx,
    const Ray& ray,
    double t_min,
    uint32_t skip_material_id,
    double& closest_t,
    std::optional<Hit>& best
) const {
    const Node& node = nodes_[static_cast<size_t>(node_idx)];
    if (!node.bounds.intersects(ray, t_min, closest_t)) {
        return;
    }
    if (node.left == -1 && node.right == -1) {
        for (size_t i = node.start; i < node.start + node.count; ++i) {
            const size_t tri_idx = tri_indices_[i];
            const Triangle& tri = triangles_[tri_idx];
            if (tri.material_id == skip_material_id) {
                continue;
            }
            const auto t_opt = intersect_triangle(tri, ray, t_min, closest_t);
            if (t_opt.has_value()) {
                closest_t = *t_opt;
                Hit hit;
                hit.t = *t_opt;
                hit.position = ray.origin + ray.dir * hit.t;
                hit.normal = tri.normal;
                hit.albedo = tri.albedo;
                hit.material_id = tri.material_id;
                hit.triangle_index = tri_idx;
                best = hit;
            }
        }
        return;
    }
    if (node.left != -1) {
        intersect_node(node.left, ray, t_min, skip_material_id, closest_t, best);
    }
    if (node.right != -1) {
        intersect_node(node.right, ray, t_min, skip_material_id, closest_t, best);
    }
}

}  // namespace hm3d
