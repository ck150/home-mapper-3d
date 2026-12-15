#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "hm3d/math.hpp"

namespace hm3d {

struct Ray {
    Vec3 origin;
    Vec3 dir;  // unit direction
};

struct Triangle {
    Vec3 v0;
    Vec3 v1;
    Vec3 v2;
    Vec3 normal;
    std::array<uint8_t, 3> albedo{200, 200, 200};
    uint32_t material_id{0};
};

struct Hit {
    double t{std::numeric_limits<double>::infinity()};
    Vec3 position;
    Vec3 normal;
    std::array<uint8_t, 3> albedo{0, 0, 0};
    uint32_t material_id{0};
    size_t triangle_index{0};
};

struct Aabb {
    Vec3 min_pt{
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
    };
    Vec3 max_pt{
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
    };

    void expand(const Vec3& p);
    bool intersects(const Ray& ray, double t_min, double t_max) const;
};

// Unified CPU BVH scene accelerator shared by:
// - Milestone 1: CPU BVH Camera Raytracer + IR/ToF range sensors
// - Milestone 3: Camera FoV occlusion & multi-wall RF raycasting
class BvhScene {
public:
    void build(std::vector<Triangle> triangles);
    std::optional<Hit> intersect(
        const Ray& ray,
        double t_min = 1e-5,
        double t_max = 1e6,
        uint32_t skip_material_id = 0xFFFFFFFFu
    ) const;
    const std::vector<Triangle>& triangles() const { return triangles_; }

private:
    struct Node {
        Aabb bounds;
        int left{-1};
        int right{-1};
        size_t start{0};
        size_t count{0};
    };

    int build_node(std::vector<size_t>& indices, size_t start, size_t end);
    void intersect_node(
        int node_idx,
        const Ray& ray,
        double t_min,
        uint32_t skip_material_id,
        double& closest_t,
        std::optional<Hit>& best
    ) const;

    std::vector<Triangle> triangles_;
    std::vector<size_t> tri_indices_;
    std::vector<Node> nodes_;
};

}  // namespace hm3d
