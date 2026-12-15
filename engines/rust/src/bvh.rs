use crate::math::Vec3;

#[derive(Debug, Clone, Copy)]
pub struct Ray {
    pub origin: Vec3,
    pub dir: Vec3,
}

#[derive(Debug, Clone, Copy)]
pub struct Triangle {
    pub v0: Vec3,
    pub v1: Vec3,
    pub v2: Vec3,
    pub normal: Vec3,
    pub albedo: [u8; 3],
    pub material_id: u32,
}

impl Triangle {
    fn centroid(&self) -> Vec3 {
        (self.v0 + self.v1 + self.v2) / 3.0
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Hit {
    pub t: f64,
    pub position: Vec3,
    pub normal: Vec3,
    pub albedo: [u8; 3],
    pub material_id: u32,
    pub triangle_index: usize,
}

#[derive(Debug, Clone, Copy)]
pub struct Aabb {
    pub min_pt: Vec3,
    pub max_pt: Vec3,
}

impl Aabb {
    pub fn empty() -> Self {
        Self {
            min_pt: Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            max_pt: Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
        }
    }

    pub fn expand(&mut self, p: Vec3) {
        self.min_pt.x = self.min_pt.x.min(p.x);
        self.min_pt.y = self.min_pt.y.min(p.y);
        self.min_pt.z = self.min_pt.z.min(p.z);
        self.max_pt.x = self.max_pt.x.max(p.x);
        self.max_pt.y = self.max_pt.y.max(p.y);
        self.max_pt.z = self.max_pt.z.max(p.z);
    }

    pub fn intersects(&self, ray: &Ray, mut t_min: f64, mut t_max: f64) -> bool {
        let origin = [ray.origin.x, ray.origin.y, ray.origin.z];
        let dir = [ray.dir.x, ray.dir.y, ray.dir.z];
        let bmin = [self.min_pt.x, self.min_pt.y, self.min_pt.z];
        let bmax = [self.max_pt.x, self.max_pt.y, self.max_pt.z];

        for axis in 0..3 {
            if dir[axis].abs() < 1e-12 {
                if origin[axis] < bmin[axis] || origin[axis] > bmax[axis] {
                    return false;
                }
                continue;
            }
            let inv_d = 1.0 / dir[axis];
            let mut t0 = (bmin[axis] - origin[axis]) * inv_d;
            let mut t1 = (bmax[axis] - origin[axis]) * inv_d;
            if inv_d < 0.0 {
                std::mem::swap(&mut t0, &mut t1);
            }
            t_min = t_min.max(t0);
            t_max = t_max.min(t1);
            if t_max < t_min {
                return false;
            }
        }
        true
    }
}

struct Node {
    bounds: Aabb,
    left: Option<usize>,
    right: Option<usize>,
    start: usize,
    count: usize,
}

pub struct BvhScene {
    triangles: Vec<Triangle>,
    tri_indices: Vec<usize>,
    nodes: Vec<Node>,
}

fn intersect_triangle(tri: &Triangle, ray: &Ray, t_min: f64, t_max: f64) -> Option<f64> {
    const EPS: f64 = 1e-9;
    let e1 = tri.v1 - tri.v0;
    let e2 = tri.v2 - tri.v0;
    let pvec = Vec3::cross(ray.dir, e2);
    let det = Vec3::dot(e1, pvec);
    if det.abs() < EPS {
        return None;
    }
    let inv_det = 1.0 / det;
    let tvec = ray.origin - tri.v0;
    let u = Vec3::dot(tvec, pvec) * inv_det;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let qvec = Vec3::cross(tvec, e1);
    let v = Vec3::dot(ray.dir, qvec) * inv_det;
    if v < 0.0 || (u + v) > 1.0 {
        return None;
    }
    let t = Vec3::dot(e2, qvec) * inv_det;
    if t < t_min || t > t_max {
        return None;
    }
    Some(t)
}

impl BvhScene {
    pub fn build(triangles: Vec<Triangle>) -> Self {
        let mut tri_indices: Vec<usize> = (0..triangles.len()).collect();
        let mut nodes = Vec::with_capacity(triangles.len() * 2);
        if !triangles.is_empty() {
            Self::build_node(&triangles, &mut tri_indices, &mut nodes, 0, triangles.len());
        }
        Self {
            triangles,
            tri_indices,
            nodes,
        }
    }

    pub fn triangles(&self) -> &[Triangle] {
        &self.triangles
    }

    fn build_node(
        triangles: &[Triangle],
        indices: &mut [usize],
        nodes: &mut Vec<Node>,
        start: usize,
        end: usize,
    ) -> usize {
        let node_idx = nodes.len();
        nodes.push(Node {
            bounds: Aabb::empty(),
            left: None,
            right: None,
            start: 0,
            count: 0,
        });

        let mut bounds = Aabb::empty();
        let mut centroid_bounds = Aabb::empty();
        for &idx in &indices[start..end] {
            let tri = &triangles[idx];
            bounds.expand(tri.v0);
            bounds.expand(tri.v1);
            bounds.expand(tri.v2);
            centroid_bounds.expand(tri.centroid());
        }
        nodes[node_idx].bounds = bounds;

        let count = end - start;
        if count <= 4 {
            nodes[node_idx].start = start;
            nodes[node_idx].count = count;
            return node_idx;
        }

        let extent = centroid_bounds.max_pt - centroid_bounds.min_pt;
        let axis = if extent.y > extent.x && extent.y >= extent.z {
            1
        } else if extent.z > extent.x && extent.z > extent.y {
            2
        } else {
            0
        };

        let mid = start + count / 2;
        indices[start..end].sort_by(|&a, &b| {
            let ca = triangles[a].centroid();
            let cb = triangles[b].centroid();
            let va = match axis {
                0 => ca.x,
                1 => ca.y,
                _ => ca.z,
            };
            let vb = match axis {
                0 => cb.x,
                1 => cb.y,
                _ => cb.z,
            };
            va.total_cmp(&vb)
        });

        let left = Self::build_node(triangles, indices, nodes, start, mid);
        let right = Self::build_node(triangles, indices, nodes, mid, end);
        nodes[node_idx].left = Some(left);
        nodes[node_idx].right = Some(right);
        node_idx
    }

    pub fn intersect(&self, ray: &Ray, t_min: f64, t_max: f64) -> Option<Hit> {
        self.intersect_skip_material(ray, t_min, t_max, u32::MAX)
    }

    pub fn intersect_skip_material(
        &self,
        ray: &Ray,
        t_min: f64,
        t_max: f64,
        skip_material_id: u32,
    ) -> Option<Hit> {
        if self.nodes.is_empty() {
            return None;
        }
        let mut closest_t = t_max;
        let mut best = None;
        self.intersect_node(0, ray, t_min, skip_material_id, &mut closest_t, &mut best);
        best
    }

    fn intersect_node(
        &self,
        node_idx: usize,
        ray: &Ray,
        t_min: f64,
        skip_material_id: u32,
        closest_t: &mut f64,
        best: &mut Option<Hit>,
    ) {
        let node = &self.nodes[node_idx];
        if !node.bounds.intersects(ray, t_min, *closest_t) {
            return;
        }
        if node.left.is_none() && node.right.is_none() {
            for &tri_idx in &self.tri_indices[node.start..node.start + node.count] {
                let tri = &self.triangles[tri_idx];
                if tri.material_id == skip_material_id {
                    continue;
                }
                if let Some(t) = intersect_triangle(tri, ray, t_min, *closest_t) {
                    *closest_t = t;
                    *best = Some(Hit {
                        t,
                        position: ray.origin + ray.dir * t,
                        normal: tri.normal,
                        albedo: tri.albedo,
                        material_id: tri.material_id,
                        triangle_index: tri_idx,
                    });
                }
            }
            return;
        }
        if let Some(left) = node.left {
            self.intersect_node(left, ray, t_min, skip_material_id, closest_t, best);
        }
        if let Some(right) = node.right {
            self.intersect_node(right, ray, t_min, skip_material_id, closest_t, best);
        }
    }
}
