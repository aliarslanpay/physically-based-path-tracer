#include "pathtracer/geometry/triangle_mesh.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "pathtracer/core/constants.hpp"
#include "pathtracer/materials/material.hpp"

namespace pt {
namespace {

[[nodiscard]] Aabb triangle_bounds(const Point3& first,
                                   const Point3& second,
                                   const Point3& third) {
    const Point3 minimum{std::min({first.x(), second.x(), third.x()}),
                         std::min({first.y(), second.y(), third.y()}),
                         std::min({first.z(), second.z(), third.z()})};
    const Point3 maximum{std::max({first.x(), second.x(), third.x()}),
                         std::max({first.y(), second.y(), third.y()}),
                         std::max({first.z(), second.z(), third.z()})};
    return Aabb{minimum, maximum}.padded(constants::minimum_bounding_box_extent);
}

}  // namespace

TriangleMeshData::TriangleMeshData(std::vector<Point3> positions,
                                   std::vector<Vec3> texture_coordinates,
                                   std::vector<Vec3> normals,
                                   std::vector<MeshTriangleIndices> triangles)
    : positions_{std::move(positions)},
      texture_coordinates_{std::move(texture_coordinates)},
      normals_{std::move(normals)},
      triangles_{std::move(triangles)} {
    if (positions_.empty() || triangles_.empty()) {
        throw std::invalid_argument("Triangle mesh requires positions and triangles");
    }

    Aabb mesh_bounds{};
    for (const Point3& position : positions_) {
        if (!position.is_finite()) {
            throw std::invalid_argument("Triangle mesh positions must be finite");
        }
        mesh_bounds = Aabb::surrounding(mesh_bounds, Aabb{position, position});
    }
    for (const Vec3& coordinate : texture_coordinates_) {
        if (!coordinate.is_finite()) {
            throw std::invalid_argument("Triangle mesh texture coordinates must be finite");
        }
    }
    for (const Vec3& normal : normals_) {
        if (!normal.is_finite() || normal.near_zero()) {
            throw std::invalid_argument("Triangle mesh normals must be finite and non-zero");
        }
    }

    for (const MeshTriangleIndices& triangle : triangles_) {
        for (const MeshVertexReference& vertex : triangle.vertices) {
            if (vertex.position >= positions_.size() ||
                (vertex.texture_coordinate &&
                 *vertex.texture_coordinate >= texture_coordinates_.size()) ||
                (vertex.normal && *vertex.normal >= normals_.size())) {
                throw std::invalid_argument("Triangle mesh index is out of range");
            }
        }
        const Point3& first = positions_[triangle.vertices[0].position];
        const Point3& second = positions_[triangle.vertices[1].position];
        const Point3& third = positions_[triangle.vertices[2].position];
        if (cross(second - first, third - first).length_squared() <=
            constants::degenerate_area_squared) {
            throw std::invalid_argument("Triangle mesh contains a degenerate triangle");
        }
    }
    bounding_box_ = mesh_bounds.padded(constants::minimum_bounding_box_extent);
}

MeshTriangle::MeshTriangle(std::shared_ptr<const TriangleMeshData> mesh,
                           std::size_t triangle_index,
                           std::shared_ptr<const Material> material)
    : mesh_{std::move(mesh)}, triangle_index_{triangle_index}, material_{std::move(material)} {
    if (!mesh_ || triangle_index_ >= mesh_->triangles().size()) {
        throw std::invalid_argument("MeshTriangle requires a valid mesh triangle index");
    }
    if (!material_) {
        throw std::invalid_argument("MeshTriangle requires a material");
    }

    const MeshTriangleIndices& triangle = mesh_->triangles()[triangle_index_];
    first_ = mesh_->positions()[triangle.vertices[0].position];
    const Point3& second = mesh_->positions()[triangle.vertices[1].position];
    const Point3& third = mesh_->positions()[triangle.vertices[2].position];
    edge_one_ = second - first_;
    edge_two_ = third - first_;
    outward_normal_ = cross(edge_one_, edge_two_).normalized();
    bounding_box_ = triangle_bounds(first_, second, third);
}

bool MeshTriangle::hit(const Ray& ray,
                       const Interval& ray_t,
                       HitRecord& record) const noexcept {
    const Vec3 determinant_vector = cross(ray.direction(), edge_two_);
    const double determinant = dot(edge_one_, determinant_vector);
    const double determinant_scale =
        std::sqrt(edge_one_.length_squared() * determinant_vector.length_squared());
    if (!std::isfinite(determinant) || determinant_scale <= 0.0 ||
        std::abs(determinant) <=
            constants::triangle_parallel_epsilon * determinant_scale) {
        return false;
    }

    const double inverse_determinant = 1.0 / determinant;
    const Vec3 first_to_origin = ray.origin() - first_;
    const double u = dot(first_to_origin, determinant_vector) * inverse_determinant;
    if (u < -constants::triangle_barycentric_epsilon ||
        u > 1.0 + constants::triangle_barycentric_epsilon) {
        return false;
    }

    const Vec3 cross_vector = cross(first_to_origin, edge_one_);
    const double v = dot(ray.direction(), cross_vector) * inverse_determinant;
    if (v < -constants::triangle_barycentric_epsilon ||
        u + v > 1.0 + constants::triangle_barycentric_epsilon) {
        return false;
    }

    const double t = dot(edge_two_, cross_vector) * inverse_determinant;
    if (!std::isfinite(t) || !ray_t.surrounds(t)) {
        return false;
    }

    record.t = t;
    record.point = ray.at(t);
    record.set_face_normal(ray, outward_normal_);
    record.material = material_.get();
    return true;
}

std::vector<std::shared_ptr<const Hittable>> instantiate_mesh(
    std::shared_ptr<const TriangleMeshData> mesh,
    std::shared_ptr<const Material> material) {
    if (!mesh || !material) {
        throw std::invalid_argument("Mesh instantiation requires mesh data and material");
    }

    std::vector<std::shared_ptr<const Hittable>> primitives;
    primitives.reserve(mesh->triangles().size());
    for (std::size_t index = 0; index < mesh->triangles().size(); ++index) {
        primitives.push_back(std::make_shared<MeshTriangle>(mesh, index, material));
    }
    return primitives;
}

}  // namespace pt
