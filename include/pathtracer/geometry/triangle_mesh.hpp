#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include "pathtracer/geometry/hittable.hpp"

namespace pt {

class Material;

struct MeshVertexReference {
    std::size_t position{0U};
    std::optional<std::size_t> texture_coordinate;
    std::optional<std::size_t> normal;
};

struct MeshTriangleIndices {
    std::array<MeshVertexReference, 3> vertices{};
};

class TriangleMeshData {
public:
    TriangleMeshData(std::vector<Point3> positions,
                     std::vector<Vec3> texture_coordinates,
                     std::vector<Vec3> normals,
                     std::vector<MeshTriangleIndices> triangles);

    [[nodiscard]] const std::vector<Point3>& positions() const noexcept {
        return positions_;
    }
    [[nodiscard]] const std::vector<Vec3>& texture_coordinates() const noexcept {
        return texture_coordinates_;
    }
    [[nodiscard]] const std::vector<Vec3>& normals() const noexcept { return normals_; }
    [[nodiscard]] const std::vector<MeshTriangleIndices>& triangles() const noexcept {
        return triangles_;
    }
    [[nodiscard]] Aabb bounding_box() const noexcept { return bounding_box_; }

private:
    std::vector<Point3> positions_;
    std::vector<Vec3> texture_coordinates_;
    std::vector<Vec3> normals_;
    std::vector<MeshTriangleIndices> triangles_;
    Aabb bounding_box_;
};

class MeshTriangle final : public Hittable {
public:
    MeshTriangle(std::shared_ptr<const TriangleMeshData> mesh,
                 std::size_t triangle_index,
                 std::shared_ptr<const Material> material);

    [[nodiscard]] bool hit(const Ray& ray,
                           const Interval& ray_t,
                           HitRecord& record) const noexcept override;
    [[nodiscard]] Aabb bounding_box() const noexcept override { return bounding_box_; }

    [[nodiscard]] std::size_t triangle_index() const noexcept { return triangle_index_; }
    [[nodiscard]] const TriangleMeshData& mesh() const noexcept { return *mesh_; }

private:
    std::shared_ptr<const TriangleMeshData> mesh_;
    std::size_t triangle_index_;
    Point3 first_;
    Vec3 edge_one_;
    Vec3 edge_two_;
    Vec3 outward_normal_;
    std::shared_ptr<const Material> material_;
    Aabb bounding_box_;
};

[[nodiscard]] std::vector<std::shared_ptr<const Hittable>> instantiate_mesh(
    std::shared_ptr<const TriangleMeshData> mesh,
    std::shared_ptr<const Material> material);

}  // namespace pt
