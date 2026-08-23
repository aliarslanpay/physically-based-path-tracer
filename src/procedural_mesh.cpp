#include "pathtracer/scenes/procedural_mesh.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

namespace pt {

std::shared_ptr<const TriangleMeshData> make_height_field_mesh(
    std::size_t cells_per_axis,
    double span) {
    if (cells_per_axis == 0U || !std::isfinite(span) || span <= 0.0) {
        throw std::invalid_argument("Height field requires a positive grid and span");
    }

    const std::size_t vertices_per_axis = cells_per_axis + 1U;
    std::vector<Point3> positions;
    positions.reserve(vertices_per_axis * vertices_per_axis);
    for (std::size_t row = 0; row < vertices_per_axis; ++row) {
        const double z = -0.5 * span +
                         span * static_cast<double>(row) /
                             static_cast<double>(cells_per_axis);
        for (std::size_t column = 0; column < vertices_per_axis; ++column) {
            const double x = -0.5 * span +
                             span * static_cast<double>(column) /
                                 static_cast<double>(cells_per_axis);
            const double y = 0.32 * std::sin(1.35 * x) * std::cos(1.15 * z) +
                             0.10 * std::sin(2.7 * (x + z));
            positions.emplace_back(x, y, z);
        }
    }

    std::vector<MeshTriangleIndices> triangles;
    triangles.reserve(2U * cells_per_axis * cells_per_axis);
    for (std::size_t row = 0; row < cells_per_axis; ++row) {
        for (std::size_t column = 0; column < cells_per_axis; ++column) {
            const std::size_t first = row * vertices_per_axis + column;
            const std::size_t right = first + 1U;
            const std::size_t next = first + vertices_per_axis;
            const std::size_t diagonal = next + 1U;
            triangles.push_back(MeshTriangleIndices{
                .vertices = {MeshVertexReference{first, std::nullopt, std::nullopt},
                             MeshVertexReference{diagonal, std::nullopt, std::nullopt},
                             MeshVertexReference{right, std::nullopt, std::nullopt}}});
            triangles.push_back(MeshTriangleIndices{
                .vertices = {MeshVertexReference{first, std::nullopt, std::nullopt},
                             MeshVertexReference{next, std::nullopt, std::nullopt},
                             MeshVertexReference{diagonal, std::nullopt, std::nullopt}}});
        }
    }

    return std::make_shared<TriangleMeshData>(std::move(positions), std::vector<Vec3>{},
                                               std::vector<Vec3>{},
                                               std::move(triangles));
}

}  // namespace pt
