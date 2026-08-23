#pragma once

#include <cstddef>
#include <memory>

#include "pathtracer/geometry/triangle_mesh.hpp"

namespace pt {

[[nodiscard]] std::shared_ptr<const TriangleMeshData> make_height_field_mesh(
    std::size_t cells_per_axis,
    double span);

}  // namespace pt
