#pragma once

#include <filesystem>
#include <istream>
#include <memory>
#include <stdexcept>
#include <string_view>

#include "pathtracer/geometry/triangle_mesh.hpp"

namespace pt {

class ObjLoadError final : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

[[nodiscard]] std::shared_ptr<const TriangleMeshData> load_obj(
    std::istream& input,
    std::string_view source_name = "<stream>");
[[nodiscard]] std::shared_ptr<const TriangleMeshData> load_obj_file(
    const std::filesystem::path& path);

}  // namespace pt
