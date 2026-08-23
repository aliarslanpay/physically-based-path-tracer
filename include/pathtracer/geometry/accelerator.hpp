#pragma once

#include <memory>
#include <string_view>

#include "pathtracer/geometry/hittable_list.hpp"

namespace pt {

enum class AccelerationMode { linear, bvh };

[[nodiscard]] AccelerationMode parse_acceleration_mode(std::string_view name);
[[nodiscard]] std::string_view acceleration_mode_name(AccelerationMode mode) noexcept;
[[nodiscard]] std::unique_ptr<Hittable> build_accelerator(
    const HittableList& primitives,
    AccelerationMode mode);

}  // namespace pt
