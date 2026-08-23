#include "pathtracer/geometry/accelerator.hpp"

#include <stdexcept>
#include <string>

#include "pathtracer/geometry/bvh.hpp"

namespace pt {

AccelerationMode parse_acceleration_mode(std::string_view name) {
    if (name == "linear") {
        return AccelerationMode::linear;
    }
    if (name == "bvh") {
        return AccelerationMode::bvh;
    }
    throw std::invalid_argument("Unknown accelerator '" + std::string{name} +
                                "'. Available accelerators: linear, bvh");
}

std::string_view acceleration_mode_name(AccelerationMode mode) noexcept {
    return mode == AccelerationMode::linear ? "linear" : "bvh";
}

std::unique_ptr<Hittable> build_accelerator(const HittableList& primitives,
                                            AccelerationMode mode) {
    if (mode == AccelerationMode::linear) {
        return std::make_unique<HittableList>(primitives);
    }
    return std::make_unique<Bvh>(primitives.objects());
}

}  // namespace pt
