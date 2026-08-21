#pragma once

#include <string>
#include <string_view>

#include "pathtracer/geometry/hittable_list.hpp"
#include "pathtracer/rendering/background.hpp"
#include "pathtracer/rendering/camera.hpp"
#include "pathtracer/rendering/renderer.hpp"

namespace pt {

struct Scene {
    std::string name;
    HittableList world;
    CameraConfiguration camera;
    RenderConfiguration render;
    Background background{Background::solid({})};
    double exposure{1.0};
    std::string default_output;
};

[[nodiscard]] Scene make_scene(std::string_view name);

}  // namespace pt
