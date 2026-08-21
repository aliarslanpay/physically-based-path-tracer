#pragma once

#include "pathtracer/core/random.hpp"
#include "pathtracer/core/ray.hpp"

namespace pt {

struct CameraConfiguration {
    int image_width{400};
    double aspect_ratio{16.0 / 9.0};
    double vertical_field_of_view_degrees{40.0};
    Point3 position{0.0, 0.0, 0.0};
    Point3 target{0.0, 0.0, -1.0};
    Vec3 up{0.0, 1.0, 0.0};
};

class Camera {
public:
    explicit Camera(const CameraConfiguration& configuration);

    [[nodiscard]] int image_width() const noexcept { return image_width_; }
    [[nodiscard]] int image_height() const noexcept { return image_height_; }
    [[nodiscard]] Ray sample_ray(int pixel_x,
                                 int pixel_y,
                                 RandomGenerator& rng) const noexcept;

private:
    int image_width_;
    int image_height_;
    Point3 center_;
    Point3 first_pixel_center_;
    Vec3 pixel_delta_u_;
    Vec3 pixel_delta_v_;
};

}  // namespace pt
