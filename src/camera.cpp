#include "pathtracer/rendering/camera.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "pathtracer/core/constants.hpp"

namespace pt {

Camera::Camera(const CameraConfiguration& configuration)
    : image_width_{configuration.image_width}, center_{configuration.position} {
    if (image_width_ <= 0 || !std::isfinite(configuration.aspect_ratio) ||
        configuration.aspect_ratio <= 0.0) {
        throw std::invalid_argument("Camera image dimensions must be positive");
    }
    if (!std::isfinite(configuration.vertical_field_of_view_degrees) ||
        configuration.vertical_field_of_view_degrees <= 0.0 ||
        configuration.vertical_field_of_view_degrees >= 179.0) {
        throw std::invalid_argument("Camera vertical field of view must be in (0, 179)");
    }
    if (!configuration.position.is_finite() || !configuration.target.is_finite() ||
        !configuration.up.is_finite()) {
        throw std::invalid_argument("Camera vectors must be finite");
    }

    image_height_ = std::max(1, static_cast<int>(
                                   std::lround(image_width_ / configuration.aspect_ratio)));
    const Vec3 view_backward = (configuration.position - configuration.target).normalized();
    if (view_backward.near_zero()) {
        throw std::invalid_argument("Camera position and target must differ");
    }
    const Vec3 view_right = cross(configuration.up, view_backward).normalized();
    if (view_right.near_zero()) {
        throw std::invalid_argument("Camera up vector must not be parallel to view direction");
    }
    const Vec3 view_up = cross(view_backward, view_right);

    const double theta = configuration.vertical_field_of_view_degrees * constants::pi / 180.0;
    const double focal_distance = (configuration.position - configuration.target).length();
    const double viewport_height = 2.0 * std::tan(theta / 2.0) * focal_distance;
    const double actual_aspect =
        static_cast<double>(image_width_) / static_cast<double>(image_height_);
    const double viewport_width = viewport_height * actual_aspect;

    const Vec3 viewport_u = viewport_width * view_right;
    const Vec3 viewport_v = -viewport_height * view_up;
    pixel_delta_u_ = viewport_u / static_cast<double>(image_width_);
    pixel_delta_v_ = viewport_v / static_cast<double>(image_height_);

    const Point3 viewport_upper_left = center_ - focal_distance * view_backward -
                                       0.5 * viewport_u - 0.5 * viewport_v;
    first_pixel_center_ = viewport_upper_left + 0.5 * (pixel_delta_u_ + pixel_delta_v_);
}

Ray Camera::sample_ray(int pixel_x, int pixel_y, RandomGenerator& rng) const noexcept {
    const double jitter_x = rng.uniform() - 0.5;
    const double jitter_y = rng.uniform() - 0.5;
    const Point3 sample = first_pixel_center_ +
                          (static_cast<double>(pixel_x) + jitter_x) * pixel_delta_u_ +
                          (static_cast<double>(pixel_y) + jitter_y) * pixel_delta_v_;
    return {center_, sample - center_};
}

}  // namespace pt
