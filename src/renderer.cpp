#include "pathtracer/rendering/renderer.hpp"

#include <limits>
#include <stdexcept>

#include "pathtracer/core/constants.hpp"
#include "pathtracer/materials/material.hpp"

namespace pt {

Color trace_path(Ray ray,
                 const Hittable& world,
                 const Background& background,
                 int maximum_depth,
                 RandomGenerator& rng) noexcept {
    Color radiance{};
    Color throughput{1.0, 1.0, 1.0};

    for (int bounce = 0; bounce < maximum_depth; ++bounce) {
        HitRecord hit{};
        if (!world.hit(ray,
                       {constants::minimum_hit_distance,
                        std::numeric_limits<double>::infinity()},
                       hit)) {
            radiance += throughput * background.sample(ray);
            break;
        }
        if (hit.material == nullptr) {
            break;
        }

        radiance += throughput * hit.material->emitted(ray, hit);
        const auto scattered = hit.material->scatter(ray, hit, rng);
        if (!scattered) {
            break;
        }

        throughput = throughput * scattered->attenuation;
        if (!throughput.is_finite() || throughput.near_zero()) {
            break;
        }
        ray = scattered->ray;
    }

    return radiance.is_finite() ? radiance : Color{};
}

Image render(const Camera& camera,
             const Hittable& world,
             const Background& background,
             const RenderConfiguration& configuration) {
    if (configuration.samples_per_pixel <= 0 || configuration.maximum_depth <= 0) {
        throw std::invalid_argument("Render samples and maximum depth must be positive");
    }

    Image image{camera.image_width(), camera.image_height()};
    for (int y = 0; y < camera.image_height(); ++y) {
        for (int x = 0; x < camera.image_width(); ++x) {
            Color accumulated{};
            for (int sample = 0; sample < configuration.samples_per_pixel; ++sample) {
                RandomGenerator rng{sample_seed(configuration.seed, x, y, sample)};
                const Ray ray = camera.sample_ray(x, y, rng);
                accumulated +=
                    trace_path(ray, world, background, configuration.maximum_depth, rng);
            }
            image.set_pixel(x, y, accumulated);
        }
    }
    return image;
}

}  // namespace pt
