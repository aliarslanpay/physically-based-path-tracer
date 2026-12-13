#include "pathtracer/rendering/renderer.hpp"

#include <atomic>
#include <exception>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>

#include "pathtracer/core/constants.hpp"
#include "pathtracer/materials/material.hpp"
#include "render_work.hpp"

namespace pt {

std::size_t detail::effective_worker_count(int requested, std::size_t tile_count) {
    const unsigned hint = requested == 0 ? std::thread::hardware_concurrency() : 0U;
    return effective_worker_count(requested, tile_count, hint);
}

Color trace_path(Ray ray,
                 const Hittable& world,
                 const Background& background,
                 int maximum_depth,
                 RandomGenerator& rng) {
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

namespace {

void render_region(const Camera& camera,
                   const Hittable& world,
                   const Background& background,
                   const RenderConfiguration& configuration,
                   detail::PixelBounds bounds,
                   Image& image) {
    for (int y = bounds.y_begin; y < bounds.y_end; ++y) {
        for (int x = bounds.x_begin; x < bounds.x_end; ++x) {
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
}

}  // namespace

Image render(const Camera& camera,
             const Hittable& world,
             const Background& background,
             const RenderConfiguration& configuration) {
    if (configuration.samples_per_pixel <= 0 || configuration.maximum_depth <= 0) {
        throw std::invalid_argument("Render samples and maximum depth must be positive");
    }

    const detail::TileGrid tiles{camera.image_width(), camera.image_height()};
    const std::size_t participants =
        detail::effective_worker_count(configuration.worker_count, tiles.count());
    // Each participant can make one final claim past the last tile.
    if (tiles.count() > std::numeric_limits<std::size_t>::max() - participants) {
        throw std::length_error("Render tile index exceeds the supported size");
    }

    Image image{camera.image_width(), camera.image_height()};
    if (participants == 1U) {
        render_region(camera, world, background, configuration,
                      {0, 0, image.width(), image.height()}, image);
        return image;
    }

    std::atomic<std::size_t> next_tile{0U};
    std::atomic<bool> failed{false};
    std::exception_ptr failure;
    const auto render_tiles = [&]() noexcept {
        try {
            while (!failed.load(std::memory_order_relaxed)) {
                // Claims only assign ownership. Joining publishes image writes.
                const std::size_t index = next_tile.fetch_add(1U, std::memory_order_relaxed);
                if (index >= tiles.count()) {
                    break;
                }
                render_region(camera, world, background, configuration, tiles.bounds(index), image);
            }
        } catch (...) {
            // The first failure elects the sole writer. The caller reads after joining.
            if (!failed.exchange(true, std::memory_order_relaxed)) {
                failure = std::current_exception();
            }
        }
    };

    {
        std::vector<std::jthread> workers;
        workers.reserve(participants - 1U);
        try {
            for (std::size_t participant = 1U; participant < participants; ++participant) {
                workers.emplace_back(render_tiles);
            }
        } catch (...) {
            // Set the failure flag before unwinding joins the started workers.
            failed.store(true, std::memory_order_relaxed);
            throw;
        }
        render_tiles();
        for (auto& worker : workers) {
            worker.join();
        }
    }
    if (failure) {
        std::rethrow_exception(failure);
    }
    return image;
}

}  // namespace pt
