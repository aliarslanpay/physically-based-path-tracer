#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string_view>
#include <vector>

#include "pathtracer/core/random.hpp"
#include "pathtracer/geometry/bvh.hpp"
#include "pathtracer/geometry/hittable_list.hpp"
#include "pathtracer/geometry/triangle_mesh.hpp"
#include "pathtracer/materials/standard_materials.hpp"
#include "pathtracer/rendering/background.hpp"
#include "pathtracer/rendering/camera.hpp"
#include "pathtracer/rendering/renderer.hpp"
#include "pathtracer/scenes/procedural_mesh.hpp"

namespace {

using Clock = std::chrono::steady_clock;

struct Configuration {
    std::size_t grid_cells{70U};
    std::size_t ray_count{20'000U};
    int traversal_runs{5};
    int render_runs{3};
    int render_width{96};
};

struct QueryResult {
    std::uint64_t hit_count{0U};
    double checksum{0.0};
};

struct TimingResult {
    double median_seconds{0.0};
    QueryResult query{};
};

[[nodiscard]] Configuration parse_configuration(int argc, const char* const* argv) {
    Configuration configuration{};
    for (int index = 1; index < argc; ++index) {
        const std::string_view option{argv[index]};
        if (option == "--quick") {
            configuration = {.grid_cells = 20U,
                             .ray_count = 2'000U,
                             .traversal_runs = 3,
                             .render_runs = 1,
                             .render_width = 48};
        } else {
            throw std::invalid_argument("Unknown benchmark option: " + std::string{option});
        }
    }
    return configuration;
}

[[nodiscard]] pt::HittableList build_primitive_set(std::size_t grid_cells,
                                                   double span) {
    const auto mesh = pt::make_height_field_mesh(grid_cells, span);
    const auto material =
        std::make_shared<pt::Lambertian>(pt::Color{0.32, 0.62, 0.28});
    pt::HittableList primitives;
    for (auto& primitive : pt::instantiate_mesh(mesh, material)) {
        primitives.add_shared(std::move(primitive));
    }
    return primitives;
}

[[nodiscard]] std::vector<pt::Ray> make_ray_batch(std::size_t count, double span) {
    std::vector<pt::Ray> rays;
    rays.reserve(count);
    pt::RandomGenerator rng{0x4d455348425648ULL};
    for (std::size_t index = 0; index < count; ++index) {
        static_cast<void>(index);
        const double x = rng.uniform(-0.65 * span, 0.65 * span);
        const double z = rng.uniform(-0.65 * span, 0.65 * span);
        const pt::Vec3 direction{rng.uniform(-0.08, 0.08), -1.0,
                                 rng.uniform(-0.08, 0.08)};
        rays.emplace_back(pt::Point3{x, 3.5, z}, direction.normalized());
    }
    return rays;
}

[[nodiscard]] QueryResult query_rays(const pt::Hittable& world,
                                     const std::vector<pt::Ray>& rays) {
    QueryResult result{};
    for (const pt::Ray& ray : rays) {
        pt::HitRecord hit{};
        if (world.hit(ray, {1.0e-6, 1000.0}, hit)) {
            ++result.hit_count;
            result.checksum += hit.t + 0.25 * hit.point.y() + 0.125 * hit.normal.x() +
                               0.0625 * hit.normal.z();
        }
    }
    return result;
}

[[nodiscard]] double median(std::vector<double> samples) {
    if (samples.empty()) {
        throw std::invalid_argument("Cannot compute a median without samples");
    }
    std::sort(samples.begin(), samples.end());
    const std::size_t middle = samples.size() / 2U;
    if (samples.size() % 2U == 1U) {
        return samples[middle];
    }
    return 0.5 * (samples[middle - 1U] + samples[middle]);
}

[[nodiscard]] TimingResult measure_queries(const pt::Hittable& world,
                                           const std::vector<pt::Ray>& rays,
                                           int run_count) {
    static_cast<void>(query_rays(world, rays));
    std::vector<double> timings;
    timings.reserve(static_cast<std::size_t>(run_count));
    QueryResult reference{};
    for (int run = 0; run < run_count; ++run) {
        const auto start = Clock::now();
        const QueryResult result = query_rays(world, rays);
        timings.push_back(std::chrono::duration<double>(Clock::now() - start).count());
        if (run == 0) {
            reference = result;
        } else if (result.hit_count != reference.hit_count ||
                   result.checksum != reference.checksum) {
            throw std::runtime_error("Traversal benchmark is not deterministic");
        }
    }
    return {median(std::move(timings)), reference};
}

[[nodiscard]] double image_checksum(const pt::Image& image) {
    double checksum = 0.0;
    for (int y = 0; y < image.height(); ++y) {
        for (int x = 0; x < image.width(); ++x) {
            const pt::Color& color = image.pixel(x, y);
            checksum += color.x() + 2.0 * color.y() + 3.0 * color.z();
        }
    }
    return checksum;
}

[[nodiscard]] bool images_equal(const pt::Image& first, const pt::Image& second) {
    if (first.width() != second.width() || first.height() != second.height()) {
        return false;
    }
    for (int y = 0; y < first.height(); ++y) {
        for (int x = 0; x < first.width(); ++x) {
            if ((first.pixel(x, y) - second.pixel(x, y)).length_squared() != 0.0) {
                return false;
            }
        }
    }
    return true;
}

struct RenderTiming {
    double median_seconds{0.0};
    double checksum{0.0};
    pt::Image last_image;
};

[[nodiscard]] RenderTiming measure_render(const pt::Hittable& world,
                                          const pt::Camera& camera,
                                          const pt::Background& background,
                                          const pt::RenderConfiguration& configuration,
                                          int run_count) {
    std::vector<double> timings;
    timings.reserve(static_cast<std::size_t>(run_count));
    pt::Image last{camera.image_width(), camera.image_height()};
    double reference_checksum = 0.0;
    for (int run = 0; run < run_count; ++run) {
        const auto start = Clock::now();
        pt::Image image = pt::render(camera, world, background, configuration);
        timings.push_back(std::chrono::duration<double>(Clock::now() - start).count());
        const double checksum = image_checksum(image);
        if (run == 0) {
            reference_checksum = checksum;
        } else if (checksum != reference_checksum) {
            throw std::runtime_error("Render benchmark is not deterministic");
        }
        last = std::move(image);
    }
    return {median(std::move(timings)), reference_checksum, std::move(last)};
}

}  // namespace

int main(int argc, const char* const* argv) {
    try {
        const Configuration configuration = parse_configuration(argc, argv);
        constexpr double span = 8.0;
        const pt::HittableList primitives =
            build_primitive_set(configuration.grid_cells, span);
        const pt::HittableList linear{primitives};

        const auto build_start = Clock::now();
        const pt::Bvh bvh{primitives.objects()};
        const double bvh_build_seconds =
            std::chrono::duration<double>(Clock::now() - build_start).count();
        const std::vector<pt::Ray> rays = make_ray_batch(configuration.ray_count, span);

        const TimingResult linear_queries =
            measure_queries(linear, rays, configuration.traversal_runs);
        const TimingResult bvh_queries =
            measure_queries(bvh, rays, configuration.traversal_runs);
        if (linear_queries.query.hit_count != bvh_queries.query.hit_count ||
            std::abs(linear_queries.query.checksum - bvh_queries.query.checksum) > 1.0e-9) {
            throw std::runtime_error("Linear and BVH query results differ");
        }

        const pt::Camera camera{pt::CameraConfiguration{
            .image_width = configuration.render_width,
            .aspect_ratio = 16.0 / 9.0,
            .vertical_field_of_view_degrees = 42.0,
            .position = {5.8, 5.0, 7.3},
            .target = {0.0, 0.0, 0.0},
            .up = {0.0, 1.0, 0.0}}};
        const pt::Background background =
            pt::Background::vertical_gradient({0.12, 0.17, 0.24}, {0.48, 0.62, 0.82});
        const pt::RenderConfiguration render_configuration{
            .samples_per_pixel = 1, .maximum_depth = 2, .seed = 42};
        const RenderTiming linear_render =
            measure_render(linear, camera, background, render_configuration,
                           configuration.render_runs);
        const RenderTiming bvh_render =
            measure_render(bvh, camera, background, render_configuration,
                           configuration.render_runs);
        if (!images_equal(linear_render.last_image, bvh_render.last_image)) {
            throw std::runtime_error("Linear and BVH render results differ");
        }

#ifdef NDEBUG
        constexpr std::string_view build_type = "Release (NDEBUG)";
#else
        constexpr std::string_view build_type = "non-Release";
#endif

        const double traversal_speedup =
            linear_queries.median_seconds / bvh_queries.median_seconds;
        const double render_speedup =
            linear_render.median_seconds / bvh_render.median_seconds;

        std::cout << std::fixed << std::setprecision(6);
        std::cout << "Acceleration benchmark\n"
                  << "Build: " << build_type << "\n"
#if defined(__VERSION__)
                  << "Compiler: " << __VERSION__ << "\n"
#elif defined(_MSC_FULL_VER)
                  << "Compiler: MSVC " << _MSC_FULL_VER << "\n"
#else
                  << "Compiler: unknown\n"
#endif
                  << "Workload: deterministic triangulated height field\n"
                  << "Grid cells: " << configuration.grid_cells << 'x'
                  << configuration.grid_cells << "\n"
                  << "Primitives: " << primitives.size() << " triangles\n"
                  << "Rays: " << rays.size() << "\n"
                  << "Traversal runs: " << configuration.traversal_runs << "\n"
                  << "Statistic: median wall-clock time after one warm-up\n"
                  << "Verified hits: " << linear_queries.query.hit_count << "\n"
                  << "Query checksum: " << std::setprecision(12)
                  << linear_queries.query.checksum << "\n\n"
                  << std::setprecision(6)
                  << "Intersection traversal\n"
                  << "Linear median: " << linear_queries.median_seconds << " s\n"
                  << "Linear rays/s: "
                  << static_cast<double>(rays.size()) / linear_queries.median_seconds
                  << "\n"
                  << "BVH build: " << bvh_build_seconds << " s\n"
                  << "BVH nodes: " << bvh.node_count() << "\n"
                  << "BVH median: " << bvh_queries.median_seconds << " s\n"
                  << "BVH rays/s: "
                  << static_cast<double>(rays.size()) / bvh_queries.median_seconds << "\n"
                  << "Traversal speedup: " << traversal_speedup << "x\n\n"
                  << "Full render computation (PPM encoding and I/O excluded)\n"
                  << "Resolution: " << camera.image_width() << 'x' << camera.image_height()
                  << "\n"
                  << "Samples: " << render_configuration.samples_per_pixel << "\n"
                  << "Depth: " << render_configuration.maximum_depth << "\n"
                  << "Seed: " << render_configuration.seed << "\n"
                  << "Render runs: " << configuration.render_runs << "\n"
                  << "Linear median: " << linear_render.median_seconds << " s\n"
                  << "BVH median: " << bvh_render.median_seconds << " s\n"
                  << "Render speedup: " << render_speedup << "x\n"
                  << "Image checksum: " << std::setprecision(12)
                  << linear_render.checksum << "\n"
                  << "Linear/BVH image equality: exact\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "benchmark error: " << error.what() << '\n';
        return 1;
    }
}
