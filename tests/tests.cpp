#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <future>
#include <iostream>
#include <latch>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "pathtracer/core/cli.hpp"
#include "pathtracer/core/constants.hpp"
#include "pathtracer/core/interval.hpp"
#include "pathtracer/core/random.hpp"
#include "pathtracer/core/ray.hpp"
#include "pathtracer/core/vec3.hpp"
#include "pathtracer/geometry/aabb.hpp"
#include "pathtracer/geometry/accelerator.hpp"
#include "pathtracer/geometry/bvh.hpp"
#include "pathtracer/geometry/hittable_list.hpp"
#include "pathtracer/geometry/sphere.hpp"
#include "pathtracer/geometry/triangle.hpp"
#include "pathtracer/geometry/triangle_mesh.hpp"
#include "pathtracer/io/obj_loader.hpp"
#include "pathtracer/materials/standard_materials.hpp"
#include "pathtracer/rendering/camera.hpp"
#include "pathtracer/rendering/color_pipeline.hpp"
#include "pathtracer/rendering/renderer.hpp"
#include "pathtracer/scenes/procedural_mesh.hpp"
#include "pathtracer/scenes/scene.hpp"
#include "render_work.hpp"

namespace test {

struct Case {
    std::string name;
    std::function<void()> function;
};

[[nodiscard]] std::vector<Case>& registry() {
    static std::vector<Case> cases;
    return cases;
}

struct Registration {
    Registration(std::string name, std::function<void()> function) {
        registry().push_back({std::move(name), std::move(function)});
    }
};

class Failure final : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

void expect(bool condition, const char* expression, const char* file, int line) {
    if (!condition) {
        throw Failure{std::string{file} + ':' + std::to_string(line) +
                      ": expectation failed: " + expression};
    }
}

void expect_near(double actual,
                 double expected,
                 double tolerance,
                 const char* actual_expression,
                 const char* expected_expression,
                 const char* file,
                 int line) {
    if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
        throw Failure{std::string{file} + ':' + std::to_string(line) + ": " +
                      actual_expression + " was " + std::to_string(actual) +
                      ", expected " + expected_expression + " within " +
                      std::to_string(tolerance)};
    }
}

}  // namespace test

#define PT_CONCAT_INNER(a, b) a##b
#define PT_CONCAT(a, b) PT_CONCAT_INNER(a, b)
#define TEST(name)                                                              \
    static void name();                                                         \
    static const test::Registration PT_CONCAT(registration_, __LINE__){#name, name}; \
    static void name()
#define EXPECT_TRUE(expression) \
    test::expect(static_cast<bool>(expression), #expression, __FILE__, __LINE__)
#define EXPECT_FALSE(expression) EXPECT_TRUE(!(expression))
#define EXPECT_NEAR(actual, expected, tolerance)                                  \
    test::expect_near((actual), (expected), (tolerance), #actual, #expected,       \
                      __FILE__, __LINE__)
#define EXPECT_THROW(statement, exception_type)                                  \
    do {                                                                          \
        bool caught_expected = false;                                              \
        try {                                                                      \
            statement;                                                             \
        } catch (const exception_type&) {                                          \
            caught_expected = true;                                                \
        }                                                                          \
        EXPECT_TRUE(caught_expected);                                              \
    } while (false)

namespace {

constexpr double tolerance = 1.0e-9;

[[nodiscard]] std::shared_ptr<const pt::Material> matte() {
    return std::make_shared<pt::Lambertian>(pt::Color{0.5, 0.5, 0.5});
}

TEST(vector_addition_and_subtraction) {
    const pt::Vec3 first{1.0, 2.0, 3.0};
    const pt::Vec3 second{4.0, -2.0, 0.5};
    const pt::Vec3 sum = first + second;
    const pt::Vec3 difference = first - second;
    EXPECT_NEAR(sum.x(), 5.0, tolerance);
    EXPECT_NEAR(sum.y(), 0.0, tolerance);
    EXPECT_NEAR(difference.z(), 2.5, tolerance);
}

TEST(vector_component_and_scalar_multiplication) {
    const pt::Vec3 product = pt::Vec3{1.0, 2.0, 3.0} * pt::Vec3{4.0, 5.0, 6.0};
    EXPECT_NEAR(product.x(), 4.0, tolerance);
    EXPECT_NEAR(product.y(), 10.0, tolerance);
    EXPECT_NEAR((2.0 * product).z(), 36.0, tolerance);
}

TEST(vector_dot_product) {
    EXPECT_NEAR(pt::dot({1.0, 2.0, 3.0}, {-2.0, 0.5, 4.0}), 11.0, tolerance);
}

TEST(vector_cross_product) {
    const pt::Vec3 result = pt::cross({1.0, 0.0, 0.0}, {0.0, 1.0, 0.0});
    EXPECT_NEAR(result.x(), 0.0, tolerance);
    EXPECT_NEAR(result.y(), 0.0, tolerance);
    EXPECT_NEAR(result.z(), 1.0, tolerance);
}

TEST(vector_normalization) {
    const pt::Vec3 result = pt::Vec3{3.0, 0.0, 4.0}.normalized();
    EXPECT_NEAR(result.length(), 1.0, tolerance);
    EXPECT_NEAR(result.x(), 0.6, tolerance);
}

TEST(zero_vector_normalization_is_safe) {
    const pt::Vec3 result = pt::Vec3{}.normalized();
    EXPECT_TRUE(result.near_zero());
    EXPECT_TRUE(result.is_finite());
}

TEST(near_zero_detection_uses_named_tolerance) {
    EXPECT_TRUE((pt::Vec3{1.0e-12, -1.0e-12, 0.0}.near_zero()));
    EXPECT_FALSE((pt::Vec3{1.0e-3, 0.0, 0.0}.near_zero()));
}

TEST(non_finite_vector_is_detected) {
    EXPECT_FALSE((pt::Vec3{std::numeric_limits<double>::infinity(), 0.0, 0.0}
                      .is_finite()));
}

TEST(reflection_across_normal) {
    const pt::Vec3 result = pt::reflect({1.0, -1.0, 0.0}, {0.0, 1.0, 0.0});
    EXPECT_NEAR(result.x(), 1.0, tolerance);
    EXPECT_NEAR(result.y(), 1.0, tolerance);
}

TEST(refraction_at_normal_incidence) {
    pt::Vec3 result{};
    EXPECT_TRUE(pt::refract({0.0, 0.0, -1.0}, {0.0, 0.0, 1.0}, 1.0 / 1.5,
                            result));
    EXPECT_NEAR(result.z(), -1.0, tolerance);
}

TEST(refraction_reports_total_internal_reflection) {
    const pt::Vec3 incident = pt::Vec3{0.9, 0.0, 0.435889894}.normalized();
    pt::Vec3 result{};
    EXPECT_FALSE(pt::refract(incident, {0.0, 0.0, -1.0}, 1.5, result));
}

TEST(vector_division_by_zero_is_rejected) {
    EXPECT_THROW((void)(pt::Vec3{1.0, 2.0, 3.0} / 0.0), std::domain_error);
}

TEST(ray_parameter_evaluation) {
    const pt::Ray ray{{1.0, 2.0, 3.0}, {2.0, 0.0, -1.0}};
    const pt::Point3 point = ray.at(2.5);
    EXPECT_NEAR(point.x(), 6.0, tolerance);
    EXPECT_NEAR(point.y(), 2.0, tolerance);
    EXPECT_NEAR(point.z(), 0.5, tolerance);
}

TEST(interval_boundary_semantics) {
    const pt::Interval interval{1.0, 2.0};
    EXPECT_TRUE(interval.contains(1.0));
    EXPECT_FALSE(interval.surrounds(1.0));
    EXPECT_TRUE(interval.surrounds(1.5));
}

TEST(sphere_front_face_intersection) {
    const pt::Sphere sphere{{0.0, 0.0, -5.0}, 1.0, matte()};
    pt::HitRecord hit{};
    EXPECT_TRUE(sphere.hit({{0.0, 0.0, 0.0}, {0.0, 0.0, -1.0}}, {0.0, 100.0}, hit));
    EXPECT_NEAR(hit.t, 4.0, tolerance);
    EXPECT_TRUE(hit.front_face);
    EXPECT_NEAR(hit.normal.z(), 1.0, tolerance);
}

TEST(sphere_miss) {
    const pt::Sphere sphere{{0.0, 0.0, -5.0}, 1.0, matte()};
    pt::HitRecord hit{};
    EXPECT_FALSE(sphere.hit({{0.0, 3.0, 0.0}, {0.0, 0.0, -1.0}}, {0.0, 100.0}, hit));
}

TEST(ray_originating_inside_sphere_hits_back_face) {
    const pt::Sphere sphere{{0.0, 0.0, 0.0}, 1.0, matte()};
    pt::HitRecord hit{};
    EXPECT_TRUE(sphere.hit({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 100.0}, hit));
    EXPECT_NEAR(hit.t, 1.0, tolerance);
    EXPECT_FALSE(hit.front_face);
    EXPECT_NEAR(hit.normal.x(), -1.0, tolerance);
}

TEST(tangent_sphere_intersection_is_accepted) {
    const pt::Sphere sphere{{0.0, 1.0, -5.0}, 1.0, matte()};
    pt::HitRecord hit{};
    EXPECT_TRUE(sphere.hit({{0.0, 0.0, 0.0}, {0.0, 0.0, -1.0}}, {0.0, 100.0}, hit));
    EXPECT_NEAR(hit.t, 5.0, tolerance);
}

TEST(zero_direction_does_not_intersect_sphere) {
    const pt::Sphere sphere{{0.0, 0.0, 0.0}, 1.0, matte()};
    pt::HitRecord hit{};
    EXPECT_FALSE(sphere.hit({{0.0, 0.0, 0.0}, {}}, pt::Interval::universe(), hit));
}

TEST(invalid_sphere_is_rejected) {
    EXPECT_THROW((void)pt::Sphere({0.0, 0.0, 0.0}, 0.0, matte()),
                 std::invalid_argument);
}

TEST(triangle_center_intersection) {
    const pt::Triangle triangle{{-1.0, -1.0, -2.0}, {1.0, -1.0, -2.0},
                                {0.0, 1.0, -2.0}, matte()};
    pt::HitRecord hit{};
    EXPECT_TRUE(triangle.hit({{0.0, 0.0, 0.0}, {0.0, 0.0, -1.0}}, {0.0, 10.0}, hit));
    EXPECT_NEAR(hit.t, 2.0, tolerance);
    EXPECT_TRUE(hit.front_face);
}

TEST(triangle_outside_barycentric_coordinates_misses) {
    const pt::Triangle triangle{{-1.0, -1.0, -2.0}, {1.0, -1.0, -2.0},
                                {0.0, 1.0, -2.0}, matte()};
    pt::HitRecord hit{};
    EXPECT_FALSE(triangle.hit({{2.0, 2.0, 0.0}, {0.0, 0.0, -1.0}}, {0.0, 10.0}, hit));
}

TEST(parallel_ray_misses_triangle) {
    const pt::Triangle triangle{{-1.0, -1.0, -2.0}, {1.0, -1.0, -2.0},
                                {0.0, 1.0, -2.0}, matte()};
    pt::HitRecord hit{};
    EXPECT_FALSE(triangle.hit({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 10.0}, hit));
}

TEST(triangle_edge_intersection_is_accepted) {
    const pt::Triangle triangle{{-1.0, -1.0, -2.0}, {1.0, -1.0, -2.0},
                                {0.0, 1.0, -2.0}, matte()};
    pt::HitRecord hit{};
    EXPECT_TRUE(triangle.hit({{0.0, -1.0, 0.0}, {0.0, 0.0, -1.0}}, {0.0, 10.0}, hit));
}

TEST(triangle_back_face_normal_is_oriented_against_ray) {
    const pt::Triangle triangle{{-1.0, -1.0, 0.0}, {1.0, -1.0, 0.0},
                                {0.0, 1.0, 0.0}, matte()};
    pt::HitRecord hit{};
    EXPECT_TRUE(triangle.hit({{0.0, 0.0, -2.0}, {0.0, 0.0, 1.0}}, {0.0, 10.0}, hit));
    EXPECT_FALSE(hit.front_face);
    EXPECT_NEAR(hit.normal.z(), -1.0, tolerance);
}

TEST(degenerate_triangle_is_rejected) {
    EXPECT_THROW((void)pt::Triangle({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0},
                                    {2.0, 0.0, 0.0}, matte()),
                 std::invalid_argument);
}

TEST(hittable_list_returns_closest_intersection) {
    pt::HittableList world;
    world.add(std::make_unique<pt::Sphere>(pt::Point3{0.0, 0.0, -5.0}, 1.0, matte()));
    world.add(std::make_unique<pt::Sphere>(pt::Point3{0.0, 0.0, -3.0}, 0.5, matte()));
    pt::HitRecord hit{};
    EXPECT_TRUE(world.hit({{0.0, 0.0, 0.0}, {0.0, 0.0, -1.0}}, {0.0, 100.0}, hit));
    EXPECT_NEAR(hit.t, 2.5, tolerance);
}

TEST(metal_roughness_is_clamped) {
    EXPECT_NEAR(pt::Metal({1.0, 1.0, 1.0}, 2.0).roughness(), 1.0, tolerance);
    EXPECT_NEAR(pt::Metal({1.0, 1.0, 1.0}, -1.0).roughness(), 0.0, tolerance);
}

TEST(dielectric_fresnel_at_normal_incidence) {
    EXPECT_NEAR(pt::Dielectric::fresnel_reflectance(1.0, 1.5), 0.04, 1.0e-12);
}

TEST(dielectric_fresnel_at_grazing_angle) {
    EXPECT_NEAR(pt::Dielectric::fresnel_reflectance(0.0, 1.5), 1.0, tolerance);
}

TEST(dielectric_total_internal_reflection_scatter) {
    const pt::Dielectric glass{1.5};
    const pt::Ray incoming{{0.0, 0.0, 0.0}, pt::Vec3{0.9, 0.0, 0.435889894}.normalized()};
    pt::HitRecord hit{.point = {0.0, 0.0, 0.0},
                      .normal = {0.0, 0.0, -1.0},
                      .t = 1.0,
                      .front_face = false,
                      .material = &glass};
    pt::RandomGenerator rng{1};
    const auto scatter = glass.scatter(incoming, hit, rng);
    EXPECT_TRUE(scatter.has_value());
    EXPECT_TRUE(scatter->ray.direction().z() < 0.0);
}

TEST(invalid_dielectric_index_is_rejected) {
    EXPECT_THROW((void)pt::Dielectric(0.0), std::invalid_argument);
}

TEST(lambertian_samples_stay_above_surface) {
    const pt::Lambertian diffuse{{0.8, 0.7, 0.6}};
    const pt::HitRecord hit{.point = {},
                            .normal = {0.0, 1.0, 0.0},
                            .t = 1.0,
                            .front_face = true,
                            .material = &diffuse};
    pt::RandomGenerator rng{99};
    for (int index = 0; index < 128; ++index) {
        const auto scatter = diffuse.scatter({}, hit, rng);
        EXPECT_TRUE(scatter.has_value());
        EXPECT_TRUE(pt::dot(scatter->ray.direction(), hit.normal) >= 0.0);
    }
}

TEST(one_sided_emission_respects_face_orientation) {
    const pt::Emissive light{{4.0, 3.0, 2.0}};
    pt::HitRecord hit{};
    hit.front_face = true;
    EXPECT_NEAR(light.emitted({}, hit).x(), 4.0, tolerance);
    hit.front_face = false;
    EXPECT_TRUE(light.emitted({}, hit).near_zero());
}

TEST(random_generator_repeats_for_equal_seed) {
    pt::RandomGenerator first{1234};
    pt::RandomGenerator second{1234};
    for (int index = 0; index < 16; ++index) {
        EXPECT_NEAR(first.uniform(), second.uniform(), 0.0);
    }
}

TEST(per_sample_seed_changes_with_coordinates) {
    EXPECT_TRUE(pt::sample_seed(42, 0, 0, 0) != pt::sample_seed(42, 1, 0, 0));
    EXPECT_TRUE(pt::sample_seed(42, 0, 0, 0) != pt::sample_seed(42, 0, 0, 1));
}

TEST(camera_computes_height_from_aspect_ratio) {
    const pt::Camera camera{pt::CameraConfiguration{.image_width = 400,
                                                    .aspect_ratio = 16.0 / 9.0}};
    EXPECT_TRUE(camera.image_height() == 225);
}

TEST(camera_rejects_parallel_up_vector) {
    EXPECT_THROW((void)pt::Camera(pt::CameraConfiguration{.position = {0.0, 0.0, 0.0},
                                                          .target = {0.0, 0.0, -1.0},
                                                          .up = {0.0, 0.0, 1.0}}),
                 std::invalid_argument);
}

TEST(color_pipeline_averages_before_tone_mapping) {
    const pt::Color averaged = pt::average_samples({4.0, 2.0, 0.0}, 2);
    EXPECT_NEAR(averaged.x(), 2.0, tolerance);
    EXPECT_NEAR(averaged.y(), 1.0, tolerance);
    EXPECT_NEAR(pt::reinhard_tone_map(averaged).x(), 2.0 / 3.0, tolerance);
}

TEST(srgb_transfer_uses_linear_segment_near_zero) {
    EXPECT_NEAR(pt::linear_to_srgb({0.003, 0.0, 0.0}).x(), 12.92 * 0.003,
                tolerance);
}

TEST(color_pipeline_sanitizes_nan_and_infinity) {
    const pt::Color invalid{std::numeric_limits<double>::quiet_NaN(),
                            std::numeric_limits<double>::infinity(), -2.0};
    const auto output = pt::process_color(invalid, 1, {});
    EXPECT_TRUE(output[0] == 0U && output[1] == 0U && output[2] == 0U);
}

TEST(fixed_seed_render_is_exactly_repeatable_in_memory) {
    pt::HittableList world;
    world.add(std::make_unique<pt::Sphere>(pt::Point3{0.0, 0.0, -1.0}, 0.5, matte()));
    const pt::Camera camera{pt::CameraConfiguration{.image_width = 12,
                                                    .aspect_ratio = 4.0 / 3.0}};
    const pt::Background background =
        pt::Background::vertical_gradient({0.2, 0.3, 0.4}, {0.7, 0.8, 1.0});
    const pt::RenderConfiguration configuration{.samples_per_pixel = 3,
                                                .maximum_depth = 4,
                                                .seed = 9876};
    const pt::Image first = pt::render(camera, world, background, configuration);
    const pt::Image second = pt::render(camera, world, background, configuration);
    for (int y = 0; y < first.height(); ++y) {
        for (int x = 0; x < first.width(); ++x) {
            EXPECT_NEAR((first.pixel(x, y) - second.pixel(x, y)).length_squared(), 0.0,
                        0.0);
        }
    }
}

TEST(different_seed_changes_stochastic_render) {
    pt::HittableList world;
    world.add(std::make_unique<pt::Sphere>(pt::Point3{0.0, 0.0, -1.0}, 0.5, matte()));
    const pt::Camera camera{pt::CameraConfiguration{.image_width = 12,
                                                    .aspect_ratio = 4.0 / 3.0}};
    const pt::Background background =
        pt::Background::vertical_gradient({0.2, 0.3, 0.4}, {0.7, 0.8, 1.0});
    const pt::RenderConfiguration first_configuration{.samples_per_pixel = 1,
                                                      .maximum_depth = 3,
                                                      .seed = 1};
    auto second_configuration = first_configuration;
    second_configuration.seed = 2;
    const pt::Image first = pt::render(camera, world, background, first_configuration);
    const pt::Image second = pt::render(camera, world, background, second_configuration);
    bool found_difference = false;
    for (int y = 0; y < first.height(); ++y) {
        for (int x = 0; x < first.width(); ++x) {
            found_difference = found_difference ||
                               (first.pixel(x, y) - second.pixel(x, y)).length_squared() > 0.0;
        }
    }
    EXPECT_TRUE(found_difference);
}

class ScatterError final : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

class ThrowingMaterial final : public pt::Material {
public:
    [[nodiscard]] std::optional<pt::ScatterRecord> scatter(
        const pt::Ray&, const pt::HitRecord&, pt::RandomGenerator&) const override {
        throw ScatterError{"scatter failed"};
    }
};

TEST(serial_render_propagates_scatter_exception) {
    const pt::Camera camera{pt::CameraConfiguration{.image_width = 1}};
    const pt::Sphere world{{0.0, 0.0, 0.0}, 2.0, std::make_shared<ThrowingMaterial>()};
    EXPECT_THROW((void)pt::render(camera, world, pt::Background::solid({}),
                                 {.samples_per_pixel = 1, .maximum_depth = 1}),
                 ScatterError);
}

[[nodiscard]] pt::Image serial_reference(const pt::Camera& camera,
                                         const pt::Hittable& world,
                                         const pt::Background& background,
                                         const pt::RenderConfiguration& configuration) {
    pt::Image image{camera.image_width(), camera.image_height()};
    for (int y = 0; y < camera.image_height(); ++y) {
        for (int x = 0; x < camera.image_width(); ++x) {
            pt::Color accumulated{};
            for (int sample = 0; sample < configuration.samples_per_pixel; ++sample) {
                pt::RandomGenerator rng{pt::sample_seed(configuration.seed, x, y, sample)};
                const pt::Ray ray = camera.sample_ray(x, y, rng);
                accumulated +=
                    pt::trace_path(ray, world, background, configuration.maximum_depth, rng);
            }
            image.set_pixel(x, y, accumulated);
        }
    }
    return image;
}

void expect_image_bits(const pt::Image& actual, const pt::Image& expected,
                       std::string_view context) {
    EXPECT_TRUE(actual.width() == expected.width());
    EXPECT_TRUE(actual.height() == expected.height());
    EXPECT_TRUE(actual.pixel_count() == expected.pixel_count());
    for (int y = 0; y < expected.height(); ++y) {
        for (int x = 0; x < expected.width(); ++x) {
            for (std::size_t channel = 0; channel < 3U; ++channel) {
                const double value = actual.pixel(x, y)[channel];
                const double reference = expected.pixel(x, y)[channel];
                const auto actual_bits = std::bit_cast<std::uint64_t>(value);
                const auto expected_bits = std::bit_cast<std::uint64_t>(reference);
                if (!std::isfinite(value) || !std::isfinite(reference) ||
                    actual_bits != expected_bits) {
                    std::ostringstream error;
                    error << context << ", pixel (" << x << ", " << y << "), channel "
                          << channel << ": got 0x" << std::hex << actual_bits
                          << ", expected finite 0x" << expected_bits;
                    throw test::Failure{error.str()};
                }
            }
        }
    }
}

TEST(serial_render_matches_independent_loop) {
    pt::Scene scene = pt::make_scene("materials");
    scene.camera.image_width = 37;
    const pt::Camera camera{scene.camera};
    pt::RenderConfiguration configuration{.samples_per_pixel = 5, .maximum_depth = 6};
    for (std::uint64_t seed : {0U, 1729U, 9876U}) {
        configuration.seed = seed;
        const auto reference = serial_reference(camera, scene.world, scene.background,
                                                configuration);
        expect_image_bits(pt::render(camera, scene.world, scene.background, configuration),
                          reference, "materials, serial, seed " + std::to_string(seed));
    }
}

constexpr std::array render_dimensions{
    std::pair{1, 1}, std::pair{1, 33}, std::pair{33, 1}, std::pair{7, 5},
    std::pair{15, 16}, std::pair{16, 16}, std::pair{17, 16}, std::pair{16, 17},
    std::pair{17, 17}, std::pair{31, 33}, std::pair{32, 32}, std::pair{37, 21},
    std::pair{65, 49}};

TEST(tile_grid_covers_each_pixel_once) {
    for (const auto& [width, height] : render_dimensions) {
        const pt::detail::TileGrid grid{width, height};
        std::vector<int> visits(static_cast<std::size_t>(width * height));
        for (std::size_t index = 0; index < grid.count(); ++index) {
            const auto bounds = grid.bounds(index);
            EXPECT_TRUE(0 <= bounds.x_begin && bounds.x_begin < bounds.x_end);
            EXPECT_TRUE(0 <= bounds.y_begin && bounds.y_begin < bounds.y_end);
            EXPECT_TRUE(bounds.x_end <= width && bounds.y_end <= height);
            for (int y = bounds.y_begin; y < bounds.y_end; ++y) {
                for (int x = bounds.x_begin; x < bounds.x_end; ++x) {
                    ++visits[static_cast<std::size_t>(y * width + x)];
                }
            }
        }
        for (int count : visits) {
            EXPECT_TRUE(count == 1);
        }
    }
    EXPECT_TRUE((pt::detail::TileGrid{16, 16}.count() == 1U));
    EXPECT_TRUE((pt::detail::TileGrid{17, 17}.count() == 4U));
}

TEST(tile_grid_validates_dimensions_and_clips_large_bounds) {
    EXPECT_THROW((void)pt::detail::TileGrid(0, 1), std::invalid_argument);
    EXPECT_THROW((void)pt::detail::TileGrid(1, -1), std::invalid_argument);
    constexpr int maximum = std::numeric_limits<int>::max();
    const pt::detail::TileGrid wide{maximum, 1};
    const auto last = wide.bounds(wide.count() - 1U);
    EXPECT_TRUE(last.x_begin < last.x_end && last.x_end == maximum);
    EXPECT_TRUE(last.y_begin == 0 && last.y_end == 1);
}

TEST(worker_count_respects_available_work_and_hardware_hint) {
    using pt::detail::effective_worker_count;
    EXPECT_TRUE(effective_worker_count(0, 20U, 0U) == 1U);
    EXPECT_TRUE(effective_worker_count(0, 20U, 1U) == 1U);
    EXPECT_TRUE(effective_worker_count(0, 20U, 8U) == 8U);
    EXPECT_TRUE(effective_worker_count(0, 300U, 1000U) == 256U);
    EXPECT_TRUE(effective_worker_count(1, 20U, 8U) == 1U);
    EXPECT_TRUE(effective_worker_count(2, 20U, 0U) == 2U);
    EXPECT_TRUE(effective_worker_count(16, 2U, 8U) == 2U);
    EXPECT_TRUE(effective_worker_count(256, 1U, 0U) == 1U);
    EXPECT_TRUE(effective_worker_count(0, 2U, 8U) == 2U);
    EXPECT_THROW((void)effective_worker_count(-1, 2U, 8U), std::invalid_argument);
    EXPECT_THROW((void)effective_worker_count(257, 2U, 8U), std::invalid_argument);
}

TEST(parallel_render_matches_serial_reference) {
    pt::Scene scene = pt::make_scene("materials");
    scene.camera.image_width = 65;
    scene.camera.aspect_ratio = 65.0 / 49.0;
    const pt::Camera camera{scene.camera};
    EXPECT_TRUE(camera.image_height() == 49);
    const pt::Bvh bvh{scene.world.objects()};
    pt::RenderConfiguration configuration{.samples_per_pixel = 5, .maximum_depth = 6,
                                           .seed = 1729};
    const auto reference = serial_reference(camera, scene.world, scene.background, configuration);
    for (int workers : {1, 2, 3, 4, 8, 16, 0, 4, 4, 4, 4, 4}) {
        configuration.worker_count = workers;
        const auto context = "materials, seed 1729, workers " + std::to_string(workers);
        expect_image_bits(pt::render(camera, scene.world, scene.background, configuration),
                          reference, context + ", linear");
        expect_image_bits(pt::render(camera, bvh, scene.background, configuration), reference,
                          context + ", BVH");
    }
}

TEST(parallel_render_matches_reference_for_other_scenes) {
    const pt::RenderConfiguration configuration{.samples_per_pixel = 3, .maximum_depth = 5,
                                                .seed = 42, .worker_count = 4};
    for (const char* name : {"cornell", "triangles", "mesh", "mesh-benchmark"}) {
        pt::Scene scene = pt::make_scene(name);
        scene.camera.image_width = 37;
        const pt::Camera camera{scene.camera};
        const pt::Bvh bvh{scene.world.objects()};
        const auto reference = serial_reference(camera, scene.world, scene.background,
                                                configuration);
        expect_image_bits(pt::render(camera, bvh, scene.background, configuration), reference,
                          std::string{name} + ", BVH, seed 42, workers 4");
    }
}

TEST(parallel_render_handles_edge_dimensions) {
    const pt::HittableList world;
    const auto background = pt::Background::vertical_gradient({0.1, 0.2, 0.3}, {0.4, 0.5, 0.6});
    const pt::RenderConfiguration configuration{.samples_per_pixel = 1, .maximum_depth = 1,
                                                .worker_count = 16};
    for (const auto& [width, height] : render_dimensions) {
        const pt::Camera camera{pt::CameraConfiguration{
            .image_width = width, .aspect_ratio = static_cast<double>(width) / height}};
        EXPECT_TRUE(camera.image_width() == width && camera.image_height() == height);
        const auto reference = serial_reference(camera, world, background, configuration);
        expect_image_bits(pt::render(camera, world, background, configuration), reference,
                          std::to_string(width) + "x" + std::to_string(height));
    }
}

TEST(parallel_render_preserves_source_order_at_hit_ties) {
    const pt::Camera camera{pt::CameraConfiguration{.image_width = 33, .aspect_ratio = 1.0}};
    pt::HittableList linear;
    for (int index = 0; index < 5; ++index) {
        const auto light = std::make_shared<pt::Emissive>(
            index == 0 ? pt::Color{1.0, 0.25, 0.5} : pt::Color{0.25, 1.0, 0.5}, true);
        linear.add(std::make_unique<pt::Triangle>(pt::Point3{-1.0, -1.0, -1.0},
                                                 pt::Point3{1.0, -1.0, -1.0},
                                                 pt::Point3{0.0, 1.0, -1.0}, light));
    }
    const pt::Bvh bvh{linear.objects()};
    const auto hash = bvh.structure_hash();
    const auto background = pt::Background::solid({});
    const pt::RenderConfiguration configuration{.samples_per_pixel = 2, .maximum_depth = 2,
                                                .worker_count = 4};
    const auto reference = serial_reference(camera, linear, background, configuration);
    EXPECT_TRUE(reference.pixel(16, 16).x() == 2.0 && reference.pixel(16, 16).y() == 0.5);
    expect_image_bits(pt::render(camera, bvh, background, configuration), reference,
                      "coincident triangles, workers 4");
    EXPECT_TRUE(bvh.structure_hash() == hash);
}

TEST(render_rejects_invalid_library_configuration) {
    const pt::Camera camera{pt::CameraConfiguration{.image_width = 17}};
    const pt::HittableList world;
    const auto background = pt::Background::solid({});
    for (const auto& configuration : {pt::RenderConfiguration{.samples_per_pixel = 0},
                                      pt::RenderConfiguration{.maximum_depth = -1},
                                      pt::RenderConfiguration{.worker_count = -1},
                                      pt::RenderConfiguration{.worker_count = 257}}) {
        EXPECT_THROW((void)pt::render(camera, world, background, configuration),
                     std::invalid_argument);
    }
    const pt::Camera huge{pt::CameraConfiguration{
        .image_width = std::numeric_limits<int>::max(), .aspect_ratio = 1.0}};
    EXPECT_THROW((void)pt::render(huge, world, background, {.worker_count = 2}),
                 std::length_error);
}

using SampleObservation = std::array<std::uint64_t, 5>;

[[nodiscard]] SampleObservation sample_observation(const pt::Ray& ray, pt::RandomGenerator& rng) {
    return {std::bit_cast<std::uint64_t>(ray.direction().x()),
            std::bit_cast<std::uint64_t>(ray.direction().y()),
            std::bit_cast<std::uint64_t>(ray.direction().z()),
            std::bit_cast<std::uint64_t>(rng.uniform()),
            std::bit_cast<std::uint64_t>(rng.uniform())};
}

enum class ScatterFailureThread { none, caller, background, both };

struct BackgroundScatterError {};

class RenderProbe final : public pt::Material {
public:
    explicit RenderProbe(std::size_t participants,
                         ScatterFailureThread failure_thread = ScatterFailureThread::none)
        : participants_{participants}, failure_thread_{failure_thread} {}

    [[nodiscard]] std::optional<pt::ScatterRecord> scatter(
        const pt::Ray& ray, const pt::HitRecord&, pt::RandomGenerator& rng) const override {
        struct ActiveCall {
            std::atomic<int>& count;
            ~ActiveCall() { --count; }
        };
        ++active_calls_;
        const ActiveCall active{active_calls_};
        const auto thread = std::this_thread::get_id();
        {
            std::unique_lock lock{mutex_};
            if (failure_thread_ == ScatterFailureThread::none) {
                samples_.emplace_back(sample_observation(ray, rng), thread);
            }
            if (std::find(threads_.begin(), threads_.end(), thread) == threads_.end()) {
                threads_.push_back(thread);
                arrived_.notify_all();
            }
            // Hold the first tile of each participant until the other threads start work.
            if (threads_.size() < participants_ &&
                !arrived_.wait_for(lock, std::chrono::seconds{5},
                                   [&] { return threads_.size() >= participants_; })) {
                throw test::Failure{"Render participants did not reach the scatter fixture"};
            }
        }

        const bool caller = thread == caller_;
        if (failure_thread_ == ScatterFailureThread::both ||
            failure_thread_ == (caller ? ScatterFailureThread::caller
                                       : ScatterFailureThread::background)) {
            ++failures_;
            if (caller) {
                throw ScatterError{"caller scatter failed"};
            }
            throw BackgroundScatterError{};
        }
        return std::nullopt;
    }

    [[nodiscard]] const auto& samples() const noexcept { return samples_; }
    [[nodiscard]] const auto& threads() const noexcept { return threads_; }
    [[nodiscard]] int active_calls() const noexcept { return active_calls_.load(); }
    [[nodiscard]] int failures() const noexcept { return failures_.load(); }

private:
    const std::thread::id caller_{std::this_thread::get_id()};
    const std::size_t participants_;
    const ScatterFailureThread failure_thread_;
    mutable std::mutex mutex_;
    mutable std::condition_variable arrived_;
    mutable std::vector<std::thread::id> threads_;
    mutable std::vector<std::pair<SampleObservation, std::thread::id>> samples_;
    mutable std::atomic<int> active_calls_{0};
    mutable std::atomic<int> failures_{0};
};

TEST(parallel_participants_process_each_sample_once) {
    const pt::Camera camera{pt::CameraConfiguration{.image_width = 65,
                                                    .aspect_ratio = 65.0 / 49.0}};
    const auto background = pt::Background::solid({});
    pt::RenderConfiguration configuration{.samples_per_pixel = 2, .maximum_depth = 1, .seed = 9876};
    std::vector<std::pair<SampleObservation, std::size_t>> expected;
    for (int y = 0; y < camera.image_height(); ++y) {
        for (int x = 0; x < camera.image_width(); ++x) {
            const auto pixel = static_cast<std::size_t>(y * camera.image_width() + x);
            for (int sample = 0; sample < configuration.samples_per_pixel; ++sample) {
                pt::RandomGenerator rng{pt::sample_seed(configuration.seed, x, y, sample)};
                const auto ray = camera.sample_ray(x, y, rng);
                expected.emplace_back(sample_observation(ray, rng), pixel);
            }
        }
    }
    auto unordered_expected = expected;
    std::sort(unordered_expected.begin(), unordered_expected.end());
    EXPECT_TRUE(std::adjacent_find(unordered_expected.begin(), unordered_expected.end(),
                                   [](const auto& a, const auto& b) { return a.first == b.first; }) ==
                unordered_expected.end());

    for (int count : {1, 2, 4, 8, 16}) {
        const auto participants = static_cast<std::size_t>(count);
        const auto probe = std::make_shared<RenderProbe>(participants);
        const pt::Sphere world{{0.0, 0.0, 0.0}, 2.0, probe};
        configuration.worker_count = count;
        (void)pt::render(camera, world, background, configuration);
        const auto& threads = probe->threads();
        EXPECT_TRUE(threads.size() == participants);
        EXPECT_TRUE(std::find(threads.begin(), threads.end(), std::this_thread::get_id()) !=
                    threads.end());
        auto actual = probe->samples();
        EXPECT_TRUE(actual.size() == expected.size());
        const auto& ordered_expected = count == 1 ? expected : unordered_expected;
        if (count > 1) {
            EXPECT_TRUE(actual[1].first != expected[1].first);
            std::sort(actual.begin(), actual.end());
        }
        std::vector<std::thread::id> owners(expected.size() /
                                            static_cast<std::size_t>(configuration.samples_per_pixel));
        for (std::size_t index = 0; index < actual.size(); ++index) {
            const auto& [sample, thread] = actual[index];
            const auto& [reference, pixel] = ordered_expected[index];
            EXPECT_TRUE(sample == reference);
            auto& owner = owners[pixel];
            if (owner == std::thread::id{}) {
                owner = thread;
            }
            EXPECT_TRUE(owner == thread);
        }
    }
}

TEST(single_tile_clips_to_the_caller) {
    const pt::Camera camera{pt::CameraConfiguration{.image_width = 1}};
    const auto probe = std::make_shared<RenderProbe>(1U);
    const pt::Sphere world{{0.0, 0.0, 0.0}, 2.0, probe};
    (void)pt::render(camera, world, pt::Background::solid({}),
                     {.samples_per_pixel = 1, .maximum_depth = 1, .worker_count = 256});
    EXPECT_TRUE(probe->threads() == std::vector{std::this_thread::get_id()});
    EXPECT_TRUE(probe->samples().size() == 1U);
}

TEST(parallel_render_rethrows_only_after_join) {
    const pt::Camera camera{pt::CameraConfiguration{.image_width = 33, .aspect_ratio = 1.0}};
    const auto background = pt::Background::solid({0.2, 0.4, 0.8});
    const pt::RenderConfiguration configuration{.samples_per_pixel = 1, .maximum_depth = 1,
                                                .worker_count = 2};
    const pt::HittableList empty;
    const auto reference = serial_reference(camera, empty, background, configuration);
    for (auto target : {ScatterFailureThread::background, ScatterFailureThread::caller,
                        ScatterFailureThread::both}) {
        const auto probe = std::make_shared<RenderProbe>(2U, target);
        const pt::Sphere world{{0.0, 0.0, 0.0}, 2.0, probe};
        bool caught = false;
        try {
            (void)pt::render(camera, world, background, configuration);
        } catch (const ScatterError& error) {
            EXPECT_TRUE(target != ScatterFailureThread::background);
            EXPECT_TRUE(std::string_view{error.what()} == "caller scatter failed");
            caught = true;
        } catch (const BackgroundScatterError&) {
            EXPECT_TRUE(target != ScatterFailureThread::caller);
            caught = true;
        }
        EXPECT_TRUE(caught);
        EXPECT_TRUE(probe->active_calls() == 0);
        EXPECT_TRUE(probe->failures() == (target == ScatterFailureThread::both ? 2 : 1));
        expect_image_bits(pt::render(camera, empty, background, configuration), reference,
                          "render after a scatter failure");
    }
}

TEST(concurrent_renders_share_immutable_input) {
    const pt::Scene scene = pt::make_scene("materials");
    auto camera_configuration = scene.camera;
    camera_configuration.image_width = 65;
    const pt::Camera camera{camera_configuration};
    const pt::Bvh bvh{scene.world.objects()};
    const pt::RenderConfiguration first{.samples_per_pixel = 4, .maximum_depth = 6,
                                        .seed = 0, .worker_count = 3};
    auto second = first;
    second.seed = 9876;
    second.worker_count = 4;
    std::latch ready{2};
    const auto start_render = [&](const pt::RenderConfiguration& configuration) {
        ready.arrive_and_wait();
        return pt::render(camera, bvh, scene.background, configuration);
    };
    auto pending = std::async(std::launch::async, start_render, first);
    const auto second_image = start_render(second);
    expect_image_bits(pending.get(), serial_reference(camera, bvh, scene.background, first),
                      "concurrent render, seed 0, workers 3");
    expect_image_bits(second_image, serial_reference(camera, bvh, scene.background, second),
                      "concurrent render, seed 9876, workers 4");
}

TEST(cli_parses_thread_counts_and_defaults) {
    const char* omitted[] = {"pathtracer"};
    EXPECT_FALSE(pt::parse_cli(1, omitted).threads.has_value());
    for (const auto& [value, expected] : {std::pair{"0", 0}, std::pair{"1", 1},
                                         std::pair{"2", 2}, std::pair{"256", 256}}) {
        const char* arguments[] = {"pathtracer", "--threads", value};
        EXPECT_TRUE(pt::parse_cli(3, arguments).threads == expected);
    }
    const char* repeated[] = {"pathtracer", "--threads", "4", "--threads", "0"};
    EXPECT_TRUE(pt::parse_cli(5, repeated).threads == 0);
    EXPECT_TRUE(pt::usage("pathtracer").find("--threads") != std::string::npos);
}

TEST(cli_rejects_invalid_thread_counts) {
    const char* missing[] = {"pathtracer", "--threads"};
    EXPECT_THROW((void)pt::parse_cli(2, missing), std::invalid_argument);
    for (const char* value : {"", "-1", "257", "999999999999999999999", "2x", "1.5", "auto"}) {
        const char* arguments[] = {"pathtracer", "--threads", value};
        EXPECT_THROW((void)pt::parse_cli(3, arguments), std::invalid_argument);
    }
}

TEST(cli_parses_supported_overrides) {
    const char* arguments[] = {"pathtracer", "--scene", "cornell", "--width", "320",
                               "--samples", "8", "--depth", "5", "--seed", "17",
                               "--output", "image.ppm"};
    const pt::CliOptions options = pt::parse_cli(13, arguments);
    EXPECT_TRUE(options.scene == "cornell");
    EXPECT_TRUE(options.width == 320);
    EXPECT_TRUE(options.samples == 8);
    EXPECT_TRUE(options.depth == 5);
    EXPECT_TRUE(options.seed == 17U);
    EXPECT_TRUE(options.output == "image.ppm");
}

TEST(cli_rejects_unknown_option) {
    const char* arguments[] = {"pathtracer", "--wat"};
    EXPECT_THROW((void)pt::parse_cli(2, arguments), std::invalid_argument);
}

TEST(cli_rejects_non_positive_samples) {
    const char* arguments[] = {"pathtracer", "--samples", "0"};
    EXPECT_THROW((void)pt::parse_cli(3, arguments), std::invalid_argument);
}

TEST(cli_rejects_non_finite_exposure) {
    const char* arguments[] = {"pathtracer", "--exposure", "nan"};
    EXPECT_THROW((void)pt::parse_cli(3, arguments), std::invalid_argument);
}

[[nodiscard]] std::shared_ptr<const pt::TriangleMeshData> parse_obj_text(
    const std::string& text) {
    std::istringstream input{text};
    return pt::load_obj(input, "fixture.obj");
}

[[nodiscard]] pt::HittableList sphere_set(std::size_t count) {
    pt::HittableList primitives;
    const auto material = matte();
    for (std::size_t index = 0; index < count; ++index) {
        const double x = static_cast<double>(index) * 1.5 - 3.0;
        primitives.add(std::make_unique<pt::Sphere>(pt::Point3{x, 0.0, -5.0}, 0.5,
                                                    material));
    }
    return primitives;
}

TEST(aabb_straightforward_positive_direction_hit) {
    const pt::Aabb box{{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}};
    EXPECT_TRUE(box.hit({{0.0, 0.0, -3.0}, {0.0, 0.0, 1.0}}, {0.0, 10.0}));
}

TEST(aabb_miss) {
    const pt::Aabb box{{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}};
    EXPECT_FALSE(box.hit({{3.0, 0.0, -3.0}, {0.0, 0.0, 1.0}}, {0.0, 10.0}));
}

TEST(aabb_ray_starting_inside_hits) {
    const pt::Aabb box{{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}};
    EXPECT_TRUE(box.hit({{0.0, 0.0, 0.0}, {1.0, 0.2, 0.0}}, {0.0, 10.0}));
}

TEST(aabb_negative_direction_hit) {
    const pt::Aabb box{{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}};
    EXPECT_TRUE(box.hit({{0.0, 0.0, 3.0}, {0.0, 0.0, -1.0}}, {0.0, 10.0}));
}

TEST(aabb_parallel_ray_outside_slab_misses) {
    const pt::Aabb box{{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}};
    EXPECT_FALSE(box.hit({{2.0, 0.0, -3.0}, {0.0, 0.0, 1.0}}, {0.0, 10.0}));
}

TEST(aabb_parallel_ray_inside_slab_hits) {
    const pt::Aabb box{{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}};
    EXPECT_TRUE(box.hit({{0.5, 0.0, -3.0}, {0.0, 0.0, 1.0}}, {0.0, 10.0}));
}

TEST(aabb_boundary_contact_is_accepted) {
    const pt::Aabb box{{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}};
    EXPECT_TRUE(box.hit({{1.0, 0.0, -3.0}, {0.0, 0.0, 1.0}}, {0.0, 10.0}));
}

TEST(aabb_respects_query_interval) {
    const pt::Aabb box{{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}};
    const pt::Ray ray{{0.0, 0.0, -3.0}, {0.0, 0.0, 1.0}};
    EXPECT_FALSE(box.hit(ray, {0.0, 1.5}));
    EXPECT_TRUE(box.hit(ray, {2.0, 4.0}));
}

TEST(aabb_surrounding_box_contains_both_inputs) {
    const pt::Aabb first{{-2.0, -1.0, 0.0}, {-1.0, 2.0, 1.0}};
    const pt::Aabb second{{0.0, -3.0, -2.0}, {4.0, 1.0, 2.0}};
    const pt::Aabb combined = pt::Aabb::surrounding(first, second);
    EXPECT_TRUE(combined.contains(first.minimum()));
    EXPECT_TRUE(combined.contains(first.maximum()));
    EXPECT_TRUE(combined.contains(second.minimum()));
    EXPECT_TRUE(combined.contains(second.maximum()));
}

TEST(aabb_centroid_and_extent) {
    const pt::Aabb box{{-2.0, 1.0, 4.0}, {4.0, 5.0, 10.0}};
    EXPECT_NEAR(box.centroid().x(), 1.0, tolerance);
    EXPECT_NEAR(box.centroid().y(), 3.0, tolerance);
    EXPECT_NEAR(box.extent().z(), 6.0, tolerance);
}

TEST(aabb_longest_axis_has_deterministic_ties) {
    EXPECT_TRUE(pt::Aabb({0.0, 0.0, 0.0}, {4.0, 2.0, 3.0}).longest_axis() == 0U);
    EXPECT_TRUE(pt::Aabb({0.0, 0.0, 0.0}, {1.0, 5.0, 2.0}).longest_axis() == 1U);
    EXPECT_TRUE(pt::Aabb({0.0, 0.0, 0.0}, {1.0, 2.0, 6.0}).longest_axis() == 2U);
}

TEST(aabb_thin_box_is_valid_and_can_be_padded) {
    const pt::Aabb thin{{0.0, 0.0, 0.0}, {1.0, 0.0, 1.0}};
    EXPECT_TRUE(thin.valid());
    const pt::Aabb padded = thin.padded(1.0e-4);
    EXPECT_NEAR(padded.extent().y(), 1.0e-4, 1.0e-12);
}

TEST(sphere_bounding_box_contains_extreme_points) {
    const pt::Sphere sphere{{1.0, 2.0, 3.0}, 2.0, matte()};
    const pt::Aabb box = sphere.bounding_box();
    EXPECT_TRUE(box.contains({-1.0, 2.0, 3.0}));
    EXPECT_TRUE(box.contains({3.0, 2.0, 3.0}));
    EXPECT_TRUE(box.contains({1.0, 0.0, 3.0}));
    EXPECT_TRUE(box.contains({1.0, 4.0, 3.0}));
}

TEST(triangle_bounding_box_contains_vertices_and_has_thickness) {
    const pt::Point3 first{-1.0, 0.0, -2.0};
    const pt::Point3 second{2.0, 0.0, -2.0};
    const pt::Point3 third{0.0, 3.0, -2.0};
    const pt::Triangle triangle{first, second, third, matte()};
    const pt::Aabb box = triangle.bounding_box();
    EXPECT_TRUE(box.contains(first));
    EXPECT_TRUE(box.contains(second));
    EXPECT_TRUE(box.contains(third));
    EXPECT_TRUE(box.extent().z() > 0.0);
}

TEST(empty_bvh_is_valid_and_always_misses) {
    const pt::Bvh bvh{{}};
    pt::HitRecord hit{};
    EXPECT_TRUE(bvh.primitive_count() == 0U);
    EXPECT_TRUE(bvh.node_count() == 0U);
    EXPECT_FALSE(bvh.bounding_box().valid());
    EXPECT_FALSE(bvh.hit({{0.0, 0.0, 0.0}, {0.0, 0.0, -1.0}}, {0.0, 10.0}, hit));
}

TEST(single_primitive_bvh_hits) {
    const pt::HittableList primitives = sphere_set(1U);
    const pt::Bvh bvh{primitives.objects()};
    pt::HitRecord hit{};
    EXPECT_TRUE(bvh.node_count() == 1U);
    EXPECT_TRUE(bvh.hit({{-3.0, 0.0, 0.0}, {0.0, 0.0, -1.0}}, {0.0, 10.0}, hit));
}

TEST(two_primitive_bvh_returns_closest_hit) {
    pt::HittableList primitives;
    primitives.add(std::make_unique<pt::Sphere>(pt::Point3{0.0, 0.0, -5.0}, 1.0,
                                                matte()));
    primitives.add(std::make_unique<pt::Sphere>(pt::Point3{0.0, 0.0, -2.0}, 0.5,
                                                matte()));
    const pt::Bvh bvh{primitives.objects()};
    pt::HitRecord hit{};
    EXPECT_TRUE(bvh.hit({{0.0, 0.0, 0.0}, {0.0, 0.0, -1.0}}, {0.0, 100.0}, hit));
    EXPECT_NEAR(hit.t, 1.5, tolerance);
}

TEST(multiple_primitive_bvh_misses_complete_scene) {
    const pt::HittableList primitives = sphere_set(8U);
    const pt::Bvh bvh{primitives.objects()};
    pt::HitRecord hit{};
    EXPECT_FALSE(bvh.hit({{0.0, 10.0, 0.0}, {0.0, 0.0, -1.0}}, {0.0, 100.0}, hit));
}

TEST(bvh_root_bounds_contain_every_primitive) {
    const pt::HittableList primitives = sphere_set(9U);
    const pt::Bvh bvh{primitives.objects()};
    const pt::Aabb root = bvh.bounding_box();
    for (const auto& primitive : primitives.objects()) {
        EXPECT_TRUE(root.contains(primitive->bounding_box().minimum()));
        EXPECT_TRUE(root.contains(primitive->bounding_box().maximum()));
    }
}

TEST(bvh_build_is_deterministic) {
    const pt::HittableList primitives = sphere_set(12U);
    const pt::Bvh first{primitives.objects()};
    const pt::Bvh second{primitives.objects()};
    EXPECT_TRUE(first.node_count() == second.node_count());
    EXPECT_TRUE(first.structure_hash() == second.structure_hash());
}

TEST(bvh_handles_degenerate_centroid_distribution) {
    pt::HittableList primitives;
    const auto material = matte();
    for (std::size_t index = 0; index < 9U; ++index) {
        primitives.add(std::make_unique<pt::Sphere>(
            pt::Point3{0.0, 0.0, -4.0}, 0.2 + 0.03 * static_cast<double>(index),
            material));
    }
    const pt::Bvh first{primitives.objects()};
    const pt::Bvh second{primitives.objects()};
    EXPECT_TRUE(first.primitive_count() == 9U);
    EXPECT_TRUE(first.structure_hash() == second.structure_hash());
}

TEST(bvh_handles_repeated_split_coordinates) {
    pt::HittableList primitives;
    const auto material = matte();
    for (std::size_t index = 0; index < 12U; ++index) {
        const double x = index < 6U ? -1.0 : 1.0;
        primitives.add(std::make_unique<pt::Sphere>(pt::Point3{x, 0.0, -5.0}, 0.2,
                                                    material));
    }
    const pt::Bvh bvh{primitives.objects()};
    EXPECT_TRUE(bvh.primitive_count() == 12U);
    EXPECT_TRUE(bvh.node_count() > 1U);
}

TEST(linear_and_bvh_intersections_are_equivalent) {
    const pt::HittableList primitives = sphere_set(7U);
    const pt::HittableList linear{primitives};
    const pt::Bvh bvh{primitives.objects()};
    pt::RandomGenerator rng{12345};
    for (int index = 0; index < 200; ++index) {
        static_cast<void>(index);
        const pt::Ray ray{{rng.uniform(-6.0, 6.0), rng.uniform(-1.5, 1.5), 2.0},
                          {rng.uniform(-0.1, 0.1), rng.uniform(-0.1, 0.1), -1.0}};
        pt::HitRecord linear_hit{};
        pt::HitRecord bvh_hit{};
        const bool linear_result = linear.hit(ray, {0.0, 100.0}, linear_hit);
        const bool bvh_result = bvh.hit(ray, {0.0, 100.0}, bvh_hit);
        EXPECT_TRUE(linear_result == bvh_result);
        if (linear_result) {
            EXPECT_NEAR(linear_hit.t, bvh_hit.t, 1.0e-12);
            EXPECT_NEAR((linear_hit.point - bvh_hit.point).length(), 0.0, 1.0e-12);
            EXPECT_NEAR((linear_hit.normal - bvh_hit.normal).length(), 0.0, 1.0e-12);
            EXPECT_TRUE(linear_hit.front_face == bvh_hit.front_face);
            EXPECT_TRUE(linear_hit.material == bvh_hit.material);
        }
    }
}

TEST(linear_and_bvh_small_renders_are_exactly_equal) {
    const pt::HittableList primitives = sphere_set(6U);
    const pt::Bvh bvh{primitives.objects()};
    const pt::Camera camera{pt::CameraConfiguration{.image_width = 18,
                                                    .aspect_ratio = 3.0 / 2.0,
                                                    .position = {0.0, 1.0, 2.0},
                                                    .target = {0.0, 0.0, -5.0}}};
    const pt::Background background = pt::Background::solid({0.4, 0.5, 0.7});
    const pt::RenderConfiguration configuration{
        .samples_per_pixel = 2, .maximum_depth = 3, .seed = 42};
    const pt::Image linear_image =
        pt::render(camera, primitives, background, configuration);
    const pt::Image bvh_image = pt::render(camera, bvh, background, configuration);
    for (int y = 0; y < linear_image.height(); ++y) {
        for (int x = 0; x < linear_image.width(); ++x) {
            EXPECT_NEAR((linear_image.pixel(x, y) - bvh_image.pixel(x, y))
                            .length_squared(),
                        0.0, 0.0);
        }
    }
}

TEST(aabb_nonzero_directions_enter_slabs) {
    const pt::Aabb box{{0.0, 0.0, 0.0}, {1.0, 1.0, 1.0}};
    const pt::Ray ray{{-1.0e-13, 0.25, -1.0}, {5.0e-13, 0.0, 1.0}};
    EXPECT_TRUE(box.hit(ray, {0.0, 2.0}));
    EXPECT_FALSE(box.hit(ray, {0.0, 0.1}));
    EXPECT_FALSE(box.hit({ray.origin(), {-0.0, 0.0, 1.0}}, {0.0, 2.0}));
    const double tiny = std::numeric_limits<double>::denorm_min();
    EXPECT_TRUE(box.hit({{-tiny, 0.25, 0.25}, {tiny, 0.0, 0.0}}, {0.0, 2.0}));
}

TEST(aabb_rounding_preserves_corner_contact) {
    // At t = 3, x is exactly the lower x bound and y exactly the upper y bound.
    // Rounding x's subtraction before the division can move its entry past 3.
    const pt::Aabb box{{0.30000000000000004, 0.0, 0.0}, {1.0, 3.0, 1.0}};
    const pt::Ray ray{{std::ldexp(1.0, -55), 0.0, 0.5}, {0.1, 1.0, 0.0}};
    EXPECT_TRUE(box.hit(ray, {0.0, 3.0}));
}

TEST(bvh_keeps_triangle_hit_with_tiny_transverse_direction) {
    pt::HittableList linear;
    linear.add(std::make_unique<pt::Triangle>(pt::Point3{0, 0, 1}, pt::Point3{1, 0, 1},
                                             pt::Point3{0, 1, 1}, matte()));
    const pt::Bvh bvh{linear.objects()};
    const pt::Ray ray{{-1.0e-13, 0.25, 0.0}, {5.0e-13, 0.0, 1.0}};
    pt::HitRecord reference{}, accelerated{};
    EXPECT_TRUE(linear.hit(ray, {0.0, 2.0}, reference));
    EXPECT_TRUE(bvh.hit(ray, {0.0, 2.0}, accelerated));
    EXPECT_NEAR(accelerated.t, reference.t, 0.0);
    EXPECT_NEAR(accelerated.t, 1.0, 0.0);
}

TEST(triangle_bounds_include_barycentric_tolerance_at_each_scale) {
    constexpr double epsilon = pt::constants::triangle_barycentric_epsilon;
    for (double size : {0.01, 1.0, 1.0e6}) {
        std::istringstream obj{"v 0 0 1\nv " + std::to_string(size) +
                               " 0 1\nv 0 " + std::to_string(size) + " 1\nf 1 2 3\n"};
        const auto mesh = pt::load_obj(obj, "tolerant-edges.obj");
        const auto material = matte();
        const auto standalone = std::make_shared<pt::Triangle>(
            pt::Point3{0, 0, 1}, pt::Point3{size, 0, 1}, pt::Point3{0, size, 1}, material);
        const auto indexed = std::make_shared<pt::MeshTriangle>(mesh, 0U, material);
        for (const pt::HittableList::Object& primitive :
             std::vector<pt::HittableList::Object>{standalone, indexed}) {
            const pt::HittableList linear{{primitive}};
            const pt::Bvh bvh{linear.objects()};
            const pt::Point3 origins[]{{-0.5 * epsilon * size, 0.25 * size, 0.0},
                                       {0.25 * size, -0.5 * epsilon * size, 0.0},
                                       {-0.75 * epsilon * size,
                                        (1.0 + 1.5 * epsilon) * size, 0.0}};
            for (const auto& origin : origins) {
                const pt::Ray ray{origin, {0, 0, 1}};
                pt::HitRecord reference{}, accelerated{};
                EXPECT_TRUE(linear.hit(ray, {0.0, 2.0}, reference));
                EXPECT_TRUE(primitive->bounding_box().hit(ray, {reference.t, reference.t}));
                EXPECT_TRUE(bvh.hit(ray, {0.0, 2.0}, accelerated));
                EXPECT_NEAR(accelerated.t, reference.t, 0.0);
            }
            pt::HitRecord miss{};
            const pt::Ray outside{{-2.0 * epsilon * size, 0.25 * size, 0.0}, {0, 0, 1}};
            EXPECT_FALSE(linear.hit(outside, {0.0, 2.0}, miss));
            EXPECT_FALSE(bvh.hit(outside, {0.0, 2.0}, miss));
        }
    }
}

TEST(bvh_keeps_edge_hit_when_tolerance_is_below_one_ulp) {
    // At x = 1000 the barycentric slack of a 0.01-wide triangle rounds away.
    pt::HittableList linear;
    linear.add(std::make_unique<pt::Triangle>(pt::Point3{1000, 0, 1}, pt::Point3{1000.01, 0, 1},
                                             pt::Point3{1000, 0.01, 1}, matte()));
    const pt::Bvh bvh{linear.objects()};
    const pt::Ray ray{{1000, 0.0025, 0}, {-5.0e-15, 0, 1}};
    pt::HitRecord reference{}, accelerated{};
    EXPECT_TRUE(linear.hit(ray, {0.0, 2.0}, reference));
    EXPECT_TRUE(bvh.hit(ray, {0.0, 2.0}, accelerated));
    EXPECT_NEAR(accelerated.t, reference.t, 0.0);
}

TEST(bvh_keeps_rays_grazing_a_sphere) {
    // The ray is one rounding step outside center + radius, but hit() still accepts it.
    const double center = -3.3127592245676087;
    const double radius = 2.034197723297428;
    const pt::HittableList linear{{std::make_shared<pt::Sphere>(pt::Point3{center, 0, 0},
                                                              radius, matte())}};
    const pt::Bvh bvh{linear.objects()};
    const pt::Ray ray{{-1.2785615012701805, 0, -10}, {0, 0, 1}};
    pt::HitRecord reference{}, accelerated{};
    EXPECT_TRUE(linear.hit(ray, {0.0, 100.0}, reference));
    EXPECT_TRUE(bvh.hit(ray, {0.0, 100.0}, accelerated));
    EXPECT_NEAR(accelerated.t, reference.t, 0.0);
}

TEST(bvh_equal_t_uses_source_order_across_children) {
    pt::HittableList linear;
    const auto first_material = matte();
    for (int i = 0; i < 5; ++i) {
        linear.add(std::make_unique<pt::Triangle>(pt::Point3{0, 0, 1}, pt::Point3{1, 0, 1},
                                                 pt::Point3{0, 1, 1},
                                                 i == 0 ? first_material : matte()));
    }
    const pt::Bvh bvh{linear.objects()};
    for (double dx : {-0.25, 0.25}) {
        const pt::Ray ray{{0.5, 0.125, 0.0}, {dx, 0.0, 1.0}};
        pt::HitRecord reference{}, accelerated{};
        EXPECT_TRUE(linear.hit(ray, {0.0, 2.0}, reference));
        EXPECT_TRUE(bvh.hit(ray, {0.0, 2.0}, accelerated));
        EXPECT_NEAR(accelerated.t, reference.t, 0.0);
        EXPECT_TRUE(reference.material == first_material.get());
        EXPECT_TRUE(accelerated.material == reference.material);
        EXPECT_FALSE(bvh.hit(ray, {0.0, 1.0}, accelerated));
        EXPECT_FALSE(bvh.hit(ray, {1.0, 2.0}, accelerated));
    }
}

TEST(bvh_equal_t_uses_source_order_within_a_reordered_leaf) {
    pt::HittableList linear;
    const auto first_material = matte();
    // The highest x centroid is first in source order but last in its sorted leaf.
    for (double shift : {0.375, -0.375, -0.25, 0.0, 0.25}) {
        linear.add(std::make_unique<pt::Triangle>(
            pt::Point3{-1.0 + shift, -1, 1}, pt::Point3{1.0 + shift, -1, 1},
            pt::Point3{shift, 1, 1}, shift == 0.375 ? first_material : matte()));
    }
    const pt::Bvh bvh{linear.objects()};
    const pt::Ray ray{{0.0, 0.0, 0.0}, {0, 0, 1}};
    pt::HitRecord reference{}, accelerated{};
    EXPECT_TRUE(linear.hit(ray, {0.0, 2.0}, reference));
    EXPECT_TRUE(bvh.hit(ray, {0.0, 2.0}, accelerated));
    EXPECT_NEAR(accelerated.t, reference.t, 0.0);
    EXPECT_TRUE(accelerated.material == reference.material);
}

TEST(bvh_one_ulp_closer_hit_wins_over_source_order) {
    const auto near_material = matte();
    const double farther = std::nextafter(1.0, 2.0);
    pt::HittableList linear;
    for (double z : {farther, 1.0, farther, farther, farther}) {
        linear.add(std::make_unique<pt::Triangle>(pt::Point3{0, 0, z}, pt::Point3{1, 0, z},
                                                 pt::Point3{0, 1, z},
                                                 z == 1.0 ? near_material : matte()));
    }
    const pt::Ray ray{{0.5, 0.125, 0.0}, {-0.25, 0.0, 1.0}};
    pt::HitRecord record{};
    const pt::Bvh bvh{linear.objects()};
    EXPECT_TRUE(bvh.hit(ray, {0.0, 2.0}, record));
    EXPECT_NEAR(record.t, 1.0, 0.0);
    EXPECT_TRUE(record.material == near_material.get());
}

TEST(distant_sphere_returns_analytic_near_and_far_roots) {
    const pt::HittableList linear{{std::make_shared<pt::Sphere>(pt::Point3{0.5, 0, 1.0e9},
                                                              1.0, matte())}};
    const pt::Bvh bvh{linear.objects()};
    for (double dz : {1.0, 2.0}) {
        const pt::Ray ray{{0, 0, 0}, {0, 0, dz}};
        for (const pt::Hittable* world : {static_cast<const pt::Hittable*>(&linear),
                                          static_cast<const pt::Hittable*>(&bvh)}) {
            pt::HitRecord record{};
            EXPECT_TRUE(world->hit(ray, {0.0, 2.0e9}, record));
            EXPECT_NEAR(record.t, (1.0e9 - std::sqrt(0.75)) / dz, 2.0e-7 / dz);
            EXPECT_TRUE(record.front_face);
            EXPECT_TRUE(world->hit(ray, {1.0e9 / dz, 2.0e9}, record));
            EXPECT_NEAR(record.t, (1.0e9 + std::sqrt(0.75)) / dz, 2.0e-7 / dz);
            EXPECT_FALSE(record.front_face);
        }
    }
}

TEST(distant_sphere_near_miss_stays_a_miss) {
    const pt::HittableList linear{{std::make_shared<pt::Sphere>(pt::Point3{1.001, 0, 1.0e9},
                                                              1.0, matte())}};
    const pt::Bvh bvh{linear.objects()};
    const pt::Ray ray{{0, 0, 0}, {0, 0, 1}};
    pt::HitRecord record{};
    EXPECT_FALSE(linear.hit(ray, {0.0, 2.0e9}, record));
    EXPECT_FALSE(bvh.hit(ray, {0.0, 2.0e9}, record));
}

TEST(sphere_preserves_tiny_positive_root_near_surface) {
    const pt::Sphere sphere{{0, 0, 0}, 1.0, matte()};
    const double y = std::ldexp(1.0, -30);
    const double root = y * y / (1.0 + std::sqrt(1.0 - y * y));
    pt::HitRecord record{};
    EXPECT_TRUE(sphere.hit({{1.0, y, 0.0}, {-1.0, 0.0, 0.0}}, {0.0, 1.0}, record));
    EXPECT_NEAR(record.t, root, root * 1.0e-12);
}

TEST(bvh_rejects_null_primitive) {
    std::vector<pt::Bvh::Primitive> primitives{nullptr};
    EXPECT_THROW((void)pt::Bvh(std::move(primitives)), std::invalid_argument);
}

TEST(obj_loads_vertices_and_triangle_face) {
    const auto mesh = parse_obj_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
    EXPECT_TRUE(mesh->positions().size() == 3U);
    EXPECT_TRUE(mesh->triangles().size() == 1U);
}

TEST(obj_triangulates_quad_face) {
    const auto mesh = parse_obj_text(
        "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n");
    EXPECT_TRUE(mesh->triangles().size() == 2U);
}

TEST(obj_triangulates_polygon_as_fan) {
    const auto mesh = parse_obj_text(
        "v 0 0 0\nv 1 0 0\nv 1.5 1 0\nv 0.5 2 0\nv -0.5 1 0\n"
        "f 1 2 3 4 5\n");
    EXPECT_TRUE(mesh->triangles().size() == 3U);
}

TEST(obj_accepts_position_texture_face_syntax) {
    const auto mesh = parse_obj_text(
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nf 1/1 2/1 3/1\n");
    EXPECT_TRUE(mesh->texture_coordinates().size() == 1U);
    EXPECT_TRUE(mesh->triangles()[0].vertices[0].texture_coordinate == 0U);
}

TEST(obj_accepts_position_normal_face_syntax) {
    const auto mesh = parse_obj_text(
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 0 1\nf 1//1 2//1 3//1\n");
    EXPECT_TRUE(mesh->normals().size() == 1U);
    EXPECT_TRUE(mesh->triangles()[0].vertices[1].normal == 0U);
}

TEST(obj_accepts_position_texture_normal_face_syntax) {
    const auto mesh = parse_obj_text(
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nvn 0 0 1\n"
        "f 1/1/1 2/1/1 3/1/1\n");
    EXPECT_TRUE(mesh->triangles()[0].vertices[2].texture_coordinate == 0U);
    EXPECT_TRUE(mesh->triangles()[0].vertices[2].normal == 0U);
}

TEST(obj_resolves_negative_relative_indices) {
    const auto mesh = parse_obj_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3 -2 -1\n");
    EXPECT_TRUE(mesh->triangles()[0].vertices[0].position == 0U);
    EXPECT_TRUE(mesh->triangles()[0].vertices[2].position == 2U);
}

TEST(obj_ignores_comments_blank_lines_and_safe_metadata) {
    const auto mesh = parse_obj_text(
        "# comment\n\n o Test\ng Group\ns off\n"
        "v 0 0 0 # position\nv 1 0 0\nv 0 1 0\nf 1 2 3\n");
    EXPECT_TRUE(mesh->positions().size() == 3U);
    EXPECT_TRUE(mesh->triangles().size() == 1U);
}

TEST(obj_rejects_malformed_vertex) {
    EXPECT_THROW((void)parse_obj_text("v 0 1\n"), pt::ObjLoadError);
}

TEST(obj_rejects_malformed_face_index) {
    EXPECT_THROW((void)parse_obj_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf one 2 3\n"),
                 pt::ObjLoadError);
}

TEST(obj_rejects_index_zero) {
    EXPECT_THROW((void)parse_obj_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 2 3\n"),
                 pt::ObjLoadError);
}

TEST(obj_rejects_out_of_range_index) {
    EXPECT_THROW((void)parse_obj_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 4\n"),
                 pt::ObjLoadError);
}

TEST(obj_rejects_face_with_fewer_than_three_vertices) {
    EXPECT_THROW((void)parse_obj_text("v 0 0 0\nv 1 0 0\nf 1 2\n"),
                 pt::ObjLoadError);
}

TEST(obj_rejects_non_finite_coordinates) {
    EXPECT_THROW((void)parse_obj_text("v nan 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n"),
                 pt::ObjLoadError);
}

TEST(obj_rejects_material_library_statements) {
    EXPECT_THROW((void)parse_obj_text("mtllib material.mtl\n"), pt::ObjLoadError);
}

TEST(obj_missing_file_reports_error) {
    EXPECT_THROW((void)pt::load_obj_file("definitely-missing-pathtracer-fixture.obj"),
                 pt::ObjLoadError);
}

TEST(mesh_triangles_share_immutable_mesh_data) {
    const auto mesh = parse_obj_text(
        "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n");
    const auto primitives = pt::instantiate_mesh(mesh, matte());
    EXPECT_TRUE(primitives.size() == 2U);
    const auto* first = dynamic_cast<const pt::MeshTriangle*>(primitives[0].get());
    const auto* second = dynamic_cast<const pt::MeshTriangle*>(primitives[1].get());
    EXPECT_TRUE(first != nullptr && second != nullptr);
    EXPECT_TRUE(&first->mesh() == &second->mesh());
}

TEST(mesh_triangle_uses_geometric_normal_in_stage_two) {
    const auto mesh = parse_obj_text(
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 0 1 0\nf 1//1 2//1 3//1\n");
    const auto primitives = pt::instantiate_mesh(mesh, matte());
    pt::HitRecord hit{};
    EXPECT_TRUE(primitives[0]->hit({{0.2, 0.2, 1.0}, {0.0, 0.0, -1.0}},
                                   {0.0, 10.0}, hit));
    EXPECT_NEAR(hit.normal.z(), 1.0, tolerance);
    EXPECT_NEAR(hit.normal.y(), 0.0, tolerance);
}

TEST(procedural_height_field_has_expected_triangle_count) {
    const auto mesh = pt::make_height_field_mesh(8U, 4.0);
    EXPECT_TRUE(mesh->positions().size() == 81U);
    EXPECT_TRUE(mesh->triangles().size() == 128U);
}

TEST(acceleration_mode_parser_accepts_modes_and_rejects_invalid_name) {
    EXPECT_TRUE(pt::parse_acceleration_mode("linear") == pt::AccelerationMode::linear);
    EXPECT_TRUE(pt::parse_acceleration_mode("bvh") == pt::AccelerationMode::bvh);
    EXPECT_THROW((void)pt::parse_acceleration_mode("octree"), std::invalid_argument);
}

}  // namespace

int main() {
    int passed = 0;
    int failed = 0;
    for (const auto& test_case : test::registry()) {
        try {
            test_case.function();
            ++passed;
            std::cout << "[PASS] " << test_case.name << '\n';
        } catch (const std::exception& error) {
            ++failed;
            std::cerr << "[FAIL] " << test_case.name << ": " << error.what() << '\n';
        } catch (...) {
            ++failed;
            std::cerr << "[FAIL] " << test_case.name << ": unknown exception\n";
        }
    }

    std::cout << "\n" << passed << " passed, " << failed << " failed, "
              << test::registry().size() << " total\n";
    return failed == 0 ? 0 : 1;
}
