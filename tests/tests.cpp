#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "pathtracer/core/cli.hpp"
#include "pathtracer/core/interval.hpp"
#include "pathtracer/core/random.hpp"
#include "pathtracer/core/ray.hpp"
#include "pathtracer/core/vec3.hpp"
#include "pathtracer/geometry/hittable_list.hpp"
#include "pathtracer/geometry/sphere.hpp"
#include "pathtracer/geometry/triangle.hpp"
#include "pathtracer/materials/standard_materials.hpp"
#include "pathtracer/rendering/camera.hpp"
#include "pathtracer/rendering/color_pipeline.hpp"
#include "pathtracer/rendering/renderer.hpp"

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
