#include <cmath>
#include <cstdint>
#include <exception>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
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
