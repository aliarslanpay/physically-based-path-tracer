#include "pathtracer/scenes/scene.hpp"

#include <filesystem>
#include <memory>
#include <stdexcept>

#include "pathtracer/geometry/sphere.hpp"
#include "pathtracer/geometry/triangle.hpp"
#include "pathtracer/geometry/triangle_mesh.hpp"
#include "pathtracer/io/obj_loader.hpp"
#include "pathtracer/materials/standard_materials.hpp"
#include "pathtracer/scenes/procedural_mesh.hpp"

#ifndef PATHTRACER_ASSET_DIR
#define PATHTRACER_ASSET_DIR "assets/models"
#endif

namespace pt {
namespace {

using MaterialPtr = std::shared_ptr<const Material>;

void add_sphere(HittableList& world,
                Point3 center,
                double radius,
                const MaterialPtr& material) {
    world.add(std::make_unique<Sphere>(center, radius, material));
}

void add_triangle(HittableList& world,
                  Point3 first,
                  Point3 second,
                  Point3 third,
                  const MaterialPtr& material) {
    world.add(std::make_unique<Triangle>(first, second, third, material));
}

void add_quad(HittableList& world,
              Point3 first,
              Point3 second,
              Point3 third,
              Point3 fourth,
              const MaterialPtr& material) {
    add_triangle(world, first, second, third, material);
    add_triangle(world, first, third, fourth, material);
}

void add_mesh(HittableList& world,
              const std::shared_ptr<const TriangleMeshData>& mesh,
              const MaterialPtr& material) {
    for (auto& primitive : instantiate_mesh(mesh, material)) {
        world.add_shared(std::move(primitive));
    }
}

[[nodiscard]] Scene material_showcase() {
    Scene scene{};
    scene.name = "materials";
    scene.camera = {.image_width = 480,
                    .aspect_ratio = 16.0 / 9.0,
                    .vertical_field_of_view_degrees = 35.0,
                    .position = {7.2, 3.2, 6.5},
                    .target = {0.4, 1.0, 0.0},
                    .up = {0.0, 1.0, 0.0}};
    scene.render = {.samples_per_pixel = 64, .maximum_depth = 12, .seed = 42};
    scene.background = Background::vertical_gradient({0.025, 0.035, 0.06},
                                                     {0.30, 0.42, 0.65});
    scene.exposure = 1.15;
    scene.default_output = "output/materials.ppm";

    const auto ground = std::make_shared<Lambertian>(Color{0.55, 0.58, 0.62});
    const auto diffuse = std::make_shared<Lambertian>(Color{0.78, 0.16, 0.09});
    const auto glass = std::make_shared<Dielectric>(1.5);
    const auto metal = std::make_shared<Metal>(Color{0.92, 0.75, 0.32}, 0.08);
    const auto light = std::make_shared<Emissive>(Color{5.0, 4.4, 3.5}, true);

    add_sphere(scene.world, {0.0, -1000.0, 0.0}, 1000.0, ground);
    add_sphere(scene.world, {-1.7, 1.0, 0.0}, 1.0, diffuse);
    add_sphere(scene.world, {0.65, 1.0, 0.0}, 1.0, glass);
    add_sphere(scene.world, {2.9, 1.0, 0.0}, 1.0, metal);
    add_sphere(scene.world, {-2.5, 3.2, -0.5}, 0.55, light);
    return scene;
}

[[nodiscard]] Scene cornell_style() {
    Scene scene{};
    scene.name = "cornell";
    scene.camera = {.image_width = 360,
                    .aspect_ratio = 1.0,
                    .vertical_field_of_view_degrees = 39.0,
                    .position = {0.0, 2.0, 7.6},
                    .target = {0.0, 2.0, 0.0},
                    .up = {0.0, 1.0, 0.0}};
    scene.render = {.samples_per_pixel = 96, .maximum_depth = 14, .seed = 42};
    scene.background = Background::solid({0.0, 0.0, 0.0});
    scene.exposure = 1.35;
    scene.default_output = "output/cornell.ppm";

    const auto white = std::make_shared<Lambertian>(Color{0.73, 0.73, 0.73});
    const auto red = std::make_shared<Lambertian>(Color{0.72, 0.08, 0.06});
    const auto green = std::make_shared<Lambertian>(Color{0.10, 0.55, 0.18});
    const auto blue = std::make_shared<Lambertian>(Color{0.10, 0.20, 0.65});
    const auto metal = std::make_shared<Metal>(Color{0.82, 0.86, 0.90}, 0.14);
    const auto ceiling_light = std::make_shared<Emissive>(Color{10.5, 9.5, 7.5});

    add_quad(scene.world, {-2.0, 0.0, 2.0}, {2.0, 0.0, 2.0},
             {2.0, 0.0, -2.0}, {-2.0, 0.0, -2.0}, white);  // floor, +Y
    add_quad(scene.world, {-2.0, 4.0, -2.0}, {2.0, 4.0, -2.0},
             {2.0, 4.0, 2.0}, {-2.0, 4.0, 2.0}, white);  // ceiling, -Y
    add_quad(scene.world, {-2.0, 0.0, -2.0}, {2.0, 0.0, -2.0},
             {2.0, 4.0, -2.0}, {-2.0, 4.0, -2.0}, white);  // back, +Z
    add_quad(scene.world, {-2.0, 0.0, 2.0}, {-2.0, 0.0, -2.0},
             {-2.0, 4.0, -2.0}, {-2.0, 4.0, 2.0}, red);  // left, +X
    add_quad(scene.world, {2.0, 0.0, -2.0}, {2.0, 0.0, 2.0},
             {2.0, 4.0, 2.0}, {2.0, 4.0, -2.0}, green);  // right, -X

    add_quad(scene.world, {-1.15, 3.985, -1.10}, {1.15, 3.985, -1.10},
             {1.15, 3.985, 1.10}, {-1.15, 3.985, 1.10}, ceiling_light);
    add_sphere(scene.world, {-0.78, 0.82, -0.35}, 0.82, blue);
    add_sphere(scene.world, {0.82, 0.63, 0.45}, 0.63, metal);
    return scene;
}

[[nodiscard]] Scene triangle_gallery() {
    Scene scene{};
    scene.name = "triangles";
    scene.camera = {.image_width = 480,
                    .aspect_ratio = 16.0 / 9.0,
                    .vertical_field_of_view_degrees = 37.0,
                    .position = {0.0, 2.3, 7.5},
                    .target = {0.0, 1.15, -0.4},
                    .up = {0.0, 1.0, 0.0}};
    scene.render = {.samples_per_pixel = 64, .maximum_depth = 12, .seed = 42};
    scene.background = Background::vertical_gradient({0.015, 0.02, 0.04},
                                                     {0.18, 0.28, 0.48});
    scene.exposure = 1.2;
    scene.default_output = "output/triangles.ppm";

    const auto ground = std::make_shared<Lambertian>(Color{0.52, 0.55, 0.60});
    const auto orange = std::make_shared<Lambertian>(Color{0.90, 0.22, 0.05});
    const auto cyan = std::make_shared<Lambertian>(Color{0.06, 0.55, 0.70});
    const auto gold = std::make_shared<Metal>(Color{0.95, 0.72, 0.20}, 0.12);
    const auto glass = std::make_shared<Dielectric>(1.5);

    add_sphere(scene.world, {0.0, -1000.0, 0.0}, 1000.0, ground);

    // Three independent, camera-facing triangles make the primitive unmistakable.
    add_triangle(scene.world, {-3.0, 0.05, 0.0}, {-0.9, 0.05, 0.0},
                 {-1.95, 2.30, 0.0}, orange);
    add_triangle(scene.world, {-0.95, 0.05, -0.75}, {0.95, 0.05, -0.75},
                 {0.0, 2.75, -0.75}, glass);
    add_triangle(scene.world, {0.95, 0.05, 0.15}, {3.10, 0.05, 0.15},
                 {2.02, 2.15, 0.15}, gold);

    // A small tetrahedral form proves triangles also compose 3D geometry.
    const Point3 apex{0.0, 1.55, -2.65};
    const Point3 a{-0.85, 0.05, -2.05};
    const Point3 b{0.85, 0.05, -2.05};
    const Point3 c{0.0, 0.05, -3.45};
    add_triangle(scene.world, a, b, apex, cyan);
    add_triangle(scene.world, b, c, apex, orange);
    add_triangle(scene.world, c, a, apex, gold);

    return scene;
}

[[nodiscard]] Scene mesh_showcase() {
    Scene scene{};
    scene.name = "mesh";
    scene.camera = {.image_width = 480,
                    .aspect_ratio = 16.0 / 9.0,
                    .vertical_field_of_view_degrees = 35.0,
                    .position = {4.8, 2.6, 6.3},
                    .target = {0.0, 0.15, 0.0},
                    .up = {0.0, 1.0, 0.0}};
    scene.render = {.samples_per_pixel = 96, .maximum_depth = 12, .seed = 42};
    scene.background = Background::vertical_gradient({0.025, 0.035, 0.065},
                                                     {0.22, 0.34, 0.56});
    scene.exposure = 1.15;
    scene.default_output = "output/mesh.ppm";

    const auto ground = std::make_shared<Lambertian>(Color{0.48, 0.51, 0.56});
    const auto mesh_material = std::make_shared<Metal>(Color{0.18, 0.62, 0.88}, 0.16);
    const auto light = std::make_shared<Emissive>(Color{3.8, 3.4, 2.8}, true);
    const auto mesh = load_obj_file(
        std::filesystem::path{PATHTRACER_ASSET_DIR} / "faceted_gem.obj");

    add_sphere(scene.world, {0.0, -1001.35, 0.0}, 1000.0, ground);
    add_mesh(scene.world, mesh, mesh_material);
    add_sphere(scene.world, {-2.4, 1.90, -0.7}, 0.55, light);
    return scene;
}

[[nodiscard]] Scene mesh_benchmark_scene() {
    Scene scene{};
    scene.name = "mesh-benchmark";
    scene.camera = {.image_width = 320,
                    .aspect_ratio = 16.0 / 9.0,
                    .vertical_field_of_view_degrees = 42.0,
                    .position = {5.8, 5.0, 7.3},
                    .target = {0.0, 0.0, 0.0},
                    .up = {0.0, 1.0, 0.0}};
    scene.render = {.samples_per_pixel = 4, .maximum_depth = 4, .seed = 42};
    scene.background = Background::vertical_gradient({0.12, 0.17, 0.24},
                                                     {0.48, 0.62, 0.82});
    scene.exposure = 1.0;
    scene.default_output = "output/mesh-benchmark.ppm";

    const auto material = std::make_shared<Lambertian>(Color{0.32, 0.62, 0.28});
    add_mesh(scene.world, make_height_field_mesh(45U, 8.0), material);
    return scene;
}

}  // namespace

Scene make_scene(std::string_view name) {
    if (name == "materials") {
        return material_showcase();
    }
    if (name == "cornell") {
        return cornell_style();
    }
    if (name == "triangles") {
        return triangle_gallery();
    }
    if (name == "mesh") {
        return mesh_showcase();
    }
    if (name == "mesh-benchmark") {
        return mesh_benchmark_scene();
    }
    throw std::invalid_argument("Unknown scene '" + std::string{name} +
                                "'. Available scenes: materials, cornell, triangles, mesh, "
                                "mesh-benchmark");
}

}  // namespace pt
