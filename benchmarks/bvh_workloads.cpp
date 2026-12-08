#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string_view>
#include <vector>

#include "pathtracer/core/random.hpp"
#include "pathtracer/geometry/bvh.hpp"
#include "pathtracer/geometry/hittable_list.hpp"
#include "pathtracer/geometry/sphere.hpp"
#include "pathtracer/materials/standard_materials.hpp"

namespace {

using Clock = std::chrono::steady_clock;
constexpr std::size_t ray_count = 32'768U;
constexpr std::size_t run_count = 9U;
constexpr pt::Interval query_interval{1.0e-6, 100.0};

struct Scene {
    pt::HittableList linear;
    std::vector<pt::Point3> centers;
};

[[nodiscard]] Scene make_scene(std::size_t count, double spacing) {
    Scene scene;
    const auto material = std::make_shared<pt::Lambertian>(pt::Color{0.5, 0.5, 0.5});
    for (std::size_t index = 0; index < count; ++index) {
        const pt::Point3 center{spacing * static_cast<double>(index % 8U),
                                spacing * static_cast<double>(index / 8U), 0.0};
        scene.centers.push_back(center);
        scene.linear.add(std::make_unique<pt::Sphere>(center, 1.0, material));
    }
    return scene;
}

enum class Rays { primary, corner_miss, root_miss, oblique, inside };

[[nodiscard]] std::vector<pt::Ray> make_rays(const Scene& scene, Rays kind) {
    pt::RandomGenerator rng{28409U};
    std::vector<pt::Ray> rays;
    rays.reserve(ray_count);
    for (std::size_t index = 0; index < ray_count; ++index) {
        const auto& center = scene.centers[index * scene.centers.size() / ray_count];
        const double x = rng.uniform(-0.15, 0.15);
        const double y = rng.uniform(-0.15, 0.15);
        switch (kind) {
        case Rays::primary:
            rays.emplace_back(center + pt::Vec3{x, y, -5}, pt::Vec3{0, 0, 1});
            break;
        case Rays::corner_miss:
            rays.emplace_back(center + pt::Vec3{0.9 + x * 0.1, 0.9 + y * 0.1, -5},
                              pt::Vec3{0, 0, 1});
            break;
        case Rays::root_miss:
            rays.emplace_back(center + pt::Vec3{x, y + 100, -5}, pt::Vec3{0, 0, 1});
            break;
        case Rays::oblique:
            rays.emplace_back(center + pt::Vec3{x, y, -5},
                              pt::Vec3{rng.uniform(-1, 1), rng.uniform(-1, 1), 1});
            break;
        case Rays::inside:
            rays.emplace_back(center + pt::Vec3{x, y, 0},
                              pt::Vec3{rng.uniform(-1, 1), rng.uniform(-1, 1), 1});
            break;
        }
    }
    return rays;
}

struct QueryResult {
    std::size_t hits{};
    double sum{};
};

[[nodiscard]] QueryResult query(const pt::Hittable& world, const std::vector<pt::Ray>& rays) {
    QueryResult result;
    for (const pt::Ray& ray : rays) {
        pt::HitRecord hit{};
        if (world.hit(ray, query_interval, hit)) {
            ++result.hits;
            result.sum += hit.t;
        }
    }
    return result;
}

class CountedPrimitive final : public pt::Hittable {
public:
    CountedPrimitive(const pt::Hittable& primitive, std::size_t& count)
        : primitive_{primitive}, count_{count} {}

    [[nodiscard]] bool hit(const pt::Ray& ray, const pt::Interval& interval,
                           pt::HitRecord& record) const noexcept override {
        ++count_;
        return primitive_.hit(ray, interval, record);
    }

    [[nodiscard]] pt::Aabb bounding_box() const noexcept override {
        return primitive_.bounding_box();
    }

private:
    const pt::Hittable& primitive_;
    std::size_t& count_;
};

void measure(std::string_view name, const Scene& scene, const std::vector<pt::Ray>& rays) {
    const pt::Bvh bvh{scene.linear.objects()};
    std::size_t hits = 0;
    for (const auto& ray : rays) {
        pt::HitRecord linear_hit{}, bvh_hit{};
        const bool linear_result = scene.linear.hit(ray, query_interval, linear_hit);
        const bool bvh_result = bvh.hit(ray, query_interval, bvh_hit);
        if (linear_result != bvh_result ||
            (linear_result && (linear_hit.t != bvh_hit.t ||
                               (linear_hit.point - bvh_hit.point).length_squared() != 0.0 ||
                               (linear_hit.normal - bvh_hit.normal).length_squared() != 0.0 ||
                               linear_hit.front_face != bvh_hit.front_face ||
                               linear_hit.material != bvh_hit.material))) {
            throw std::runtime_error("Linear and BVH ray results differ");
        }
        hits += static_cast<std::size_t>(linear_result);
    }

    const auto linear_reference = query(scene.linear, rays);
    const auto bvh_reference = query(bvh, rays);
    std::array<double, run_count> linear_times{}, bvh_times{};
    const auto time = [&](const pt::Hittable& world, const QueryResult& reference) {
        const auto begin = Clock::now();
        const auto result = query(world, rays);
        const auto elapsed = std::chrono::duration<double, std::nano>(Clock::now() - begin);
        if (result.hits != reference.hits || result.sum != reference.sum) {
            throw std::runtime_error("Query batch changed across runs");
        }
        return elapsed.count() / static_cast<double>(rays.size());
    };
    for (std::size_t run = 0; run < run_count; ++run) {
        if (run % 2U == 0U) {
            linear_times[run] = time(scene.linear, linear_reference);
            bvh_times[run] = time(bvh, bvh_reference);
        } else {
            bvh_times[run] = time(bvh, bvh_reference);
            linear_times[run] = time(scene.linear, linear_reference);
        }
    }
    std::ranges::sort(linear_times);
    std::ranges::sort(bvh_times);

    // Measure primitive calls separately from the wall-clock runs.
    std::size_t primitive_tests = 0;
    pt::HittableList counted;
    for (const auto& object : scene.linear.objects()) {
        counted.add(std::make_unique<CountedPrimitive>(*object, primitive_tests));
    }
    const pt::Bvh counted_bvh{counted.objects()};
    if (query(counted_bvh, rays).hits != hits) {
        throw std::runtime_error("Instrumentation changed the hit count");
    }
    const double linear_median = linear_times[run_count / 2U];
    const double bvh_median = bvh_times[run_count / 2U];
    std::cout << name << ',' << scene.linear.size() << ',' << hits << ',' << bvh.node_count()
              << ',' << linear_median << ',' << bvh_median << ',' << linear_median / bvh_median
              << ',' << static_cast<double>(primitive_tests) / static_cast<double>(rays.size())
              << ',' << linear_times.front() << ',' << linear_times.back()
              << ',' << bvh_times.front() << ',' << bvh_times.back() << '\n';
}

}  // namespace

int main() {
    try {
        std::cout << "workload,primitives,hits,nodes,linear_ns,bvh_ns,speedup,"
                     "bvh_primitive_tests_per_ray,linear_min_ns,linear_max_ns,"
                     "bvh_min_ns,bvh_max_ns\n"
                  << std::fixed << std::setprecision(3);
        for (std::size_t count : {1U, 2U, 4U, 5U, 8U, 16U, 32U, 64U}) {
            const auto scene = make_scene(count, 3.0);
            measure("coherent", scene, make_rays(scene, Rays::primary));
        }
        const auto four = make_scene(4U, 3.0);
        measure("root-miss", four, make_rays(four, Rays::root_miss));
        const auto separated = make_scene(64U, 3.0);
        const auto overlapping = make_scene(64U, 0.0);
        measure("corner-miss-separated", separated, make_rays(separated, Rays::corner_miss));
        measure("corner-miss-coincident", overlapping, make_rays(overlapping, Rays::corner_miss));
        auto shuffled = make_rays(separated, Rays::primary);
        pt::RandomGenerator rng{61039U};
        for (std::size_t end = shuffled.size(); end > 1U; --end) {
            const std::size_t index =
                static_cast<std::size_t>(rng.uniform() * static_cast<double>(end));
            std::swap(shuffled[index], shuffled[end - 1U]);
        }
        measure("shuffled", separated, shuffled);
        measure("oblique", separated, make_rays(separated, Rays::oblique));
        measure("inside", separated, make_rays(separated, Rays::inside));
        measure("root-miss", separated, make_rays(separated, Rays::root_miss));
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "workload benchmark error: " << error.what() << '\n';
        return 1;
    }
}
