#include "pathtracer/geometry/bvh.hpp"

#include <algorithm>
#include <bit>
#include <limits>
#include <span>
#include <stdexcept>

namespace pt {
namespace {

constexpr std::size_t leaf_capacity = 4U;
constexpr std::size_t invalid_node = std::numeric_limits<std::size_t>::max();
constexpr std::uint64_t fnv_offset = 14695981039346656037ULL;
constexpr std::uint64_t fnv_prime = 1099511628211ULL;

void hash_value(std::uint64_t& hash, std::uint64_t value) noexcept {
    for (unsigned int byte = 0; byte < 8U; ++byte) {
        hash ^= (value >> (byte * 8U)) & 0xffU;
        hash *= fnv_prime;
    }
}

}  // namespace

struct Bvh::BuildEntry {
    Primitive primitive;
    Aabb bounds;
    Point3 centroid;
    std::size_t source_index;
};

struct Bvh::Node {
    Aabb bounds{};
    std::size_t left{invalid_node};
    std::size_t right{invalid_node};
    std::size_t first_primitive{0U};
    std::size_t primitive_count{0U};
    std::size_t split_axis{0U};

    [[nodiscard]] bool is_leaf() const noexcept { return primitive_count > 0U; }
};

Bvh::~Bvh() = default;

std::size_t Bvh::node_count() const noexcept { return nodes_.size(); }

Bvh::Bvh(std::vector<Primitive> primitives) {
    if (primitives.empty()) {
        return;
    }

    std::vector<BuildEntry> entries;
    entries.reserve(primitives.size());
    for (std::size_t index = 0; index < primitives.size(); ++index) {
        if (!primitives[index]) {
            throw std::invalid_argument("BVH cannot contain a null primitive");
        }
        const Aabb bounds = primitives[index]->bounding_box();
        if (!bounds.valid()) {
            throw std::invalid_argument("Every BVH primitive must have a valid bounding box");
        }
        entries.push_back({std::move(primitives[index]), bounds, bounds.centroid(), index});
    }

    nodes_.reserve(2U * entries.size());
    primitives_.reserve(entries.size());
    source_indices_.reserve(entries.size());
    static_cast<void>(build_range(entries, 0U, entries.size()));
}

std::size_t Bvh::build_range(std::vector<BuildEntry>& entries,
                             std::size_t begin,
                             std::size_t end) {
    Aabb bounds{};
    Aabb centroid_bounds{};
    for (std::size_t index = begin; index < end; ++index) {
        bounds = Aabb::surrounding(bounds, entries[index].bounds);
        centroid_bounds =
            Aabb::surrounding(centroid_bounds,
                              Aabb{entries[index].centroid, entries[index].centroid});
    }

    const std::size_t count = end - begin;
    const std::size_t node_index = nodes_.size();
    nodes_.push_back(Node{.bounds = bounds});

    if (count <= leaf_capacity) {
        nodes_[node_index].first_primitive = primitives_.size();
        nodes_[node_index].primitive_count = count;
        for (std::size_t index = begin; index < end; ++index) {
            primitives_.push_back(std::move(entries[index].primitive));
            source_indices_.push_back(entries[index].source_index);
        }
        return node_index;
    }

    const std::size_t axis = centroid_bounds.longest_axis();
    auto range = std::span<BuildEntry>{entries}.subspan(begin, count);
    std::sort(range.begin(), range.end(), [axis](const BuildEntry& left,
                                                 const BuildEntry& right) {
        const double left_coordinate = left.centroid[axis];
        const double right_coordinate = right.centroid[axis];
        if (left_coordinate != right_coordinate) {
            return left_coordinate < right_coordinate;
        }
        return left.source_index < right.source_index;
    });

    const std::size_t middle = begin + count / 2U;
    const std::size_t left = build_range(entries, begin, middle);
    const std::size_t right = build_range(entries, middle, end);
    nodes_[node_index].left = left;
    nodes_[node_index].right = right;
    nodes_[node_index].split_axis = axis;
    return node_index;
}

bool Bvh::hit(const Ray& ray,
              const Interval& ray_t,
              HitRecord& record) const noexcept {
    return !nodes_.empty() && hit_node(0U, ray, ray_t, record);
}

bool Bvh::hit_node(std::size_t node_index,
                   const Ray& ray,
                   const Interval& ray_t,
                   HitRecord& record) const noexcept {
    const Node& node = nodes_[node_index];
    if (!node.bounds.hit(ray, ray_t)) {
        return false;
    }

    if (node.is_leaf()) {
        bool hit_anything = false;
        double closest = ray_t.maximum();
        HitRecord candidate{};
        const std::size_t end = node.first_primitive + node.primitive_count;
        for (std::size_t index = node.first_primitive; index < end; ++index) {
            if (primitives_[index]->hit(ray, {ray_t.minimum(), closest}, candidate)) {
                closest = candidate.t;
                record = candidate;
                hit_anything = true;
            }
        }
        return hit_anything;
    }

    std::size_t first_child = node.left;
    std::size_t second_child = node.right;
    if (ray.direction()[node.split_axis] < 0.0) {
        std::swap(first_child, second_child);
    }

    HitRecord first_record{};
    const bool hit_first = hit_node(first_child, ray, ray_t, first_record);
    const double closest = hit_first ? first_record.t : ray_t.maximum();
    HitRecord second_record{};
    const bool hit_second =
        hit_node(second_child, ray, {ray_t.minimum(), closest}, second_record);

    if (hit_second) {
        record = second_record;
        return true;
    }
    if (hit_first) {
        record = first_record;
        return true;
    }
    return false;
}

Aabb Bvh::bounding_box() const noexcept {
    return nodes_.empty() ? Aabb{} : nodes_.front().bounds;
}

std::uint64_t Bvh::structure_hash() const noexcept {
    std::uint64_t hash = fnv_offset;
    hash_value(hash, static_cast<std::uint64_t>(nodes_.size()));
    hash_value(hash, static_cast<std::uint64_t>(primitives_.size()));
    for (const Node& node : nodes_) {
        const Point3 low = node.bounds.minimum();
        const Point3 high = node.bounds.maximum();
        hash_value(hash, std::bit_cast<std::uint64_t>(low.x()));
        hash_value(hash, std::bit_cast<std::uint64_t>(low.y()));
        hash_value(hash, std::bit_cast<std::uint64_t>(low.z()));
        hash_value(hash, std::bit_cast<std::uint64_t>(high.x()));
        hash_value(hash, std::bit_cast<std::uint64_t>(high.y()));
        hash_value(hash, std::bit_cast<std::uint64_t>(high.z()));
        hash_value(hash, static_cast<std::uint64_t>(node.left));
        hash_value(hash, static_cast<std::uint64_t>(node.right));
        hash_value(hash, static_cast<std::uint64_t>(node.first_primitive));
        hash_value(hash, static_cast<std::uint64_t>(node.primitive_count));
        hash_value(hash, static_cast<std::uint64_t>(node.split_axis));
    }
    for (const std::size_t index : source_indices_) {
        hash_value(hash, static_cast<std::uint64_t>(index));
    }
    return hash;
}

}  // namespace pt
