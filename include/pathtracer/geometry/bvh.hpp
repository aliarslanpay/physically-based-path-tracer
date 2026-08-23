#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "pathtracer/geometry/hittable.hpp"

namespace pt {

class Bvh final : public Hittable {
public:
    using Primitive = std::shared_ptr<const Hittable>;

    explicit Bvh(std::vector<Primitive> primitives);
    ~Bvh() override;

    [[nodiscard]] bool hit(const Ray& ray,
                           const Interval& ray_t,
                           HitRecord& record) const noexcept override;
    [[nodiscard]] Aabb bounding_box() const noexcept override;

    [[nodiscard]] std::size_t primitive_count() const noexcept {
        return primitives_.size();
    }
    [[nodiscard]] std::size_t node_count() const noexcept;
    [[nodiscard]] std::uint64_t structure_hash() const noexcept;

private:
    struct BuildEntry;
    struct Node;

    [[nodiscard]] std::size_t build_range(std::vector<BuildEntry>& entries,
                                          std::size_t begin,
                                          std::size_t end);
    [[nodiscard]] bool hit_node(std::size_t node_index,
                                const Ray& ray,
                                const Interval& ray_t,
                                HitRecord& record) const noexcept;

    std::vector<Node> nodes_;
    std::vector<Primitive> primitives_;
    std::vector<std::size_t> source_indices_;
};

}  // namespace pt
