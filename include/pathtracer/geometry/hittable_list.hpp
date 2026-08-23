#pragma once

#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "pathtracer/geometry/hittable.hpp"

namespace pt {

class HittableList final : public Hittable {
public:
    using Object = std::shared_ptr<const Hittable>;

    HittableList() = default;
    explicit HittableList(std::vector<Object> objects);

    void add(std::unique_ptr<Hittable> object) {
        if (!object) {
            throw std::invalid_argument("Cannot add a null geometry object");
        }
        objects_.emplace_back(std::move(object));
    }

    void add_shared(Object object) {
        if (!object) {
            throw std::invalid_argument("Cannot add a null geometry object");
        }
        objects_.push_back(std::move(object));
    }

    void clear() noexcept { objects_.clear(); }
    [[nodiscard]] std::size_t size() const noexcept { return objects_.size(); }
    [[nodiscard]] const std::vector<Object>& objects() const noexcept { return objects_; }

    [[nodiscard]] bool hit(const Ray& ray,
                           const Interval& ray_t,
                           HitRecord& record) const noexcept override;
    [[nodiscard]] Aabb bounding_box() const noexcept override;

private:
    std::vector<Object> objects_;
};

}  // namespace pt
