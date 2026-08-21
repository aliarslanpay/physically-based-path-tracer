#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

#include "pathtracer/core/constants.hpp"

namespace pt {

class Vec3 {
public:
    constexpr Vec3() noexcept = default;
    constexpr Vec3(double x, double y, double z) noexcept : values_{x, y, z} {}

    [[nodiscard]] constexpr double x() const noexcept { return values_[0]; }
    [[nodiscard]] constexpr double y() const noexcept { return values_[1]; }
    [[nodiscard]] constexpr double z() const noexcept { return values_[2]; }

    [[nodiscard]] constexpr double operator[](std::size_t index) const noexcept {
        return values_[index];
    }
    [[nodiscard]] constexpr double& operator[](std::size_t index) noexcept {
        return values_[index];
    }

    [[nodiscard]] constexpr Vec3 operator-() const noexcept {
        return {-values_[0], -values_[1], -values_[2]};
    }

    constexpr Vec3& operator+=(const Vec3& other) noexcept {
        values_[0] += other.values_[0];
        values_[1] += other.values_[1];
        values_[2] += other.values_[2];
        return *this;
    }

    constexpr Vec3& operator-=(const Vec3& other) noexcept {
        values_[0] -= other.values_[0];
        values_[1] -= other.values_[1];
        values_[2] -= other.values_[2];
        return *this;
    }

    constexpr Vec3& operator*=(double scalar) noexcept {
        values_[0] *= scalar;
        values_[1] *= scalar;
        values_[2] *= scalar;
        return *this;
    }

    Vec3& operator/=(double scalar) {
        if (scalar == 0.0) {
            throw std::domain_error("Vec3 division by zero");
        }
        return *this *= (1.0 / scalar);
    }

    [[nodiscard]] constexpr double length_squared() const noexcept {
        return values_[0] * values_[0] + values_[1] * values_[1] +
               values_[2] * values_[2];
    }

    [[nodiscard]] double length() const noexcept { return std::sqrt(length_squared()); }

    [[nodiscard]] bool near_zero(
        double epsilon = constants::near_zero_epsilon) const noexcept {
        return std::abs(values_[0]) < epsilon && std::abs(values_[1]) < epsilon &&
               std::abs(values_[2]) < epsilon;
    }

    [[nodiscard]] bool is_finite() const noexcept {
        return std::isfinite(values_[0]) && std::isfinite(values_[1]) &&
               std::isfinite(values_[2]);
    }

    [[nodiscard]] Vec3 normalized() const noexcept {
        const double magnitude = length();
        if (!std::isfinite(magnitude) || magnitude <= constants::direction_epsilon) {
            return {};
        }
        Vec3 result = *this;
        result *= (1.0 / magnitude);
        return result;
    }

private:
    double values_[3]{0.0, 0.0, 0.0};
};

using Point3 = Vec3;
using Color = Vec3;

[[nodiscard]] constexpr Vec3 operator+(Vec3 lhs, const Vec3& rhs) noexcept {
    return lhs += rhs;
}

[[nodiscard]] constexpr Vec3 operator-(Vec3 lhs, const Vec3& rhs) noexcept {
    return lhs -= rhs;
}

[[nodiscard]] constexpr Vec3 operator*(Vec3 vector, double scalar) noexcept {
    return vector *= scalar;
}

[[nodiscard]] constexpr Vec3 operator*(double scalar, Vec3 vector) noexcept {
    return vector *= scalar;
}

[[nodiscard]] constexpr Vec3 operator*(const Vec3& lhs, const Vec3& rhs) noexcept {
    return {lhs.x() * rhs.x(), lhs.y() * rhs.y(), lhs.z() * rhs.z()};
}

[[nodiscard]] inline Vec3 operator/(Vec3 vector, double scalar) {
    return vector /= scalar;
}

[[nodiscard]] constexpr double dot(const Vec3& lhs, const Vec3& rhs) noexcept {
    return lhs.x() * rhs.x() + lhs.y() * rhs.y() + lhs.z() * rhs.z();
}

[[nodiscard]] constexpr Vec3 cross(const Vec3& lhs, const Vec3& rhs) noexcept {
    return {lhs.y() * rhs.z() - lhs.z() * rhs.y(),
            lhs.z() * rhs.x() - lhs.x() * rhs.z(),
            lhs.x() * rhs.y() - lhs.y() * rhs.x()};
}

[[nodiscard]] inline Vec3 reflect(const Vec3& incident, const Vec3& normal) noexcept {
    return incident - 2.0 * dot(incident, normal) * normal;
}

[[nodiscard]] inline bool refract(const Vec3& unit_incident,
                                  const Vec3& normal,
                                  double eta_ratio,
                                  Vec3& refracted) noexcept {
    const double cos_theta = std::min(dot(-unit_incident, normal), 1.0);
    const Vec3 perpendicular = eta_ratio * (unit_incident + cos_theta * normal);
    const double parallel_squared = 1.0 - perpendicular.length_squared();
    if (parallel_squared < -constants::direction_epsilon) {
        return false;
    }
    refracted = perpendicular - std::sqrt(std::max(0.0, parallel_squared)) * normal;
    return refracted.is_finite();
}

}  // namespace pt
