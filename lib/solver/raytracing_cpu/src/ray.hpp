#pragma once
#include <cmath>
#include <limits>
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <utility>
#include <concepts>

namespace RfSim::Solver {

    enum class Axis: uint8_t {
        X = 0,
        Y = 1,
    };

    enum class Crossing : uint8_t {
        X      = 0b01,
        Y      = 0b10,
        Corner = X | Y,
    };

    [[nodiscard]] constexpr bool crosses(const Crossing c, const Axis a) noexcept {
        const auto bit = static_cast<uint8_t>(1U << std::to_underlying(a));
        return (std::to_underlying(c) & bit) != 0;
    }

    template <typename T>
    struct Vec2D {
        T x{0};
        T y{0};

        constexpr Vec2D &operator+=(const Vec2D &o) noexcept {
            x += o.x;
            y += o.y;
            return *this;
        }

        constexpr Vec2D &operator-=(const Vec2D &o) noexcept {
            x -= o.x;
            y -= o.y;
            return *this;
        }

        constexpr Vec2D &operator*=(T s) noexcept {
            x *= s;
            y *= s;
            return *this;
        }

        constexpr Vec2D &operator/=(T s) noexcept requires std::floating_point<T> {
            x /= s;
            y /= s;
            return *this;
        }

        friend constexpr Vec2D operator+(Vec2D a, const Vec2D &b) noexcept {
            return a += b;
        }

        friend constexpr Vec2D operator-(Vec2D a, const Vec2D &b) noexcept {
            return a -= b;
        }

        friend constexpr Vec2D operator-(const Vec2D &v) noexcept {
            return {.x = -v.x, .y = -v.y};
        }

        friend constexpr Vec2D operator*(Vec2D v, T s) noexcept {
            return v *= s;
        }

        friend constexpr Vec2D operator*(T s, Vec2D v) noexcept {
            return v *= s;
        }

        friend constexpr Vec2D operator/(Vec2D v, T s) noexcept requires std::floating_point<T> {
            return v /= s;
        }

        constexpr bool operator==(const Vec2D &) const noexcept = default;

        // ReSharper disable once CppNonExplicitConversionOperator
        operator std::pair<int, int>() const noexcept requires std::same_as<T, int> {
            return {x, y};
        }
    };

    template <typename T>
    [[nodiscard]] constexpr T dot(const Vec2D<T> &a, const Vec2D<T> &b) noexcept {
        return (a.x * b.x) + (a.y * b.y);
    }

    template <std::floating_point T>
    [[nodiscard]] constexpr T length(const Vec2D<T> &v) noexcept {
        return std::sqrt(dot(v, v));
    }

    template <std::floating_point T>
    [[nodiscard]] constexpr Vec2D<T> normalized(const Vec2D<T> &v) noexcept {
        const T len = length(v);
        assert(len > T{0} && "cannot normalize zero vector");
        return v / len;
    }

    template <std::floating_point T>
    [[nodiscard]] constexpr Vec2D<T> reflect(const Vec2D<T> &d, const Vec2D<T> &n) noexcept {
        return d - (T{2} * dot(d, n) * n);
    }

    [[nodiscard]] constexpr Vec2D<float> axisNormal(const Axis axis) noexcept {
        switch (axis) {
        case Axis::X:
            return {.x = 1.0F, .y = 0.0F};
        case Axis::Y:
            return {.x = 0.0F, .y = 1.0F};
        }
        std::unreachable();
    }

    struct Ray2D {
        Vec2D<float> origin;
        Vec2D<float> direction;
        Vec2D<int> startCell;
        float distanceOffset{0};
        float gain{1};
        unsigned int bounces{0};

        [[nodiscard]] constexpr Vec2D<float> pointAt(const float t) const noexcept {
            return origin + t * direction;
        }
    };

    class RayTraversal2D {
    public:
        RayTraversal2D(const Vec2D<float> origin, const Vec2D<float> direction, const Vec2D<int> startCell) noexcept
            : m_origin{origin},
              m_direction{direction},
              m_step{.x = direction.x > 0 ? 1 : -1, .y = direction.y > 0 ? 1 : -1},
              m_boundaryOffset{.x = direction.x > 0 ? 1 : 0, .y = direction.y > 0 ? 1 : 0},
              m_invDir{.x = safeInverse(direction.x), .y = safeInverse(direction.y)},
              m_pos{startCell},
              m_prevPos{startCell},
              m_tMaxX{initialTMax(origin.x, startCell.x, m_boundaryOffset.x, direction.x, m_invDir.x)},
              m_tMaxY{initialTMax(origin.y, startCell.y, m_boundaryOffset.y, direction.y, m_invDir.y)},
              m_tExit{std::min(m_tMaxX, m_tMaxY)} {
            assert(std::abs(dot(direction, direction) - 1.0F) < 1e-4F && "direction must be a unit vector");

            assert(origin.x >= static_cast<float>(startCell.x) &&
                origin.x <= static_cast<float>(startCell.x + 1) &&
                origin.y >= static_cast<float>(startCell.y) &&
                origin.y <= static_cast<float>(startCell.y + 1) &&
                "origin must lie within startCell");
        }

        void advance() noexcept {
            m_prevPos = m_pos;
            m_tEntry = m_tExit;

            Crossing c;
            if (nearlyEqual(m_tMaxX, m_tMaxY)) {
                c = Crossing::Corner;
            } else {
                c = m_tMaxX < m_tMaxY ? Crossing::X : Crossing::Y;
            }

            if (crosses(c, Axis::X)) {
                assert(m_direction.x != 0.0F);
                m_pos.x += m_step.x;
                m_tMaxX = boundaryT(m_origin.x, m_pos.x, m_boundaryOffset.x, m_invDir.x);
            }
            if (crosses(c, Axis::Y)) {
                assert(m_direction.y != 0.0F);
                m_pos.y += m_step.y;
                m_tMaxY = boundaryT(m_origin.y, m_pos.y, m_boundaryOffset.y, m_invDir.y);
            }

            m_tExit = std::min(m_tMaxX, m_tMaxY);
            m_lastCrossing = c;
        }

        [[nodiscard]] Vec2D<float> entryPoint() const noexcept {
            assert(m_pos != m_prevPos && "entryPoint() requires at least one advance()");
            const auto [ax, ay] = m_origin + m_tEntry * m_direction;
            const auto bx = static_cast<float>(std::max(m_pos.x, m_prevPos.x));
            const auto by = static_cast<float>(std::max(m_pos.y, m_prevPos.y));

            switch (m_lastCrossing) {
            case Crossing::X:
                return {.x = bx, .y = std::clamp(ay, static_cast<float>(m_pos.y), static_cast<float>(m_pos.y + 1))};
            case Crossing::Y:
                return {.x = std::clamp(ax, static_cast<float>(m_pos.x), static_cast<float>(m_pos.x + 1)), .y = by};
            case Crossing::Corner:
                return {.x = bx, .y = by};
            }
            std::unreachable();
        }

        [[nodiscard]] Vec2D<int> pos() const noexcept {
            return m_pos;
        }

        [[nodiscard]] Vec2D<int> prevPos() const noexcept {
            return m_prevPos;
        }

        [[nodiscard]] float tEntry() const noexcept {
            return m_tEntry;
        }

        [[nodiscard]] float tExit() const noexcept {
            return m_tExit;
        }

        [[nodiscard]] Crossing lastCrossing() const noexcept {
            assert(m_pos != m_prevPos && "lastCrossing() requires at least one advance()");
            return m_lastCrossing;
        }

        [[nodiscard]] std::pair<Vec2D<int>, Vec2D<int>> skippedCells() const noexcept {
            assert(m_lastCrossing == Crossing::Corner);
            return {
                {.x = m_pos.x, .y = m_prevPos.y},
                {.x = m_prevPos.x, .y = m_pos.y},
            };
        }

    private:
        static float safeInverse(const float d) noexcept {
            return d != 0.0F ? 1.0F / d : std::numeric_limits<float>::infinity();
        }

        // t at which the ray reaches the next boundary of `cell` on this axis.
        static float boundaryT(const float origin,
                               const int cell,
                               const int boundaryOffset,
                               const float invDir) noexcept {
            return (static_cast<float>(cell + boundaryOffset) - origin) * invDir;
        }

        // Constructor-only variant guarding against 0 * inf when origin lies on the boundary.
        static float initialTMax(const float origin,
                                 const int cell,
                                 const int boundaryOffset,
                                 const float direction,
                                 const float invDir) noexcept {
            if (direction == 0.0F) return std::numeric_limits<float>::infinity();
            return boundaryT(origin, cell, boundaryOffset, invDir);
        }

        [[nodiscard]] static bool nearlyEqual(const float a, const float b) noexcept {
            constexpr float k_absTolerance = 1e-4F;
            constexpr float k_ulpTolerance = 4.0F * std::numeric_limits<float>::epsilon();
            if (!std::isfinite(a) || !std::isfinite(b)) return false;
            const float tolerance = std::max(k_absTolerance, k_ulpTolerance * std::max(std::abs(a), std::abs(b)));
            return std::abs(a - b) <= tolerance;
        }

        // Ray definition
        Vec2D<float> m_origin;
        Vec2D<float> m_direction;

        // Per-axis stepping data
        Vec2D<int> m_step;
        Vec2D<int> m_boundaryOffset; // 1 if moving in +axis (next boundary is cell+1), else 0
        Vec2D<float> m_invDir;

        // Grid position
        Vec2D<int> m_pos;
        Vec2D<int> m_prevPos;

        // Ray parameters
        float m_tMaxX;
        float m_tMaxY;
        float m_tExit;
        float m_tEntry{0};
        Crossing m_lastCrossing{Crossing::X}; // meaningful only after the first advance()
    };
}
