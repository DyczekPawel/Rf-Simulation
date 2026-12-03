#pragma once
#include "fdtd_fields.hpp"

#include <cstddef>
#include <simd>

#include <xmmintrin.h>

namespace RfSim::Solver::Detail {
    /// The two half steps of the Yee update, as one solver runs them (scalar or SIMD).
    struct Kernels {
        void (*updateH)(const FieldView &f, float courant, const Rect &r) noexcept;
        void (*updateE)(const FieldView &f, const Rect &r) noexcept;
    };

    /**
     * @brief While alive, the calling thread treats denormal floats (below ~1e-38) as zero.
     *
     * @details The tails of the wave and fields dying out in lossy walls pass through denormals, and
     *          x86 handles those tens of times slower. Fields that small do not matter, so every thread
     *          that runs the kernels sets this; then all solvers still give the same result.
     */
    class DenormalsAsZero {
    public:
        DenormalsAsZero() noexcept : m_saved(_mm_getcsr()) {
            constexpr unsigned flushToZero = 0x8000U;
            constexpr unsigned denormalsAreZero = 0x0040U;
            _mm_setcsr(m_saved | flushToZero | denormalsAreZero);
        }

        ~DenormalsAsZero() {
            _mm_setcsr(m_saved);
        }

        DenormalsAsZero(const DenormalsAsZero &) = delete;
        DenormalsAsZero &operator=(const DenormalsAsZero &) = delete;
        DenormalsAsZero(DenormalsAsZero &&) = delete;
        DenormalsAsZero &operator=(DenormalsAsZero &&) = delete;

    private:
        unsigned m_saved;
    };
}

/**
 * @file
 * @brief Yee update of the TMz mode (Ez, Hx, Hy) in normalized units (H scaled by the free-space
 *        impedance), so the H coefficient is the Courant number and the Ez coefficients come from
 *        the material (see fdtd_physics.hpp).
 *
 * @details One time step is updateH on the whole grid, then updateE on the whole grid. They are
 *          separate because with several threads updateE of one band reads H of the neighboring band,
 *          so all H must be finished first.
 */
namespace RfSim::Solver::Detail::Scalar {
    /**
     * @brief H half step: Hx from the Ez difference to the next row, Hy from the Ez difference
     *        to the next column.
     *
     * @param courant S = c * dt / dx.
     */
    inline void updateH(const FieldView &f, float courant, const Rect &r) noexcept {
        for (std::size_t y = r.y0; y < r.y1; ++y) {
            const std::ptrdiff_t offset = static_cast<std::ptrdiff_t>(y) * f.stride;
            float *hx = f.hx + offset;
            float *hy = f.hy + offset;
            const float *ez = f.ez + offset;
            const float *ezNextRow = ez + f.stride; // Ez(x, y + 1)
            const float *ezNextCol = ez + 1;        // Ez(x + 1, y)

            for (std::size_t x = r.x0; x < r.x1; ++x) {
                hx[x] -= courant * (ezNextRow[x] - ez[x]);
                hy[x] += courant * (ezNextCol[x] - ez[x]);
            }
        }
    }

    /**
     * @brief E step: Ez = ca * Ez + cb * curl(H) around the cell.
     */
    inline void updateE(const FieldView &f, const Rect &r) noexcept {
        for (std::size_t y = r.y0; y < r.y1; ++y) {
            const std::ptrdiff_t offset = static_cast<std::ptrdiff_t>(y) * f.stride;
            float *ez = f.ez + offset;
            const float *hx = f.hx + offset;
            const float *hxPrevRow = hx - f.stride; // Hx(x, y - 1)
            const float *hy = f.hy + offset;
            const float *hyPrevCol = hy - 1; // Hy(x - 1, y)
            const float *ca = f.ca + offset;
            const float *cb = f.cb + offset;

            for (std::size_t x = r.x0; x < r.x1; ++x) {
                const float curl = (hy[x] - hyPrevCol[x]) - (hx[x] - hxPrevRow[x]);
                ez[x] = (ca[x] * ez[x]) + (cb[x] * curl);
            }
        }
    }
}

namespace RfSim::Solver::Detail::Simd {
    namespace simd = std::simd;

    /// Native float vector of the target: 4 lanes with SSE (x86-64-v2), 8 with AVX2 (x86-64-v3).
    using FloatV = simd::vec<float>;
    inline constexpr std::ptrdiff_t k_lanes = FloatV::size();

    [[nodiscard]] inline FloatV load(const float *p) noexcept {
        return simd::unchecked_load<FloatV>(p, k_lanes);
    }

    inline void store(const FloatV &v, float *p) noexcept {
        simd::unchecked_store(v, p, k_lanes);
    }

    /**
     * @brief Scalar::updateH, k_lanes cells at a time; the cells left at the end of a row go through
     *        Scalar::updateH. Same operations in the same order, so the result is bit for bit the same.
     */
    inline void updateH(const FieldView &f, const float courant, const Rect &r) noexcept {
        const FloatV s{courant};
        for (std::size_t y = r.y0; y < r.y1; ++y) {
            const std::ptrdiff_t offset = static_cast<std::ptrdiff_t>(y) * f.stride;
            float *hx = f.hx + offset;
            float *hy = f.hy + offset;
            const float *ez = f.ez + offset;
            const float *ezNextRow = ez + f.stride; // Ez(x, y + 1)
            const float *ezNextCol = ez + 1;        // Ez(x + 1, y)

            auto x = static_cast<std::ptrdiff_t>(r.x0);
            for (; x + k_lanes <= static_cast<std::ptrdiff_t>(r.x1); x += k_lanes) {
                const FloatV e = load(ez + x);
                store(load(hx + x) - (s * (load(ezNextRow + x) - e)), hx + x);
                store(load(hy + x) + (s * (load(ezNextCol + x) - e)), hy + x);
            }
            Scalar::updateH(f, courant, {.x0 = static_cast<std::size_t>(x), .x1 = r.x1, .y0 = y, .y1 = y + 1});
        }
    }

    /**
     * @brief Scalar::updateE, k_lanes cells at a time; the cells left at the end of a row go through
     *        Scalar::updateE.
     */
    inline void updateE(const FieldView &f, const Rect &r) noexcept {
        for (std::size_t y = r.y0; y < r.y1; ++y) {
            const std::ptrdiff_t offset = static_cast<std::ptrdiff_t>(y) * f.stride;
            float *ez = f.ez + offset;
            const float *hx = f.hx + offset;
            const float *hxPrevRow = hx - f.stride; // Hx(x, y - 1)
            const float *hy = f.hy + offset;
            const float *hyPrevCol = hy - 1; // Hy(x - 1, y)
            const float *ca = f.ca + offset;
            const float *cb = f.cb + offset;

            auto x = static_cast<std::ptrdiff_t>(r.x0);
            for (; x + k_lanes <= static_cast<std::ptrdiff_t>(r.x1); x += k_lanes) {
                const FloatV curl = (load(hy + x) - load(hyPrevCol + x)) - (load(hx + x) - load(hxPrevRow + x));
                store((load(ca + x) * load(ez + x)) + (load(cb + x) * curl), ez + x);
            }
            Scalar::updateE(f, {.x0 = static_cast<std::size_t>(x), .x1 = r.x1, .y0 = y, .y1 = y + 1});
        }
    }
}


namespace RfSim::Solver::Detail {
    inline constexpr Kernels k_scalarKernels{.updateH = &Scalar::updateH, .updateE = &Scalar::updateE};
    inline constexpr Kernels k_simdKernels{.updateH = &Simd::updateH, .updateE = &Simd::updateE};
}
