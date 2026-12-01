#pragma once
#include "fdtd_fields.hpp"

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
