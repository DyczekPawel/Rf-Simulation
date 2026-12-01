#pragma once
#include <rf_sim/model/floor_plan.hpp>
#include <rf_sim/model/material.hpp>
#include <rf_sim/solver/api/fdtd_config.hpp>

#include <cstddef>

/**
 * @file
 * @brief FDTD discretisation and material formulas. Pure functions: no field arrays here.
 */
namespace RfSim::Solver::Detail {
    /**
     * @brief Space and time discretization of one simulation (one transmitter frequency).
     */
    struct GridSpec {
        float frequencyHz;
        float dx;                ///< cell size [m], the same in x and y
        float dt;                ///< time step [s]
        float courant;           ///< S = c * dt / dx, never above courantFactor / sqrt(2)
        unsigned stepsPerPeriod; ///< one wave period in time steps, a multiple of 4
        std::size_t width;       ///< cells in x
        std::size_t height;      ///< cells in y

        /// Cell containing the given position [m], clamped to the grid.
        [[nodiscard]] std::size_t cellX(float xM) const noexcept;
        [[nodiscard]] std::size_t cellY(float yM) const noexcept;
    };

    /// Loss tangent sigma / (omega * eps) above which a material is treated as a perfect conductor:
    /// the wave dies within a fraction of a cell anyway (skin depth << dx).
    inline constexpr float k_pecLossTangent = 100.0F;

    [[nodiscard]] bool isPerfectConductor(const Model::MaterialEM &em, float frequencyHz) noexcept;

    /**
     * @brief Chooses dx from the shortest wavelength among the materials used by the floor plan,
     *        and dt so that one period is a whole number of steps divisible by 4.
     *
     * @throws std::invalid_argument on a non-positive frequency.
     */
    [[nodiscard]] GridSpec makeGridSpec(const Model::FloorPlan &fp, float frequencyHz, const FdtdConfig &config);

    /// Ez update coefficients of one material (see Scalar::updateE).
    struct CellCoeffs {
        float ca;
        float cb;
    };

    /**
     * @brief Coefficients in normalized units: air (1, S), lossless dielectric (1, S / eps_r),
     *        lossy material with exponential decay, perfect conductor (0, 0).
     */
    [[nodiscard]] CellCoeffs materialCoeffs(const Model::MaterialEM &em, const GridSpec &spec) noexcept;
}
