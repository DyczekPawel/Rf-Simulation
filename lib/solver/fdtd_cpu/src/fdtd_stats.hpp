#pragma once
#include <rf_sim/solver/api/solver.hpp>

#include <cstddef>
#include <inplace_vector>
#include <limits>

namespace RfSim::Solver::Detail {
    inline constexpr size_t k_maxFdtdMetrics = 16;
    using FdtdMetrics = std::inplace_vector<Metric, k_maxFdtdMetrics>;

    struct FdtdStats {
        // Discretization, fixed per transmitter
        size_t gridWidth = 0;
        size_t gridHeight = 0;
        float cellSizeM = 0.0F;
        float timeStepS = 0.0F;
        float courant = 0.0F;
        unsigned stepsPerPeriod = 0;
        size_t memoryBytes = 0;
        float calibration = 0.0F; ///< free-space |E|^2 * r, see calibrateFreeSpace
        size_t smoothingWindow = 1; ///< side [cells] of the square the result is averaged over; 1 = raw

        // Progress
        size_t stepsDone = 0;
        size_t cellUpdates = 0;

        // Field at the last sample (once per period); should level off in steady state
        double fieldEnergy = 0.0; ///< sum of Ez^2 + Hx^2 + Hy^2 in normalized units
        float maxField = 0.0F;    ///< max |Ez|; growing without bound means instability

        // Convergence, checked after every phasor window
        float windowChangeDb = std::numeric_limits<float>::infinity(); ///< inf until two windows were compared
        bool converged = false;

        [[nodiscard]] FdtdMetrics metrics() const noexcept {
            return {{
                {.name = "grid width", .value = static_cast<double>(gridWidth)},
                {.name = "grid height", .value = static_cast<double>(gridHeight)},
                {.name = "cell size [mm]", .value = static_cast<double>(cellSizeM) * 1e3},
                {.name = "time step [ps]", .value = static_cast<double>(timeStepS) * 1e12},
                {.name = "courant number", .value = static_cast<double>(courant)},
                {.name = "steps per period", .value = static_cast<double>(stepsPerPeriod)},
                {.name = "memory [MiB]", .value = static_cast<double>(memoryBytes) / (1024.0 * 1024.0)},
                {.name = "calibration", .value = static_cast<double>(calibration)},
                {.name = "smoothing window [cells]", .value = static_cast<double>(smoothingWindow)},
                {.name = "time steps", .value = static_cast<double>(stepsDone)},
                {.name = "cell updates", .value = static_cast<double>(cellUpdates)},
                {.name = "field energy", .value = fieldEnergy},
                {.name = "max |Ez|", .value = static_cast<double>(maxField)},
                {.name = "window change [dB]", .value = static_cast<double>(windowChangeDb)},
                {.name = "converged", .value = converged ? 1.0 : 0.0},
            }};
        }
    };
}
