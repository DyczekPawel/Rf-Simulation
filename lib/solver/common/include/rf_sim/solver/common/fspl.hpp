#pragma once
#include <rf_sim/solver/common/units.hpp>

#include <algorithm>
#include <numbers>

/**
 * @file
 * @brief Free-space path loss (Friis, isotropic antennas) shared by all solvers, so that
 *        "x dBm at distance r in free space" means the same thing in every one of them.
 */
namespace RfSim::Solver::Common {
    /**
     * @return Free-space wavelength [m].
     */
    [[nodiscard]] constexpr float wavelength(const float frequencyHz) noexcept {
        return k_speedOfLight / frequencyHz;
    }

    /**
     * @return P_tx [mW] * (lambda / 4pi)^2, the numerator of the Friis equation.
     */
    [[nodiscard]] inline float fsplNumeratorMw(const float powerDbm, const float frequencyHz) noexcept {
        const float k = wavelength(frequencyHz) / (4.F * std::numbers::pi_v<float>);
        return dbmToMw(powerDbm) * k * k;
    }

    /**
     * @brief Received power [mW] at the given distance.
     *
     * @details Distances below one wavelength are treated as one wavelength: the far-field formula
     *          does not hold there and would diverge at the transmitter.
     *
     * @param numeratorMw fsplNumeratorMw(), optionally scaled by a path gain.
     */
    [[nodiscard]] inline float fsplMw(const float numeratorMw,
                                      const float distanceM,
                                      const float wavelengthM) noexcept {
        const float d = std::max(distanceM, wavelengthM);
        return numeratorMw / (d * d);
    }
}
