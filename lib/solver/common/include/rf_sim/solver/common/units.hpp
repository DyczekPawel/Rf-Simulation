#pragma once
#include <rf_sim/model/signal_map.hpp>

#include <cmath>
#include <limits>

namespace RfSim::Solver::Common {
    inline constexpr float k_speedOfLight = 299'792'458.0F; ///< [m/s]
    inline constexpr float k_mu0 = 1.25663706212e-6F;       ///< vacuum permeability [H/m]
    inline constexpr float k_eps0 = 8.8541878128e-12F;      ///< vacuum permittivity [F/m]

    [[nodiscard]] inline float dbmToMw(const float dbm) noexcept {
        return std::pow(10.F, dbm / 10.F);
    }

    /**
     * @return Power in dBm; -inf for non-positive input (no signal).
     */
    [[nodiscard]] inline float mwToDbm(const float mw) noexcept {
        return mw > 0.0F
                   ? 10.0F * std::log10(mw)
                   : -std::numeric_limits<float>::infinity();
    }

    /**
     * @brief Converts every cell of the map from mW to dBm in place (see mwToDbm).
     */
    void convertMwToDbm(Model::SignalMap &map);
}
