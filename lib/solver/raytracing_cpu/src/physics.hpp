#pragma once
#include "rf_sim/solver/api/polarization.hpp"

#include <numbers>
#include <complex>

namespace RfSim::Solver {
    inline constexpr float k_speedOfLight = 299'792'458.0F;
    inline constexpr float k_neperToDb = 20.0F / std::numbers::ln10_v<float>;

    struct MaterialPhysics {
        std::complex<float> eta;
        std::complex<float> n;
        float attenuationPerM;

        MaterialPhysics(const float epsilonR, const float sigma, const float frequency) {
            const float frequencyGhz = frequency * 1e-9F;
            eta = {epsilonR, -17.98F * sigma / frequencyGhz};
            n = std::sqrt(eta);

            const float k0 = 2.0F * std::numbers::pi_v<float> * frequency / k_speedOfLight;
            attenuationPerM = k_neperToDb * k0 * std::abs(std::sqrt(eta).imag()) * (
                                  std::numbers::ln10_v<float> / 10.0F);
        }
    };

    inline float dbmToMw(const float dbm) noexcept {
        return std::pow(10.F, dbm / 10.F);
    }

    inline float reflectance(const MaterialPhysics &m1,
                             const MaterialPhysics &m2,
                             const float cosTheta,
                             const Polarization pol) noexcept {
        if (m1.eta == m2.eta) {
            return 0.0F;
        }

        const float sin2 = std::max(0.0F, 1.0F - (cosTheta * cosTheta));
        const auto n1cos1 = m1.n * cosTheta;
        const auto n2cos2 = std::sqrt(m2.eta - m1.eta * sin2);

        std::complex<float> num;
        std::complex<float> den;
        switch (pol) {
        case Polarization::TE:
            num = n1cos1 - n2cos2;
            den = n1cos1 + n2cos2;
            break;
        case Polarization::TM:
            num = m2.eta * n1cos1 - m1.eta * n2cos2;
            den = m2.eta * n1cos1 + m1.eta * n2cos2;
            break;
        default:
            std::unreachable();
        }

        const float denNorm = std::norm(den);
        if (denNorm <= std::numeric_limits<float>::min()) [[unlikely]] {
            return 0.0F;
        }
        const float r = std::norm(num) / denNorm;
        assert(r <= 1.0F + 1e-4F);
        return std::min(r, 1.0F);
    }
}
