#include "fdtd_physics.hpp"

#include <rf_sim/solver/common/fspl.hpp>
#include <rf_sim/solver/common/units.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <numbers>
#include <stdexcept>

namespace RfSim::Solver::Detail {
    namespace {
        float angularFrequency(const float frequencyHz) noexcept {
            return 2.0F * std::numbers::pi_v<float> * frequencyHz;
        }

        /// Real part of the complex refractive index: how many times shorter the wave is in the material.
        float refractiveIndex(const Model::MaterialEM &em, const float frequencyHz) noexcept {
            const std::complex<float> eps{em.epsilonR,
                                          -em.sigma / (angularFrequency(frequencyHz) * Common::k_eps0)};
            return std::sqrt(eps).real();
        }

        std::array<bool, 256> usedMaterials(const Model::FloorPlan &fp) {
            std::array<bool, 256> used{};
            for (const Model::MaterialId id: fp.materialGrid()) {
                used[id] = true;
            }
            return used;
        }

        std::size_t cellsFor(const float lengthM, const float dx) {
            return std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(lengthM / dx)));
        }

        std::size_t clampedCell(const float posM, const float dx, const std::size_t count) noexcept {
            const float cell = std::floor(posM / dx);
            if (!(cell > 0.0F)) return 0; // negative or NaN
            return std::min(static_cast<std::size_t>(cell), count - 1);
        }
    }

    std::size_t GridSpec::cellX(const float xM) const noexcept {
        return clampedCell(xM, dx, width);
    }

    std::size_t GridSpec::cellY(const float yM) const noexcept {
        return clampedCell(yM, dx, height);
    }

    bool isPerfectConductor(const Model::MaterialEM &em, const float frequencyHz) noexcept {
        return em.sigma > k_pecLossTangent * angularFrequency(frequencyHz) * Common::k_eps0 * em.epsilonR;
    }

    GridSpec makeGridSpec(const Model::FloorPlan &fp, const float frequencyHz, const FdtdConfig &config) {
        if (!(frequencyHz > 0.0F)) {
            throw std::invalid_argument("makeGridSpec: frequency must be positive");
        }

        // dx: the shortest wavelength among materials the wave actually propagates in.
        // Unused materials (e.g. glass listed in materials.json but absent from the plan) do not count.
        float maxIndex = 1.0F;
        const auto used = usedMaterials(fp);
        const auto &materials = fp.materials();
        for (std::size_t id = 0; id < materials.size(); ++id) {
            if (!used[id]) continue;
            const Model::MaterialEM em{materials[id].ituModel, frequencyHz};
            if (isPerfectConductor(em, frequencyHz)) continue; // field is 0 inside, nothing to resolve
            maxIndex = std::max(maxIndex, refractiveIndex(em, frequencyHz));
        }
        const float dx = Common::wavelength(frequencyHz) / maxIndex / config.cellsPerWavelength;

        // dt: within the stability limit, and one period = a whole number of steps divisible by 4
        const float maxCourant = config.courantFactor / std::numbers::sqrt2_v<float>;
        const float dtMax = maxCourant * dx / Common::k_speedOfLight;
        const float period = 1.0F / frequencyHz;
        const auto minSteps = static_cast<unsigned>(std::ceil(period / dtMax));
        const unsigned stepsPerPeriod = (minSteps + 3U) / 4U * 4U;
        const float dt = period / static_cast<float>(stepsPerPeriod);

        const float ppm = fp.pixelsPerMeter();
        const GridSpec spec{
            .frequencyHz = frequencyHz,
            .dx = dx,
            .dt = dt,
            .courant = Common::k_speedOfLight * dt / dx,
            .stepsPerPeriod = stepsPerPeriod,
            .width = cellsFor(static_cast<float>(fp.width()) / ppm, dx),
            .height = cellsFor(static_cast<float>(fp.height()) / ppm, dx),
        };

        return spec;
    }

    CellCoeffs materialCoeffs(const Model::MaterialEM &em, const GridSpec &spec) noexcept {
        if (isPerfectConductor(em, spec.frequencyHz)) {
            return {.ca = 0.0F, .cb = 0.0F}; // Ez stays 0: perfect mirror
        }

        const float cbLossless = spec.courant / em.epsilonR;
        const float decay = em.sigma * spec.dt / (Common::k_eps0 * em.epsilonR); // exponent per step
        if (!(decay > 0.0F)) {
            return {.ca = 1.0F, .cb = cbLossless};
        }

        // Exponential time differencing: Ez decays by exp(-decay) per step; stable for any sigma.
        // (1 - e^-decay) / decay -> 1 for decay -> 0, so this smoothly becomes the lossless case.
        const float oneMinusCa = -std::expm1(-decay);
        return {.ca = 1.0F - oneMinusCa, .cb = cbLossless * oneMinusCa / decay};
    }
}
