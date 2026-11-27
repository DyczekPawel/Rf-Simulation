#pragma once
#include <rf_sim/solver/api/polarization.hpp>

#include <thread>

namespace RfSim::Solver {
    struct RaytracingConfig {
        unsigned maxBounces = 3;
        float minPowerDbm = -90.0;
        Polarization polarization = Polarization::TE;
    };

    struct RaytracingMtConfig : RaytracingConfig {
        unsigned threads{std::max<unsigned>(1, std::thread::hardware_concurrency())};
    };
}
