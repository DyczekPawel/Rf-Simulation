#pragma once

#include <thread>
#include <cstddef>

namespace RfSim::Solver {
    struct FdtdConfig {
        /// Grid resolution: cells per wavelength in the densest material used by the floor plan.
        float cellsPerWavelength = 15.0F;

        /// Time step as a fraction of the 2D stability limit (S <= courantFactor / sqrt(2)).
        float courantFactor = 0.95F;

        /// Upper limit of the simulated time, in multiples of the time a wave needs to cross the floor plan
        /// diagonal. The run usually ends earlier, once the result has converged (see convergenceDb).
        float maxTransits = 20.0F;

        /// The run ends once, between two consecutive 4-period windows, 95% of the plan (in half-wavelength
        /// blocks) changed by less than this many dB. 0 always runs maxTransits.
        float convergenceDb = 0.05F;

        size_t maxMemoryMiB = 8'192; // Default 8GiB

        /// Side of the square, in free-space wavelengths, over which the received power is averaged.
        /// A single frequency leaves interference fringes every half wavelength that a real, wideband
        /// signal does not have; one wavelength removes them. 0 keeps the raw result.
        float smoothingWavelengths = 1.0F;
    };

    struct FdtdMtSimdConfig : FdtdConfig {
        unsigned threads{std::max<unsigned>(1, std::thread::hardware_concurrency())};
    };
}
