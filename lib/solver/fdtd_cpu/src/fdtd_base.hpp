#pragma once
#include "fdtd_fields.hpp"
#include "fdtd_physics.hpp"

#include <rf_sim/model/scene.hpp>
#include <rf_sim/solver/api/fdtd_config.hpp>
#include <rf_sim/solver/api/solver.hpp>
#include <rf_sim/utils/thread_pool.hpp>

#include <cstddef>
#include <functional>
#include <vector>

namespace RfSim::Solver::Detail {
    /// Ez on one grid edge and on the line next to it, saved before the E update (Mur boundary).
    struct MurLine {
        std::vector<float> edge;
        std::vector<float> inner;
    };

    /// One transmitter's simulation: grid, fields, source cell, run length and phasor accumulators.
    struct Simulation {
        Simulation(const GridSpec &spec, std::size_t sourceX, std::size_t sourceY, std::size_t totalSteps);

        GridSpec spec;
        Fields fields;
        std::size_t sourceX;
        std::size_t sourceY;
        std::size_t totalSteps; ///< a multiple of spec.stepsPerPeriod
        AlignedField2D phasorRe;
        AlignedField2D phasorIm;
        MurLine left;
        MurLine right;
        MurLine top;
        MurLine bottom;
    };

    /// One time step on the whole grid: H, E, Mur boundary, source, phasor sampling.
    void timeStep(Simulation &sim, std::size_t step);

    using AdvanceFn = std::function<void(Simulation &sim, std::size_t firstStep, std::size_t count)>;

    /**
     * @brief Simulates every transmitter with advance, through Common::solvePerTransmitter
     *        (dBm conversion and the sink call run on utility, overlapped with the next transmitter).
     *
     * @throws SolverError before solving anything if a transmitter's grid does not fit in config.maxMemoryMiB.
     */
    void solvePerTransmitter(const Model::Scene &scene,
                             SolverObserver &observer,
                             const FdtdConfig &config,
                             const AdvanceFn &advance,
                             const ResultSink &sink,
                             Utils::ThreadPool &utility);
}
