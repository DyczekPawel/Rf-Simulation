#pragma once
#include "fdtd_fields.hpp"
#include "fdtd_kernels.hpp"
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

    /// Mur lines of the grid edges a StepRegion touches, along the region's rows (left, right)
    /// or columns (top, bottom).
    struct MurState {
        MurLine left;
        MurLine right;
        MurLine top;
        MurLine bottom;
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
        MurState mur; ///< Mur scratch when the whole grid is stepped at once
    };

    /**
     * @brief Part of the grid one timeStep works on: the simulation's own fields (FdtdSolver), or a
     *        private copy of a tile with a margin around it (FdtdMtSimdSolver).
     */
    struct StepRegion {
        FieldView fields;        ///< view cell (0, 0) is grid cell (originX, originY)
        std::size_t originX;
        std::size_t originY;
        Rect cells;              ///< cells to update, in view coordinates, all inside the grid
        Rect owned;              ///< cells whose phasor this region records, in view coordinates
        MurState *mur;           ///< scratch for the Mur boundary of the grid edges in cells
    };

    /// The whole grid of sim, with sim.mur as the Mur scratch.
    [[nodiscard]] StepRegion wholeGridRegion(Simulation &sim) noexcept;

    /**
     * @brief One time step of region: H and E with kernels, then the Mur boundary on the grid edges
     *        inside it, the source if it lies inside, and phasor sampling of the owned cells.
     */
    void timeStep(Simulation &sim, const StepRegion &region, std::size_t step, const Kernels &kernels);

    using AdvanceFn = std::function<void(Simulation &sim, std::size_t firstStep, std::size_t count)>;

    /// Runs task(0) ... task(count - 1), in any order and possibly in parallel; returns when all are done.
    using ParallelFn = std::function<void(std::size_t count, const std::function<void(std::size_t index)> &task)>;

    /// ParallelFn that runs the tasks one after another on the calling thread.
    void runSerially(std::size_t count, const std::function<void(std::size_t index)> &task);

    /**
     * @brief Simulates every transmitter with advance, through Common::solvePerTransmitter
     *        (dBm conversion and the sink call run on utility, overlapped with the next transmitter).
     *
     * @param parallel runs the statistics computed between advance calls (field energy, convergence).
     *
     * @param extraArraysPerCell float arrays per grid cell the solver keeps besides the simulation;
     *        counted in config.maxMemoryMiB.
     *
     * @throws SolverError before solving anything if a transmitter's grid does not fit in config.maxMemoryMiB.
     */
    void solvePerTransmitter(const Model::Scene &scene,
                             SolverObserver &observer,
                             const FdtdConfig &config,
                             const AdvanceFn &advance,
                             const ParallelFn &parallel,
                             const ResultSink &sink,
                             Utils::ThreadPool &utility,
                             std::size_t extraArraysPerCell = 0);
}
