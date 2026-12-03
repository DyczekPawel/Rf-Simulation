#include "fdtd_base.hpp"

#include <rf_sim/solver/fdtd_cpu/fdtd_solver.hpp>
#include <rf_sim/profiling.hpp>

namespace RfSim::Solver {
    FdtdSolver::FdtdSolver(const FdtdConfig &config, Utils::ThreadPool &utility)
        : m_config{config},
          m_utility{utility} {
    }

    void FdtdSolver::doSolve(const Model::Scene &scene,
                             SolverObserver &observer,
                             const ResultSink &sink) {
        RF_SIM_PROFILE_FUNCTION();

        const auto advance = [](Detail::Simulation &sim, const size_t firstStep, const size_t count) {
            const Detail::DenormalsAsZero denormalsAsZero;
            const Detail::StepRegion grid = Detail::wholeGridRegion(sim);
            for (size_t step = firstStep; step < firstStep + count; ++step) {
                RF_SIM_PROFILE_SCOPE("Time step");
                RF_SIM_PROFILE_ZONE_VALUE(step);
                Detail::timeStep(sim, grid, step, Detail::k_scalarKernels);
            }
        };

        Detail::solvePerTransmitter(scene, observer, m_config, advance, Detail::runSerially, sink, m_utility);
    }
}
