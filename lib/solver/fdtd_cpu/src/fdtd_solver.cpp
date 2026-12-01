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
            for (size_t step = firstStep; step < firstStep + count; ++step) {
                Detail::timeStep(sim, step);
            }
        };

        Detail::solvePerTransmitter(scene, observer, m_config, advance, sink, m_utility);
    }
}
