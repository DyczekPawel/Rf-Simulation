#pragma once
#include <rf_sim/solver/api/solver.hpp>
#include <rf_sim/solver/api/raytracing_config.hpp>
#include <rf_sim/solver/api/fdtd_config.hpp>
#include <rf_sim/utils/thread_pool.hpp>

#include <memory>
#include <variant>

namespace RfSim::Solver {
    using SolverConfig = std::variant<RaytracingConfig, RaytracingMtConfig, FdtdConfig, FdtdMtSimdConfig>;

    /**
     * @param utility passed to the solver for post-processing results; must outlive the returned solver.
     */
    [[nodiscard]] std::unique_ptr<ISolver> createSolver(const SolverConfig &config, Utils::ThreadPool &utility);
}
