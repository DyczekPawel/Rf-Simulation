#pragma once
#include <rf_sim/solver/api/fdtd_config.hpp>
#include <rf_sim/solver/api/solver.hpp>
#include <rf_sim/utils/thread_pool.hpp>

namespace RfSim::Solver {
    /**
     * @brief FDTD solver that advances cache-sized tiles by several time steps at once, in parallel,
     *        with SIMD kernels.
     *
     * @details Every cell goes through the same operations as in FdtdSolver, so the result is the same
     *          bit for bit, unless the compiler fuses a*b + c (FMA, x86-64-v3) differently in the two kernels.
     */
    class FdtdMtSimdSolver final : public ISolver {
    public:
        /**
         * @param utility runs dBm conversion and the result sink; must outlive the solver.
         *
         * @throws std::invalid_argument if config.threads or config.tileSize is 0.
         */
        FdtdMtSimdSolver(const FdtdMtSimdConfig &config, Utils::ThreadPool &utility);

    private:
        void doSolve(const Model::Scene &scene, SolverObserver &observer, const ResultSink &sink) override;

        [[nodiscard]] std::string doName() const override {
            return "FDTD Multithreaded SIMD CPU Solver";
        }

        FdtdMtSimdConfig m_config;
        Utils::ThreadPool &m_utility;
    };
}
