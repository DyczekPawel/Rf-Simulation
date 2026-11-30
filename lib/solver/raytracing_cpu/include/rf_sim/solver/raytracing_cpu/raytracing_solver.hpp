#pragma once
#include <rf_sim/solver/api/raytracing_config.hpp>
#include <rf_sim/solver/api/solver.hpp>
#include <rf_sim/utils/thread_pool.hpp>

namespace RfSim::Solver {
    class RaytracingSolver final : public ISolver {
    public:
        /**
         * @param utility runs dBm conversion and the result sink; must outlive the solver.
         */
        RaytracingSolver(const RaytracingConfig &config, Utils::ThreadPool &utility);

    private:
        void doSolve(const Model::Scene &scene, SolverObserver &observer, const ResultSink &sink) override;

        [[nodiscard]] std::string doName() const override {
            return "Raytracing CPU Solver";
        }

        RaytracingConfig m_config;
        Utils::ThreadPool &m_utility;
    };
}
