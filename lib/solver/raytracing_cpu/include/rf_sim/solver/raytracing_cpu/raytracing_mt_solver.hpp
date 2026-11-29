#pragma once
#include "rf_sim/solver/api/raytracing_config.hpp"

#include <rf_sim/solver/api/solver.hpp>

namespace RfSim::Solver {

    class RaytracingMtSolver final : public ISolver {
    public:
        explicit RaytracingMtSolver(const RaytracingMtConfig &config);

    private:
        void doSolve(const Model::Scene &scene, SolverObserver &observer, const ResultSink &sink) override;

        [[nodiscard]] std::string doName() const override {
            return "Raytracing Multithreaded CPU Solver";
        }

        RaytracingMtConfig m_config;
    };
}
