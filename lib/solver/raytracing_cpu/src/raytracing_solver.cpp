#include "raytracing_base.hpp"

#include <rf_sim/solver/raytracing_cpu/raytracing_solver.hpp>
#include <rf_sim/profiling.hpp>

namespace RfSim::Solver {
    RaytracingSolver::RaytracingSolver(const RaytracingConfig &config, Utils::ThreadPool &utility)
        : m_config{config},
          m_utility{utility} {
    }

    void RaytracingSolver::doSolve(const Model::Scene &scene,
                                   SolverObserver &observer,
                                   const ResultSink &sink) {
        RF_SIM_PROFILE_FUNCTION();

        const auto traceAll = [](const Detail::TraceContext &ctx,
                                 const std::span<const Ray2D> rays,
                                 Model::SignalMap &map,
                                 SolverObserver &obs) {
            const Detail::PlainMaxWriter writer{map.grid()};
            Detail::TraceStats stats;
            std::vector<Ray2D> pending;

            for (size_t i = 0; i < rays.size(); ++i) {
                Detail::traceRayTree(rays[i], ctx, writer, pending, stats);
                obs.onProgress({.done = i + 1, .total = rays.size(), .metrics = stats.metrics()});
            }
            return stats.metrics();
        };

        Detail::solvePerTransmitter(scene, observer, m_config, traceAll, sink, m_utility);
    }
}
