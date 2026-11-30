#include <rf_sim/solver/api/solver.hpp>
#include <rf_sim/solver/api/solver_error.hpp>
#include <rf_sim/profiling.hpp>

#include <ranges>
#include <set>

namespace RfSim::Solver {
    void ISolver::solve(const Model::Scene &scene,
                        SolverObserver &observer,
                        const ResultSink &sink) {
        RF_SIM_PROFILE_FUNCTION();

        const auto &fp = scene.floorPlan();
        auto txExpectedIdxs = std::views::iota(size_t{0}, scene.transmitters().size())
                              | std::ranges::to<std::set>();

        const auto sinkWrapper = [this, &fp, &sink, &txExpectedIdxs](const size_t txIdx, Model::SignalMap &&map) {
            if (!txExpectedIdxs.contains(txIdx)) {
                throw SolverError(name() + ": solver tried saving result for unexpected transmitter");
            }
            txExpectedIdxs.erase(txExpectedIdxs.find(txIdx));

            if (map.height() != fp.height() || map.width() != fp.width()) {
                throw SolverError(name() +
                                  ": result txIdx[" + std::to_string(txIdx) + "] size does not match floor plan");
            }
            if (map.pixelsPerMeter() != fp.pixelsPerMeter()) {
                throw SolverError(
                    name() + ": result txIdx[" + std::to_string(txIdx) + "] has different meters per pixel");
            }

            sink(txIdx, std::move(map));
        };

        doSolve(scene, observer, sinkWrapper);

        if (!txExpectedIdxs.empty()) {
            throw SolverError(name() + ": solver did not return results for every transmitter");
        }
    }

    std::string ISolver::name() const {
        auto name = doName();

        if (name.empty()) {
            throw SolverError("ISolver: name does not exist");
        }

        return name;
    }
}
