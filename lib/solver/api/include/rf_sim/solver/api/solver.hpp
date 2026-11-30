#pragma once
#include <rf_sim/model/scene.hpp>
#include <rf_sim/model/signal_map.hpp>

#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>

namespace RfSim::Solver {
    struct Metric {
        std::string_view name;
        double value;
    };

    struct ProgressEvent {
        size_t done;
        size_t total;
        std::span<const Metric> metrics;
    };

    /**
     * @brief Receives the finished signal map (dBm) of one transmitter and takes ownership of it.
     *
     * @details May be called from a thread other than the one that called ISolver::solve, but calls
     *          never overlap and all of them complete before solve() returns.
     *          An exception thrown by the sink aborts the solve and is rethrown from solve().
     */
    using ResultSink = std::function<void(size_t txIdx, Model::SignalMap &&map)>;

    class SolverObserver {
    public:
        virtual ~SolverObserver() = default;

        virtual void onTransmitterStart(size_t /*txIdx*/, size_t /*txTotal*/) {
        }

        virtual void onProgress(const ProgressEvent & /*event*/) {
        }

        virtual void onTransmitterFinish(size_t /*txIdx*/, std::span<const Metric> /*metrics*/) {
        }
    };

    class ISolver {
    public:
        virtual ~ISolver() = default;

        /**
         * @brief Solves every transmitter of the scene and hands each map to sink as soon as it is ready.
         *
         * @param observer called only from the calling thread.
         * @param sink see ResultSink for the threading contract.
         *
         * @throws SolverError if a result is missing, duplicated or does not match the floor plan.
         */
        void solve(const Model::Scene &scene, SolverObserver &observer, const ResultSink &sink);

        [[nodiscard]] std::string name() const;

    private:
        virtual void doSolve(const Model::Scene &scene, SolverObserver &observer, const ResultSink &sink) = 0;

        [[nodiscard]] virtual std::string doName() const = 0;
    };
}
