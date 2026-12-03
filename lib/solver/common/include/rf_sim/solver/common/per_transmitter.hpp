#pragma once
#include <rf_sim/solver/api/solver.hpp>
#include <rf_sim/utils/thread_pool.hpp>

#include <functional>
#include <vector>

namespace RfSim::Solver::Common {
    /**
     * @brief Result of solving one transmitter.
     */
    struct TransmitterResult {
        Model::SignalMap powerMw;    ///< received power in mW, the size of the floor plan
        std::vector<Metric> metrics; ///< passed to SolverObserver::onTransmitterFinish
    };

    /**
     * @brief Solves one transmitter on the calling thread.
     *
     * @param observer the observer given to solve(); may be used for progress reports.
     */
    using SolveOneFn = std::function<TransmitterResult(size_t txIdx,
                                                       const Model::Transmitter &tx,
                                                       SolverObserver &observer)>;

    /**
     * @brief Solves every transmitter on the calling thread; mW to dBm conversion and the sink call
     *        run on utility, overlapped with solving the next transmitter.
     *
     * @details Calls observer.onTransmitterStart before and observer.onTransmitterFinish after each
     *          solveOne. At most one finished map waits for post-processing at a time. Returns only
     *          after the sink has received the last map; if anything throws, still waits for the
     *          post-processing in flight, because it calls the sink owned by the caller.
     */
    void solvePerTransmitter(const Model::Scene &scene,
                             SolverObserver &observer,
                             const SolveOneFn &solveOne,
                             const ResultSink &sink,
                             Utils::ThreadPool &utility);
}
