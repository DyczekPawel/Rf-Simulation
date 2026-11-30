#include <rf_sim/solver/common/per_transmitter.hpp>
#include <rf_sim/solver/common/units.hpp>
#include <rf_sim/profiling.hpp>

#include <future>
#include <utility>

#include <fmt/format.h>

namespace RfSim::Solver::Common {
    namespace {
        /**
         * @brief Waits in its destructor for the post-processing task still running on the utility thread.
         *
         * @details The task calls the sink, which is owned by the caller of solvePerTransmitter. If solving
         *          throws, unwinding must not leave solvePerTransmitter while the task may still call it.
         *          wait() does not rethrow, so the original exception keeps propagating.
         */
        class PendingTaskGuard {
        public:
            explicit PendingTaskGuard(std::future<void> &task) noexcept : m_task(task) {
            }

            ~PendingTaskGuard() {
                if (m_task.valid()) m_task.wait();
            }

            PendingTaskGuard(const PendingTaskGuard &) = delete;
            PendingTaskGuard &operator=(const PendingTaskGuard &) = delete;
            PendingTaskGuard(PendingTaskGuard &&) = delete;
            PendingTaskGuard &operator=(PendingTaskGuard &&) = delete;

        private:
            std::future<void> &m_task;
        };
    }

    void solvePerTransmitter(const Model::Scene &scene,
                             SolverObserver &observer,
                             const SolveOneFn &solveOne,
                             const ResultSink &sink,
                             Utils::ThreadPool &utility) {
        const auto &txs = scene.transmitters();

        std::future<void> postProcess;
        const PendingTaskGuard guard{postProcess};

        for (size_t txIdx = 0; txIdx < txs.size(); ++txIdx) {
            RF_SIM_PROFILE_SCOPE_DYN("Transmitter", fmt::format("Transmitter {}", txIdx));
            observer.onTransmitterStart(txIdx, txs.size());

            auto result = solveOne(txIdx, txs[txIdx], observer);
            observer.onTransmitterFinish(txIdx, result.metrics);

            if (postProcess.valid()) {
                RF_SIM_PROFILE_SCOPE("Waiting for post-processing");
                postProcess.get();
            }

            postProcess = utility.enqueue([&sink, txIdx, map = std::move(result.powerMw)] mutable {
                RF_SIM_PROFILE_SCOPE("Post-processing");
                convertMwToDbm(map);
                sink(txIdx, std::move(map));
            });
        }

        if (postProcess.valid()) postProcess.get();
    }
}
