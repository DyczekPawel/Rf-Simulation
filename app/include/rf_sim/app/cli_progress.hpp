#pragma once
#include <rf_sim/solver/api/solver.hpp>
#include <rf_sim/profiling.hpp>

#include <chrono>
#include <condition_variable>
#include <optional>

#include <indicators/progress_bar.hpp>

namespace RfSim::App {
    /// Draws one console progress bar per transmitter.
    class CliProgress final : public Solver::SolverObserver {
    public:
        CliProgress();
        ~CliProgress() override;

        CliProgress(const CliProgress &) = delete;
        CliProgress &operator=(const CliProgress &) = delete;

        CliProgress(CliProgress &&) = delete;
        CliProgress &operator=(CliProgress &&) = delete;

        void onTransmitterStart(size_t txIdx, size_t txTotal) override;
        void onProgress(const Solver::ProgressEvent &event) override;
        void onTransmitterFinish(size_t txIdx, std::span<const Solver::Metric> metrics) override;

    private:
        void renderLoop(std::stop_token st);
        void redrawLocked();

        static constexpr auto k_redrawInterval = std::chrono::milliseconds(300);

        RF_SIM_PROFILE_LOCKABLE(std::mutex, m_mutex);
        std::condition_variable_any m_cv;
        std::optional<indicators::ProgressBar> m_bar;
        std::atomic<size_t> m_done{0};
        std::atomic<size_t> m_total{0};
        std::jthread m_renderThread;
    };
}
