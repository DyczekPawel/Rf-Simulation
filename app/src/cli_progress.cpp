#include <rf_sim/app/cli_progress.hpp>
#include <rf_sim/profiling.hpp>

#include <iostream>

#include <indicators/cursor_control.hpp>

namespace RfSim::App {
    namespace opt = indicators::option;

    CliProgress::CliProgress() {
        indicators::show_console_cursor(false);
        m_renderThread = std::jthread([this](std::stop_token st) {
            renderLoop(std::move(st));
        });
    }

    CliProgress::~CliProgress() {
        m_renderThread.request_stop();
        if (m_renderThread.joinable()) {
            m_renderThread.join();
        }

        if (m_bar && !m_bar->is_completed()) {
            std::cout << '\n'; // solve() was interrupted; don't leave the error message on the bar line
        }
        indicators::show_console_cursor(true);
    }

    void CliProgress::onTransmitterStart(const size_t txIdx, size_t txTotal) {
        const std::scoped_lock lock(m_mutex);
        m_done.store(0, std::memory_order_relaxed);
        m_total.store(0, std::memory_order_relaxed);
        m_bar.emplace(
            opt::BarWidth{40},
            opt::Start{"["},
            opt::Fill{"="},
            opt::Lead{">"},
            opt::Remainder{" "},
            opt::End{"]"},
            opt::PrefixText{std::format("TX {}/{} ", txIdx + 1, txTotal)},
            opt::ShowPercentage{true},
            opt::ShowElapsedTime{true},
            opt::ShowRemainingTime{true});
    }

    void CliProgress::onProgress(const Solver::ProgressEvent &event) {
        m_total.store(event.total, std::memory_order_relaxed);
        m_done.store(event.done, std::memory_order_relaxed);
    }

    void CliProgress::onTransmitterFinish(size_t /*txIdx*/, std::span<const Solver::Metric> /*metrics*/) {
        const std::scoped_lock lock(m_mutex);
        if (m_bar && !m_bar->is_completed()) {
            m_bar->set_progress(100); // reaching max completes the bar and ends the line
        }
        m_bar.reset();
    }

    void CliProgress::renderLoop(std::stop_token st) {
        RF_SIM_PROFILE_THREAD_NAME("CLI progress");

        std::unique_lock lock(m_mutex);
        while (!st.stop_requested()) {
            m_cv.wait_for(lock,
                          st,
                          k_redrawInterval,
                          [] {
                              return false;
                          });
            if (st.stop_requested()) {
                break;
            }
            redrawLocked();
        }
    }

    void CliProgress::redrawLocked() {
        if (!m_bar || m_bar->is_completed()) {
            return;
        }
        const size_t total = m_total.load(std::memory_order_relaxed);
        if (total == 0) {
            return;
        }
        const size_t done = m_done.load(std::memory_order_relaxed);
        const size_t percent = std::min<size_t>(done * 100 / total, 100);

        RF_SIM_PROFILE_SCOPE("CliProgress redraw");
        m_bar->set_progress(percent);
    }
}
