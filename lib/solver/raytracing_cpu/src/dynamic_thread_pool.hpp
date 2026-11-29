#pragma once
#include "rf_sim/profiling.hpp"

#include <future>
#include <mutex>
#include <queue>
#include <thread>

namespace RfSim::Solver::Utils {
    class DynamicThreadPool {
        struct ActiveTaskGuard {

            explicit ActiveTaskGuard(DynamicThreadPool &pool) : m_pool(pool) {
            }

            ~ActiveTaskGuard() {
                bool depleted;
                {
                    const std::scoped_lock lock(m_pool.m_mutex);
                    --m_pool.m_activeTasks;
                    depleted = m_pool.isDepletedUnlocked();
                }
                if (depleted) m_pool.m_depletedCv.notify_all();
            }

            ActiveTaskGuard(ActiveTaskGuard &&) = delete;
            ActiveTaskGuard &operator=(ActiveTaskGuard &&) = delete;

            ActiveTaskGuard(const ActiveTaskGuard &) = delete;
            ActiveTaskGuard &operator=(const ActiveTaskGuard &) = delete;

        private:
            DynamicThreadPool &m_pool;
        };

        static inline thread_local const DynamicThreadPool *s_ownerPool = nullptr;

    public:
        explicit DynamicThreadPool(const size_t threadCount = std::thread::hardware_concurrency()) {
            const auto threadCountClamped = std::clamp<size_t>(threadCount, 1, 256);
            m_workers.reserve(threadCountClamped);

            for (size_t i = 0; i < threadCountClamped; ++i) {
                m_workers.emplace_back([this, i](std::stop_token st) {
                    s_ownerPool = this;
                    RF_SIM_PROFILE_THREAD_NAME(("Pool worker " + std::to_string(i)).c_str());
                    workerLoop(std::move(st));
                });
            }
        }

        ~DynamicThreadPool() {
            {
                const std::scoped_lock lock(m_mutex);
                m_isDraining = true;
            }

            for (auto &worker: m_workers) {
                worker.request_stop();
            }
        }

        DynamicThreadPool(const DynamicThreadPool &) = delete;
        DynamicThreadPool &operator=(const DynamicThreadPool &) = delete;

        DynamicThreadPool(DynamicThreadPool &&) = delete;
        DynamicThreadPool &operator=(DynamicThreadPool &&) = delete;

        /**
         * @return Number of worker threads (after clamping the requested count).
         */
        [[nodiscard]] size_t size() const noexcept {
            return m_workers.size();
        }

        template <typename F, typename... Args>
        auto enqueue(F &&function, Args &&... args) {
            using ReturnType = std::invoke_result_t<std::decay_t<F>, std::decay_t<Args>...>;

            std::packaged_task<ReturnType()> task(
                [func = std::forward<F>(function), ...capturedArgs = std::forward<Args>(args)] mutable -> ReturnType {
                    return std::invoke(std::move(func), std::move(capturedArgs)...);
                });

            std::future<ReturnType> result = task.get_future();

            {
                const std::scoped_lock lock(m_mutex);

                if (m_isDraining) {
                    throw std::runtime_error{"Cannot enqueue task: thread pool is draining"};
                }
                m_tasks.emplace(std::move(task));

                RF_SIM_PROFILE_PLOT("pool queue", m_tasks.size());
            }

            m_cv.notify_one();
            return result;
        }

        void waitUntilDepleted() {
            if (s_ownerPool == this) {
                throw std::logic_error{"waitUntilDepleted() called from a worker of the same pool"};
            }

            std::unique_lock lock(m_mutex);
            m_depletedCv.wait(lock,
                              [this] {
                                  return isDepletedUnlocked();
                              });
        }

    private:
        [[nodiscard]] bool isDepletedUnlocked() const noexcept {
            return m_tasks.empty() && m_activeTasks == 0;
        }

        void workerLoop(std::stop_token &&st) {
            const auto stop = std::move(st);

            for (;;) {
                std::move_only_function<void()> task;

                {
                    std::unique_lock lock(m_mutex);
                    m_cv.wait(lock,
                              stop,
                              [this] {
                                  return !m_tasks.empty();
                              });

                    if (stop.stop_requested() && m_tasks.empty()) return;

                    task = std::move(m_tasks.front());
                    m_tasks.pop();
                    ++m_activeTasks;

                    RF_SIM_PROFILE_PLOT("pool queue", m_tasks.size());
                }

                {
                    const ActiveTaskGuard guard{*this};
                    task();
                }

            }
        }

        RF_SIM_PROFILE_LOCKABLE(std::mutex, m_mutex);
        std::condition_variable_any m_cv;
        std::condition_variable_any m_depletedCv;
        std::queue<std::move_only_function<void()>> m_tasks;
        size_t m_activeTasks{0};
        bool m_isDraining{false};
        std::vector<std::jthread> m_workers;
    };
}
