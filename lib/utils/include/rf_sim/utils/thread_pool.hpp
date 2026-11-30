#pragma once
#include <rf_sim/profiling.hpp>

#include <algorithm>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <future>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace RfSim::Utils {
    /**
     * @brief Fixed-size pool of worker threads consuming a FIFO task queue.
     *
     * @details Results and exceptions are delivered through the std::future returned by enqueue().
     *          The destructor stops accepting new tasks, lets workers finish everything already queued
     *          and joins them.
     *          With a single worker, tasks run one at a time in the order they were enqueued.
     */
    class ThreadPool {
    public:
        static constexpr size_t k_maxThreads = 256;

        /**
         * @param threadCount requested number of workers, clamped to [1, k_maxThreads].
         * @param name thread name shown in the profiler; "<name> <i>" when there is more than one worker.
         */
        explicit ThreadPool(const size_t threadCount = std::thread::hardware_concurrency(),
                            const std::string_view name = "Pool worker") {
            const auto threadCountClamped = std::clamp<size_t>(threadCount, 1, k_maxThreads);
            m_workers.reserve(threadCountClamped);

            for (size_t i = 0; i < threadCountClamped; ++i) {
                std::string threadName{name};
                if (threadCountClamped > 1) {
                    threadName += ' ' + std::to_string(i);
                }

                m_workers.emplace_back([this, threadName = std::move(threadName)](const std::stop_token &st) {
                    RF_SIM_PROFILE_THREAD_NAME(threadName.c_str());
                    workerLoop(st);
                });
            }
        }

        ~ThreadPool() {
            {
                const std::scoped_lock lock(m_mutex);
                m_isDraining = true;
            }

            for (auto &worker: m_workers) {
                worker.request_stop();
            }
        }

        ThreadPool(const ThreadPool &) = delete;
        ThreadPool &operator=(const ThreadPool &) = delete;

        ThreadPool(ThreadPool &&) = delete;
        ThreadPool &operator=(ThreadPool &&) = delete;

        /**
         * @return Number of worker threads (after clamping the requested count).
         */
        [[nodiscard]] size_t size() const noexcept {
            return m_workers.size();
        }

        /**
         * @brief Queues function(args...) for execution on a worker.
         *
         * @return Future holding the result or the exception thrown by the task.
         */
        template <typename F, typename... Args>
        auto enqueue(F &&function, Args &&... args) {
            using ReturnType = std::invoke_result_t<std::decay_t<F>, std::decay_t<Args>...>;

            std::packaged_task<ReturnType()> task(
                [func = std::forward<F>(function), ...capturedArgs = std::forward<Args>(args)] mutable -> ReturnType {
                    return [](std::decay_t<F> f, std::decay_t<Args>... a) -> ReturnType {
                        return std::invoke(std::move(f), std::move(a)...);
                    }(std::move(func), std::move(capturedArgs)...);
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

    private:
        void workerLoop(const std::stop_token &stop) {
            for (;;) {
                std::move_only_function<void()> task;

                {
                    std::unique_lock lock(m_mutex);
                    m_cv.wait(lock,
                              stop,
                              [this] {
                                  return !m_tasks.empty();
                              });

                    if (m_tasks.empty()) return;

                    task = std::move(m_tasks.front());
                    m_tasks.pop();

                    RF_SIM_PROFILE_PLOT("pool queue", m_tasks.size());
                }

                task();
            }
        }

        RF_SIM_PROFILE_LOCKABLE(std::mutex, m_mutex);
        std::condition_variable_any m_cv;
        std::queue<std::move_only_function<void()>> m_tasks;
        bool m_isDraining{false};
        std::vector<std::jthread> m_workers;
    };
}
