#include <rf_sim/utils/thread_pool.hpp>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

namespace {
    using RfSim::Utils::ThreadPool;

    TEST(ThreadPoolTest, ClampsThreadCount) {
        EXPECT_EQ(ThreadPool{0}.size(), 1U);
        EXPECT_EQ(ThreadPool{3}.size(), 3U);
        EXPECT_EQ(ThreadPool{ThreadPool::k_maxThreads + 10}.size(), ThreadPool::k_maxThreads);
    }

    TEST(ThreadPoolTest, ReturnsResultsAndForwardsArguments) {
        ThreadPool pool{4};

        std::vector<std::future<int>> results;
        for (int i = 0; i < 100; ++i) {
            results.push_back(pool.enqueue([](const int a, const int b) {
                                               return a * b;
                                           },
                                           i,
                                           2));
        }

        for (int i = 0; i < 100; ++i) {
            EXPECT_EQ(results[static_cast<size_t>(i)].get(), i * 2);
        }
    }

    TEST(ThreadPoolTest, AcceptsMoveOnlyCallablesAndArguments) {
        ThreadPool pool{2};
        auto value = std::make_unique<int>(41);
        auto fut = pool.enqueue([](std::unique_ptr<int> p) {
                                    return *p + 1;
                                },
                                std::move(value));
        EXPECT_EQ(fut.get(), 42);
    }

    TEST(ThreadPoolTest, PropagatesExceptionsThroughFuture) {
        ThreadPool pool{2};
        auto fut = pool.enqueue([]() -> int {
            throw std::runtime_error("boom");
        });
        EXPECT_THROW((void)fut.get(), std::runtime_error);

        // The worker survives a throwing task.
        EXPECT_EQ(pool.enqueue([] {
                      return 7;
                  }).get(),
                  7);
    }

    TEST(ThreadPoolTest, DestructorRunsAllQueuedTasks) {
        std::atomic_int counter{0};
        {
            ThreadPool pool{1};
            for (int i = 0; i < 50; ++i) {
                // Futures are discarded on purpose: the pool must still drain the queue.
                (void)pool.enqueue([&counter] {
                    std::this_thread::sleep_for(std::chrono::microseconds(100));
                    counter.fetch_add(1, std::memory_order_relaxed);
                });
            }
        }
        EXPECT_EQ(counter.load(), 50);
    }

    TEST(ThreadPoolTest, RunsTasksConcurrently) {
        constexpr size_t threads = 4;
        ThreadPool pool{threads};

        // Every task waits until all of them are running; with fewer workers this would time out.
        std::atomic_size_t running{0};
        std::vector<std::future<bool>> results;
        for (size_t i = 0; i < threads; ++i) {
            results.push_back(pool.enqueue([&running] {
                running.fetch_add(1);
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
                while (running.load() < threads) {
                    if (std::chrono::steady_clock::now() > deadline) return false;
                    std::this_thread::yield();
                }
                return true;
            }));
        }
        for (auto &r: results) {
            EXPECT_TRUE(r.get());
        }
    }
}
