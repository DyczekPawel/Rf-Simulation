#include "raytracing_base.hpp"

#include <rf_sim/solver/raytracing_cpu/raytracing_mt_solver.hpp>
#include <rf_sim/profiling.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <stdexcept>
#include <vector>

namespace RfSim::Solver {
    namespace {
        constexpr auto k_progressInterval = std::chrono::milliseconds(100);

        /**
         * @brief On destruction, signals cancellation and waits for every still-valid future.
         *
         * @details Must be declared after everything the enqueued tasks reference, so it is
         *          destroyed (and joins the tasks) before those objects go away.
         */
        template <typename T>
        class ChunkJoiner {
        public:
            ChunkJoiner(std::atomic_bool &canceled, std::vector<std::future<T>> &chunks) noexcept
                : m_canceled(canceled), m_chunks(chunks) {
            }

            ~ChunkJoiner() {
                m_canceled.store(true, std::memory_order_relaxed);
                for (const auto &f: m_chunks) {
                    if (f.valid()) f.wait();
                }
            }

            ChunkJoiner(const ChunkJoiner &) = delete;
            ChunkJoiner &operator=(const ChunkJoiner &) = delete;
            ChunkJoiner(ChunkJoiner &&) = delete;
            ChunkJoiner &operator=(ChunkJoiner &&) = delete;

        private:
            std::atomic_bool &m_canceled;
            std::vector<std::future<T>> &m_chunks;
        };
    }


    RaytracingMtSolver::RaytracingMtSolver(const RaytracingMtConfig &config, Utils::ThreadPool &utility)
        : m_config{config},
          m_utility{utility} {
        if (m_config.threads == 0) {
            throw std::invalid_argument("RaytracingMtSolver: thread count must be at least 1");
        }
    }


    void RaytracingMtSolver::doSolve(const Model::Scene &scene,
                                     SolverObserver &observer,
                                     const ResultSink &sink) {
        RF_SIM_PROFILE_FUNCTION();
        Utils::ThreadPool threadPool{m_config.threads, "Solver worker"};
        const auto taskCount = threadPool.size() * 64;

        const auto traceAll = [&](const Detail::TraceContext &ctx,
                                  const std::span<const Ray2D> rays,
                                  Model::SignalMap &map,
                                  SolverObserver &obs) {
            const Detail::AtomicMaxWriter writer{map.grid()};
            std::atomic_bool canceled{false};
            std::atomic_size_t raysDone{0};
            const size_t raysPerTask = std::max<size_t>(64, (rays.size() + taskCount - 1) / taskCount);

            const auto traceChunk = [&](const size_t begin, const size_t end) -> Detail::TraceMtStats {
                RF_SIM_PROFILE_SCOPE("Trace chunk");
                Detail::TraceMtStats local;
                std::vector<Ray2D> pending;

                for (size_t i = begin; i < end && !canceled.load(std::memory_order_relaxed); ++i) {
                    Detail::traceRayTree(rays[i], ctx, writer, pending, local);
                    raysDone.fetch_add(1, std::memory_order_relaxed);
                }

                RF_SIM_PROFILE_PLOT("CAS retries per chunk", local.casRetries);
                return local;
            };

            std::vector<std::future<Detail::TraceMtStats>> chunks;
            chunks.reserve((rays.size() + raysPerTask - 1) / raysPerTask);

            const ChunkJoiner joiner{canceled, chunks};

            {
                RF_SIM_PROFILE_SCOPE("Enqueue chunks");
                for (size_t begin = 0; begin < rays.size(); begin += raysPerTask) {
                    const size_t end = std::min(begin + raysPerTask, rays.size());
                    chunks.push_back(threadPool.enqueue([&traceChunk, begin, end] {
                        return traceChunk(begin, end);
                    }));
                }
            }

            Detail::TraceMtStats stats;
            const auto reportProgress = [&] {
                const size_t done = raysDone.load(std::memory_order_relaxed);
                obs.onProgress({.done = done, .total = rays.size(), .metrics = stats.metrics()});
            };

            {
                RF_SIM_PROFILE_SCOPE("Await chunks");
                for (auto &chunk: chunks) {
                    while (chunk.wait_for(k_progressInterval) != std::future_status::ready) {
                        reportProgress();
                    }
                    stats += chunk.get();
                    reportProgress();
                }
            }

            return stats.metrics();
        };

        Detail::solvePerTransmitter(scene, observer, m_config, traceAll, sink, m_utility);
    }
}
