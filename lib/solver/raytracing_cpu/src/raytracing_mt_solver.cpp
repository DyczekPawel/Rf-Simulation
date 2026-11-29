#include "raytracing_base.hpp"
#include "dynamic_thread_pool.hpp"

#include <rf_sim/solver/raytracing_cpu/raytracing_mt_solver.hpp>
#include <rf_sim/profiling.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace RfSim::Solver {
    namespace {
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


    RaytracingMtSolver::RaytracingMtSolver(const RaytracingMtConfig &config) : m_config{config} {
        if (m_config.threads == 0) {
            throw std::invalid_argument("RaytracingMtSolver: thread count must be at least 1");
        }
    }


    std::vector<Model::SignalMap> RaytracingMtSolver::doSolve(const Model::Scene &scene,
                                                              SolverObserver &observer) {
        RF_SIM_PROFILE_FUNCTION();
        Utils::DynamicThreadPool threadPool{m_config.threads};
        const auto taskCount = threadPool.size() * 64;

        const auto traceAll = [&](const Detail::TraceContext &ctx,
                                  const std::span<const Ray2D> rays,
                                  Model::SignalMap &map,
                                  SolverObserver &obs) {
            const Detail::AtomicMaxWriter writer{map.grid()};
            std::atomic_bool canceled{false};
            const size_t raysPerTask = std::max<size_t>(64, (rays.size() + taskCount - 1) / taskCount);

            const auto traceChunk = [&](const size_t begin, const size_t end)-> Detail::TraceMtStats {
                RF_SIM_PROFILE_SCOPE("Trace chunk");
                Detail::TraceMtStats local;
                std::vector<Ray2D> pending;

                for (size_t i = begin; i < end && !canceled.load(std::memory_order_relaxed); ++i) {
                    Detail::traceRayTree(rays[i], ctx, writer, pending, local);
                }

                RF_SIM_PROFILE_PLOT("CAS retries per chunk", local.casRetries);
                return local;
            };

            std::vector<std::future<Detail::TraceMtStats>> chunks;
            chunks.reserve((rays.size() + raysPerTask - 1) / raysPerTask);

            const ChunkJoiner joiner{canceled, chunks};

            for (size_t begin = 0; begin < rays.size(); begin += raysPerTask) {
                const size_t end = std::min(begin + raysPerTask, rays.size());
                chunks.push_back(threadPool.enqueue([&traceChunk,begin,end] {
                    return traceChunk(begin, end);
                }));
            }

            Detail::TraceMtStats stats;

            for (size_t c = 0; c < chunks.size(); ++c) {
                stats += chunks[c].get();
                const size_t done = std::min((c + 1) * raysPerTask, rays.size());
                obs.onProgress({.done = done, .total = rays.size(), .metrics = stats.metrics()});
            }

            return stats.metrics();
        };

        return Detail::solvePerTransmitter(scene, observer, m_config, traceAll);
    }
}
