#pragma once
#include "ray.hpp"
#include "physics.hpp"
#include "trace_stats.hpp"

#include <rf_sim/solver/api/raytracing_config.hpp>
#include <rf_sim/utils/thread_pool.hpp>

#include <algorithm>
#include <atomic>
#include <concepts>
#include <functional>
#include <span>
#include <vector>

namespace RfSim::Solver::Detail {
    struct TraceContext {
        const Model::Grid2D<Model::MaterialId> &matGrid;
        std::vector<MaterialPhysics> matPhys;
        float pixelsPerMeter;
        float fsplNumeratorMw;
        float wavelength;
        float minPowerMw;
        unsigned maxBounces;
        Polarization polarization;
    };

    struct BoundaryHit {
        Crossing crossing;
        Model::MaterialId toMatX;
        Model::MaterialId toMatY;
    };

    template <class W>
    concept CellWriter = requires(const W &w, size_t x, size_t y, float v)
    {
        { w.write(x, y, v) } -> std::same_as<unsigned>; // returns retries
    };

    struct PlainMaxWriter {
        explicit PlainMaxWriter(Model::Grid2D<float> &grid) : m_grid(grid) {
        }

        [[nodiscard]] unsigned write(const size_t x, const size_t y, const float v) const {
            auto &cell = m_grid[x, y];
            cell = std::max(cell, v);
            return 0;
        }

    private:
        Model::Grid2D<float> &m_grid;
    };

    struct AtomicMaxWriter {
        explicit AtomicMaxWriter(Model::Grid2D<float> &grid) : m_grid(grid) {
        }

        [[nodiscard]] unsigned write(const size_t x, const size_t y, const float v) const {
            return atomicMax(m_grid[x, y], v);
        }

    private:
        Model::Grid2D<float> &m_grid;

        static unsigned atomicMax(float &cell, const float value) {
            static_assert(std::atomic_ref<float>::is_always_lock_free);
            std::atomic_ref const ref(cell);
            float current = ref.load(std::memory_order_relaxed);
            unsigned retries = 0;
            while (value > current &&
                   !ref.compare_exchange_weak(current, value, std::memory_order_relaxed)) {
                ++retries;
            }
            return retries;
        }
    };


    template <CellWriter Writer, class Stats>
    void traceRayTree(const Ray2D &root,
                      const TraceContext &ctx,
                      const Writer &writer,
                      std::vector<Ray2D> &pending,
                      Stats &stats);

    using TraceAllFn = std::function<TraceMetrics(const TraceContext &,
                                                  std::span<const Ray2D>,
                                                  Model::SignalMap &,
                                                  SolverObserver &)>;

    /**
     * @brief Traces every transmitter on the calling thread; dBm conversion and the sink call
     *        run on utility, overlapped with tracing the next transmitter.
     *
     * @details At most one finished map waits for post-processing at a time. Returns only after
     *          the sink has received the last map.
     */
    void solvePerTransmitter(const Model::Scene &scene,
                             SolverObserver &observer,
                             const RaytracingConfig &config,
                             const TraceAllFn &traceAll,
                             const ResultSink &sink,
                             Utils::ThreadPool &utility);
}
