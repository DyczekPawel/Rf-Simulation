#include "raytracing_base.hpp"

#include <rf_sim/profiling.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <future>

#include <fmt/format.h>

namespace RfSim::Solver::Detail {
    namespace {
        /**
           * @brief Waits in its destructor for the post-processing task still running on the utility thread.
           *
           * @details The task calls the sink, which is owned by the caller of solvePerTransmitter. If tracing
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

        void convertMwToDbm(Model::SignalMap &map) {
            RF_SIM_PROFILE_FUNCTION();

            for (auto &cell: map.grid()) {
                cell = cell > 0.0F
                           ? 10.0F * std::log10(cell)
                           : -std::numeric_limits<float>::infinity();
            }
        }

        Model::MaterialId materialAt(const TraceContext &ctx, const Vec2D<int> c) {
            return ctx.matGrid[static_cast<size_t>(c.x), static_cast<size_t>(c.y)];
        }

        std::optional<BoundaryHit> resolveBoundary(const RayTraversal2D &rt,
                                                   const TraceContext &ctx,
                                                   const Model::MaterialId fromMat,
                                                   const Model::MaterialId toMat) {
            const Crossing crossing = rt.lastCrossing();

            if (crossing != Crossing::Corner) {
                if (toMat == fromMat) return std::nullopt;
                return BoundaryHit{.crossing = crossing, .toMatX = toMat, .toMatY = toMat};
            }

            const auto [viaX, viaY] = rt.skippedCells();
            const Model::MaterialId mX = materialAt(ctx, viaX);
            const Model::MaterialId mY = materialAt(ctx, viaY);
            const bool wallX = mX != fromMat;
            const bool wallY = mY != fromMat;

            if (wallX && wallY) {
                return BoundaryHit{.crossing = Crossing::Corner, .toMatX = mX, .toMatY = mY};
            }
            if (toMat == fromMat) return std::nullopt;

            if (wallX) return BoundaryHit{.crossing = Crossing::X, .toMatX = mX, .toMatY = mX};
            if (wallY) return BoundaryHit{.crossing = Crossing::Y, .toMatX = mY, .toMatY = mY};

            return BoundaryHit{.crossing = Crossing::Corner, .toMatX = toMat, .toMatY = toMat};
        }

        template <typename Stats>
        float handleBoundary(const Ray2D &ray,
                             const RayTraversal2D &rt,
                             const TraceContext &ctx,
                             const BoundaryHit &hit,
                             const Model::MaterialId fromMat,
                             const float tEntryM,
                             std::vector<Ray2D> &pending,
                             Stats &stats) {
            float refl = 1.F;
            float trans = 1.F;
            Vec2D<float> dir = ray.direction;

            if (crosses(hit.crossing, Axis::X)) {
                const float r = reflectance(ctx.matPhys[fromMat],
                                            ctx.matPhys[hit.toMatX],
                                            std::abs(dir.x),
                                            ctx.polarization);

                refl *= r;
                trans *= 1.F - r;
                dir.x = -dir.x;
            }
            if (crosses(hit.crossing, Axis::Y)) {
                const float r = reflectance(ctx.matPhys[fromMat],
                                            ctx.matPhys[hit.toMatY],
                                            std::abs(dir.y),
                                            ctx.polarization);

                refl *= r;
                trans *= 1.F - r;
                dir.y = -dir.y;
            }

            if (refl <= 0.F) {
                return trans;
            }

            if (ray.bounces >= ctx.maxBounces) {
                ++stats.reflectionsSkippedByBounces;
                return trans;
            }

            const float childGain = ray.gain * refl;
            const float childDistM = ray.distanceOffset + tEntryM;
            const auto d = std::max(childDistM, ctx.wavelength);

            if (ctx.fsplNumeratorMw * childGain < ctx.minPowerMw * d * d) {
                ++stats.reflectionsSkippedByPower;
                return trans;
            }

            pending.push_back(Ray2D{
                .origin = rt.entryPoint(),
                .direction = dir,
                .startCell = rt.prevPos(),
                .distanceOffset = childDistM,
                .gain = childGain,
                .bounces = ray.bounces + 1,
            });
            ++stats.raysSpawned;
            return trans;
        }

        template <CellWriter Writer, class Stats>
        void traceRay(Ray2D ray,
                      const TraceContext &ctx,
                      const Writer &writer,
                      std::vector<Ray2D> &pending,
                      Stats &stats) {
            ++stats.raysTraced;

            if (!ctx.matGrid.contains(ray.startCell)) [[unlikely]] {
                ++stats.endedOutOfGrid;
                return;
            }

            RayTraversal2D rt(ray.origin, ray.direction, ray.startCell);
            Model::MaterialId prevMatId = materialAt(ctx, ray.startCell);

            const float metersPerPixel = 1.0F / ctx.pixelsPerMeter;
            const size_t iterLimit = ctx.matGrid.width() + ctx.matGrid.height();

            for (size_t iter = 0;; ++iter) {
                const Vec2D<int> cell = rt.pos();

                if (!ctx.matGrid.contains(cell)) {
                    ++stats.endedOutOfGrid;
                    return;
                }
                if (iter >= iterLimit) [[unlikely]] {
                    ++stats.endedByIterLimit;
                    return;
                }
                ++stats.cellsVisited;

                const Model::MaterialId matId = materialAt(ctx, cell);
                const float tEntryM = rt.tEntry() * metersPerPixel;
                const float tExitM = rt.tExit() * metersPerPixel;

                if (iter > 0) {
                    if (const auto hit = resolveBoundary(rt, ctx, prevMatId, matId)) {
                        const float trans = handleBoundary(ray, rt, ctx, *hit, prevMatId, tEntryM, pending, stats);
                        if (trans <= 0.F) {
                            ++stats.endedByTotalReflection;
                            return;
                        }
                        ray.gain *= trans;
                    }
                }

                const float alpha = ctx.matPhys[matId].attenuationPerM;
                const float halfAtt = alpha > 0.F ? std::exp(-0.5F * alpha * (tExitM - tEntryM)) : 1.F;
                ray.gain *= halfAtt;

                const float distM = std::max(ray.distanceOffset + (0.5F * (tEntryM + tExitM)), ctx.wavelength);
                const float powerMw = ctx.fsplNumeratorMw * ray.gain / (distM * distM);

                [[maybe_unused]] const unsigned retries = writer.write(static_cast<size_t>(cell.x),
                                                                       static_cast<size_t>(cell.y),
                                                                       powerMw);
                if constexpr (requires { stats.casRetries += retries; }) {
                    stats.casRetries += retries;
                }

                ray.gain *= halfAtt;

                if (powerMw < ctx.minPowerMw) {
                    ++stats.endedByPower;
                    return;
                }

                prevMatId = matId;
                rt.advance();
            }
        }

        std::vector<MaterialPhysics> preProcessMats(const Model::Materials &mats,
                                                    const float frequency) {
            RF_SIM_PROFILE_FUNCTION();

            std::vector<MaterialPhysics> result;
            result.reserve(mats.size());

            for (const auto &mat: mats) {
                const Model::MaterialEM matEM{mat.ituModel, frequency};
                const MaterialPhysics matPhy{matEM.epsilonR, matEM.sigma, frequency};
                result.push_back(matPhy);
            }

            return result;
        }

        TraceContext makeTraceContext(const Model::FloorPlan &fp,
                                      const Model::Transmitter &tx,
                                      const RaytracingConfig &config) {
            const float wavelength = k_speedOfLight / tx.frequencyHz();
            const float k = wavelength / (4.F * std::numbers::pi_v<float>);

            return {
                .matGrid = fp.materialGrid(),
                .matPhys = preProcessMats(fp.materials(), tx.frequencyHz()),
                .pixelsPerMeter = fp.pixelsPerMeter(),
                .fsplNumeratorMw = dbmToMw(tx.powerDbm()) * k * k,
                .wavelength = wavelength,
                .minPowerMw = dbmToMw(config.minPowerDbm),
                .maxBounces = config.maxBounces,
                .polarization = config.polarization,
            };
        }

        std::vector<Ray2D> getInitialRays(const Model::FloorPlan &fp,
                                          const Model::Transmitter &tx) {
            RF_SIM_PROFILE_FUNCTION();

            const auto [txMetersX, txMetersY] = tx.positionM();
            const auto coordX = txMetersX * fp.pixelsPerMeter();
            const auto coordY = txMetersY * fp.pixelsPerMeter();

            const int rayAmount = static_cast<int>(
                (std::hypot(fp.height(), fp.width()) * 2 * std::numbers::pi) + 1);

            std::vector<Ray2D> initialRays;
            initialRays.reserve(static_cast<size_t>(rayAmount));

            for (int i = 0; i < rayAmount; ++i) {
                const float phi = 2.F * std::numbers::pi_v<float> * static_cast<float>(i) /
                                  static_cast<float>(rayAmount);
                initialRays.push_back(Ray2D{
                    .origin = {.x = coordX, .y = coordY},
                    .direction = {.x = std::cos(phi), .y = std::sin(phi)},
                    .startCell = {.x = static_cast<int>(std::floor(coordX)),
                                  .y = static_cast<int>(std::floor(coordY)),},

                });
            }

            return initialRays;
        }
    }


    template <CellWriter Writer, class Stats>
    void traceRayTree(const Ray2D &root,
                      const TraceContext &ctx,
                      const Writer &writer,
                      std::vector<Ray2D> &pending,
                      Stats &stats) {
        RF_SIM_PROFILE_SCOPE("Ray tree");
        [[maybe_unused]] const auto raysBefore = stats.raysTraced;
        [[maybe_unused]] const auto cellsBefore = stats.cellsVisited;

        pending.push_back(root);
        while (!pending.empty()) {
            const Ray2D ray{pending.back()};
            pending.pop_back();
            traceRay(ray, ctx, writer, pending, stats);
            stats.maxPendingSize = std::max(stats.maxPendingSize, pending.size());
        }

        RF_SIM_PROFILE_PLOT("rays per tree", stats.raysTraced - raysBefore);
        RF_SIM_PROFILE_PLOT("cells per tree", stats.cellsVisited - cellsBefore);
    }

    template void traceRayTree<PlainMaxWriter, TraceStats>(
        const Ray2D &,
        const TraceContext &,
        const PlainMaxWriter &,
        std::vector<Ray2D> &,
        TraceStats &);
    template void traceRayTree<AtomicMaxWriter, TraceMtStats>(
        const Ray2D &,
        const TraceContext &,
        const AtomicMaxWriter &,
        std::vector<Ray2D> &,
        TraceMtStats &);


    void solvePerTransmitter(const Model::Scene &scene,
                             SolverObserver &observer,
                             const RaytracingConfig &config,
                             const TraceAllFn &traceAll,
                             const ResultSink &sink,
                             Utils::ThreadPool &utility) {
        const auto &fp = scene.floorPlan();
        const auto &txs = scene.transmitters();

        std::future<void> postProcess;
        const PendingTaskGuard guard{postProcess};

        for (size_t txIdx = 0; txIdx < txs.size(); ++txIdx) {
            RF_SIM_PROFILE_SCOPE_DYN("Transmitter", fmt::format("Transmitter {}", txIdx));
            observer.onTransmitterStart(txIdx, txs.size());

            const auto ctx = makeTraceContext(fp, txs[txIdx], config);
            const auto rays = getInitialRays(fp, txs[txIdx]);
            Model::SignalMap signalMap{fp.width(), fp.height(), fp.pixelsPerMeter()};

            const auto metrics = traceAll(ctx, rays, signalMap, observer);
            observer.onTransmitterFinish(txIdx, metrics);

            if (postProcess.valid()) {
                RF_SIM_PROFILE_SCOPE("Waiting for post-processing");
                postProcess.get();
            }

            postProcess = utility.enqueue([&sink, txIdx, map = std::move(signalMap)] mutable {
                RF_SIM_PROFILE_SCOPE("Post-processing");
                convertMwToDbm(map);
                sink(txIdx, std::move(map));
            });
        }

        if (postProcess.valid()) postProcess.get();
    }


}
