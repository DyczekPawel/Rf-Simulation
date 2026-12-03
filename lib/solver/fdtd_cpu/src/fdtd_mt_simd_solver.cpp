#include "fdtd_base.hpp"

#include <rf_sim/solver/fdtd_cpu/fdtd_mt_simd_solver.hpp>
#include <rf_sim/profiling.hpp>

#include <algorithm>
#include <atomic>
#include <functional>
#include <future>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace RfSim::Solver {
    namespace {
        /// Time steps per round: the grid goes through RAM once per round instead of once per step.
        constexpr size_t k_roundSteps = 16;
        /// Margin copied around a tile. The copy goes stale from its edge inwards, one cell per step,
        /// so after a round the tile itself is still exact.
        constexpr size_t k_margin = k_roundSteps + 1;
        /// ez, hx, hy of the next state (see NextState).
        constexpr size_t k_extraArraysPerCell = 3;

        /// A worker's private copy of one tile with its margin.
        struct TileBuffer {
            explicit TileBuffer(const size_t tileSize)
                : fields(tileSize + (2 * k_margin), tileSize + (2 * k_margin)) {
            }

            Detail::Fields fields;
            Detail::MurState mur;
        };

        /// Fields a round writes into while tiles still read the current state; swapped in after the round.
        struct NextState {
            NextState(const size_t width, const size_t height)
                : ez(width, height),
                  hx(width, height),
                  hy(width, height) {
            }

            Detail::AlignedField2D ez;
            Detail::AlignedField2D hx;
            Detail::AlignedField2D hy;
        };

        /// Copies the w x h cells of src starting at (x0, y0) into dst starting at (dx0, dy0).
        void copyCells(const Detail::AlignedField2D &src,
                       const size_t x0,
                       const size_t y0,
                       Detail::AlignedField2D &dst,
                       const size_t dx0,
                       const size_t dy0,
                       const size_t w,
                       const size_t h) {
            for (size_t y = 0; y < h; ++y) {
                const float *from = src.row(static_cast<std::ptrdiff_t>(y0 + y)) + x0;
                std::copy_n(from, w, dst.row(static_cast<std::ptrdiff_t>(dy0 + y)) + dx0);
            }
        }

        /**
         * @brief Advances one tile by steps time steps in buf and writes its cells into next.
         *
         * @details Every step updates the tile and a margin that shrinks by one cell per step: the cells
         *          at the edge of the copy are wrong (their neighbours outside were not copied), the error
         *          moves inwards one cell per step, and the shrinking margin always stays ahead of the tile.
         */
        void runTile(Detail::Simulation &sim,
                     const Detail::Rect &tile,
                     const size_t firstStep,
                     const size_t steps,
                     TileBuffer &buf,
                     NextState &next) {
            const size_t width = sim.spec.width;
            const size_t height = sim.spec.height;
            const size_t x0 = tile.x0 - std::min(tile.x0, k_margin);
            const size_t y0 = tile.y0 - std::min(tile.y0, k_margin);
            const size_t w = std::min(width, tile.x1 + k_margin) - x0;
            const size_t h = std::min(height, tile.y1 + k_margin) - y0;

            Detail::Fields &local = buf.fields;
            copyCells(sim.fields.ez, x0, y0, local.ez, 0, 0, w, h);
            copyCells(sim.fields.hx, x0, y0, local.hx, 0, 0, w, h);
            copyCells(sim.fields.hy, x0, y0, local.hy, 0, 0, w, h);
            copyCells(sim.fields.ca, x0, y0, local.ca, 0, 0, w, h);
            copyCells(sim.fields.cb, x0, y0, local.cb, 0, 0, w, h);

            // The H update reads Ez one cell right of and below the copy. Where the copy reaches the grid
            // edge that is the grid's zero halo; the buffer may still hold a previous, larger tile there.
            for (size_t y = 0; y <= h; ++y) local.ez[w, y] = 0.0F;
            for (size_t x = 0; x < w; ++x) local.ez[x, h] = 0.0F;

            const Detail::Rect owned{
                .x0 = tile.x0 - x0,
                .x1 = tile.x1 - x0,
                .y0 = tile.y0 - y0,
                .y1 = tile.y1 - y0,
            };
            Detail::StepRegion region{
                .fields = Detail::view(local),
                .originX = x0,
                .originY = y0,
                .cells = owned,
                .owned = owned,
                .mur = &buf.mur,
            };

            for (size_t s = 0; s < steps; ++s) {
                const size_t margin = steps - s;
                region.cells = {
                    .x0 = owned.x0 - std::min(owned.x0, margin),
                    .x1 = std::min(w, owned.x1 + margin),
                    .y0 = owned.y0 - std::min(owned.y0, margin),
                    .y1 = std::min(h, owned.y1 + margin),
                };
                Detail::timeStep(sim, region, firstStep + s, Detail::k_simdKernels);
            }

            const size_t tileW = tile.x1 - tile.x0;
            const size_t tileH = tile.y1 - tile.y0;
            copyCells(local.ez, owned.x0, owned.y0, next.ez, tile.x0, tile.y0, tileW, tileH);
            copyCells(local.hx, owned.x0, owned.y0, next.hx, tile.x0, tile.y0, tileW, tileH);
            copyCells(local.hy, owned.x0, owned.y0, next.hy, tile.x0, tile.y0, tileW, tileH);
        }
    }

    FdtdMtSimdSolver::FdtdMtSimdSolver(const FdtdMtSimdConfig &config, Utils::ThreadPool &utility)
        : m_config{config},
          m_utility{utility} {
        if (m_config.threads == 0) {
            throw std::invalid_argument("FdtdMtSimdSolver: thread count must be at least 1");
        }
        if (m_config.tileSize == 0) {
            throw std::invalid_argument("FdtdMtSimdSolver: tile size must be at least 1");
        }
    }

    void FdtdMtSimdSolver::doSolve(const Model::Scene &scene,
                                   SolverObserver &observer,
                                   const ResultSink &sink) {
        RF_SIM_PROFILE_FUNCTION();
        Utils::ThreadPool workers{m_config.threads, "FDTD worker"};
        const size_t tileSize = m_config.tileSize;
        std::vector<TileBuffer> buffers;
        buffers.reserve(workers.size());
        for (size_t i = 0; i < workers.size(); ++i) {
            buffers.emplace_back(tileSize);
        }
        std::optional<NextState> next;

        // One round: every worker takes tiles until none are left; all tiles read the current state
        // and write the next one, so the round ends when every tile is done.
        const auto runRound = [&](Detail::Simulation &sim, const size_t firstStep, const size_t steps) {
            RF_SIM_PROFILE_SCOPE("Round");
            const size_t tilesX = (sim.spec.width + tileSize - 1) / tileSize;
            const size_t tilesY = (sim.spec.height + tileSize - 1) / tileSize;
            std::atomic_size_t nextTile{0};

            std::vector<std::future<void>> workersDone;
            for (size_t i = 0; i < workers.size(); ++i) {
                workersDone.push_back(workers.enqueue([&, i] {
                    const Detail::DenormalsAsZero denormalsAsZero;
                    for (size_t t; (t = nextTile.fetch_add(1, std::memory_order_relaxed)) < tilesX * tilesY;) {
                        RF_SIM_PROFILE_SCOPE("Tile");
                        const size_t tx = (t % tilesX) * tileSize;
                        const size_t ty = (t / tilesX) * tileSize;
                        const Detail::Rect tile{
                            .x0 = tx,
                            .x1 = std::min(sim.spec.width, tx + tileSize),
                            .y0 = ty,
                            .y1 = std::min(sim.spec.height, ty + tileSize),
                        };
                        runTile(sim, tile, firstStep, steps, buffers[i], *next);
                    }
                }));
            }
            for (auto &done: workersDone) done.wait(); // every task finished before anything is rethrown
            for (auto &done: workersDone) done.get();

            std::swap(sim.fields.ez, next->ez);
            std::swap(sim.fields.hx, next->hx);
            std::swap(sim.fields.hy, next->hy);
        };

        // Statistics between rounds: the same workers take tasks until none are left.
        const Detail::ParallelFn parallel = [&workers](const size_t count,
                                                       const std::function<void(size_t index)> &task) {
            std::atomic_size_t nextTask{0};
            std::vector<std::future<void>> workersDone;
            for (size_t i = 0; i < std::min(workers.size(), count); ++i) {
                workersDone.push_back(workers.enqueue([&] {
                    for (size_t t; (t = nextTask.fetch_add(1, std::memory_order_relaxed)) < count;) task(t);
                }));
            }
            for (auto &done: workersDone) done.wait();
            for (auto &done: workersDone) done.get();
        };

        const auto advance = [&](Detail::Simulation &sim, const size_t firstStep, const size_t count) {
            if (!next || next->ez.width() != sim.spec.width || next->ez.height() != sim.spec.height) {
                next.emplace(sim.spec.width, sim.spec.height); // calibration and the plan differ in size
            }
            for (size_t step = firstStep; step < firstStep + count; step += k_roundSteps) {
                runRound(sim, step, std::min(k_roundSteps, firstStep + count - step));
            }
        };

        Detail::solvePerTransmitter(scene,
                                    observer,
                                    m_config,
                                    advance,
                                    parallel,
                                    sink,
                                    m_utility,
                                    k_extraArraysPerCell);
    }
}
