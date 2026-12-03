#include <rf_sim/solver/api/solver_error.hpp>
#include <rf_sim/solver/fdtd_cpu/fdtd_mt_simd_solver.hpp>
#include <rf_sim/solver/fdtd_cpu/fdtd_solver.hpp>
#include <rf_sim/utils/thread_pool.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <numbers>
#include <string>
#include <vector>

#include <gtest/gtest.h>

namespace {
    using namespace RfSim;

    constexpr float k_pixelsPerMeter = 50.0F;
    constexpr size_t k_planPixels = 100; // 2 m x 2 m
    constexpr float k_frequencyHz = 2.4e9F;
    constexpr float k_txPowerDbm = 20.0F;
    constexpr float k_txPositionM = 1.0F; // centre of the plan

    constexpr Model::MaterialId k_air = 0;
    constexpr Model::MaterialId k_absorber = 1; // lossy, but n ~ 1: does not shrink the cells
    constexpr Model::MaterialId k_metal = 2;

    Model::Materials makeMaterials() {
        return {
            {.name = "air", .rgb = {255, 255, 255}, .ituModel = {.a = 1.0F, .b = 0.0F, .c = 0.0F, .d = 0.0F}},
            {.name = "absorber", .rgb = {0, 0, 0}, .ituModel = {.a = 1.0F, .b = 0.0F, .c = 0.05F, .d = 0.0F}},
            {.name = "metal", .rgb = {128, 128, 128}, .ituModel = {.a = 1.0F, .b = 0.0F, .c = 1e7F, .d = 0.0F}},
        };
    }

    /// Coarse grid and a short run: accurate to well under a dB here, and fast even in debug builds.
    Solver::FdtdConfig fastConfig() {
        Solver::FdtdConfig config;
        config.cellsPerWavelength = 8.0F;
        config.maxTransits = 2.0F;
        return config;
    }

    /// Plan of air with an optional vertical wall [x0, x0 + thickness) pixels of the given material.
    Model::Scene makeScene(const Model::MaterialId wall = k_air, const size_t x0 = 0, const size_t thickness = 0) {
        Model::Grid2D<Model::MaterialId> grid{k_planPixels, k_planPixels, k_air};
        for (size_t y = 0; y < k_planPixels; ++y) {
            for (size_t x = x0; x < x0 + thickness; ++x) grid[x, y] = wall;
        }
        Model::FloorPlan floorPlan{std::move(grid), makeMaterials(), k_pixelsPerMeter};
        std::vector<Model::Transmitter> txs{
            {"tx", {.x = k_txPositionM, .y = k_txPositionM}, k_frequencyHz, k_txPowerDbm},
        };
        return Model::Scene{std::move(floorPlan), std::move(txs)};
    }

    class RecordingObserver final : public Solver::SolverObserver {
    public:
        void onProgress(const Solver::ProgressEvent &event) override {
            progress.push_back({.done = event.done, .total = event.total, .metrics = {}});
        }

        void onTransmitterFinish(size_t /*txIdx*/, const std::span<const Solver::Metric> metrics) override {
            for (const auto &[name, value]: metrics) {
                finished.emplace(std::string{name}, value);
            }
        }

        std::vector<Solver::ProgressEvent> progress;
        std::map<std::string, double> finished;
    };

    Model::SignalMap solveWith(Solver::ISolver &solver, const Model::Scene &scene, Solver::SolverObserver &observer) {
        std::vector<Model::SignalMap> maps;
        solver.solve(scene, observer, [&maps](size_t /*txIdx*/, Model::SignalMap &&map) {
            maps.push_back(std::move(map));
        });
        EXPECT_EQ(maps.size(), 1U);
        return std::move(maps.front());
    }

    Model::SignalMap solve(const Model::Scene &scene,
                           const Solver::FdtdConfig &config,
                           Solver::SolverObserver &observer) {
        Utils::ThreadPool utility{1};
        Solver::FdtdSolver solver{config, utility};
        return solveWith(solver, scene, observer);
    }

    Model::SignalMap solve(const Model::Scene &scene, const Solver::FdtdConfig &config = fastConfig()) {
        Solver::SolverObserver noop;
        return solve(scene, config, noop);
    }

    /// Mean power [dBm] (averaged in mW) of the pixels at distance r [m] from the transmitter,
    /// at angles within halfAngle [rad] around direction angle.
    double ringDbm(const Model::SignalMap &map,
                   const double r,
                   const double angle = 0.0,
                   const double halfAngle = std::numbers::pi) {
        constexpr int samples = 360;
        constexpr auto txM = static_cast<double>(k_txPositionM);
        constexpr auto ppm = static_cast<double>(k_pixelsPerMeter);
        double sumMw = 0.0;
        for (int i = 0; i < samples; ++i) {
            const double a = angle - halfAngle + (2.0 * halfAngle * i / samples);
            const auto px = static_cast<size_t>((txM + (r * std::cos(a))) * ppm);
            const auto py = static_cast<size_t>((txM + (r * std::sin(a))) * ppm);
            sumMw += std::pow(10.0, static_cast<double>(map.grid()[px, py]) / 10.0);
        }
        return 10.0 * std::log10(sumMw / samples);
    }

    double fsplDbm(const double r) {
        const double lambda = 299'792'458.0 / static_cast<double>(k_frequencyHz);
        return static_cast<double>(k_txPowerDbm) - (20.0 * std::log10(4.0 * std::numbers::pi * r / lambda));
    }

    /// Standard deviation [dB] of map - reference on row y between columns [x0, x1): how strong the fringes
    /// are, with the distance trend (present in both maps) taken out.
    double rowSpreadDb(const Model::SignalMap &map,
                       const Model::SignalMap &reference,
                       const size_t y,
                       const size_t x0,
                       const size_t x1) {
        double sum = 0.0;
        double sumSq = 0.0;
        for (size_t x = x0; x < x1; ++x) {
            const double v = static_cast<double>(map.grid()[x, y]) - static_cast<double>(reference.grid()[x, y]);
            sum += v;
            sumSq += v * v;
        }
        const auto n = static_cast<double>(x1 - x0);
        const double mean = sum / n;
        return std::sqrt((sumSq / n) - (mean * mean));
    }


    TEST(FdtdSolverTest, FreeSpaceMatchesFspl) {
        const auto map = solve(makeScene());

        for (const double r: {0.4, 0.6, 0.8}) {
            EXPECT_NEAR(ringDbm(map, r), fsplDbm(r), 1.0) << "r = " << r << " m";
        }
    }

    TEST(FdtdSolverTest, LossyWallAttenuatesBehindIt) {
        // 10 cm absorber 0.3 m right of the transmitter; about 8 dB of loss through it
        const auto free = solve(makeScene());
        const auto wall = solve(makeScene(k_absorber, 65, 5));

        const double loss = ringDbm(free, 0.8, 0.0, 0.3) - ringDbm(wall, 0.8, 0.0, 0.3);
        EXPECT_GT(loss, 4.0);
        EXPECT_LT(loss, 12.0);

        // the other side of the transmitter sees almost no change
        EXPECT_NEAR(ringDbm(wall, 0.6, std::numbers::pi, 0.3), ringDbm(free, 0.6, std::numbers::pi, 0.3), 1.5);
    }

    TEST(FdtdSolverTest, SmoothingRemovesStandingWaveFringes) {
        // a metal wall reflects the wave back: standing wave with minima every half wavelength
        const auto scene = makeScene(k_metal, 80, 3);
        auto rawConfig = fastConfig();
        rawConfig.smoothingWavelengths = 0.0F;

        const auto raw = solve(scene, rawConfig);
        const auto rawFree = solve(makeScene(), rawConfig);
        const auto smoothed = solve(scene);
        const auto smoothedFree = solve(makeScene());

        constexpr size_t row = 50;
        constexpr size_t x0 = 58;
        constexpr size_t x1 = 76; // between the transmitter and the wall
        const double rawSpread = rowSpreadDb(raw, rawFree, row, x0, x1);
        const double smoothSpread = rowSpreadDb(smoothed, smoothedFree, row, x0, x1);

        EXPECT_GT(rawSpread, 2.0);
        EXPECT_LT(smoothSpread, rawSpread / 3.0);
    }

    TEST(FdtdSolverTest, ReportsProgressAndMetrics) {
        RecordingObserver observer;
        (void)solve(makeScene(), fastConfig(), observer);

        ASSERT_FALSE(observer.progress.empty());
        EXPECT_EQ(observer.progress.back().done, observer.progress.back().total);
        EXPECT_GT(observer.finished.at("grid width"), 0.0);
        EXPECT_GT(observer.finished.at("field energy"), 0.0);
        EXPECT_GT(observer.finished.at("smoothing window [cells]"), 1.0);
        EXPECT_DOUBLE_EQ(observer.finished.at("cell updates"),
                         observer.finished.at("grid width") * observer.finished.at("grid height") *
                         observer.finished.at("time steps"));
    }

    TEST(FdtdSolverTest, ConvergenceEndsRunEarlyWithSameResult) {
        auto config = fastConfig();
        config.maxTransits = 10.0F;
        auto fullConfig = config;
        fullConfig.convergenceDb = 0.0F;

        RecordingObserver converging;
        RecordingObserver full;
        const auto early = solve(makeScene(k_absorber, 65, 5), config, converging);
        const auto reference = solve(makeScene(k_absorber, 65, 5), fullConfig, full);

        EXPECT_EQ(converging.finished.at("converged"), 1.0);
        EXPECT_LT(converging.finished.at("time steps"), full.finished.at("time steps") / 2.0);
        EXPECT_LT(converging.finished.at("window change [dB]"), static_cast<double>(config.convergenceDb));
        EXPECT_EQ(converging.progress.back().done, converging.progress.back().total);

        for (const double r: {0.4, 0.8}) {
            EXPECT_NEAR(ringDbm(early, r), ringDbm(reference, r), 0.2) << "r = " << r << " m";
        }
    }

    TEST(FdtdSolverTest, ZeroConvergenceThresholdRunsMaxTransits) {
        auto config = fastConfig();
        config.convergenceDb = 0.0F;

        RecordingObserver observer;
        (void)solve(makeScene(), config, observer);

        EXPECT_EQ(observer.finished.at("converged"), 0.0);
        EXPECT_EQ(observer.progress.back().done, observer.progress.back().total);
    }

    TEST(FdtdSolverTest, MemoryLimitFailsBeforeSolving) {
        Solver::FdtdConfig config; // default resolution: 241 x 241 cells, about 2.5 MiB
        config.maxMemoryMiB = 1;

        Utils::ThreadPool utility{1};
        Solver::FdtdSolver solver{config, utility};
        Solver::SolverObserver noop;
        bool sinkCalled = false;

        EXPECT_THROW(solver.solve(makeScene(), noop, [&](size_t, Model::SignalMap &&) { sinkCalled = true; }),
                     Solver::SolverError);
        EXPECT_FALSE(sinkCalled);
    }

    TEST(FdtdSolverTest, HasName) {
        Utils::ThreadPool utility{1};
        const Solver::FdtdSolver solver{Solver::FdtdConfig{}, utility};
        EXPECT_EQ(solver.name(), "FDTD CPU Solver");
    }


    // ---- Multithreaded SIMD solver ----

    class FdtdMtSimdEquivalenceTest : public ::testing::TestWithParam<unsigned> {
    };

    /**
     * Every cell goes through the same float operations in the same order, only several at once, on
     * several threads and in tiles, so the result must match the reference bit for bit, including where
     * it converged. The plan grid is 2 x 2 tiles and the calibration grid 3 x 3, so tiles with grid edges
     * on every side and a tile with none are covered.
     */
    TEST_P(FdtdMtSimdEquivalenceTest, MatchesReferenceBitForBit) {
        const auto scene = makeScene(k_absorber, 65, 5);
        Solver::FdtdMtSimdConfig mtConfig;
        static_cast<Solver::FdtdConfig &>(mtConfig) = fastConfig();
        mtConfig.threads = GetParam();

        RecordingObserver referenceObserver;
        RecordingObserver mtObserver;
        const auto reference = solve(scene, fastConfig(), referenceObserver);
        Utils::ThreadPool utility{1};
        Solver::FdtdMtSimdSolver solver{mtConfig, utility};
        const auto mt = solveWith(solver, scene, mtObserver);

        size_t mismatches = 0;
        for (size_t y = 0; y < k_planPixels; ++y) {
            for (size_t x = 0; x < k_planPixels; ++x) {
                if (std::bit_cast<std::uint32_t>(reference.grid()[x, y]) != std::bit_cast<std::uint32_t>(mt.grid()[x, y])) {
                    ++mismatches;
                }
            }
        }
        EXPECT_EQ(mismatches, 0U);

        // the tiled solver keeps a second field state, everything else must be the same
        EXPECT_GT(mtObserver.finished.at("memory [MiB]"), referenceObserver.finished.at("memory [MiB]"));
        mtObserver.finished.erase("memory [MiB]");
        referenceObserver.finished.erase("memory [MiB]");
        EXPECT_EQ(mtObserver.finished, referenceObserver.finished);
    }

    // Not all hardware threads: 1 checks tiles and SIMD alone, 3 takes the tiles in varying order.
    INSTANTIATE_TEST_SUITE_P(Threads, FdtdMtSimdEquivalenceTest, ::testing::Values(1U, 3U));

    TEST(FdtdMtSimdSolverTest, MatchesReferenceWithSmallTiles) {
        // 16-cell tiles, smaller than their margin: many tiles, most of them with no grid edge
        const auto scene = makeScene(k_absorber, 65, 5);
        Solver::FdtdMtSimdConfig mtConfig;
        static_cast<Solver::FdtdConfig &>(mtConfig) = fastConfig();
        mtConfig.threads = 2;
        mtConfig.tileSize = 16;

        const auto reference = solve(scene);
        Utils::ThreadPool utility{1};
        Solver::FdtdMtSimdSolver solver{mtConfig, utility};
        Solver::SolverObserver noop;
        const auto mt = solveWith(solver, scene, noop);

        size_t mismatches = 0;
        for (size_t y = 0; y < k_planPixels; ++y) {
            for (size_t x = 0; x < k_planPixels; ++x) {
                if (std::bit_cast<std::uint32_t>(reference.grid()[x, y]) != std::bit_cast<std::uint32_t>(mt.grid()[x, y])) {
                    ++mismatches;
                }
            }
        }
        EXPECT_EQ(mismatches, 0U);
    }

    TEST(FdtdMtSimdSolverTest, RejectsZeroTileSize) {
        Utils::ThreadPool utility{1};
        Solver::FdtdMtSimdConfig config;
        config.tileSize = 0;
        EXPECT_THROW((Solver::FdtdMtSimdSolver{config, utility}), std::invalid_argument);
    }

    TEST(FdtdMtSimdSolverTest, RejectsZeroThreads) {
        Utils::ThreadPool utility{1};
        Solver::FdtdMtSimdConfig config;
        config.threads = 0;
        EXPECT_THROW((Solver::FdtdMtSimdSolver{config, utility}), std::invalid_argument);
    }

    TEST(FdtdMtSimdSolverTest, HasName) {
        Utils::ThreadPool utility{1};
        Solver::FdtdMtSimdConfig config;
        config.threads = 2;
        const Solver::FdtdMtSimdSolver solver{config, utility};
        EXPECT_EQ(solver.name(), "FDTD Multithreaded SIMD CPU Solver");
    }
}
