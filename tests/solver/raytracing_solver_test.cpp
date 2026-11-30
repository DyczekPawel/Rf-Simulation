#include <rf_sim/solver/raytracing_cpu/raytracing_mt_solver.hpp>
#include <rf_sim/solver/raytracing_cpu/raytracing_solver.hpp>

#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <numbers>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

namespace {
    using namespace RfSim;

    constexpr float k_pixelsPerMeter = 10.0F;
    constexpr float k_frequencyHz = 2.4e9F;
    constexpr float k_txPowerDbm = 20.0F;

    constexpr Model::MaterialId k_air = 0;
    constexpr Model::MaterialId k_concrete = 1;
    constexpr Model::MaterialId k_glass = 2;

    Model::Materials makeMaterials() {
        return {
            {.name = "air", .rgb = {255, 255, 255}, .ituModel = {.a = 1.0F, .b = 0.0F, .c = 0.0F, .d = 0.0F}},
            {.name = "concrete", .rgb = {0, 0, 0}, .ituModel = {.a = 5.24F, .b = 0.0F, .c = 0.0462F, .d = 0.7822F}},
            {.name = "glass", .rgb = {0, 0, 255}, .ituModel = {.a = 6.31F, .b = 0.0F, .c = 0.0036F, .d = 1.3394F}},
        };
    }

    /// Rooms with straight, diagonal (staircase) and thin walls, so reflections, transmissions and
    /// corner crossings are all exercised.
    Model::Scene makeRoomsScene() {
        constexpr size_t w = 240;
        constexpr size_t h = 160;
        Model::Grid2D<Model::MaterialId> grid{w, h, k_air};

        for (size_t x = 0; x < w; ++x) {
            grid[x, 5] = k_concrete;
            grid[x, 6] = k_concrete;
            grid[x, h - 6] = k_concrete;
        }
        for (size_t y = 5; y < h - 5; ++y) {
            grid[5, y] = k_concrete;
            grid[w - 6, y] = k_concrete;
            if (y < 60 || y > 80) grid[120, y] = k_concrete; // inner wall with a door
        }
        for (size_t i = 0; i < 50; ++i) {
            grid[150 + i, 20 + i] = k_glass; // 1 px diagonal staircase wall
        }

        Model::FloorPlan floorPlan{std::move(grid), makeMaterials(), k_pixelsPerMeter};
        std::vector<Model::Transmitter> txs{
            {"tx0", {.x = 4.05F, .y = 7.23F}, k_frequencyHz, k_txPowerDbm},
            {"tx1", {.x = 18.5F, .y = 11.0F}, 5.0e9F, 10.0F},
        };
        return Model::Scene{std::move(floorPlan), std::move(txs)};
    }

    struct RecordedMetric {
        std::string name;
        double value;
    };

    class RecordingObserver final : public Solver::SolverObserver {
    public:
        void onTransmitterStart(size_t /*txIdx*/, size_t /*txTotal*/) override {
            progress.emplace_back();
        }

        void onProgress(const Solver::ProgressEvent &event) override {
            progress.back().push_back({.done = event.done, .total = event.total, .metrics = {}});
        }

        void onTransmitterFinish(size_t /*txIdx*/, const std::span<const Solver::Metric> metrics) override {
            auto &out = finished.emplace_back();
            for (const auto &[name, value]: metrics) {
                out.emplace(std::string{name}, value);
            }
        }

        std::vector<std::vector<Solver::ProgressEvent>> progress;
        std::vector<std::map<std::string, double>> finished;
    };

    void expectBitwiseEqual(const Model::SignalMap &expected, const Model::SignalMap &actual) {
        ASSERT_EQ(expected.width(), actual.width());
        ASSERT_EQ(expected.height(), actual.height());

        size_t mismatches = 0;
        for (size_t y = 0; y < expected.height(); ++y) {
            for (size_t x = 0; x < expected.width(); ++x) {
                const float e = expected.grid()[x, y];
                const float a = actual.grid()[x, y];
                if (std::bit_cast<std::uint32_t>(e) != std::bit_cast<std::uint32_t>(a)) {
                    if (++mismatches <= 5) {
                        ADD_FAILURE() << "cell (" << x << ", " << y << "): expected " << e << ", got " << a;
                    }
                }
            }
        }
        EXPECT_EQ(mismatches, 0U);
    }

    /// Collects the maps the solver hands to the sink, checking they arrive once per transmitter, in order.
    std::vector<Model::SignalMap> solveAll(Solver::ISolver &solver,
                                           const Model::Scene &scene,
                                           Solver::SolverObserver &observer) {
        std::vector<Model::SignalMap> maps;
        solver.solve(scene,
                     observer,
                     [&maps](const size_t txIdx, Model::SignalMap &&map) {
                         EXPECT_EQ(txIdx, maps.size());
                         maps.push_back(std::move(map));
                     });
        return maps;
    }


    // ---- MT vs single-threaded ----

    class RaytracingMtEquivalenceTest : public ::testing::TestWithParam<unsigned> {
    };

    /**
     * Per-ray computations are identical and the cell value is a max over rays, which does not depend on
     * the order in which threads write. The MT solver must therefore reproduce the reference bit for bit.
     */
    TEST_P(RaytracingMtEquivalenceTest, ProducesBitwiseIdenticalMapsAndMetrics) {
        const auto scene = makeRoomsScene();

        Solver::RaytracingConfig base;
        base.maxBounces = 3;
        base.minPowerDbm = -100.0F;
        base.polarization = Solver::Polarization::TM;

        Solver::RaytracingMtConfig mtConfig;
        static_cast<Solver::RaytracingConfig &>(mtConfig) = base;
        mtConfig.threads = GetParam();

        Utils::ThreadPool utility{1, "Test utility"};
        Solver::RaytracingSolver stSolver{base, utility};
        Solver::RaytracingMtSolver mtSolver{mtConfig, utility};

        RecordingObserver stObserver;
        RecordingObserver mtObserver;
        const auto expected = solveAll(stSolver, scene, stObserver);
        const auto actual = solveAll(mtSolver, scene, mtObserver);

        ASSERT_EQ(expected.size(), scene.transmitters().size());
        ASSERT_EQ(actual.size(), expected.size());
        for (size_t i = 0; i < expected.size(); ++i) {
            SCOPED_TRACE("transmitter " + std::to_string(i));
            expectBitwiseEqual(expected[i], actual[i]);
        }

        ASSERT_EQ(mtObserver.finished.size(), stObserver.finished.size());
        for (size_t i = 0; i < stObserver.finished.size(); ++i) {
            for (const auto &[name, value]: stObserver.finished[i]) {
                ASSERT_TRUE(mtObserver.finished[i].contains(name)) << name;
                EXPECT_EQ(mtObserver.finished[i].at(name), value) << "tx " << i << ", " << name;
            }
            EXPECT_GT(stObserver.finished[i].at("rays spawned"), 0.0) << "scene should produce reflections";
            EXPECT_EQ(stObserver.finished[i].at("ended: iteration limit"), 0.0);
        }
    }

    INSTANTIATE_TEST_SUITE_P(ThreadCounts,
                             RaytracingMtEquivalenceTest,
                             ::testing::Values(1U, 3U, 8U),
                             [](const auto &paramInfo) {
                                 return "Threads" + std::to_string(paramInfo.param);
                             });

    TEST(RaytracingMtSolverTest, RejectsZeroThreads) {
        Solver::RaytracingMtConfig config;
        config.threads = 0;
        Utils::ThreadPool utility{1};
        EXPECT_THROW((Solver::RaytracingMtSolver{config, utility}), std::invalid_argument);
    }

    TEST(RaytracingMtSolverTest, ProgressIsMonotonicAndCompletes) {
        const auto scene = makeRoomsScene();
        Solver::RaytracingMtConfig config;
        config.threads = 4;

        Utils::ThreadPool utility{1};
        Solver::RaytracingMtSolver solver{config, utility};
        RecordingObserver observer;
        (void)solveAll(solver, scene, observer);

        ASSERT_EQ(observer.progress.size(), scene.transmitters().size());
        for (const auto &events: observer.progress) {
            ASSERT_FALSE(events.empty());
            size_t lastDone = 0;
            for (const auto &e: events) {
                EXPECT_GE(e.done, lastDone);
                EXPECT_LE(e.done, e.total);
                lastDone = e.done;
            }
            EXPECT_EQ(events.back().done, events.back().total);
        }
    }

    // ---- Result sink ----

    TEST(RaytracingSolverTest, SinkExceptionIsRethrownFromSolve) {
        const auto scene = makeRoomsScene();
        Utils::ThreadPool utility{1};
        Solver::RaytracingSolver solver{Solver::RaytracingConfig{}, utility};
        Solver::SolverObserver noop;

        const auto throwingSink = [](size_t /*txIdx*/, Model::SignalMap && /*map*/) {
            throw std::runtime_error{"sink failed"};
        };
        EXPECT_THROW(solver.solve(scene, noop, throwingSink), std::runtime_error);
    }

    TEST(RaytracingMtSolverTest, SinkExceptionStopsSolveAfterFirstTransmitter) {
        const auto scene = makeRoomsScene();
        ASSERT_GE(scene.transmitters().size(), 2U);

        Solver::RaytracingMtConfig config;
        config.threads = 4;
        Utils::ThreadPool utility{1};
        Solver::RaytracingMtSolver solver{config, utility};
        Solver::SolverObserver noop;

        std::atomic_size_t sinkCalls{0};
        const auto throwingSink = [&sinkCalls](size_t /*txIdx*/, Model::SignalMap && /*map*/) {
            ++sinkCalls;
            throw std::runtime_error{"sink failed"};
        };

        EXPECT_THROW(solver.solve(scene, noop, throwingSink), std::runtime_error);
        // The error from tx0 is picked up before tx1 is handed to the sink.
        EXPECT_EQ(sinkCalls.load(), 1U);
    }

    /// Throws when tracing of the given transmitter starts, i.e. on the calling thread.
    class ThrowingObserver final : public Solver::SolverObserver {
    public:
        explicit ThrowingObserver(const size_t failAt) : m_failAt(failAt) {
        }

        void onTransmitterStart(const size_t txIdx, size_t /*txTotal*/) override {
            if (txIdx == m_failAt) throw std::runtime_error{"observer failed"};
        }

    private:
        size_t m_failAt;
    };

    TEST(RaytracingSolverTest, TracingErrorWaitsForPendingSinkCall) {
        const auto scene = makeRoomsScene();
        ASSERT_GE(scene.transmitters().size(), 2U);

        Utils::ThreadPool utility{1};
        Solver::RaytracingSolver solver{Solver::RaytracingConfig{}, utility};
        ThrowingObserver observer{1};

        std::atomic_bool sinkFinished{false};
        const auto slowSink = [&sinkFinished](size_t /*txIdx*/, Model::SignalMap && /*map*/) {
            std::this_thread::sleep_for(std::chrono::milliseconds{200});
            sinkFinished = true;
        };

        EXPECT_THROW(solver.solve(scene, observer, slowSink), std::runtime_error);
        // solve() must not return while the sink (owned by the caller) may still run on the utility thread.
        EXPECT_TRUE(sinkFinished.load());
    }

    // ---- Physics sanity ----

    TEST(RaytracingSolverTest, FreeSpaceMatchesFriis) {
        constexpr size_t size = 201;
        Model::FloorPlan floorPlan{Model::Grid2D<Model::MaterialId>{size, size, k_air}, makeMaterials(),
                                   k_pixelsPerMeter};
        const Model::Scene scene{std::move(floorPlan),
                                 {{"tx", {.x = 10.05F, .y = 10.05F}, k_frequencyHz, k_txPowerDbm}}};

        Utils::ThreadPool utility{1};
        Solver::RaytracingSolver solver{Solver::RaytracingConfig{}, utility};
        Solver::SolverObserver noop;
        const auto maps = solveAll(solver, scene, noop);
        ASSERT_EQ(maps.size(), 1U);

        const double wavelength = 299'792'458.0 / static_cast<double>(k_frequencyHz);
        const double distanceM = 8.0;
        const double expectedDbm = static_cast<double>(k_txPowerDbm) - (20.0 * std::log10(
                                                                            4.0 * std::numbers::pi * distanceM /
                                                                            wavelength));
        const float actualDbm = maps[0].grid()[180, 100];
        EXPECT_NEAR(actualDbm, expectedDbm, 0.1);

        const float cornerDbm = maps[0].grid()[0, 0];
        EXPECT_TRUE(std::isfinite(cornerDbm));
    }
}
