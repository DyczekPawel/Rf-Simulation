#include <rf_sim/solver/common/fspl.hpp>
#include <rf_sim/solver/common/per_transmitter.hpp>
#include <rf_sim/solver/common/units.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

namespace {
    using namespace RfSim;
    namespace Common = Solver::Common;

    // ---- units ----

    TEST(SolverCommonUnitsTest, DbmToMw) {
        EXPECT_FLOAT_EQ(Common::dbmToMw(0.0F), 1.0F);
        EXPECT_FLOAT_EQ(Common::dbmToMw(30.0F), 1000.0F);
        EXPECT_FLOAT_EQ(Common::dbmToMw(-30.0F), 0.001F);
    }

    TEST(SolverCommonUnitsTest, MwToDbmIsInverseOfDbmToMw) {
        for (const float dbm: {-90.0F, -30.0F, 0.0F, 20.0F}) {
            EXPECT_NEAR(Common::mwToDbm(Common::dbmToMw(dbm)), dbm, 1e-4F);
        }
    }

    TEST(SolverCommonUnitsTest, NonPositivePowerIsMinusInfinity) {
        EXPECT_EQ(Common::mwToDbm(0.0F), -std::numeric_limits<float>::infinity());
        EXPECT_EQ(Common::mwToDbm(-1.0F), -std::numeric_limits<float>::infinity());
    }

    TEST(SolverCommonUnitsTest, ConvertMwToDbmConvertsEveryCell) {
        Model::SignalMap map{2, 1, 1.0F};
        map.grid()[0, 0] = 100.0F;
        map.grid()[1, 0] = 0.0F;

        Common::convertMwToDbm(map);

        EXPECT_FLOAT_EQ((map.grid()[0, 0]), 20.0F);
        EXPECT_EQ((map.grid()[1, 0]), -std::numeric_limits<float>::infinity());
    }

    TEST(SolverCommonUnitsTest, VacuumConstantsAreConsistent) {
        // c^2 * eps0 * mu0 == 1
        const double c = Common::k_speedOfLight;
        const double eps0 = Common::k_eps0;
        const double mu0 = Common::k_mu0;
        EXPECT_NEAR(c * c * eps0 * mu0, 1.0, 1e-6);
    }

    // ---- FSPL ----

    TEST(SolverCommonFsplTest, WavelengthAt2400MHz) {
        EXPECT_NEAR(Common::wavelength(2.4e9F), 0.1249F, 1e-4F);
    }

    TEST(SolverCommonFsplTest, MatchesFriisInDb) {
        constexpr float frequency = 2.4e9F;
        constexpr float powerDbm = 20.0F;
        constexpr double distance = 8.0;

        const float lambda = Common::wavelength(frequency);
        const float mw = Common::fsplMw(Common::fsplNumeratorMw(powerDbm, frequency),
                                        static_cast<float>(distance),
                                        lambda);

        const double expectedDbm = static_cast<double>(powerDbm) -
                                   (20.0 * std::log10(4.0 * std::numbers::pi * distance / static_cast<double>(lambda)));
        EXPECT_NEAR(Common::mwToDbm(mw), expectedDbm, 1e-3);
    }

    TEST(SolverCommonFsplTest, DistanceBelowWavelengthIsClamped) {
        constexpr float numerator = 1.0F;
        constexpr float lambda = 0.125F;
        const float atLambda = Common::fsplMw(numerator, lambda, lambda);

        EXPECT_FLOAT_EQ(Common::fsplMw(numerator, 0.0F, lambda), atLambda);
        EXPECT_FLOAT_EQ(Common::fsplMw(numerator, lambda / 2.0F, lambda), atLambda);
        EXPECT_LT(Common::fsplMw(numerator, 2.0F * lambda, lambda), atLambda);
    }

    // ---- solvePerTransmitter ----

    Model::Scene makeScene(const size_t txCount) {
        Model::FloorPlan floorPlan{Model::Grid2D<Model::MaterialId>{4, 4, 0},
                                   {{.name = "air", .rgb = {255, 255, 255}, .ituModel = {.a = 1.0F}}},
                                   1.0F};
        std::vector<Model::Transmitter> txs;
        for (size_t i = 0; i < txCount; ++i) {
            txs.emplace_back("tx" + std::to_string(i), Model::Point2D{.x = 1.0F, .y = 1.0F}, 2.4e9F, 0.0F);
        }
        return Model::Scene{std::move(floorPlan), std::move(txs)};
    }

    /// Fills the whole map with 10^txIdx mW, i.e. 10 * txIdx dBm.
    Common::TransmitterResult constantResult(const Model::Scene &scene, const size_t txIdx) {
        const auto &fp = scene.floorPlan();
        Model::SignalMap map{fp.width(), fp.height(), fp.pixelsPerMeter()};
        for (auto &cell: map.grid()) {
            cell = std::pow(10.0F, static_cast<float>(txIdx));
        }
        return {.powerMw = std::move(map), .metrics = {{.name = "tx", .value = static_cast<double>(txIdx)}}};
    }

    class EventLog final : public Solver::SolverObserver {
    public:
        void onTransmitterStart(const size_t txIdx, const size_t txTotal) override {
            events.push_back("start " + std::to_string(txIdx) + "/" + std::to_string(txTotal));
        }

        void onTransmitterFinish(const size_t txIdx, const std::span<const Solver::Metric> metrics) override {
            ASSERT_EQ(metrics.size(), 1U);
            EXPECT_EQ(metrics[0].value, static_cast<double>(txIdx));
            events.push_back("finish " + std::to_string(txIdx));
        }

        std::vector<std::string> events;
    };

    TEST(SolverCommonPerTransmitterTest, CallsObserverInOrderAndSinksDbmMaps) {
        const auto scene = makeScene(3);
        Utils::ThreadPool utility{1};
        EventLog log;

        std::vector<float> sunk;
        const auto sink = [&sunk](const size_t txIdx, Model::SignalMap &&map) {
            EXPECT_EQ(txIdx, sunk.size());
            sunk.push_back(map.grid()[0, 0]);
        };
        const auto solveOne = [&scene](const size_t txIdx, const Model::Transmitter &, Solver::SolverObserver &) {
            return constantResult(scene, txIdx);
        };

        Common::solvePerTransmitter(scene, log, solveOne, sink, utility);

        EXPECT_EQ(log.events,
                  (std::vector<std::string>{
                      "start 0/3", "finish 0", "start 1/3", "finish 1", "start 2/3", "finish 2"}));
        ASSERT_EQ(sunk.size(), 3U);
        EXPECT_FLOAT_EQ(sunk[0], 0.0F);
        EXPECT_FLOAT_EQ(sunk[1], 10.0F);
        EXPECT_FLOAT_EQ(sunk[2], 20.0F);
    }

    TEST(SolverCommonPerTransmitterTest, SolveErrorWaitsForPendingSinkCall) {
        const auto scene = makeScene(2);
        Utils::ThreadPool utility{1};
        Solver::SolverObserver noop;

        std::atomic_bool sinkFinished{false};
        const auto slowSink = [&sinkFinished](size_t, Model::SignalMap &&) {
            std::this_thread::sleep_for(std::chrono::milliseconds{200});
            sinkFinished = true;
        };
        const auto solveOne = [&scene](const size_t txIdx, const Model::Transmitter &, Solver::SolverObserver &) {
            if (txIdx == 1) throw std::runtime_error{"solve failed"};
            return constantResult(scene, txIdx);
        };

        EXPECT_THROW(Common::solvePerTransmitter(scene, noop, solveOne, slowSink, utility), std::runtime_error);
        // The sink is owned by the caller: it must not be running anymore once solvePerTransmitter has left.
        EXPECT_TRUE(sinkFinished.load());
    }

    TEST(SolverCommonPerTransmitterTest, SinkErrorIsRethrownBeforeNextSinkCall) {
        const auto scene = makeScene(3);
        Utils::ThreadPool utility{1};
        Solver::SolverObserver noop;

        std::atomic_size_t sinkCalls{0};
        const auto throwingSink = [&sinkCalls](size_t, Model::SignalMap &&) {
            ++sinkCalls;
            throw std::runtime_error{"sink failed"};
        };
        const auto solveOne = [&scene](const size_t txIdx, const Model::Transmitter &, Solver::SolverObserver &) {
            return constantResult(scene, txIdx);
        };

        EXPECT_THROW(Common::solvePerTransmitter(scene, noop, solveOne, throwingSink, utility), std::runtime_error);
        EXPECT_EQ(sinkCalls.load(), 1U);
    }
}
