#include <rf_sim/io/simulation_config_io.hpp>

#include <common/test_utils.hpp>

#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

namespace {
    using RfSim::Io::loadRaytracingConfig;
    using RfSim::Io::loadRaytracingMtConfig;
    using RfSim::Solver::Polarization;
    using RfSim::Test::TempDir;

    class LoadRaytracingParamsTest : public ::testing::Test {
    protected:
        [[nodiscard]] std::filesystem::path writeSolver(const std::string &solverJson) const {
            return m_dir.writeFile("simulation.json", R"({"solver": )" + solverJson + "}");
        }

        TempDir m_dir;
    };

    TEST_F(LoadRaytracingParamsTest, MtLoadsAllKeys) {
        const auto config = loadRaytracingMtConfig(writeSolver(R"({
            "type": "raytracing_cpu_mt",
            "params": {"max_bounces": 5, "min_power_dbm": -80.5, "polarization": "TM", "threads": 3}
        })"));

        EXPECT_EQ(config.maxBounces, 5U);
        EXPECT_FLOAT_EQ(config.minPowerDbm, -80.5F);
        EXPECT_EQ(config.polarization, Polarization::TM);
        EXPECT_EQ(config.threads, 3U);
    }

    TEST_F(LoadRaytracingParamsTest, MtMissingParamsKeepsDefaults) {
        const RfSim::Solver::RaytracingMtConfig defaults;
        const auto config = loadRaytracingMtConfig(writeSolver(R"({"type": "raytracing_cpu_mt"})"));

        EXPECT_EQ(config.maxBounces, defaults.maxBounces);
        EXPECT_FLOAT_EQ(config.minPowerDbm, defaults.minPowerDbm);
        EXPECT_EQ(config.polarization, defaults.polarization);
        EXPECT_EQ(config.threads, defaults.threads);
        EXPECT_GE(config.threads, 1U);
    }

    TEST_F(LoadRaytracingParamsTest, MtRejectsZeroThreads) {
        const auto path = writeSolver(R"({"type": "raytracing_cpu_mt", "params": {"threads": 0}})");
        EXPECT_THROW((void)loadRaytracingMtConfig(path), std::runtime_error);
    }

    TEST_F(LoadRaytracingParamsTest, MtRejectsNegativeThreads) {
        const auto path = writeSolver(R"({"type": "raytracing_cpu_mt", "params": {"threads": -2}})");
        EXPECT_THROW((void)loadRaytracingMtConfig(path), std::runtime_error);
    }

    TEST_F(LoadRaytracingParamsTest, MtRejectsUnknownKey) {
        const auto path = writeSolver(R"({"type": "raytracing_cpu_mt", "params": {"thread": 4}})");
        EXPECT_THROW((void)loadRaytracingMtConfig(path), std::runtime_error);
    }

    TEST_F(LoadRaytracingParamsTest, SingleThreadedRejectsThreadsKey) {
        const auto path = writeSolver(R"({"type": "raytracing_cpu", "params": {"threads": 4}})");
        EXPECT_THROW((void)loadRaytracingConfig(path), std::runtime_error);
    }

    TEST_F(LoadRaytracingParamsTest, SingleThreadedLoadsSharedKeys) {
        const auto config = loadRaytracingConfig(writeSolver(R"({
            "type": "raytracing_cpu",
            "params": {"max_bounces": 1, "min_power_dbm": -70, "polarization": "TE"}
        })"));

        EXPECT_EQ(config.maxBounces, 1U);
        EXPECT_FLOAT_EQ(config.minPowerDbm, -70.0F);
        EXPECT_EQ(config.polarization, Polarization::TE);
    }

    TEST_F(LoadRaytracingParamsTest, ErrorNamesLoaderAndFile) {
        const auto path = writeSolver(R"({"type": "raytracing_cpu_mt", "params": {"threads": 0}})");
        try {
            (void)loadRaytracingMtConfig(path);
            FAIL() << "expected std::runtime_error";
        } catch (const std::runtime_error &e) {
            const std::string message = e.what();
            EXPECT_NE(message.find("loadRaytracingMtConfig"), std::string::npos) << message;
            EXPECT_NE(message.find("threads"), std::string::npos) << message;
        }
    }
}
