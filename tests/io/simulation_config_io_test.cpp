#include <rf_sim/io/simulation_config_io.hpp>

#include <common/test_utils.hpp>

#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

namespace {
    using RfSim::Io::loadRaytracingConfig;
    using RfSim::Io::loadRaytracingMtConfig;
    using RfSim::Io::loadFdtdConfig;
    using RfSim::Io::loadFdtdMtSimdConfig;
    using RfSim::Io::loadSimulationFile;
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

    using LoadFdtdParamsTest = LoadRaytracingParamsTest;

    TEST_F(LoadFdtdParamsTest, LoadsAllKeys) {
        const auto config = loadFdtdConfig(writeSolver(R"({
            "type": "fdtd_cpu",
            "params": {"cells_per_wavelength": 20, "courant_factor": 0.9, "max_transits": 5, "max_memory_mib": 1024,
                       "smoothing_wavelengths": 0, "convergence_db": 0.1}
        })"));

        EXPECT_FLOAT_EQ(config.cellsPerWavelength, 20.0F);
        EXPECT_FLOAT_EQ(config.courantFactor, 0.9F);
        EXPECT_FLOAT_EQ(config.maxTransits, 5.0F);
        EXPECT_EQ(config.maxMemoryMiB, 1024U);
        EXPECT_FLOAT_EQ(config.smoothingWavelengths, 0.0F);
        EXPECT_FLOAT_EQ(config.convergenceDb, 0.1F);
    }

    TEST_F(LoadFdtdParamsTest, MissingParamsKeepDefaults) {
        const auto config = loadFdtdConfig(writeSolver(R"({"type": "fdtd_cpu"})"));
        const RfSim::Solver::FdtdConfig defaults;

        EXPECT_FLOAT_EQ(config.cellsPerWavelength, defaults.cellsPerWavelength);
        EXPECT_FLOAT_EQ(config.courantFactor, defaults.courantFactor);
        EXPECT_FLOAT_EQ(config.maxTransits, defaults.maxTransits);
        EXPECT_EQ(config.maxMemoryMiB, defaults.maxMemoryMiB);
        EXPECT_FLOAT_EQ(config.smoothingWavelengths, defaults.smoothingWavelengths);
        EXPECT_FLOAT_EQ(config.convergenceDb, defaults.convergenceDb);
    }

    TEST_F(LoadFdtdParamsTest, RejectsCourantFactorAboveOne) {
        const auto path = writeSolver(R"({"type": "fdtd_cpu", "params": {"courant_factor": 1.5}})");
        EXPECT_THROW((void)loadFdtdConfig(path), std::runtime_error);
    }

    TEST_F(LoadFdtdParamsTest, RejectsNegativeSmoothing) {
        const auto path = writeSolver(R"({"type": "fdtd_cpu", "params": {"smoothing_wavelengths": -1}})");
        EXPECT_THROW((void)loadFdtdConfig(path), std::runtime_error);
    }

    TEST_F(LoadFdtdParamsTest, RejectsNegativeConvergence) {
        const auto path = writeSolver(R"({"type": "fdtd_cpu", "params": {"convergence_db": -0.1}})");
        EXPECT_THROW((void)loadFdtdConfig(path), std::runtime_error);
    }

    TEST_F(LoadFdtdParamsTest, MtSimdLoadsThreadsAndSharedKeys) {
        const auto config = loadFdtdMtSimdConfig(writeSolver(R"({
            "type": "fdtd_cpu_mt_simd",
            "params": {"threads": 3, "tile_size": 64, "cells_per_wavelength": 12}
        })"));

        EXPECT_EQ(config.threads, 3U);
        EXPECT_EQ(config.tileSize, 64U);
        EXPECT_FLOAT_EQ(config.cellsPerWavelength, 12.0F);
    }

    TEST_F(LoadFdtdParamsTest, MtSimdRejectsZeroTileSize) {
        const auto path = writeSolver(R"({"type": "fdtd_cpu_mt_simd", "params": {"tile_size": 0}})");
        EXPECT_THROW((void)loadFdtdMtSimdConfig(path), std::runtime_error);
    }

    TEST_F(LoadFdtdParamsTest, MtSimdRejectsZeroThreads) {
        const auto path = writeSolver(R"({"type": "fdtd_cpu_mt_simd", "params": {"threads": 0}})");
        EXPECT_THROW((void)loadFdtdMtSimdConfig(path), std::runtime_error);
    }

    TEST_F(LoadFdtdParamsTest, SingleThreadedRejectsThreadsKey) {
        const auto path = writeSolver(R"({"type": "fdtd_cpu", "params": {"threads": 4}})");
        EXPECT_THROW((void)loadFdtdConfig(path), std::runtime_error);
    }

    TEST_F(LoadFdtdParamsTest, RejectsRaytracingKeys) {
        const auto path = writeSolver(R"({"type": "fdtd_cpu", "params": {"max_bounces": 3}})");
        EXPECT_THROW((void)loadFdtdConfig(path), std::runtime_error);
    }

    class LoadColorRangeTest : public ::testing::Test {
    protected:
        /// Minimal valid simulation file with the given extra top-level entries.
        [[nodiscard]] std::filesystem::path writeSimulation(const std::string &extra) const {
            return m_dir.writeFile("simulation.json",
                                   R"({"input": "plan.png", "output": "out", "pixels_per_meter": 100, )" + extra +
                                   R"("solver": {"type": "raytracing_cpu"}})");
        }

        TempDir m_dir;
    };

    TEST_F(LoadColorRangeTest, IsEmptyWhenAbsent) {
        EXPECT_FALSE(loadSimulationFile(writeSimulation("")).colorRange.has_value());
    }

    TEST_F(LoadColorRangeTest, LoadsMinAndMax) {
        const auto file = loadSimulationFile(writeSimulation(R"("color_range_dbm": {"min": -90, "max": -20}, )"));

        ASSERT_TRUE(file.colorRange.has_value());
        EXPECT_FLOAT_EQ(file.colorRange->minDbm, -90.0F);
        EXPECT_FLOAT_EQ(file.colorRange->maxDbm, -20.0F);
    }

    TEST_F(LoadColorRangeTest, RejectsMinNotBelowMax) {
        const auto path = writeSimulation(R"("color_range_dbm": {"min": -20, "max": -20}, )");
        EXPECT_THROW((void)loadSimulationFile(path), std::runtime_error);
    }

    TEST_F(LoadColorRangeTest, RejectsMissingAndUnknownKeys) {
        EXPECT_THROW((void)loadSimulationFile(writeSimulation(R"("color_range_dbm": {"min": -90}, )")),
                     std::runtime_error);
        EXPECT_THROW((void)loadSimulationFile(writeSimulation(R"("color_range_dbm": {"min": -90, "max": 0, "mid": -40}, )")),
                     std::runtime_error);
    }
}
