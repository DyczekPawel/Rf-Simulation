#include "fdtd_physics.hpp"

#include <rf_sim/solver/common/fspl.hpp>
#include <rf_sim/solver/common/units.hpp>

#include <cmath>
#include <numbers>
#include <stdexcept>

#include <gtest/gtest.h>

namespace {
    using namespace RfSim;
    using namespace RfSim::Solver::Detail;

    constexpr float k_frequencyHz = 2.4e9F;
    constexpr float k_pixelsPerMeter = 100.0F;

    constexpr Model::MaterialId k_air = 0;
    constexpr Model::MaterialId k_dielectric = 1; // eps_r = 4, lossless: refractive index 2
    constexpr Model::MaterialId k_concrete = 2;
    constexpr Model::MaterialId k_metal = 3;

    Model::Materials makeMaterials() {
        return {
            {.name = "air", .rgb = {255, 255, 255}, .ituModel = {.a = 1.0F, .b = 0.0F, .c = 0.0F, .d = 0.0F}},
            {.name = "dielectric", .rgb = {0, 255, 0}, .ituModel = {.a = 4.0F, .b = 0.0F, .c = 0.0F, .d = 0.0F}},
            {.name = "concrete", .rgb = {0, 0, 0}, .ituModel = {.a = 5.24F, .b = 0.0F, .c = 0.0462F, .d = 0.7822F}},
            {.name = "metal", .rgb = {128, 128, 128}, .ituModel = {.a = 1.0F, .b = 0.0F, .c = 1e7F, .d = 0.0F}},
        };
    }

    /// 2 m x 1 m of air with a 10 cm block of the given material in the middle.
    Model::FloorPlan makePlan(const Model::MaterialId block) {
        Model::Grid2D<Model::MaterialId> grid{200, 100, k_air};
        for (size_t y = 40; y < 50; ++y) {
            for (size_t x = 100; x < 110; ++x) grid[x, y] = block;
        }
        return Model::FloorPlan{std::move(grid), makeMaterials(), k_pixelsPerMeter};
    }

    float freeSpaceWavelength() {
        return Solver::Common::wavelength(k_frequencyHz);
    }

    GridSpec airSpec() {
        return makeGridSpec(makePlan(k_air), k_frequencyHz, Solver::FdtdConfig{});
    }


    // ---- makeGridSpec ----

    TEST(FdtdGridSpecTest, AirResolvesFreeSpaceWavelength) {
        const Solver::FdtdConfig config;
        const GridSpec spec = airSpec();

        EXPECT_FLOAT_EQ(spec.dx, freeSpaceWavelength() / config.cellsPerWavelength);
        EXPECT_EQ(spec.width, static_cast<size_t>(std::ceil(2.0F / spec.dx)));
        EXPECT_EQ(spec.height, static_cast<size_t>(std::ceil(1.0F / spec.dx)));
    }

    TEST(FdtdGridSpecTest, TimeStepIsStableAndDividesPeriodIntoQuarters) {
        const Solver::FdtdConfig config;
        const GridSpec spec = airSpec();

        EXPECT_EQ(spec.stepsPerPeriod % 4, 0U);
        EXPECT_NEAR(spec.dt * static_cast<float>(spec.stepsPerPeriod), 1.0F / k_frequencyHz, 1e-15F);
        EXPECT_NEAR(spec.courant, Solver::Common::k_speedOfLight * spec.dt / spec.dx, 1e-5F);
        EXPECT_LE(spec.courant, config.courantFactor / std::numbers::sqrt2_v<float>);
    }

    TEST(FdtdGridSpecTest, DenseMaterialShrinksCells) {
        const GridSpec spec = makeGridSpec(makePlan(k_dielectric), k_frequencyHz, Solver::FdtdConfig{});
        EXPECT_NEAR(spec.dx, airSpec().dx / 2.0F, 1e-6F);
    }

    TEST(FdtdGridSpecTest, UnusedMaterialDoesNotShrinkCells) {
        // the dielectric is in the materials list, but no pixel uses it
        EXPECT_FLOAT_EQ(airSpec().dx, freeSpaceWavelength() / Solver::FdtdConfig{}.cellsPerWavelength);
    }

    TEST(FdtdGridSpecTest, PerfectConductorDoesNotShrinkCells) {
        const GridSpec spec = makeGridSpec(makePlan(k_metal), k_frequencyHz, Solver::FdtdConfig{});
        EXPECT_FLOAT_EQ(spec.dx, airSpec().dx);
    }

    TEST(FdtdGridSpecTest, CellPositionIsClampedToGrid) {
        const GridSpec spec = airSpec();

        EXPECT_EQ(spec.cellX(-1.0F), 0U);
        EXPECT_EQ(spec.cellY(100.0F), spec.height - 1);
        EXPECT_EQ(spec.cellX(0.5F), static_cast<size_t>(std::floor(0.5F / spec.dx)));
    }

    TEST(FdtdGridSpecTest, RejectsNonPositiveFrequency) {
        EXPECT_THROW((void)makeGridSpec(makePlan(k_air), 0.0F, Solver::FdtdConfig{}), std::invalid_argument);
    }


    // ---- materialCoeffs ----

    CellCoeffs coeffsOf(const Model::MaterialId id, const GridSpec &spec) {
        return materialCoeffs(Model::MaterialEM{makeMaterials()[id].ituModel, k_frequencyHz}, spec);
    }

    TEST(FdtdMaterialCoeffsTest, AirKeepsFieldAndUsesCourantNumber) {
        const GridSpec spec = airSpec();
        const CellCoeffs c = coeffsOf(k_air, spec);

        EXPECT_FLOAT_EQ(c.ca, 1.0F);
        EXPECT_FLOAT_EQ(c.cb, spec.courant);
    }

    TEST(FdtdMaterialCoeffsTest, LosslessDielectricDividesByPermittivity) {
        const GridSpec spec = airSpec();
        const CellCoeffs c = coeffsOf(k_dielectric, spec);

        EXPECT_FLOAT_EQ(c.ca, 1.0F);
        EXPECT_FLOAT_EQ(c.cb, spec.courant / 4.0F);
    }

    TEST(FdtdMaterialCoeffsTest, LossyMaterialDecaysField) {
        const GridSpec spec = airSpec();
        const Model::MaterialEM em{makeMaterials()[k_concrete].ituModel, k_frequencyHz};
        const CellCoeffs c = coeffsOf(k_concrete, spec);

        EXPECT_GT(c.ca, 0.0F);
        EXPECT_LT(c.ca, 1.0F);
        EXPECT_GT(c.cb, 0.0F);
        EXPECT_LT(c.cb, spec.courant / em.epsilonR);
    }

    TEST(FdtdMaterialCoeffsTest, PerfectConductorZeroesField) {
        const GridSpec spec = airSpec();
        const Model::MaterialEM em{makeMaterials()[k_metal].ituModel, k_frequencyHz};
        const CellCoeffs c = coeffsOf(k_metal, spec);

        EXPECT_TRUE(isPerfectConductor(em, k_frequencyHz));
        EXPECT_FLOAT_EQ(c.ca, 0.0F);
        EXPECT_FLOAT_EQ(c.cb, 0.0F);
    }
}
