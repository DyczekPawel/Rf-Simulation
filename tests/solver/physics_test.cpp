#include "physics.hpp"

#include <cmath>
#include <complex>
#include <numbers>

#include <gtest/gtest.h>

namespace {
    using RfSim::Solver::dbmToMw;
    using RfSim::Solver::k_speedOfLight;
    using RfSim::Solver::MaterialPhysics;
    using RfSim::Solver::Polarization;
    using RfSim::Solver::reflectance;

    constexpr float k_frequency = 2.4e9F;

    MaterialPhysics lossless(const float epsilonR) {
        return MaterialPhysics{epsilonR, 0.0F, k_frequency};
    }

    // ---- MaterialPhysics ----

    TEST(MaterialPhysicsTest, LosslessMaterialHasNoAttenuation) {
        const auto m = lossless(4.0F);
        EXPECT_FLOAT_EQ(m.eta.real(), 4.0F);
        EXPECT_FLOAT_EQ(m.eta.imag(), 0.0F);
        EXPECT_FLOAT_EQ(m.n.real(), 2.0F);
        EXPECT_FLOAT_EQ(m.attenuationPerM, 0.0F);
    }

    TEST(MaterialPhysicsTest, LossyMaterialFollowsItuPermittivityAndPowerAttenuation) {
        constexpr float epsilonR = 5.24F;
        constexpr float sigma = 0.1F;
        const MaterialPhysics m{epsilonR, sigma, k_frequency};

        // ITU-R P.2040: eta = epsilonR - j * 17.98 * sigma / f[GHz]
        EXPECT_FLOAT_EQ(m.eta.real(), epsilonR);
        EXPECT_FLOAT_EQ(m.eta.imag(), -17.98F * sigma / 2.4F);

        // Power decays as exp(-2 * k0 * |Im(n)| * L)
        const double k0 = 2.0 * std::numbers::pi * static_cast<double>(k_frequency) / static_cast<double>(
                              k_speedOfLight);
        const auto n = std::sqrt(std::complex<double>{m.eta.real(), m.eta.imag()});
        EXPECT_NEAR(m.attenuationPerM, 2.0 * k0 * std::abs(n.imag()), 1e-3);
        EXPECT_GT(m.attenuationPerM, 0.0F);
    }

    TEST(PhysicsTest, DbmToMw) {
        EXPECT_FLOAT_EQ(dbmToMw(0.0F), 1.0F);
        EXPECT_FLOAT_EQ(dbmToMw(30.0F), 1000.0F);
        EXPECT_FLOAT_EQ(dbmToMw(-30.0F), 0.001F);
    }

    // ---- reflectance ----

    class ReflectancePolarizationTest : public ::testing::TestWithParam<Polarization> {
    };

    TEST_P(ReflectancePolarizationTest, SameMaterialDoesNotReflect) {
        const auto m = lossless(4.0F);
        EXPECT_FLOAT_EQ(reflectance(m, m, 0.7F, GetParam()), 0.0F);
    }

    TEST_P(ReflectancePolarizationTest, NormalIncidenceMatchesFresnel) {
        // ((n1 - n2) / (n1 + n2))^2 = ((1 - 2) / (1 + 2))^2 = 1/9, independent of polarization
        EXPECT_NEAR(reflectance(lossless(1.0F), lossless(4.0F), 1.0F, GetParam()), 1.0F / 9.0F, 1e-6F);
        EXPECT_NEAR(reflectance(lossless(4.0F), lossless(1.0F), 1.0F, GetParam()), 1.0F / 9.0F, 1e-6F);
    }

    TEST_P(ReflectancePolarizationTest, TotalInternalReflectionBeyondCriticalAngle) {
        // n1 = 2 -> n2 = 1: critical angle 30 deg; at 60 deg everything is reflected.
        const float cos60 = 0.5F;
        EXPECT_NEAR(reflectance(lossless(4.0F), lossless(1.0F), cos60, GetParam()), 1.0F, 1e-5F);
    }

    TEST_P(ReflectancePolarizationTest, GrazingIncidenceReflectsEverything) {
        EXPECT_NEAR(reflectance(lossless(1.0F), lossless(4.0F), 0.0F, GetParam()), 1.0F, 1e-5F);
    }

    TEST_P(ReflectancePolarizationTest, LossyMaterialStaysWithinUnitRange) {
        const MaterialPhysics concrete{5.24F, 0.0462F, k_frequency};
        for (int i = 0; i <= 100; ++i) {
            const float cosTheta = static_cast<float>(i) / 100.0F;
            const float r = reflectance(lossless(1.0F), concrete, cosTheta, GetParam());
            EXPECT_GE(r, 0.0F) << "cosTheta = " << cosTheta;
            EXPECT_LE(r, 1.0F) << "cosTheta = " << cosTheta;
        }
    }

    INSTANTIATE_TEST_SUITE_P(Polarizations,
                             ReflectancePolarizationTest,
                             ::testing::Values(Polarization::TE, Polarization::TM),
                             [](const auto &paramInfo) {
                                 return paramInfo.param == Polarization::TE ? std::string{"TE"} : std::string{"TM"};
                             });

    TEST(ReflectanceTest, TmVanishesAtBrewsterAngleButTeDoesNot) {
        // tan(theta_B) = n2 / n1 = 2  ->  cos(theta_B) = 1 / sqrt(5)
        const float cosBrewster = 1.0F / std::sqrt(5.0F);
        const auto air = lossless(1.0F);
        const auto glass = lossless(4.0F);

        EXPECT_NEAR(reflectance(air, glass, cosBrewster, Polarization::TM), 0.0F, 1e-6F);
        EXPECT_GT(reflectance(air, glass, cosBrewster, Polarization::TE), 0.1F);
    }

    TEST(ReflectanceTest, TeMatchesClosedFormAtObliqueIncidence) {
        // 45 deg, n1 = 1, n2 = 2: cos2 = sqrt(1 - sin^2/4)
        const double cos1 = std::sqrt(0.5);
        const double cos2 = std::sqrt(1.0 - (0.5 / 4.0));
        const double gammaTe = (cos1 - (2.0 * cos2)) / (cos1 + (2.0 * cos2));
        const double gammaTm = ((2.0 * cos1) - cos2) / ((2.0 * cos1) + cos2);

        const auto air = lossless(1.0F);
        const auto glass = lossless(4.0F);
        EXPECT_NEAR(reflectance(air, glass, static_cast<float>(cos1), Polarization::TE), gammaTe * gammaTe, 1e-5);
        EXPECT_NEAR(reflectance(air, glass, static_cast<float>(cos1), Polarization::TM), gammaTm * gammaTm, 1e-5);
    }
}
