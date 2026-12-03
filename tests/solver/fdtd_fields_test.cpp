#include "fdtd_fields.hpp"
#include "fdtd_kernels.hpp"

#include <bit>
#include <cstdint>
#include <random>
#include <stdexcept>

#include <gtest/gtest.h>

namespace {
    using namespace RfSim::Solver::Detail;

    constexpr float k_courant = 0.6F;

    // ---- AlignedField2D ----

    TEST(FdtdAlignedFieldTest, FillsInteriorAndKeepsHaloZero) {
        const AlignedField2D field{5, 3, 7.0F};

        for (std::size_t y = 0; y < 3; ++y) {
            for (std::size_t x = 0; x < 5; ++x) EXPECT_EQ((field[x, y]), 7.0F);
            EXPECT_EQ(field.row(static_cast<std::ptrdiff_t>(y))[-1], 0.0F);
            EXPECT_EQ(field.row(static_cast<std::ptrdiff_t>(y))[5], 0.0F);
        }
        for (std::ptrdiff_t x = -1; x <= 5; ++x) {
            EXPECT_EQ(field.row(-1)[x], 0.0F);
            EXPECT_EQ(field.row(3)[x], 0.0F);
        }
    }

    TEST(FdtdAlignedFieldTest, RowsAreAlignedAndPadded) {
        const AlignedField2D field{37, 4};

        EXPECT_GE(field.stride(), field.width() + (2 * k_lineFloats));
        EXPECT_EQ(field.stride() % k_lineFloats, 0U);
        for (std::ptrdiff_t y = -1; y <= 4; ++y) {
            EXPECT_EQ(reinterpret_cast<std::uintptr_t>(field.row(y)) % k_alignment, 0U) << "row " << y;
        }
        EXPECT_EQ(AlignedField2D::bytesFor(37, 4), (4 + 2) * field.stride() * sizeof(float));
    }

    TEST(FdtdAlignedFieldTest, CopyKeepsValues) {
        AlignedField2D field{4, 4};
        field[2, 3] = 5.0F;

        const AlignedField2D copy = field; // the origin is an index, so the copy points at its own data
        field[2, 3] = 0.0F;
        EXPECT_EQ((copy[2, 3]), 5.0F);
    }

    TEST(FdtdAlignedFieldTest, RejectsEmptySize) {
        EXPECT_THROW((AlignedField2D{0, 3}), std::invalid_argument);
        EXPECT_THROW((AlignedField2D{3, 0}), std::invalid_argument);
    }

    TEST(FdtdFieldsTest, CellsStartInert) {
        const Fields f{3, 3};
        EXPECT_EQ((f.ca[1, 1]), 0.0F);
        EXPECT_EQ((f.cb[1, 1]), 0.0F);
    }


    // ---- Scalar kernels ----

    /// 9 x 9 cells of air with a unit Ez impulse in the centre.
    Fields airWithImpulse() {
        Fields f{9, 9};
        for (std::size_t y = 0; y < 9; ++y) {
            for (std::size_t x = 0; x < 9; ++x) {
                f.ca[x, y] = 1.0F;
                f.cb[x, y] = k_courant;
            }
        }
        f.ez[4, 4] = 1.0F;
        return f;
    }

    void step(Fields &f, const Rect &r) {
        const FieldView v = view(f);
        Scalar::updateH(v, k_courant, r);
        Scalar::updateE(v, r);
    }

    TEST(FdtdKernelsTest, ZeroFieldStaysZero) {
        Fields f = airWithImpulse();
        f.ez[4, 4] = 0.0F;
        step(f, wholeGrid(f));

        for (std::size_t y = 0; y < 9; ++y) {
            for (std::size_t x = 0; x < 9; ++x) EXPECT_EQ((f.ez[x, y]), 0.0F);
        }
    }

    TEST(FdtdKernelsTest, ImpulseSpreadsEquallyToFourNeighbours) {
        Fields f = airWithImpulse();
        step(f, wholeGrid(f));

        const float right = f.ez[5, 4];
        EXPECT_GT(right, 0.0F);
        EXPECT_FLOAT_EQ((f.ez[3, 4]), right);
        EXPECT_FLOAT_EQ((f.ez[4, 5]), right);
        EXPECT_FLOAT_EQ((f.ez[4, 3]), right);
        EXPECT_FLOAT_EQ(right, k_courant * k_courant); // one step of the discrete wave equation
    }

    TEST(FdtdKernelsTest, PerfectConductorCellStaysZero) {
        Fields f = airWithImpulse();
        f.ca[5, 4] = 0.0F;
        f.cb[5, 4] = 0.0F;
        step(f, wholeGrid(f));

        EXPECT_EQ((f.ez[5, 4]), 0.0F);
        EXPECT_GT((f.ez[3, 4]), 0.0F);
    }

    TEST(FdtdKernelsTest, UpdatesOnlyCellsInsideRect) {
        Fields f = airWithImpulse();
        step(f, Rect{.x0 = 0, .x1 = 5, .y0 = 0, .y1 = 9}); // left part, up to and including the centre column

        EXPECT_GT((f.ez[3, 4]), 0.0F);
        EXPECT_EQ((f.ez[5, 4]), 0.0F);
        EXPECT_EQ((f.hy[5, 4]), 0.0F);
    }

    /// Random fields and coefficients; width 37 is not a multiple of any SIMD width, so the scalar tail runs too.
    Fields randomFields() {
        Fields f{37, 6};
        std::mt19937 rng{42};
        std::uniform_real_distribution<float> field{-1.0F, 1.0F};
        std::uniform_real_distribution<float> coeff{0.0F, 1.0F};
        for (std::size_t y = 0; y < 6; ++y) {
            for (std::size_t x = 0; x < 37; ++x) {
                f.ez[x, y] = field(rng);
                f.hx[x, y] = field(rng);
                f.hy[x, y] = field(rng);
                f.ca[x, y] = coeff(rng);
                f.cb[x, y] = coeff(rng);
            }
        }
        return f;
    }

    void expectBitwiseEqual(const AlignedField2D &expected, const AlignedField2D &actual, const char *name) {
        for (std::ptrdiff_t y = -1; y <= static_cast<std::ptrdiff_t>(expected.height()); ++y) { // halo rows too
            for (std::size_t x = 0; x < expected.stride() - k_lineFloats; ++x) {
                EXPECT_EQ(std::bit_cast<std::uint32_t>(expected.row(y)[x]), std::bit_cast<std::uint32_t>(actual.row(y)[x]))
                    << name << " (" << x << ", " << y << ")";
            }
        }
    }

    TEST(FdtdKernelsTest, SimdMatchesScalarBitForBit) {
        Fields scalar = randomFields();
        Fields simd = randomFields();
        const Rect inner{.x0 = 3, .x1 = 30, .y0 = 1, .y1 = 5}; // unaligned start and end

        for (const Rect &r: {wholeGrid(scalar), inner}) {
            for (int step = 0; step < 3; ++step) {
                Scalar::updateH(view(scalar), k_courant, r);
                Scalar::updateE(view(scalar), r);
                Simd::updateH(view(simd), k_courant, r);
                Simd::updateE(view(simd), r);
            }
        }

        expectBitwiseEqual(scalar.ez, simd.ez, "ez");
        expectBitwiseEqual(scalar.hx, simd.hx, "hx");
        expectBitwiseEqual(scalar.hy, simd.hy, "hy");
    }
}
