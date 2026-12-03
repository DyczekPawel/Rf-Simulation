#pragma once
#include <rf_sim/utils/aligned_allocator.hpp>

#include <cstddef>
#include <vector>

namespace RfSim::Solver::Detail {
    /// Row alignment and padding unit: one cache line, enough for any SIMD width up to AVX-512.
    inline constexpr std::size_t k_alignment = 64;
    inline constexpr std::size_t k_lineFloats = k_alignment / sizeof(float);

    /**
     * @brief Dense 2D float array with aligned, padded rows and a zero halo around it.
     *
     * @details Element (x, y) exists for x in [0, width), y in [0, height). Around it there is a halo:
     *          k_lineFloats columns on the left, at least as many on the right (row padding), and one
     *          row above and below. The halo is zero and the kernels never write it, so stencils at
     *          the edges read 0 instead of going out of bounds. Every row starts on a k_alignment boundary.
     */
    class AlignedField2D {
    public:
        /**
         * @param fill value of every element; the halo is always 0.
         *
         * @throws std::invalid_argument if width or height is 0.
         */
        AlignedField2D(std::size_t width, std::size_t height, float fill = 0.0F) : m_width(width),
            m_height(height),
            m_stride(roundUp(width + (2 * k_lineFloats), k_lineFloats)),
            m_origin(m_stride + k_lineFloats) {

            // skip the halo row above and the left halo
            if (width == 0 || height == 0) {
                throw std::invalid_argument("AlignedField2D: width and height must be positive");
            }

            m_data.resize((height + 2) * m_stride); // value-initialized: the whole halo is 0
            for (std::size_t y = 0; y < height; ++y) {
                std::fill_n(row(static_cast<std::ptrdiff_t>(y)), width, fill);
            }
        }

        [[nodiscard]] std::size_t width() const noexcept {
            return m_width;
        }

        [[nodiscard]] std::size_t height() const noexcept {
            return m_height;
        }

        /// Bytes taken by a field of this size, including the halo and row padding.
        [[nodiscard]] static std::size_t bytesFor(std::size_t width, std::size_t height) noexcept {
            return (height + 2) * strideFor(width) * sizeof(float);
        }

        /// Distance between consecutive rows, in elements.
        [[nodiscard]] std::size_t stride() const noexcept {
            return m_stride;
        }

        /// Pointer to element (0, y); y = -1 and y = height are the halo rows.
        [[nodiscard]] float *row(const std::ptrdiff_t y) noexcept {
            return m_data.data() + rowOffset(y);
        }

        [[nodiscard]] const float *row(const std::ptrdiff_t y) const noexcept {
            return m_data.data() + rowOffset(y);
        }

        float &operator[](const std::size_t x, const std::size_t y) noexcept {
            return row(static_cast<std::ptrdiff_t>(y))[x];
        }

        const float &operator[](const std::size_t x, const std::size_t y) const noexcept {
            return row(static_cast<std::ptrdiff_t>(y))[x];
        }

    private:
        using Storage = std::vector<float, Utils::AlignedAllocator<float, k_alignment>>;

        static constexpr size_t roundUp(const std::size_t value, const std::size_t multiple) noexcept {
            return (value + multiple - 1) / multiple * multiple;
        }

        [[nodiscard]] std::ptrdiff_t rowOffset(const std::ptrdiff_t y) const noexcept {
            return static_cast<std::ptrdiff_t>(m_origin) + (y * static_cast<std::ptrdiff_t>(m_stride));
        }

        [[nodiscard]] static std::size_t strideFor(std::size_t width) noexcept {
            return roundUp(width + (2 * k_lineFloats), k_lineFloats);
        }

        std::size_t m_width;
        std::size_t m_height;
        std::size_t m_stride;
        std::size_t m_origin; ///< index of element (0, 0) in m_data; an index, so copies stay correct
        Storage m_data;
    };

    /**
     * @brief State of one simulation: fields and per-cell Ez update coefficients, all the same size.
     *
     * @details ca and cb start at 0, which makes a cell inert (Ez stays 0) until coefficients are set,
     *          so a forgotten material gives a dead cell rather than an unstable one.
     */
    struct Fields {
        Fields(const std::size_t width, const std::size_t height)
            : ez(width, height),
              hx(width, height),
              hy(width, height),
              ca(width, height),
              cb(width, height) {
        }

        AlignedField2D ez; ///< Ez at cell centres
        AlignedField2D hx; ///< Hx between Ez(x, y) and Ez(x, y + 1)
        AlignedField2D hy; ///< Hy between Ez(x, y) and Ez(x + 1, y)
        AlignedField2D ca; ///< Ez "keep" factor (losses)
        AlignedField2D cb; ///< Ez "curl" factor (material)
    };

    /**
     * @brief Non-owning view the kernels work on: pointers to element (0, 0) and a shared stride.
     *
     * @details The same view type will later describe a tile's private buffer, so kernels do not
     *          care whether they run on the whole grid or on a copy of a fragment.
     */
    struct FieldView {
        float *ez;
        float *hx;
        float *hy;
        const float *ca;
        const float *cb;
        std::ptrdiff_t stride;
    };

    [[nodiscard]] inline FieldView view(Fields &f) noexcept {
        return {
            .ez = f.ez.row(0),
            .hx = f.hx.row(0),
            .hy = f.hy.row(0),
            .ca = f.ca.row(0),
            .cb = f.cb.row(0),
            .stride = static_cast<std::ptrdiff_t>(f.ez.stride()),
        };
    }

    /// Cells [x0, x1) x [y0, y1) to update.
    struct Rect {
        std::size_t x0;
        std::size_t x1;
        std::size_t y0;
        std::size_t y1;
    };

    [[nodiscard]] inline Rect wholeGrid(const Fields &f) noexcept {
        return {.x0 = 0, .x1 = f.ez.width(), .y0 = 0, .y1 = f.ez.height()};
    }
}
