#pragma once
#include <bit>
#include <cstddef>
#include <limits>
#include <new>

namespace RfSim::Utils {
    /**
     * @brief Stateless allocator returning memory aligned to Alignment bytes (e.g. a cache line for SIMD).
     *
     * @details Uses the aligned forms of operator new/delete (C++17), which also work on MinGW/UCRT,
     *          unlike std::aligned_alloc.
     */
    template <typename T, std::size_t Alignment>
    class AlignedAllocator {
        static_assert(std::has_single_bit(Alignment), "Alignment must be a power of two");
        static_assert(Alignment >= alignof(T), "Alignment must not be weaker than the type's own");

    public:
        using value_type = T;

        template <typename U>
        struct rebind {
            using other = AlignedAllocator<U, Alignment>;
        };

        AlignedAllocator() noexcept = default;

        template <typename U>
        AlignedAllocator(const AlignedAllocator<U, Alignment> & /*other*/) noexcept { // NOLINT(*-explicit-constructor)
        }

        [[nodiscard]] T *allocate(const std::size_t n) {
            if (n > std::numeric_limits<std::size_t>::max() / sizeof(T)) {
                throw std::bad_array_new_length{};
            }
            return static_cast<T *>(::operator new(n * sizeof(T), std::align_val_t{Alignment}));
        }

        void deallocate(T *p, const std::size_t n) noexcept {
            ::operator delete(p, n * sizeof(T), std::align_val_t{Alignment});
        }

        template <typename U>
        [[nodiscard]] bool operator==(const AlignedAllocator<U, Alignment> & /*other*/) const noexcept {
            return true;
        }
    };
}
