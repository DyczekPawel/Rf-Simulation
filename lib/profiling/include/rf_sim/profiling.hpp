#pragma once

#ifdef RF_SIM_PROFILING

#include <cstdint>
#include <string_view>
#include <type_traits>

#include <tracy/Tracy.hpp>

namespace RfSim::Profiling::detail {
/// TracyPlot only accepts int64_t / float / double; size_t etc. would be ambiguous.
    template <typename T>
    inline void plot(const char *name, T value) {
        static_assert(std::is_arithmetic_v<T>, "RF_SIM_PROFILE_PLOT expects a number");
        if constexpr (std::is_integral_v<T>) {
            TracyPlot(name, static_cast<std::int64_t>(value));
        } else {
            TracyPlot(name, static_cast<double>(value));
        }
    }
} // namespace RfSim::Profiling::detail

/// Zone covering the enclosing scope, named after the enclosing function.
#define RF_SIM_PROFILE_FUNCTION() ZoneScoped
/// Zone covering the enclosing scope with an explicit name (string literal).
#define RF_SIM_PROFILE_SCOPE(name) ZoneScopedN(name)
/// Runtime name of the zone opened in the same scope (FUNCTION/SCOPE).
#define RF_SIM_PROFILE_ZONE_NAME(str)                                           \
    do {                                                                        \
        const auto &rfSimZoneNameSrc_ = (str);                                  \
        const std::string_view rfSimZoneName_{rfSimZoneNameSrc_};               \
        ZoneName(rfSimZoneName_.data(), rfSimZoneName_.size());                 \
    } while (0)
/// Zone with a static name for grouping and a runtime name for display.
#define RF_SIM_PROFILE_SCOPE_DYN(staticName, dynamicName) \
    RF_SIM_PROFILE_SCOPE(staticName);                     \
    RF_SIM_PROFILE_ZONE_NAME(dynamicName)
/// Number attached to the zone opened in the same scope (FUNCTION/SCOPE), shown in zone details.
#define RF_SIM_PROFILE_ZONE_VALUE(value) ZoneValue(static_cast<std::uint64_t>(value))
/// Numeric value sampled over time, drawn as a plot under the timeline.
#define RF_SIM_PROFILE_PLOT(name, value) ::RfSim::Profiling::detail::plot(name, value)
/// Point-in-time marker on the timeline (string literal).
#define RF_SIM_PROFILE_MESSAGE(text) TracyMessageL(text)
/// Name of the calling thread as shown in the profiler (copied by Tracy, need not outlive the call).
#define RF_SIM_PROFILE_THREAD_NAME(name) ::tracy::SetThreadName(name)
/// Declares a mutex whose lock/wait times are shown on the timeline.
#define RF_SIM_PROFILE_LOCKABLE(type, var) TracyLockable(type, var)
/// Type of a variable declared with RF_SIM_PROFILE_LOCKABLE (for references/parameters).
#define RF_SIM_PROFILE_LOCKABLE_TYPE(type) LockableBase(type)

#else

#define RF_SIM_PROFILE_FUNCTION() static_cast<void>(0)
#define RF_SIM_PROFILE_SCOPE(name) static_cast<void>(0)
#define RF_SIM_PROFILE_ZONE_NAME(str) static_cast<void>(sizeof(str))
#define RF_SIM_PROFILE_SCOPE_DYN(staticName, dynamicName) static_cast<void>(sizeof(dynamicName))
#define RF_SIM_PROFILE_ZONE_VALUE(value) static_cast<void>(sizeof(value))
// sizeof keeps the operand unevaluated but still "used" - no -Wunused warnings
// for variables that exist only to be plotted.
#define RF_SIM_PROFILE_PLOT(name, value) static_cast<void>(sizeof(value))
#define RF_SIM_PROFILE_MESSAGE(text) static_cast<void>(0)
#define RF_SIM_PROFILE_THREAD_NAME(name) static_cast<void>(0)
#define RF_SIM_PROFILE_LOCKABLE(type, var) type var
#define RF_SIM_PROFILE_LOCKABLE_TYPE(type) type

#endif
