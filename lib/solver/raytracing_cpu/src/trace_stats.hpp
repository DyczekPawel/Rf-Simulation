#pragma once
#include <rf_sim/solver/api/solver.hpp>

#include <inplace_vector>

namespace RfSim::Solver::Detail {
    inline constexpr size_t k_maxTraceMetrics = 16;
    using TraceMetrics = std::inplace_vector<Metric, k_maxTraceMetrics>;

    struct TraceStats {
        size_t raysTraced = 0;
        size_t raysSpawned = 0;
        size_t cellsVisited = 0;

        size_t endedOutOfGrid = 0;
        size_t endedByPower = 0;
        size_t endedByTotalReflection = 0;
        size_t endedByIterLimit = 0; // Should be always 0

        size_t reflectionsSkippedByBounces = 0;
        size_t reflectionsSkippedByPower = 0;

        size_t maxPendingSize = 0;

        TraceStats &operator+=(const TraceStats &other) noexcept {
            raysTraced += other.raysTraced;
            raysSpawned += other.raysSpawned;
            cellsVisited += other.cellsVisited;
            endedOutOfGrid += other.endedOutOfGrid;
            endedByPower += other.endedByPower;
            endedByTotalReflection += other.endedByTotalReflection;
            endedByIterLimit += other.endedByIterLimit;
            reflectionsSkippedByBounces += other.reflectionsSkippedByBounces;
            reflectionsSkippedByPower += other.reflectionsSkippedByPower;
            maxPendingSize = std::max(maxPendingSize, other.maxPendingSize);
            return *this;
        }

        [[nodiscard]] TraceMetrics metrics() const noexcept {
            return {{
                {.name = "rays traced", .value = static_cast<double>(raysTraced)},
                {.name = "rays spawned", .value = static_cast<double>(raysSpawned)},
                {.name = "cells visited", .value = static_cast<double>(cellsVisited)},
                {.name = "ended: out of grid", .value = static_cast<double>(endedOutOfGrid)},
                {.name = "ended: below power", .value = static_cast<double>(endedByPower)},
                {.name = "ended: total reflection", .value = static_cast<double>(endedByTotalReflection)},
                {.name = "ended: iteration limit", .value = static_cast<double>(endedByIterLimit)},
                {.name = "reflections skipped: bounces", .value = static_cast<double>(reflectionsSkippedByBounces)},
                {.name = "reflections skipped: power", .value = static_cast<double>(reflectionsSkippedByPower)},
                {.name = "max pending", .value = static_cast<double>(maxPendingSize)},
            }};
        }
    };

    struct TraceMtStats : TraceStats {
        size_t casRetries = 0;

        TraceMtStats &operator+=(const TraceMtStats &other) noexcept {
            TraceStats::operator+=(other);
            casRetries += other.casRetries;
            return *this;
        }

        [[nodiscard]] TraceMetrics metrics() const noexcept {
            auto m = TraceStats::metrics();
            m.push_back({.name = "cas retries", .value = static_cast<double>(casRetries)});
            return m;
        }
    };
}
