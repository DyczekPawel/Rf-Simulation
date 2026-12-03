#pragma once
#include <rf_sim/solver/api/raytracing_config.hpp>
#include <rf_sim/solver/api/fdtd_config.hpp>

#include <filesystem>
#include <optional>
#include <string>

namespace RfSim::Io {
    /**
     * @brief Floor plan input description.
     */
    struct InputConfig {
        std::filesystem::path floorPlan;
        float pixelsPerMeter{0};
    };

    /**
     * @brief Where simulation results are written.
     */
    struct OutputConfig {
        std::filesystem::path directory;
    };

    /**
     * @brief Fixed ends of the result color scale [dBm].
     */
    struct ColorRangeConfig {
        float minDbm;
        float maxDbm;
    };

    /**
     * @brief Solver-independent part of the simulation config file.
     *
     * @details Paths are returned exactly as written in the file (possibly relative);
     *          resolving them against the config file location is the caller's job.
     *          Solver parameters are loaded separately, by the loader matching solverType.
     */
    struct SimulationFile {
        InputConfig input;
        OutputConfig output;
        std::string solverType;

        // Optional overrides of the scenario directory convention (e.g. a shared materials library)
        std::optional<std::filesystem::path> materials;
        std::optional<std::filesystem::path> transmitters;

        // Fixed color scale of the rendered maps; without it each map spans its own weakest to strongest value
        std::optional<ColorRangeConfig> colorRange;
    };

    /**
     * @brief Loads the simulation config file.
     *
     * @details Expected format:
     *          @code{.json}
     *              {
     *                "input": "floor_plan.png",
     *                "output": "./out/",
     *                "pixels_per_meter": 100,
     *                "materials": "../common/materials.json",   // optional
     *                "transmitters": "transmitters.json",       // optional
     *                "color_range_dbm": {"min": -90, "max": -20}, // optional
     *                "solver": { "type": "raytracing_cpu", "params": { ... } }
     *              }
     *          @endcode
     *          Unknown keys are rejected, so typos do not pass silently.
     *
     * @throws std::runtime_error if the file cannot be read or any field is missing or invalid.
     */
    [[nodiscard]] SimulationFile loadSimulationFile(const std::filesystem::path &path);

    /**
     * @brief Loads "solver.params" of the simulation config file as raytracing parameters.
     *
     * @details Every parameter is optional; a missing one (or the whole "params" object)
     *          keeps the RaytracingConfig default. Does not check "solver.type".
     *          Supported keys: "max_bounces", "min_power_dbm", "polarization" ("TE" | "TM").
     *
     * @throws std::runtime_error if the file cannot be read or a present parameter is invalid.
     */
    [[nodiscard]] Solver::RaytracingConfig loadRaytracingConfig(const std::filesystem::path &path);

    /**
     * @brief Loads "solver.params" of the simulation config file as multithreaded raytracing parameters.
     *
     * @details Every parameter is optional; a missing one (or the whole "params" object)
     *          keeps the RaytracingMtConfig default. Does not check "solver.type".
     *          Supported keys: all keys of loadRaytracingConfig() plus "threads" (unsigned, at least 1).
     *
     * @throws std::runtime_error if the file cannot be read or a present parameter is invalid
     *         (including "threads": 0).
     */
    [[nodiscard]] Solver::RaytracingMtConfig loadRaytracingMtConfig(const std::filesystem::path &path);

    /**
     * @brief Loads "solver.params" of the simulation config file as FDTD parameters.
     *
     * @details Every parameter is optional; a missing one (or the whole "params" object)
     *          keeps the FdtdConfig default. Does not check "solver.type".
     *          Supported keys: "cells_per_wavelength" (positive), "courant_factor" (0, 1],
     *          "max_transits" (positive), "max_memory_mib" (unsigned),
     *          "smoothing_wavelengths" (0 or more), "convergence_db" (0 or more).
     *
     * @throws std::runtime_error if the file cannot be read or a present parameter is invalid.
     */
    [[nodiscard]] Solver::FdtdConfig loadFdtdConfig(const std::filesystem::path &path);

    /**
     * @brief Loads "solver.params" of the simulation config file as multithreaded SIMD FDTD parameters.
     *
     * @details Every parameter is optional; a missing one (or the whole "params" object)
     *          keeps the FdtdMtSimdConfig default. Does not check "solver.type".
     *          Supported keys: all keys of loadFdtdConfig() plus "threads" and "tile_size"
     *          (unsigned, at least 1).
     *
     * @throws std::runtime_error if the file cannot be read or a present parameter is invalid
     *         (including "threads": 0 or "tile_size": 0).
     */
    [[nodiscard]] Solver::FdtdMtSimdConfig loadFdtdMtSimdConfig(const std::filesystem::path &path);
}
