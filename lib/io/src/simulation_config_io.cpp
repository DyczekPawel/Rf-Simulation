#include <rf_sim/io/simulation_config_io.hpp>
#include <rf_sim/profiling.hpp>

#include "json_utils.hpp"

namespace RfSim::Io {
    namespace {
        // Simulation config JSON key names
        constexpr std::string_view k_input = "input";
        constexpr std::string_view k_output = "output";
        constexpr std::string_view k_pixelsPerMeter = "pixels_per_meter";
        constexpr std::string_view k_materials = "materials";
        constexpr std::string_view k_transmitters = "transmitters";
        constexpr std::string_view k_solver = "solver";
        constexpr std::string_view k_type = "type";
        constexpr std::string_view k_params = "params";
        constexpr std::string_view k_colorRange = "color_range_dbm";
        constexpr std::string_view k_min = "min";
        constexpr std::string_view k_max = "max";

        // Raytracing params key names
        constexpr std::string_view k_maxBounces = "max_bounces";
        constexpr std::string_view k_minPowerDbm = "min_power_dbm";
        constexpr std::string_view k_polarization = "polarization";

        // Raytracing multithreaded key names (inherits base raytracing params)
        constexpr std::string_view k_threads = "threads";

        // FDTD params key names
        constexpr std::string_view k_cellsPerWavelength = "cells_per_wavelength";
        constexpr std::string_view k_courantFactor = "courant_factor";
        constexpr std::string_view k_maxTransits = "max_transits";
        constexpr std::string_view k_maxMemoryMib = "max_memory_mib";
        constexpr std::string_view k_smoothingWavelengths = "smoothing_wavelengths";
        constexpr std::string_view k_convergenceDb = "convergence_db";

        // FDTD multithreaded SIMD key names (also uses k_threads)
        constexpr std::string_view k_tileSize = "tile_size";

        std::filesystem::path requirePath(const nlohmann::json &json, const std::string_view key) {
            const auto value = Detail::require<std::string>(json, key);
            if (value.empty()) throw std::runtime_error("'" + std::string(key) + "' must not be empty");
            return Detail::pathFromUtf8(value);
        }

        /**
         * @brief Strict enum parsing: unknown values are an error, never a fallback.
         */
        Solver::Polarization parsePolarization(const std::string &value) {
            if (value == "TE") return Solver::Polarization::TE;
            if (value == "TM") return Solver::Polarization::TM;
            throw std::runtime_error("'" + std::string(k_polarization) + "' must be \"TE\" or \"TM\", got \"" +
                                     value + "\"");
        }

        ColorRangeConfig parseColorRange(const nlohmann::json &range) {
            Detail::rejectUnknownKeys(range, {k_min, k_max});

            const ColorRangeConfig config{
                .minDbm = Detail::require<float>(range, k_min),
                .maxDbm = Detail::require<float>(range, k_max),
            };
            if (!(config.minDbm < config.maxDbm))
                throw std::runtime_error("'" + std::string(k_min) + "' must be below '" + std::string(k_max) + "'");
            return config;
        }

        /**
         * @brief Reads the solver type name from the "solver" object.
         *
         * @details "params" is only allowed here; it is validated by the solver-specific loader.
         */
        std::string parseSolverType(const nlohmann::json &solver) {
            Detail::rejectUnknownKeys(solver, {k_type, k_params});

            auto type = Detail::require<std::string>(solver, k_type);
            if (type.empty()) throw std::runtime_error("'" + std::string(k_type) + "' must not be empty");
            return type;
        }

        /**
         * @brief Reads the base raytracing keys into config; missing keys keep the current values.
         *
         * @details Does not check for unknown keys - the caller does, with its own allowed set.
         */
        void readRaytracingFields(const nlohmann::json &params, Solver::RaytracingConfig &config) {
            // decltype keeps the parser in sync with the field types in RaytracingConfig
            config.maxBounces = Detail::getOr<decltype(config.maxBounces)>(params, k_maxBounces, config.maxBounces);
            config.minPowerDbm = Detail::getOr<decltype(config.minPowerDbm)>(params,
                                                                             k_minPowerDbm,
                                                                             config.minPowerDbm);
            if (params.contains(k_polarization))
                config.polarization = parsePolarization(Detail::require<std::string>(params, k_polarization));
        }

        /**
         * @brief Parses "solver.params" for the raytracing solver; missing keys keep the defaults.
         */
        Solver::RaytracingConfig parseRaytracingParams(const nlohmann::json &params) {
            if (!params.is_object()) throw std::runtime_error("must be an object");
            Detail::rejectUnknownKeys(params, {k_maxBounces, k_minPowerDbm, k_polarization});

            Solver::RaytracingConfig config;
            readRaytracingFields(params, config);
            return config;
        }

        /**
         * @brief Parses "solver.params" for the raytracing multithreaded solver; missing keys keep the defaults.
         */
        Solver::RaytracingMtConfig parseRaytracingMtParams(const nlohmann::json &params) {
            if (!params.is_object()) throw std::runtime_error("must be an object");
            Detail::rejectUnknownKeys(params, {k_maxBounces, k_minPowerDbm, k_polarization, k_threads});

            Solver::RaytracingMtConfig config;
            readRaytracingFields(params, config);

            config.threads = Detail::getOr<decltype(config.threads)>(params, k_threads, config.threads);
            if (config.threads == 0)
                throw std::runtime_error("'" + std::string(k_threads) + "' must be at least 1");

            return config;
        }

        /**
         * @brief Parses "solver.params" for the FDTD solver; missing keys keep the defaults.
         */
        /**
         * @brief Reads and checks the base FDTD keys into config; missing keys keep the current values.
         *
         * @details Does not check for unknown keys - the caller does, with its own allowed set.
         */
        void readFdtdFields(const nlohmann::json &params, Solver::FdtdConfig &config) {
            config.cellsPerWavelength = Detail::getOr<decltype(config.cellsPerWavelength)>(params,
                k_cellsPerWavelength,
                config.cellsPerWavelength);
            config.courantFactor = Detail::getOr<decltype(config.courantFactor)>(params,
                k_courantFactor,
                config.courantFactor);
            config.maxTransits = Detail::getOr<decltype(config.maxTransits)>(params, k_maxTransits, config.maxTransits);
            config.maxMemoryMiB = Detail::getOr<decltype(config.maxMemoryMiB)>(params,
                                                                               k_maxMemoryMib,
                                                                               config.maxMemoryMiB);
            config.smoothingWavelengths = Detail::getOr<decltype(config.smoothingWavelengths)>(
                params,
                k_smoothingWavelengths,
                config.smoothingWavelengths);
            config.convergenceDb = Detail::getOr<decltype(config.convergenceDb)>(params,
                                                                                 k_convergenceDb,
                                                                                 config.convergenceDb);

            if (!(config.cellsPerWavelength > 0.0F))
                throw std::runtime_error("'" + std::string(k_cellsPerWavelength) + "' must be positive");
            if (!(config.courantFactor > 0.0F && config.courantFactor <= 1.0F))
                throw std::runtime_error("'" + std::string(k_courantFactor) + "' must be in (0, 1]");
            if (!(config.maxTransits > 0.0F))
                throw std::runtime_error("'" + std::string(k_maxTransits) + "' must be positive");
            if (!(config.smoothingWavelengths >= 0.0F))
                throw std::runtime_error("'" + std::string(k_smoothingWavelengths) + "' must not be negative");
            if (!(config.convergenceDb >= 0.0F))
                throw std::runtime_error("'" + std::string(k_convergenceDb) + "' must not be negative");
        }

        /**
         * @brief Parses "solver.params" for the FDTD solver; missing keys keep the defaults.
         */
        Solver::FdtdConfig parseFdtdParams(const nlohmann::json &params) {
            if (!params.is_object()) throw std::runtime_error("must be an object");
            Detail::rejectUnknownKeys(params,
                                      {k_cellsPerWavelength,
                                       k_courantFactor,
                                       k_maxTransits,
                                       k_maxMemoryMib,
                                       k_smoothingWavelengths,
                                       k_convergenceDb});

            Solver::FdtdConfig config;
            readFdtdFields(params, config);
            return config;
        }

        /**
         * @brief Parses "solver.params" for the multithreaded SIMD FDTD solver; missing keys keep the defaults.
         */
        Solver::FdtdMtSimdConfig parseFdtdMtSimdParams(const nlohmann::json &params) {
            if (!params.is_object()) throw std::runtime_error("must be an object");
            Detail::rejectUnknownKeys(params,
                                      {k_cellsPerWavelength,
                                       k_courantFactor,
                                       k_maxTransits,
                                       k_maxMemoryMib,
                                       k_smoothingWavelengths,
                                       k_convergenceDb,
                                       k_threads,
                                       k_tileSize});

            Solver::FdtdMtSimdConfig config;
            readFdtdFields(params, config);

            config.threads = Detail::getOr<decltype(config.threads)>(params, k_threads, config.threads);
            if (config.threads == 0)
                throw std::runtime_error("'" + std::string(k_threads) + "' must be at least 1");

            config.tileSize = Detail::getOr<decltype(config.tileSize)>(params, k_tileSize, config.tileSize);
            if (config.tileSize == 0)
                throw std::runtime_error("'" + std::string(k_tileSize) + "' must be at least 1");

            return config;
        }

        /**
         * @brief Reads "solver.params" from the simulation file and parses it with parse;
         *        a missing "params" object yields a default-constructed Config.
         */
        template <typename Config, typename Parser>
        Config loadSolverParams(const std::filesystem::path &path, const std::string_view loaderName, Parser parse) {
            const auto load = [&] {
                const auto json = Detail::readJsonFile(path);
                const auto &solver = Detail::requireObject(json, k_solver);

                const auto paramsIt = solver.find(k_params);
                if (paramsIt == solver.end()) return Config{}; // all defaults

                return Detail::withContext("'solver.params'", parse, *paramsIt);
            };

            return Detail::withContext(std::string(loaderName) + ": " + path.string(), load);
        }
    }

    SimulationFile loadSimulationFile(const std::filesystem::path &path) {
        RF_SIM_PROFILE_FUNCTION();

        const auto load = [&] {
            const auto json = Detail::readJsonFile(path);
            if (!json.is_object()) throw std::runtime_error("root must be an object");
            Detail::rejectUnknownKeys(json,
                                      {k_input,
                                       k_output,
                                       k_pixelsPerMeter,
                                       k_materials,
                                       k_transmitters,
                                       k_colorRange,
                                       k_solver});

            SimulationFile file;
            file.input.floorPlan = requirePath(json, k_input);
            file.input.pixelsPerMeter = Detail::require<float>(json, k_pixelsPerMeter);
            if (!(file.input.pixelsPerMeter > 0.0F))
                throw std::runtime_error("'" + std::string(k_pixelsPerMeter) + "' must be positive");

            file.output.directory = requirePath(json, k_output);
            if (json.contains(k_materials)) file.materials = requirePath(json, k_materials);
            if (json.contains(k_transmitters)) file.transmitters = requirePath(json, k_transmitters);
            if (json.contains(k_colorRange)) {
                file.colorRange = Detail::withContext("'" + std::string(k_colorRange) + "'",
                                                      parseColorRange,
                                                      Detail::requireObject(json, k_colorRange));
            }

            const auto &solver = Detail::requireObject(json, k_solver);
            file.solverType = Detail::withContext("'solver'", parseSolverType, solver);

            return file;
        };

        return Detail::withContext("loadSimulationFile: " + path.string(), load);
    }

    Solver::RaytracingConfig loadRaytracingConfig(const std::filesystem::path &path) {
        RF_SIM_PROFILE_FUNCTION();
        return loadSolverParams<Solver::RaytracingConfig>(path, "loadRaytracingConfig", parseRaytracingParams);
    }

    Solver::RaytracingMtConfig loadRaytracingMtConfig(const std::filesystem::path &path) {
        RF_SIM_PROFILE_FUNCTION();
        return loadSolverParams<Solver::RaytracingMtConfig>(path, "loadRaytracingMtConfig", parseRaytracingMtParams);
    }

    Solver::FdtdConfig loadFdtdConfig(const std::filesystem::path &path) {
        RF_SIM_PROFILE_FUNCTION();
        return loadSolverParams<Solver::FdtdConfig>(path, "loadFdtdConfig", parseFdtdParams);
    }

    Solver::FdtdMtSimdConfig loadFdtdMtSimdConfig(const std::filesystem::path &path) {
        RF_SIM_PROFILE_FUNCTION();
        return loadSolverParams<Solver::FdtdMtSimdConfig>(path, "loadFdtdMtSimdConfig", parseFdtdMtSimdParams);
    }
}
