#include "context.hpp"

#include <rf_sim/core/simulation_config.hpp>
#include <rf_sim/io/simulation_config_io.hpp>

#include <string_view>

namespace RfSim::Core {
    namespace {
        // Scenario directory convention
        constexpr std::string_view k_simulationFile = "simulation.json";
        constexpr std::string_view k_materialsFile = "materials.json";
        constexpr std::string_view k_transmittersFile = "transmitters.json";

        // Solver type names used in simulation.json
        constexpr std::string_view k_raytracingCpu = "raytracing_cpu";
        constexpr std::string_view k_raytracingCpuMt = "raytracing_cpu_mt";
        constexpr std::string_view k_fdtdCpu = "fdtd_cpu";
        constexpr std::string_view k_fdtdCpuMtSimd = "fdtd_cpu_mt_simd";

        std::filesystem::path resolve(const std::filesystem::path &base, const std::filesystem::path &path) {
            return path.is_absolute() ? path : (base / path).lexically_normal();
        }

        /**
         * @brief Maps the solver type name to the matching SolverConfig alternative and loads its params.
         */
        Solver::SolverConfig makeSolverConfig(const std::string &type, const std::filesystem::path &simulationFile) {
            if (type == k_raytracingCpu) return Io::loadRaytracingConfig(simulationFile);
            if (type == k_raytracingCpuMt) return Io::loadRaytracingMtConfig(simulationFile);
            if (type == k_fdtdCpu) return Io::loadFdtdConfig(simulationFile);
            if (type == k_fdtdCpuMtSimd) return Io::loadFdtdMtSimdConfig(simulationFile);

            throw std::runtime_error("unknown solver type '" + type + "', supported: " +
                                     std::string(k_raytracingCpu) + ", " +
                                     std::string(k_raytracingCpuMt) + ", " +
                                     std::string(k_fdtdCpu) + ", " +
                                     std::string(k_fdtdCpuMtSimd));
        }
    }

    SimulationConfig loadConfig(const std::filesystem::path &scenarioDir) {
        const auto load = [&] {
            if (!std::filesystem::is_directory(scenarioDir))
                throw std::runtime_error("not a directory");

            const auto simulationFile = scenarioDir / k_simulationFile;
            const auto [input, output, solverType, materials, transmitters, colorRange] =
                Io::loadSimulationFile(simulationFile);

            return SimulationConfig{
                .floorPlan = resolve(scenarioDir, input.floorPlan),
                .materials = resolve(scenarioDir, materials.value_or(k_materialsFile)),
                .transmitters = resolve(scenarioDir, transmitters.value_or(k_transmittersFile)),
                .pixelsPerMeter = input.pixelsPerMeter,
                .outputDirectory = resolve(scenarioDir, output.directory),
                .colorRange = colorRange.transform([](const Io::ColorRangeConfig &r) {
                    return ColorRange{.minDbm = r.minDbm, .maxDbm = r.maxDbm};
                }),
                .solver = makeSolverConfig(solverType, simulationFile),
            };
        };

        return Detail::withContext("loadConfig: " + scenarioDir.string(), load);
    }
}
