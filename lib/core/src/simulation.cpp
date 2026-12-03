#include "context.hpp"
#include "logging_observer.hpp"

#include <rf_sim/solver/api/composite_observer.hpp>
#include <rf_sim/visualization/render.hpp>
#include <rf_sim/core/simulation.hpp>
#include <rf_sim/io/async_result_writer.hpp>
#include <rf_sim/io/image_io.hpp>
#include <rf_sim/io/materials_io.hpp>
#include <rf_sim/io/transmitters_io.hpp>
#include <rf_sim/utils/thread_pool.hpp>
#include <rf_sim/profiling.hpp>

#include <fmt/format.h>

namespace RfSim::Core {

    Model::Scene loadScene(const SimulationConfig &config) {
        RF_SIM_PROFILE_FUNCTION();

        const auto load = [&] {
            auto materials = Io::loadMaterials(config.materials);
            const auto image = Io::loadImage(config.floorPlan);
            auto transmitters = Io::loadTransmitters(config.transmitters);

            auto floorPlan = Model::FloorPlan::fromImage(image, std::move(materials), config.pixelsPerMeter);

            return Model::Scene{std::move(floorPlan), std::move(transmitters)};
        };

        return Detail::withContext("loadScene", load);
    }

    std::string runSimulation(const SimulationConfig &config, Solver::SolverObserver &observer) {
        RF_SIM_PROFILE_FUNCTION();

        const auto run = [&] -> std::pair<std::string, std::string> {
            LoggingObserver logging;
            Solver::CompositeObserver observers{logging, observer};
            Utils::ThreadPool utility{1, "Utility"};

            RF_SIM_PROFILE_MESSAGE("Loading scene");
            fmt::println("  - Loading scene");
            const auto scene = loadScene(config);

            // Created after the scene loads, so a bad scenario does not leave an empty output directory.
            Io::AsyncResultWriter resultWriter{config.outputDirectory, utility};

            RF_SIM_PROFILE_MESSAGE("Creating solver");
            fmt::println("  - Creating solver");
            const auto solver = Solver::createSolver(config.solver, utility);
            fmt::println("  - Solver: {}", solver->name());

            // Runs on the utility thread.
            const auto resultSink = [&](const size_t txIdx, Model::SignalMap &&signalMap) {
                RF_SIM_PROFILE_SCOPE("Render signal map");
                auto image = renderSignalMap(scene.floorPlan(), signalMap, config.colorRange);
                resultWriter.submit(txIdx, std::move(image));
            };

            const auto solve = [&] {
                solver->solve(scene, observers, resultSink);
            };

            RF_SIM_PROFILE_MESSAGE("Running simulation");
            fmt::println("\nRunning simulation...");
            Detail::withContext("solver '" + solver->name() + "'", solve);

            return resultWriter.finish();
        };

        const auto [writes, errors] = Detail::withContext("runSimulation", run);

        std::string result = "\nSimulation summary:\n";
        if (!errors.empty()) {
            result += "\t- Errors have occurred during runtime, the following results were not saved:\n\t\t" + errors;
            result += '\n';
        }
        if (!writes.empty()) {
            result += "\t- Results were written to the following files:\n\t\t" + writes;
            result += '\n';
        } else {
            result += "\t- No results were written";
            result += '\n';
        }
        result += '\n';
        return result;
    }

    std::string runSimulation(const SimulationConfig &config) {
        Solver::SolverObserver noop;
        return runSimulation(config, noop);
    }
}
