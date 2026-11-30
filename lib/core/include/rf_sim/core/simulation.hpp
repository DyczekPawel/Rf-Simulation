#pragma once
#include <rf_sim/core/simulation_config.hpp>
#include <rf_sim/model/scene.hpp>
#include <rf_sim/model/signal_map.hpp>
#include <rf_sim/solver/api/solver.hpp>

#include <filesystem>
#include <vector>

namespace RfSim::Core {

    /**
     * @brief Reads materials, floor plan image and transmitters, and builds the scene.
     *
     * @throws std::runtime_error if any file cannot be loaded, the floor plan cannot be built
     *          or a transmitter lies outside the floor plan.
     */
    [[nodiscard]] Model::Scene loadScene(const SimulationConfig &config);

    /**
     * @brief Runs the whole pipeline: loadScene, solve, writeResults.
     *
     * @param observer receives solver progress; it is called only from the calling thread.
     *
     * @throws std::runtime_error from any stage, prefixed with the stage that failed.
     */
    [[nodiscard]] std::string runSimulation(const SimulationConfig &config, Solver::SolverObserver &observer);

    /**
     * @brief Same as above, without progress reporting.
     */
    [[nodiscard]] std::string runSimulation(const SimulationConfig &config);
}
