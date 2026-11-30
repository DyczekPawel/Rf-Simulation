#pragma once
#include <rf_sim/core/simulation_config.hpp>
#include <rf_sim/model/scene.hpp>
#include <rf_sim/solver/api/solver.hpp>

#include <string>

namespace RfSim::Core {

    /**
     * @brief Reads materials, floor plan image and transmitters, and builds the scene.
     *
     * @throws std::runtime_error if any file cannot be loaded, the floor plan cannot be built
     *          or a transmitter lies outside the floor plan.
     */
    [[nodiscard]] Model::Scene loadScene(const SimulationConfig &config);

    /**
     * @brief Runs the whole pipeline: loads the scene, solves it and saves every signal map
     *        as "signal_tx<i>.png" in config.outputDirectory while the solver is still running.
     *
     * @details Rendering and saving run on a separate utility thread. A file that cannot be saved
     *          does not stop the simulation; it is reported in the returned summary instead.
     *
     * @param observer receives solver progress; it is called only from the calling thread.
     *
     * @return Human-readable summary listing the saved files and the files that could not be saved.
     *
     * @throws std::runtime_error from any stage, prefixed with the stage that failed.
     */
    [[nodiscard]] std::string runSimulation(const SimulationConfig &config, Solver::SolverObserver &observer);

    /**
     * @brief Same as above, without progress reporting.
     */
    [[nodiscard]] std::string runSimulation(const SimulationConfig &config);
}
