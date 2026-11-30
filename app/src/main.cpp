#include <rf_sim/app/cli_progress.hpp>
#include <rf_sim/app/logging_session.hpp>
#include <rf_sim/core/simulation.hpp>
#include <rf_sim/profiling.hpp>
#include <rf_sim/profiling_opencv.hpp>

#include <cstdlib>
#include <iostream>
#include <string_view>

#include <spdlog/spdlog.h>

using namespace RfSim;

namespace {
    constexpr std::string_view k_usage = "usage: rf-sim <scenario_dir> | --help | --version\n";

    void printHelp() {
        std::cout << k_usage
            << "\n"
            << "arguments (exactly one):\n"
            << "\t<scenario_dir>: runs the simulation described by <scenario_dir>/simulation.json\n"
            << "\t--version, -v: shows version information\n"
            << "\t--help, -h: shows help information\n";
    }
}

int main(const int argc, char *const*argv) {
    RF_SIM_PROFILE_TRACK_OPENCV();
    RF_SIM_PROFILE_THREAD_NAME("main");

    if (argc != 2) {
        std::cerr << k_usage;
        return 2;
    }

    const std::string_view arg{argv[1]};

    if (arg == "--help" || arg == "-h") {
        printHelp();
        return EXIT_SUCCESS;
    }

    if (arg == "--version" || arg == "-v") {
        std::cout << RF_SIM_VERSION << '\n';
        return EXIT_SUCCESS;
    }

    const std::filesystem::path scenarioDir{argv[1]};
    const App::LoggingSession logging(scenarioDir / "rf_sim.log");

    const auto startTime = std::chrono::steady_clock::now();

    try {
        RF_SIM_PROFILE_SCOPE("Scenario");

        std::cout << "Initializing..." << '\n';
        SPDLOG_INFO("Scenario: {}", scenarioDir.string());
        const auto config = Core::loadConfig(argv[1]);
        App::CliProgress progress;
        const auto results = Core::runSimulation(config, progress);
        std::cout << results << std::flush;
    } catch (const std::exception &e) {
        SPDLOG_CRITICAL("{}", e.what());
        return EXIT_FAILURE;
    }

    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();
    SPDLOG_INFO("Scenario finished, total duration: {:.3f} s ", seconds);

    return EXIT_SUCCESS;
}
