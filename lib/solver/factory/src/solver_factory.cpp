#include <rf_sim/solver/solver_factory.hpp>
#include <rf_sim/solver/raytracing_cpu/raytracing_mt_solver.hpp>
#include <rf_sim/solver/raytracing_cpu/raytracing_solver.hpp>
#include <rf_sim/solver/fdtd_cpu/fdtd_mt_simd_solver.hpp>
#include <rf_sim/solver/fdtd_cpu/fdtd_solver.hpp>

namespace RfSim::Solver {
    namespace {
        template <class... Ts>
        struct Overloaded : Ts... {
            using Ts::operator()...;
        };
    }

    std::unique_ptr<ISolver> createSolver(const SolverConfig &config, Utils::ThreadPool &utility) {
        return std::visit(Overloaded{
                              [&utility](const RaytracingConfig &c) -> std::unique_ptr<ISolver> {
                                  return std::make_unique<RaytracingSolver>(c, utility);
                              },
                              [&utility](const RaytracingMtConfig &c) -> std::unique_ptr<ISolver> {
                                  return std::make_unique<RaytracingMtSolver>(c, utility);
                              },
                              [&utility](const FdtdConfig &c) -> std::unique_ptr<ISolver> {
                                  return std::make_unique<FdtdSolver>(c, utility);
                              },
                              [&utility](const FdtdMtSimdConfig &c) -> std::unique_ptr<ISolver> {
                                  return std::make_unique<FdtdMtSimdSolver>(c, utility);
                              },
                          },
                          config);
    }
}
