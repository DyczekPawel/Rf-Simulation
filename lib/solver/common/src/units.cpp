#include <rf_sim/solver/common/units.hpp>
#include <rf_sim/profiling.hpp>

namespace RfSim::Solver::Common {
    void convertMwToDbm(Model::SignalMap &map) {
        RF_SIM_PROFILE_FUNCTION();

        for (auto &cell: map.grid()) {
            cell = mwToDbm(cell);
        }
    }
}
