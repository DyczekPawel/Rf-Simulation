#pragma once
#include <rf_sim/model/floor_plan.hpp>
#include <rf_sim/model/rgb.hpp>
#include <rf_sim/model/signal_map.hpp>

#include <optional>

namespace RfSim::Core {
    /**
     * @brief Signal strengths [dBm] at the two ends of the color scale.
     */
    struct ColorRange {
        float minDbm;
        float maxDbm;
    };

    /**
     * @brief Renders a signal map over the floor plan.
     *
     * @details Cells of the default material (id 0, usually air) are colored by signal strength,
     *          all other cells keep their material color. Without range the color scale spans the
     *          weakest to the strongest finite value found in default material cells, so it adapts to
     *          each map; with range it is fixed, so maps of different runs and solvers compare color
     *          for color, and values outside it get the end colors.
     *          Cells the signal never reached (-inf) keep the default material color.
     *
     * @throws std::runtime_error if the signal map and floor plan sizes differ.
     */
    [[nodiscard]] Model::RgbImage renderSignalMap(const Model::FloorPlan &floorPlan,
                                                  const Model::SignalMap &signalMap,
                                                  const std::optional<ColorRange> &range = std::nullopt);
}
