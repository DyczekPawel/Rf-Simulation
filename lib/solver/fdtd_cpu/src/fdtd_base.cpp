#include "fdtd_base.hpp"
#include "fdtd_kernels.hpp"
#include "fdtd_stats.hpp"

#include <rf_sim/solver/api/solver_error.hpp>
#include <rf_sim/solver/common/fspl.hpp>
#include <rf_sim/solver/common/per_transmitter.hpp>
#include <rf_sim/solver/common/units.hpp>
#include <rf_sim/profiling.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include <fmt/format.h>

namespace RfSim::Solver::Detail {
    namespace {
        constexpr std::size_t k_rampPeriods = 3;   ///< smooth source switch-on
        constexpr std::size_t k_phasorPeriods = 4; ///< the amplitude is measured over windows of this many periods
        /// ez, hx, hy, ca, cb, phasorRe, phasorIm, plus two power maps while toSignalMap smooths the result
        constexpr std::size_t k_arraysPerCell = 9;

        /// Calibration grid half-size and measuring ring, in wavelengths. 16 periods (4 phasor windows)
        /// end before the reflection from the grid edge comes back to the ring.
        constexpr float k_calibrationHalfSize = 16.0F;
        constexpr float k_calibrationRingInner = 3.0F;
        constexpr float k_calibrationRingOuter = 6.0F;
        constexpr std::size_t k_calibrationPeriods = 16;

        /// Convergence is checked on blocks about half a wavelength wide, so interference nulls,
        /// where a tiny change is many dB, do not decide it.
        constexpr float k_convergenceBlockWavelengths = 0.5F;
        /// Share of blocks that must have settled within config.convergenceDb.
        constexpr float k_convergedShare = 0.95F;
        /// Before the wave has crossed the whole plan once, unreached blocks would look settled.
        constexpr float k_minTransitsBeforeConvergence = 1.0F;

        float toFloat(const std::size_t value) noexcept {
            return static_cast<float>(value);
        }

        float distanceCells(const Simulation &sim, const std::size_t x, const std::size_t y) noexcept {
            return std::hypot(toFloat(x) - toFloat(sim.sourceX), toFloat(y) - toFloat(sim.sourceY));
        }

        void checkMemory(const Model::Scene &scene, const FdtdConfig &config) {
            RF_SIM_PROFILE_FUNCTION();
            constexpr std::size_t k_mib = std::size_t{1} << 20U;
            const std::size_t limitBytes = config.maxMemoryMiB * k_mib;

            for (const auto &tx: scene.transmitters()) {
                const GridSpec spec = makeGridSpec(scene.floorPlan(), tx.frequencyHz(), config);
                const std::size_t bytesPerArray = AlignedField2D::bytesFor(spec.width, spec.height);

                if (bytesPerArray > limitBytes / k_arraysPerCell) {
                    throw SolverError(fmt::format("FDTD: transmitter '{}' needs a {} x {} grid, about {} MiB, "
                                                  "above max_memory_mib = {}",
                                                  tx.name(),
                                                  spec.width,
                                                  spec.height,
                                                  bytesPerArray * k_arraysPerCell / k_mib,
                                                  config.maxMemoryMiB));
                }
            }
        }

        /// ca and cb of every cell from the material of the pixel under the cell centre.
        void fillCoefficients(Fields &fields, const Model::FloorPlan &fp, const GridSpec &spec) {
            RF_SIM_PROFILE_FUNCTION();
            std::vector<CellCoeffs> coeffs;
            coeffs.reserve(fp.materials().size());
            for (const auto &material: fp.materials()) {
                coeffs.push_back(materialCoeffs(Model::MaterialEM{material.ituModel, spec.frequencyHz}, spec));
            }

            const float pixelsPerCell = spec.dx * fp.pixelsPerMeter();
            const auto toPixel = [pixelsPerCell](const std::size_t cell, const std::size_t pixels) {
                return std::min(static_cast<std::size_t>((toFloat(cell) + 0.5F) * pixelsPerCell), pixels - 1);
            };

            for (std::size_t y = 0; y < spec.height; ++y) {
                for (std::size_t x = 0; x < spec.width; ++x) {
                    const CellCoeffs c = coeffs[fp.materialGrid()[toPixel(x, fp.width()), toPixel(y, fp.height())]];
                    fields.ca[x, y] = c.ca;
                    fields.cb[x, y] = c.cb;
                }
            }
        }

        /// Time steps a wave needs to cross the grid diagonal.
        float transitSteps(const GridSpec &spec) noexcept {
            const float diagonalM = spec.dx * std::hypot(toFloat(spec.width), toFloat(spec.height));
            return diagonalM / (Common::k_speedOfLight * spec.dt);
        }

        Simulation makeSimulation(const Model::FloorPlan &fp, const Model::Transmitter &tx, const FdtdConfig &config) {
            RF_SIM_PROFILE_FUNCTION();

            const GridSpec spec = makeGridSpec(fp, tx.frequencyHz(), config);

            // maxTransits crossings of the grid diagonal, rounded up to whole phasor windows
            const auto requested = std::max(
                k_rampPeriods + k_phasorPeriods,
                static_cast<std::size_t>(std::ceil(config.maxTransits * transitSteps(spec) /
                                                   toFloat(spec.stepsPerPeriod))));
            const std::size_t periods = (requested + k_phasorPeriods - 1) / k_phasorPeriods * k_phasorPeriods;

            const auto [txX, txY] = tx.positionM();
            Simulation sim{spec, spec.cellX(txX), spec.cellY(txY), periods * spec.stepsPerPeriod};
            fillCoefficients(sim.fields, fp, spec);
            return sim;
        }

        void captureBoundary(Simulation &sim) {
            const auto &ez = sim.fields.ez;
            const std::size_t w = sim.spec.width;
            const std::size_t h = sim.spec.height;

            for (std::size_t y = 0; y < h; ++y) {
                sim.left.edge[y] = ez[0, y];
                sim.left.inner[y] = ez[1, y];
                sim.right.edge[y] = ez[w - 1, y];
                sim.right.inner[y] = ez[w - 2, y];
            }
            for (std::size_t x = 0; x < w; ++x) {
                sim.top.edge[x] = ez[x, 0];
                sim.top.inner[x] = ez[x, 1];
                sim.bottom.edge[x] = ez[x, h - 1];
                sim.bottom.inner[x] = ez[x, h - 2];
            }
        }

        /// Mur 1st order, assumes air at the edge: the outgoing wave moves the old inner value outwards.
        void applyBoundary(Simulation &sim) {
            auto &ez = sim.fields.ez;
            const std::size_t w = sim.spec.width;
            const std::size_t h = sim.spec.height;
            const float s = sim.spec.courant;
            const float coef = (s - 1.0F) / (s + 1.0F);

            for (std::size_t y = 0; y < h; ++y) {
                ez[0, y] = sim.left.inner[y] + (coef * (ez[1, y] - sim.left.edge[y]));
                ez[w - 1, y] = sim.right.inner[y] + (coef * (ez[w - 2, y] - sim.right.edge[y]));
            }
            for (std::size_t x = 0; x < w; ++x) {
                ez[x, 0] = sim.top.inner[x] + (coef * (ez[x, 1] - sim.top.edge[x]));
                ez[x, h - 1] = sim.bottom.inner[x] + (coef * (ez[x, h - 2] - sim.bottom.edge[x]));
            }
        }

        /// Soft source: a sine ramped up with smoothstep over k_rampPeriods.
        void injectSource(Simulation &sim, const std::size_t step) {
            const std::size_t period = sim.spec.stepsPerPeriod;
            const float phase = 2.0F * std::numbers::pi_v<float> * toFloat(step % period) / toFloat(period);
            const float t = std::min(1.0F, toFloat(step) / toFloat(k_rampPeriods * period));
            const float ramp = t * t * (3.0F - (2.0F * t));
            sim.fields.ez[sim.sourceX, sim.sourceY] += ramp * std::sin(phase);
        }

        /**
         * @brief Phasor of the current window of k_phasorPeriods periods: adds Ez at 0, 90, 180 and 270 degrees
         *        as +re, +im, -re, -im.
         *
         * @details Windows follow each other from step 0; the first sample of a window replaces the sums of
         *          the previous one, so after a whole window the phasor holds exactly that window.
         */
        void samplePhasor(Simulation &sim, const std::size_t step) {
            const std::size_t quarter = sim.spec.stepsPerPeriod / 4;
            const std::size_t offset = step % (k_phasorPeriods * sim.spec.stepsPerPeriod);
            if (offset % quarter != 0) return;

            RF_SIM_PROFILE_SCOPE("Sample phasor");

            const std::size_t q = (offset / quarter) % 4;
            AlignedField2D &target = q % 2 == 0 ? sim.phasorRe : sim.phasorIm;
            const float sign = q < 2 ? 1.0F : -1.0F;

            for (std::size_t y = 0; y < sim.spec.height; ++y) {
                const auto row = static_cast<std::ptrdiff_t>(y);
                const float *ez = sim.fields.ez.row(row);
                float *acc = target.row(row);
                if (offset == 0) { // new window: q == 0, so target is phasorRe
                    float *im = sim.phasorIm.row(row);
                    for (std::size_t x = 0; x < sim.spec.width; ++x) {
                        acc[x] = ez[x];
                        im[x] = 0.0F;
                    }
                } else {
                    for (std::size_t x = 0; x < sim.spec.width; ++x) acc[x] += sign * ez[x];
                }
            }
        }

        /// Amplitude squared over the last whole window; one period of A * cos(wt + phi) gives |(re, im)| = 2A.
        float phasorPower(const Simulation &sim, const std::size_t x, const std::size_t y) noexcept {
            constexpr float scale = 2.0F * static_cast<float>(k_phasorPeriods);
            const float re = sim.phasorRe[x, y];
            const float im = sim.phasorIm[x, y];
            return ((re * re) + (im * im)) / (scale * scale);
        }

        /**
         * @brief |E|^2 * r of a free-space wave far from the source: the constant that turns the 2D
         *        cylindrical wave into 3D free-space path loss. Air-only simulation with the same dx and dt.
         */
        float calibrateFreeSpace(const GridSpec &spec, const AdvanceFn &advance) {
            RF_SIM_PROFILE_FUNCTION();

            const float lambdaCells = Common::wavelength(spec.frequencyHz) / spec.dx;
            const std::size_t size = static_cast<std::size_t>(std::ceil(2.0F * k_calibrationHalfSize * lambdaCells)) |
                                     1U;

            GridSpec airSpec = spec;
            airSpec.width = size;
            airSpec.height = size;
            Simulation sim{airSpec, size / 2, size / 2, k_calibrationPeriods * spec.stepsPerPeriod};
            for (std::size_t y = 0; y < size; ++y) {
                for (std::size_t x = 0; x < size; ++x) {
                    sim.fields.ca[x, y] = 1.0F;
                    sim.fields.cb[x, y] = spec.courant;
                }
            }

            advance(sim, 0, sim.totalSteps);

            std::vector<float> samples;
            for (std::size_t y = 0; y < size; ++y) {
                for (std::size_t x = 0; x < size; ++x) {
                    const float r = distanceCells(sim, x, y);
                    if (r >= k_calibrationRingInner * lambdaCells && r <= k_calibrationRingOuter * lambdaCells) {
                        samples.push_back(phasorPower(sim, x, y) * r * spec.dx);
                    }
                }
            }

            const auto median = samples.begin() + static_cast<std::ptrdiff_t>(samples.size() / 2);
            std::ranges::nth_element(samples, median);
            return *median;
        }

        /// Half-size [cells] of the smoothing window: its side, 2 * radius + 1 cells, is about
        /// config.smoothingWavelengths free-space wavelengths.
        std::size_t smoothingRadius(const GridSpec &spec, const FdtdConfig &config) noexcept {
            const float side = config.smoothingWavelengths * Common::wavelength(spec.frequencyHz) / spec.dx;
            return static_cast<std::size_t>(std::max(0.0F, std::round((side - 1.0F) / 2.0F)));
        }

        FdtdStats makeStats(const Simulation &sim, const float calibration, const std::size_t smoothing) {
            return {
                .gridWidth = sim.spec.width,
                .gridHeight = sim.spec.height,
                .cellSizeM = sim.spec.dx,
                .timeStepS = sim.spec.dt,
                .courant = sim.spec.courant,
                .stepsPerPeriod = sim.spec.stepsPerPeriod,
                .memoryBytes = k_arraysPerCell * AlignedField2D::bytesFor(sim.spec.width, sim.spec.height),
                .calibration = calibration,
                .smoothingWindow = (2 * smoothing) + 1,
            };
        }

        /// Field energy and peak |Ez| right now: one extra read of ez, hx, hy, done once per period.
        void sampleField(const Simulation &sim, FdtdStats &stats) {
            RF_SIM_PROFILE_FUNCTION();

            double energy = 0.0;
            float maxField = 0.0F;
            for (std::size_t y = 0; y < sim.spec.height; ++y) {
                const auto row = static_cast<std::ptrdiff_t>(y);
                const float *ez = sim.fields.ez.row(row);
                const float *hx = sim.fields.hx.row(row);
                const float *hy = sim.fields.hy.row(row);

                float rowEnergy = 0.0F; // float per row, double across rows: fast and accurate enough
                for (std::size_t x = 0; x < sim.spec.width; ++x) {
                    rowEnergy += (ez[x] * ez[x]) + (hx[x] * hx[x]) + (hy[x] * hy[x]);
                    maxField = std::max(maxField, std::abs(ez[x]));
                }
                energy += static_cast<double>(rowEnergy);
            }

            stats.fieldEnergy = energy;
            stats.maxField = maxField;
        }

        /// Side [cells] of the convergence blocks.
        std::size_t convergenceBlock(const GridSpec &spec) noexcept {
            const float cells = k_convergenceBlockWavelengths * Common::wavelength(spec.frequencyHz) / spec.dx;
            return std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(cells)));
        }

        /// Sum of phasorPower over blocks of block x block cells, row by row.
        std::vector<float> blockPower(const Simulation &sim, const std::size_t block) {
            RF_SIM_PROFILE_FUNCTION();

            const std::size_t blocksX = (sim.spec.width + block - 1) / block;
            const std::size_t blocksY = (sim.spec.height + block - 1) / block;
            std::vector<double> sums(blocksX * blocksY, 0.0);
            for (std::size_t y = 0; y < sim.spec.height; ++y) {
                double *blockRow = sums.data() + ((y / block) * blocksX);
                for (std::size_t x = 0; x < sim.spec.width; ++x) {
                    blockRow[x / block] += static_cast<double>(phasorPower(sim, x, y));
                }
            }
            return {sums.begin(), sums.end()};
        }

        /**
         * @brief Change [dB] between two windows that k_convergedShare of the blocks stay within.
         *
         * @details Blocks with no field in either window (perfect conductors) are skipped; a block with field
         *          in only one of them has not settled.
         */
        float windowChangeDb(const std::vector<float> &previous, const std::vector<float> &current) {
            std::vector<float> changes;
            changes.reserve(current.size());
            for (std::size_t i = 0; i < current.size(); ++i) {
                if (previous[i] == 0.0F && current[i] == 0.0F) continue;
                changes.push_back(previous[i] == 0.0F || current[i] == 0.0F
                                      ? std::numeric_limits<float>::infinity()
                                      : std::abs(10.0F * std::log10(current[i] / previous[i])));
            }
            if (changes.empty()) return 0.0F;

            const auto rank = std::min(changes.size() - 1,
                                       static_cast<std::size_t>(k_convergedShare * toFloat(changes.size())));
            const auto it = changes.begin() + static_cast<std::ptrdiff_t>(rank);
            std::ranges::nth_element(changes, it);
            return *it;
        }

        /// Received power [mW] of every cell, row by row: P = FSPL(r) * |E|^2 * r / C, exactly FSPL in free space.
        std::vector<float> cellPowerMw(const Simulation &sim, const Model::Transmitter &tx, const float calibration) {
            const float numerator = Common::fsplNumeratorMw(tx.powerDbm(), sim.spec.frequencyHz);
            const float lambda = Common::wavelength(sim.spec.frequencyHz);

            std::vector<float> power(sim.spec.width * sim.spec.height);
            for (std::size_t y = 0; y < sim.spec.height; ++y) {
                for (std::size_t x = 0; x < sim.spec.width; ++x) {
                    const float r = distanceCells(sim, x, y) * sim.spec.dx;
                    power[(y * sim.spec.width) + x] = Common::fsplMw(numerator, r, lambda) * phasorPower(sim, x, y) *
                                                      std::max(r, lambda) / calibration;
                }
            }
            return power;
        }

        /**
         * @brief Mean over a (2 * radius + 1)^2 square around every cell, the square cut at the map edges.
         *
         * @details Removes the interference fringes (standing waves every half wavelength) that a single
         *          frequency produces and a real, wideband signal averages out. Separable: running sums
         *          along rows, then down columns, so the cost does not depend on radius.
         */
        std::vector<float> boxAverage(std::vector<float> values,
                                      const std::size_t width,
                                      const std::size_t height,
                                      const std::size_t radius) {
            RF_SIM_PROFILE_FUNCTION();

            std::vector<float> rows(values.size());
            for (std::size_t y = 0; y < height; ++y) {
                const float *in = values.data() + (y * width);
                float *out = rows.data() + (y * width);
                double sum = 0.0;
                std::size_t lo = 0; // window [lo, hi)
                std::size_t hi = 0;
                for (std::size_t x = 0; x < width; ++x) {
                    for (; hi < std::min(width, x + radius + 1); ++hi) sum += static_cast<double>(in[hi]);
                    for (; lo + radius < x; ++lo) sum -= static_cast<double>(in[lo]);
                    out[x] = static_cast<float>(sum / static_cast<double>(hi - lo));
                }
            }

            std::vector<double> columnSums(width, 0.0);
            std::size_t lo = 0;
            std::size_t hi = 0;
            for (std::size_t y = 0; y < height; ++y) {
                for (; hi < std::min(height, y + radius + 1); ++hi) {
                    for (std::size_t x = 0; x < width; ++x) columnSums[x] += static_cast<double>(rows[(hi * width) + x]);
                }
                for (; lo + radius < y; ++lo) {
                    for (std::size_t x = 0; x < width; ++x) columnSums[x] -= static_cast<double>(rows[(lo * width) + x]);
                }
                const auto count = static_cast<double>(hi - lo);
                for (std::size_t x = 0; x < width; ++x) {
                    values[(y * width) + x] = static_cast<float>(columnSums[x] / count);
                }
            }
            return values;
        }

        /// Power [mW] of every pixel from the (smoothed) cell under its centre.
        Model::SignalMap toSignalMap(const Simulation &sim,
                                     const Model::FloorPlan &fp,
                                     const Model::Transmitter &tx,
                                     const float calibration,
                                     const std::size_t smoothing) {
            RF_SIM_PROFILE_FUNCTION();

            auto power = cellPowerMw(sim, tx, calibration);
            if (smoothing > 0) {
                power = boxAverage(std::move(power), sim.spec.width, sim.spec.height, smoothing);
            }

            const float metersPerPixel = 1.0F / fp.pixelsPerMeter();
            Model::SignalMap map{fp.width(), fp.height(), fp.pixelsPerMeter()};
            for (std::size_t py = 0; py < fp.height(); ++py) {
                const std::size_t y = sim.spec.cellY((toFloat(py) + 0.5F) * metersPerPixel);
                for (std::size_t px = 0; px < fp.width(); ++px) {
                    const std::size_t x = sim.spec.cellX((toFloat(px) + 0.5F) * metersPerPixel);
                    map.grid()[px, py] = power[(y * sim.spec.width) + x];
                }
            }
            return map;
        }
    }

    Simulation::Simulation(const GridSpec &gridSpec,
                           const std::size_t srcX,
                           const std::size_t srcY,
                           const std::size_t steps)
        : spec(gridSpec),
          fields(gridSpec.width, gridSpec.height),
          sourceX(srcX),
          sourceY(srcY),
          totalSteps(steps),
          phasorRe(gridSpec.width, gridSpec.height),
          phasorIm(gridSpec.width, gridSpec.height),
          left{std::vector<float>(gridSpec.height), std::vector<float>(gridSpec.height)},
          right{std::vector<float>(gridSpec.height), std::vector<float>(gridSpec.height)},
          top{std::vector<float>(gridSpec.width), std::vector<float>(gridSpec.width)},
          bottom{std::vector<float>(gridSpec.width), std::vector<float>(gridSpec.width)} {
    }

    void timeStep(Simulation &sim, const std::size_t step) {
        RF_SIM_PROFILE_FUNCTION();
        RF_SIM_PROFILE_ZONE_VALUE(step);

        const FieldView v = view(sim.fields);
        const Rect all = wholeGrid(sim.fields);

        {
            RF_SIM_PROFILE_SCOPE("Update H");
            Scalar::updateH(v, sim.spec.courant, all);
        }
        captureBoundary(sim);
        {
            RF_SIM_PROFILE_SCOPE("Update E");
            Scalar::updateE(v, all);
        }
        applyBoundary(sim);
        injectSource(sim, step);
        samplePhasor(sim, step);
    }

    void solvePerTransmitter(const Model::Scene &scene,
                             SolverObserver &observer,
                             const FdtdConfig &config,
                             const AdvanceFn &advance,
                             const ResultSink &sink,
                             Utils::ThreadPool &utility) {
        checkMemory(scene, config);
        const auto &fp = scene.floorPlan();

        const auto solveOne = [&](std::size_t /*txIdx*/, const Model::Transmitter &tx, SolverObserver &obs) {
            auto sim = makeSimulation(fp, tx, config);
            const float calibration = calibrateFreeSpace(sim.spec, advance);
            const std::size_t smoothing = smoothingRadius(sim.spec, config);
            FdtdStats stats = makeStats(sim, calibration, smoothing);

            const std::size_t period = sim.spec.stepsPerPeriod;
            const std::size_t window = k_phasorPeriods * period;
            const std::size_t cellsPerPeriod = sim.spec.width * sim.spec.height * period;
            const std::size_t block = convergenceBlock(sim.spec);
            const auto minSteps = static_cast<std::size_t>(k_minTransitsBeforeConvergence * transitSteps(sim.spec));
            std::vector<float> previousBlocks;

            for (std::size_t step = 0; step < sim.totalSteps; step += period) {
                RF_SIM_PROFILE_SCOPE("Period");
                RF_SIM_PROFILE_ZONE_VALUE(step / period);

                advance(sim, step, period);
                stats.stepsDone += period;
                stats.cellUpdates += cellsPerPeriod;
                sampleField(sim, stats);

                RF_SIM_PROFILE_PLOT("FDTD field energy", stats.fieldEnergy);
                RF_SIM_PROFILE_PLOT("FDTD max |Ez|", stats.maxField);

                if (stats.stepsDone % window == 0) { // a phasor window has just ended
                    auto blocks = blockPower(sim, block);
                    if (!previousBlocks.empty()) {
                        stats.windowChangeDb = windowChangeDb(previousBlocks, blocks);
                        RF_SIM_PROFILE_PLOT("FDTD window change [dB]", stats.windowChangeDb);
                        stats.converged = config.convergenceDb > 0.0F && stats.stepsDone >= minSteps &&
                                          stats.windowChangeDb < config.convergenceDb;
                    }
                    previousBlocks = std::move(blocks);
                }

                // once converged the run ends here, so the total shrinks to what was done
                const std::size_t total = stats.converged ? stats.stepsDone : sim.totalSteps;
                obs.onProgress({.done = stats.stepsDone, .total = total, .metrics = stats.metrics()});
                if (stats.converged) {
                    RF_SIM_PROFILE_MESSAGE("FDTD: converged");
                    break;
                }
            }

            const auto metrics = stats.metrics();
            return Common::TransmitterResult{
                .powerMw = toSignalMap(sim, fp, tx, calibration, smoothing),
                .metrics = {metrics.begin(), metrics.end()},
            };
        };

        Common::solvePerTransmitter(scene, observer, solveOne, sink, utility);
    }
}
