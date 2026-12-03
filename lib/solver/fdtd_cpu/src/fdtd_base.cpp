#include "fdtd_base.hpp"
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
#include <numeric>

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

        /// Field statistics are summed over this many row bands whatever the thread count, so every
        /// solver adds them up in the same order and gets the same result.
        constexpr std::size_t k_statisticsBands = 64;

        float toFloat(const std::size_t value) noexcept {
            return static_cast<float>(value);
        }

        float distanceCells(const Simulation &sim, const std::size_t x, const std::size_t y) noexcept {
            return std::hypot(toFloat(x) - toFloat(sim.sourceX), toFloat(y) - toFloat(sim.sourceY));
        }

        /// Cell (x, y) of an array seen through a FieldView.
        float &at(float *array, const std::ptrdiff_t stride, const std::size_t x, const std::size_t y) noexcept {
            return array[(static_cast<std::ptrdiff_t>(y) * stride) + static_cast<std::ptrdiff_t>(x)];
        }

        void checkMemory(const Model::Scene &scene, const FdtdConfig &config, const std::size_t arraysPerCell) {
            RF_SIM_PROFILE_FUNCTION();
            constexpr std::size_t k_mib = std::size_t{1} << 20U;
            const std::size_t limitBytes = config.maxMemoryMiB * k_mib;

            for (const auto &tx: scene.transmitters()) {
                const GridSpec spec = makeGridSpec(scene.floorPlan(), tx.frequencyHz(), config);
                const std::size_t bytesPerArray = AlignedField2D::bytesFor(spec.width, spec.height);

                if (bytesPerArray > limitBytes / arraysPerCell) {
                    throw SolverError(fmt::format("FDTD: transmitter '{}' needs a {} x {} grid, about {} MiB, "
                                                  "above max_memory_mib = {}",
                                                  tx.name(),
                                                  spec.width,
                                                  spec.height,
                                                  bytesPerArray * arraysPerCell / k_mib,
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

        /// Which grid edges lie inside the cells of a region.
        struct GridEdges {
            bool left;
            bool right;
            bool top;
            bool bottom;
        };

        GridEdges edgesIn(const GridSpec &spec, const StepRegion &region) noexcept {
            const Rect &c = region.cells;
            return {
                .left = region.originX + c.x0 == 0,
                .right = region.originX + c.x1 == spec.width,
                .top = region.originY + c.y0 == 0,
                .bottom = region.originY + c.y1 == spec.height,
            };
        }

        void captureBoundary(const GridSpec &spec, const StepRegion &region) {
            const auto [left, right, top, bottom] = edgesIn(spec, region);
            const Rect &c = region.cells;
            float *ez = region.fields.ez;
            const std::ptrdiff_t stride = region.fields.stride;
            MurState &mur = *region.mur;

            const std::size_t rows = c.y1 - c.y0;
            for (MurLine *line: {&mur.left, &mur.right}) {
                line->edge.resize(rows);
                line->inner.resize(rows);
            }
            for (std::size_t i = 0; i < rows; ++i) {
                const std::size_t y = c.y0 + i;
                if (left) {
                    mur.left.edge[i] = at(ez, stride, c.x0, y);
                    mur.left.inner[i] = at(ez, stride, c.x0 + 1, y);
                }
                if (right) {
                    mur.right.edge[i] = at(ez, stride, c.x1 - 1, y);
                    mur.right.inner[i] = at(ez, stride, c.x1 - 2, y);
                }
            }

            const std::size_t cols = c.x1 - c.x0;
            for (MurLine *line: {&mur.top, &mur.bottom}) {
                line->edge.resize(cols);
                line->inner.resize(cols);
            }
            for (std::size_t i = 0; i < cols; ++i) {
                const std::size_t x = c.x0 + i;
                if (top) {
                    mur.top.edge[i] = at(ez, stride, x, c.y0);
                    mur.top.inner[i] = at(ez, stride, x, c.y0 + 1);
                }
                if (bottom) {
                    mur.bottom.edge[i] = at(ez, stride, x, c.y1 - 1);
                    mur.bottom.inner[i] = at(ez, stride, x, c.y1 - 2);
                }
            }
        }

        /// Mur 1st order, assumes air at the edge: the outgoing wave moves the old inner value outwards.
        void applyBoundary(const GridSpec &spec, const StepRegion &region) {
            const auto [left, right, top, bottom] = edgesIn(spec, region);
            const Rect &c = region.cells;
            float *ez = region.fields.ez;
            const std::ptrdiff_t stride = region.fields.stride;
            const MurState &mur = *region.mur;
            const float s = spec.courant;
            const float coef = (s - 1.0F) / (s + 1.0F);

            for (std::size_t i = 0; i < c.y1 - c.y0; ++i) {
                const std::size_t y = c.y0 + i;
                if (left) {
                    at(ez, stride, c.x0, y) = mur.left.inner[i] +
                                              (coef * (at(ez, stride, c.x0 + 1, y) - mur.left.edge[i]));
                }
                if (right) {
                    at(ez, stride, c.x1 - 1, y) = mur.right.inner[i] +
                                                  (coef * (at(ez, stride, c.x1 - 2, y) - mur.right.edge[i]));
                }
            }
            for (std::size_t i = 0; i < c.x1 - c.x0; ++i) {
                const std::size_t x = c.x0 + i;
                if (top) {
                    at(ez, stride, x, c.y0) = mur.top.inner[i] +
                                              (coef * (at(ez, stride, x, c.y0 + 1) - mur.top.edge[i]));
                }
                if (bottom) {
                    at(ez, stride, x, c.y1 - 1) = mur.bottom.inner[i] +
                                                  (coef * (at(ez, stride, x, c.y1 - 2) - mur.bottom.edge[i]));
                }
            }
        }

        /// Soft source: a sine ramped up with smoothstep over k_rampPeriods, if the source cell is in the region.
        void injectSource(const Simulation &sim, const StepRegion &region, const std::size_t step) {
            const Rect &c = region.cells;
            if (sim.sourceX < region.originX + c.x0 || sim.sourceX >= region.originX + c.x1 ||
                sim.sourceY < region.originY + c.y0 || sim.sourceY >= region.originY + c.y1) {
                return;
            }

            const std::size_t period = sim.spec.stepsPerPeriod;
            const float phase = 2.0F * std::numbers::pi_v<float> * toFloat(step % period) / toFloat(period);
            const float t = std::min(1.0F, toFloat(step) / toFloat(k_rampPeriods * period));
            const float ramp = t * t * (3.0F - (2.0F * t));
            at(region.fields.ez, region.fields.stride, sim.sourceX - region.originX, sim.sourceY - region.originY) +=
                ramp * std::sin(phase);
        }

        /**
         * @brief Phasor of the current window of k_phasorPeriods periods: adds Ez at 0, 90, 180 and 270 degrees
         *        as +re, +im, -re, -im.
         *
         * @details Windows follow each other from step 0; the first sample of a window replaces the sums of
         *          the previous one, so after a whole window the phasor holds exactly that window.
         */
        void samplePhasor(Simulation &sim, const StepRegion &region, const std::size_t step) {
            const std::size_t quarter = sim.spec.stepsPerPeriod / 4;
            const std::size_t offset = step % (k_phasorPeriods * sim.spec.stepsPerPeriod);
            if (offset % quarter != 0) return;

            const std::size_t q = (offset / quarter) % 4;
            AlignedField2D &target = q % 2 == 0 ? sim.phasorRe : sim.phasorIm;
            const float sign = q < 2 ? 1.0F : -1.0F;

            const Rect &o = region.owned;
            const auto originX = static_cast<std::ptrdiff_t>(region.originX);
            for (std::size_t y = o.y0; y < o.y1; ++y) {
                const auto row = static_cast<std::ptrdiff_t>(region.originY + y);
                const float *ez = &at(region.fields.ez, region.fields.stride, 0, y);
                float *acc = target.row(row) + originX; // same x as the view
                if (offset == 0) { // new window: q == 0, so target is phasorRe
                    float *im = sim.phasorIm.row(row) + originX;
                    for (std::size_t x = o.x0; x < o.x1; ++x) {
                        acc[x] = ez[x];
                        im[x] = 0.0F;
                    }
                } else {
                    for (std::size_t x = o.x0; x < o.x1; ++x) acc[x] += sign * ez[x];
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

        FdtdStats makeStats(const Simulation &sim,
                            const float calibration,
                            const std::size_t smoothing,
                            const std::size_t arraysPerCell) {
            return {
                .gridWidth = sim.spec.width,
                .gridHeight = sim.spec.height,
                .cellSizeM = sim.spec.dx,
                .timeStepS = sim.spec.dt,
                .courant = sim.spec.courant,
                .stepsPerPeriod = sim.spec.stepsPerPeriod,
                .memoryBytes = arraysPerCell * AlignedField2D::bytesFor(sim.spec.width, sim.spec.height),
                .calibration = calibration,
                .smoothingWindow = (2 * smoothing) + 1,
            };
        }

        /// Field energy and peak |Ez| right now: one extra read of ez, hx, hy, done once per period.
        void sampleField(const Simulation &sim, FdtdStats &stats, const ParallelFn &parallel) {
            RF_SIM_PROFILE_FUNCTION();

            const std::size_t height = sim.spec.height;
            const std::size_t bands = std::min(k_statisticsBands, height);
            std::vector<double> energy(bands);
            std::vector<float> maxField(bands);

            parallel(bands, [&](const std::size_t band) {
                double bandEnergy = 0.0;
                float bandMax = 0.0F;
                for (std::size_t y = height * band / bands; y < height * (band + 1) / bands; ++y) {
                    const auto row = static_cast<std::ptrdiff_t>(y);
                    const float *ez = sim.fields.ez.row(row);
                    const float *hx = sim.fields.hx.row(row);
                    const float *hy = sim.fields.hy.row(row);

                    float rowEnergy = 0.0F; // float per row, double across rows: fast and accurate enough
                    for (std::size_t x = 0; x < sim.spec.width; ++x) {
                        rowEnergy += (ez[x] * ez[x]) + (hx[x] * hx[x]) + (hy[x] * hy[x]);
                        bandMax = std::max(bandMax, std::abs(ez[x]));
                    }
                    bandEnergy += static_cast<double>(rowEnergy);
                }
                energy[band] = bandEnergy;
                maxField[band] = bandMax;
            });

            stats.fieldEnergy = std::accumulate(energy.begin(), energy.end(), 0.0);
            stats.maxField = *std::ranges::max_element(maxField);
        }

        /// Side [cells] of the convergence blocks.
        std::size_t convergenceBlock(const GridSpec &spec) noexcept {
            const float cells = k_convergenceBlockWavelengths * Common::wavelength(spec.frequencyHz) / spec.dx;
            return std::max<std::size_t>(1, static_cast<std::size_t>(std::lround(cells)));
        }

        /**
         * @brief Sum of re^2 + im^2 of the phasor over blocks of block x block cells, row by row.
         *
         * @details Not normalized like phasorPower: only ratios between two windows are used.
         *          One task per row of blocks, so tasks never write the same block.
         */
        std::vector<float> blockPower(const Simulation &sim, const std::size_t block, const ParallelFn &parallel) {
            RF_SIM_PROFILE_FUNCTION();

            const std::size_t width = sim.spec.width;
            const std::size_t height = sim.spec.height;
            const std::size_t blocksX = (width + block - 1) / block;
            const std::size_t blocksY = (height + block - 1) / block;
            std::vector<double> sums(blocksX * blocksY, 0.0);

            parallel(blocksY, [&](const std::size_t by) {
                double *blockRow = sums.data() + (by * blocksX);
                for (std::size_t y = by * block; y < std::min(height, (by + 1) * block); ++y) {
                    const auto row = static_cast<std::ptrdiff_t>(y);
                    const float *re = sim.phasorRe.row(row);
                    const float *im = sim.phasorIm.row(row);
                    for (std::size_t bx = 0; bx < blocksX; ++bx) {
                        float sum = 0.0F;
                        for (std::size_t x = bx * block; x < std::min(width, (bx + 1) * block); ++x) {
                            sum += (re[x] * re[x]) + (im[x] * im[x]);
                        }
                        blockRow[bx] += static_cast<double>(sum);
                    }
                }
            });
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
          phasorIm(gridSpec.width, gridSpec.height) {
    }

    void runSerially(const std::size_t count, const std::function<void(std::size_t index)> &task) {
        for (std::size_t i = 0; i < count; ++i) {
            task(i);
        }
    }

    StepRegion wholeGridRegion(Simulation &sim) noexcept {
        const Rect all = wholeGrid(sim.fields);
        return {.fields = view(sim.fields), .originX = 0, .originY = 0, .cells = all, .owned = all, .mur = &sim.mur};
    }

    void timeStep(Simulation &sim, const StepRegion &region, const std::size_t step, const Kernels &kernels) {
        kernels.updateH(region.fields, sim.spec.courant, region.cells);
        captureBoundary(sim.spec, region);
        kernels.updateE(region.fields, region.cells);
        applyBoundary(sim.spec, region);
        injectSource(sim, region, step);
        samplePhasor(sim, region, step);
    }

    void solvePerTransmitter(const Model::Scene &scene,
                             SolverObserver &observer,
                             const FdtdConfig &config,
                             const AdvanceFn &advance,
                             const ParallelFn &parallel,
                             const ResultSink &sink,
                             Utils::ThreadPool &utility,
                             const std::size_t extraArraysPerCell) {
        const std::size_t arraysPerCell = k_arraysPerCell + extraArraysPerCell;
        checkMemory(scene, config, arraysPerCell);
        const auto &fp = scene.floorPlan();

        const auto solveOne = [&](std::size_t /*txIdx*/, const Model::Transmitter &tx, SolverObserver &obs) {
            auto sim = makeSimulation(fp, tx, config);
            const float calibration = calibrateFreeSpace(sim.spec, advance);
            const std::size_t smoothing = smoothingRadius(sim.spec, config);
            FdtdStats stats = makeStats(sim, calibration, smoothing, arraysPerCell);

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
                sampleField(sim, stats, parallel);

                RF_SIM_PROFILE_PLOT("FDTD field energy", stats.fieldEnergy);
                RF_SIM_PROFILE_PLOT("FDTD max |Ez|", stats.maxField);

                if (stats.stepsDone % window == 0) { // a phasor window has just ended
                    auto blocks = blockPower(sim, block, parallel);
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
