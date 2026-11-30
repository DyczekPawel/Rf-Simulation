#pragma once
#include "image_io.hpp"

#include <rf_sim/model/rgb.hpp>
#include <rf_sim/profiling.hpp>
#include <rf_sim/utils/thread_pool.hpp>

#include <exception>
#include <filesystem>
#include <future>
#include <ranges>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace RfSim::Io {
    /**
     * @brief Saves rendered results as "signal_tx<i>.png" on the utility pool, one file at a time.
     *
     * @details submit() waits for the previous file before queueing the next, so at most one image is pending.
     *          It may be called from the utility thread itself: with a single FIFO worker the previous write
     *          was queued before the task that calls submit(), so it has already finished and get() never
     *          waits on the thread it is running on.
     *          Save errors are collected instead of thrown; finish() returns both lists.
     */
    class AsyncResultWriter {
    public:
        /**
         * @param utility must outlive the writer.
         *
         * @throws std::filesystem::filesystem_error if outputDir cannot be created.
         */
        AsyncResultWriter(std::filesystem::path outputDir, Utils::ThreadPool &utility)
            : m_utility(utility),
              m_outputDir(std::move(outputDir)) {
            std::filesystem::create_directories(m_outputDir);
        }

        void submit(const size_t txIdx, Model::RgbImage &&image) {
            RF_SIM_PROFILE_FUNCTION();
            if (m_pending.valid()) m_pending.get();

            m_pending = m_utility.enqueue([this, txIdx, img = std::move(image)] {
                write(txIdx, img);
            });
        }

        /**
         * @brief Waits for the last file; call only after the last submit() has returned.
         *
         * @return Comma-separated saved file names and comma-separated save errors.
         */
        std::pair<std::string, std::string> finish() {
            RF_SIM_PROFILE_FUNCTION();
            if (m_pending.valid()) m_pending.get();

            const auto joinVector = [](const std::vector<std::string> &v) -> std::string {
                return v | std::views::join_with(std::string_view(", "))
                       | std::ranges::to<std::string>();
            };

            return {joinVector(m_filesSaved), joinVector(m_saveErrors)};
        }

        ~AsyncResultWriter() {
            if (m_pending.valid()) m_pending.wait();
        }

        AsyncResultWriter(const AsyncResultWriter &) = delete;
        AsyncResultWriter &operator=(const AsyncResultWriter &) = delete;

        AsyncResultWriter(AsyncResultWriter &&) = delete;
        AsyncResultWriter &operator=(AsyncResultWriter &&) = delete;

    private:
        void write(const size_t txIdx, const Model::RgbImage &image) {
            RF_SIM_PROFILE_FUNCTION();

            const auto filename = "signal_tx" + std::to_string(txIdx) + ".png";
            try {
                saveImage(m_outputDir / filename, image);
                m_filesSaved.push_back(filename);
            } catch (const std::exception &e) {
                m_saveErrors.push_back(filename + ": " + e.what());
            }
        }

        Utils::ThreadPool &m_utility;
        std::filesystem::path m_outputDir;
        std::vector<std::string> m_filesSaved;
        std::vector<std::string> m_saveErrors;
        std::future<void> m_pending;
    };
}
