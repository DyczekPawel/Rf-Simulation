#include <rf_sim/io/async_result_writer.hpp>
#include <rf_sim/io/image_io.hpp>
#include <rf_sim/utils/thread_pool.hpp>

#include <common/test_utils.hpp>

#include <filesystem>
#include <future>

#include <gtest/gtest.h>

namespace {
    using RfSim::Io::AsyncResultWriter;
    using RfSim::Io::loadImage;
    using RfSim::Model::Rgb;
    using RfSim::Model::RgbImage;
    using RfSim::Test::TempDir;
    using RfSim::Utils::ThreadPool;

    RgbImage makeImage(const Rgb color) {
        return RgbImage{3, 2, color};
    }

    class AsyncResultWriterTest : public ::testing::Test {
    protected:
        TempDir m_dir;
        ThreadPool m_utility{1, "Test utility"};
    };

    TEST_F(AsyncResultWriterTest, SavesImagesAndListsFileNames) {
        AsyncResultWriter writer{m_dir.path(), m_utility};
        writer.submit(0, makeImage({.r = 10, .g = 20, .b = 30}));
        writer.submit(1, makeImage({.r = 200, .g = 0, .b = 0}));

        const auto [written, errors] = writer.finish();

        EXPECT_EQ(written, "signal_tx0.png, signal_tx1.png");
        EXPECT_EQ(errors, "");

        const auto image0 = loadImage(m_dir.file("signal_tx0.png"));
        ASSERT_EQ(image0.width(), 3U);
        ASSERT_EQ(image0.height(), 2U);
        EXPECT_EQ((image0[2, 1]), (Rgb{.r = 10, .g = 20, .b = 30}));
        EXPECT_EQ((loadImage(m_dir.file("signal_tx1.png"))[0, 0]), (Rgb{.r = 200, .g = 0, .b = 0}));
    }

    TEST_F(AsyncResultWriterTest, CreatesMissingOutputDirectory) {
        const auto outputDir = m_dir.path() / "nested" / "out";

        const AsyncResultWriter writer{outputDir, m_utility};

        EXPECT_TRUE(std::filesystem::is_directory(outputDir));
    }

    TEST_F(AsyncResultWriterTest, FinishWithoutSubmitReturnsEmptyLists) {
        AsyncResultWriter writer{m_dir.path(), m_utility};

        const auto [written, errors] = writer.finish();

        EXPECT_EQ(written, "");
        EXPECT_EQ(errors, "");
    }

    TEST_F(AsyncResultWriterTest, CollectsSaveErrorsAndKeepsWriting) {
        // A directory in place of the target file makes saving tx0 fail.
        std::filesystem::create_directories(m_dir.file("signal_tx0.png"));

        AsyncResultWriter writer{m_dir.path(), m_utility};
        EXPECT_NO_THROW(writer.submit(0, makeImage({})));
        EXPECT_NO_THROW(writer.submit(1, makeImage({})));

        const auto [written, errors] = writer.finish();

        EXPECT_EQ(written, "signal_tx1.png");
        EXPECT_TRUE(errors.starts_with("signal_tx0.png: ")) << errors;
        EXPECT_TRUE(std::filesystem::is_regular_file(m_dir.file("signal_tx1.png")));
    }

    TEST_F(AsyncResultWriterTest, SubmitFromUtilityThreadDoesNotDeadlock) {
        // Same pattern as the solver: each submit() runs in a task on the utility thread,
        // and the next task is queued only after the previous one finished.
        AsyncResultWriter writer{m_dir.path(), m_utility};

        for (size_t txIdx = 0; txIdx < 3; ++txIdx) {
            auto task = m_utility.enqueue([&writer, txIdx] {
                writer.submit(txIdx, makeImage({}));
            });
            ASSERT_EQ(task.wait_for(std::chrono::seconds{10}), std::future_status::ready);
            task.get();
        }

        const auto [written, errors] = writer.finish();

        EXPECT_EQ(written, "signal_tx0.png, signal_tx1.png, signal_tx2.png");
        EXPECT_EQ(errors, "");
    }
}
