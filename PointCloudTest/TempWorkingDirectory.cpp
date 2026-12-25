#include "pch.h"

// Runs the whole suite inside a fresh directory under the system temp directory, so that the files
// the tests write by bare name never land where the test executable was started from. The directory
// is removed afterwards, including whatever a failing test left behind.

#include <chrono>
#include <filesystem>
#include <random>
#include <string>
#include <system_error>

namespace {

class TempWorkingDirectory : public ::testing::Environment
{
public:
    void SetUp() override
    {
        std::error_code ec;
        previous = std::filesystem::current_path(ec);
        ASSERT_FALSE(ec) << ec.message();

        // ctest runs every test in its own process, possibly in parallel: the name has to be unique.
        const auto ticks = std::chrono::steady_clock::now().time_since_epoch().count();
        const auto name = "PointCloudTest_" + std::to_string(ticks) + "_" + std::to_string(std::random_device{}());
        const auto path = std::filesystem::temp_directory_path(ec) / name;
        ASSERT_FALSE(ec) << ec.message();
        ASSERT_TRUE(std::filesystem::create_directory(path, ec)) << path << ": " << ec.message();
        directory = path;
        std::filesystem::current_path(directory, ec);
        ASSERT_FALSE(ec) << ec.message();
    }

    void TearDown() override
    {
        if (directory.empty()) return;
        std::error_code ec;
        std::filesystem::current_path(previous, ec);
        std::filesystem::remove_all(directory, ec);
    }

private:
    std::filesystem::path previous;
    std::filesystem::path directory;
};

const auto* const tempWorkingDirectory = ::testing::AddGlobalTestEnvironment(new TempWorkingDirectory);

} // namespace
