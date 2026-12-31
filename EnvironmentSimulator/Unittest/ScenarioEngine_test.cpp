#include <iostream>
#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <vector>
#include <stdexcept>
#include <array>
#include <cmath>
#include <set>
#include <algorithm>

#include "CommonMini.hpp"
#include "ScenarioEngine.hpp"
#include "ScenarioReader.hpp"
#include "ControllerUDPDriver.hpp"
#include "ControllerLooming.hpp"
#include "ControllerALKS_R157SM.hpp"
#include "ControllerInteractive.hpp"
#include "OSCParameterDistribution.hpp"
#include "OSCCondition.hpp"
#include "PedestrianSkeleton.hpp"
#include "PedestrianWalkClip.hpp"
#include "OSCGlobalAction.hpp"
#include "pugixml.hpp"
#include "simple_expr.h"

#if defined(_USE_OSI) && _RUN_OSI_TESTS
#include "playerbase.hpp"
#include <google/protobuf/io/coded_stream.h>
#include <chrono>
#include <regex>
#include <tuple>

#if __has_include(<filesystem>)
#include <filesystem>
namespace fs = std::filesystem;
#elif __has_include(<experimental/filesystem>)
#include <experimental/filesystem>
namespace fs = std::experimental::filesystem;
#else
#error "Missing <filesystem> header"
#endif
#endif

using namespace roadmanager;
using namespace scenarioengine;

#define TRIG_ERR_MARGIN 0.001

static void scenario_step(ScenarioEngine* scenario_engine, double dt)
{
    DirtyBits::SetReadFront();

    scenario_engine->step(dt);
    scenario_engine->prepareGroundTruth(dt);

    scenario_engine->SwapAndClearDirtyBits();
    DirtyBits::SetReadBack();
}

#if defined(_USE_OSI) && _RUN_OSI_TESTS
class OSIFileTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        directory_ = fs::current_path();
        scenario_  = "../../../resources/xosc/cut-in_simple.xosc";
        for (const auto* filename : {"gt.osi", "gt_my_file.osi"})
        {
            if (fs::exists(filename))
            {
                ASSERT_TRUE(fs::is_regular_file(filename)) << filename;
                ASSERT_TRUE(fs::remove(filename)) << filename;
            }
        }
        for (const auto& entry : fs::directory_iterator(directory_))
        {
            if (entry.path().extension() == ".osi")
            {
                existing_traces_.insert(entry.path());
            }
        }
        ASSERT_TRUE(fs::exists(scenario_));
    }

    void TearDown() override
    {
        for (const auto& path : GetTraces())
        {
            EXPECT_TRUE(fs::remove(path)) << path;
        }
    }

    std::vector<fs::path> GetTraces() const
    {
        std::vector<fs::path> traces;
        for (const auto& entry : fs::directory_iterator(directory_))
        {
            if (entry.path().extension() == ".osi" && existing_traces_.count(entry.path()) == 0)
            {
                traces.push_back(entry.path());
            }
        }
        return traces;
    }

    std::set<fs::path> existing_traces_;
    fs::path           directory_;
    std::string        scenario_;
};

class OSIFileOptionsTest : public OSIFileTest, public ::testing::WithParamInterface<std::tuple<int, int>>
{
};

TEST_P(OSIFileOptionsTest, FilenameCombinations)
{
    // File: absent, bare, explicit. Suffix also covers relative/absolute paths and a directory without a suffix.
    const int                file_mode   = std::get<0>(GetParam());
    const int                suffix_mode = std::get<1>(GetParam());
    std::vector<std::string> args        = {"esmini", "--osc", scenario_, "--headless", "--disable_log"};
    if (file_mode != 0)
    {
        args.push_back("--osi_file");
        if (file_mode == 2)
        {
            args.push_back("gt.osi");
        }
    }
    if (suffix_mode > 0)
    {
        args.push_back("--osi_file_suffix");
        switch (suffix_mode)
        {
            case 1:
                args.push_back("my_file");
                break;
            case 2:
                args.push_back("./my_file");
                break;
            case 3:
                args.push_back((directory_ / "my_file").string());
                break;
            case 4:
                args.push_back("./");
                break;
        }
    }
    std::vector<char*> argv;
    for (auto& arg : args)
    {
        argv.push_back(&arg[0]);
    }
    {
        ScenarioPlayer player(static_cast<int>(argv.size()), argv.data());
        ASSERT_EQ(player.Init(), 0);
        player.Frame(0.01);
        player.Frame(0.01);
    }

    const auto traces = GetTraces();
    if (file_mode == 0 && suffix_mode == 0)
    {
        EXPECT_TRUE(traces.empty());
        return;
    }
    ASSERT_EQ(traces.size(), 1u);
    EXPECT_GT(fs::file_size(traces[0]), 0u);
    const std::string suffix = suffix_mode >= 1 && suffix_mode <= 3 ? "_my_file" : "";
    EXPECT_EQ(traces[0].parent_path(), directory_);
    if (file_mode == 2)
    {
        EXPECT_EQ(traces[0].filename().string(), "gt" + suffix + ".osi");
    }
    else
    {
        EXPECT_TRUE(std::regex_match(traces[0].filename().string(), std::regex("[0-9]{8}T[0-9]{6}Z_gt_[0-9]+_[0-9]+_3" + suffix + "\\.osi")));
    }
}

// File: 0=absent, 1=bare, 2=explicit; suffix: 0=absent, 1=named, 2=relative, 3=absolute, 4=directory.
INSTANTIATE_TEST_SUITE_P(OSIFileOptions, OSIFileOptionsTest, ::testing::Combine(::testing::Range(0, 3), ::testing::Range(0, 5)));

class OSIBareFileOptionTest : public OSIFileTest
{
protected:
    void RunWithBareOption(const char* option)
    {
        // scenario_ comes from OSIFileTest fixture
        std::vector<std::string> args = {"esmini", "--osc", scenario_, "--headless", "--disable_log", option};
        std::vector<char*>       argv;
        for (auto& arg : args)
        {
            argv.push_back(&arg[0]);
        }
        ScenarioPlayer player(static_cast<int>(argv.size()), argv.data());
        ASSERT_EQ(player.Init(), 0);
        // Traffic commands are only written when scenario actions start.
        for (int step = 0; step < 10 && !player.IsQuitRequested(); ++step)
        {
            player.Frame(1.0);
        }
    }
};

MATCHER_P(HasDefaultTraceFilename, type, "")
{
    const std::regex pattern("[0-9]{8}T[0-9]{6}Z_" + std::string(type) + "_[0-9]+_[0-9]+_[1-9][0-9]*\\.osi");
    return std::regex_match(arg.filename().string(), pattern);
}

TEST_F(OSIBareFileOptionTest, AllTraces)
{
    ASSERT_NO_FATAL_FAILURE(RunWithBareOption("--osi_files"));
    // Require exactly one default GT filename and one default TC filename, in either directory iteration order.
    EXPECT_THAT(GetTraces(), ::testing::UnorderedElementsAre(HasDefaultTraceFilename("gt"), HasDefaultTraceFilename("tc")));
}

TEST_F(OSIBareFileOptionTest, TrafficCommand)
{
    ASSERT_NO_FATAL_FAILURE(RunWithBareOption("--osi_tc_file"));
    // Require exactly one trace, and check that its filename matches the default TC pattern.
    EXPECT_THAT(GetTraces(), ::testing::ElementsAre(HasDefaultTraceFilename("tc")));
}

// GetParam() selects compression. Output files are removed by TearDown().
class OSITraceWriterTest : public ::testing::TestWithParam<bool>
{
protected:
    void SetUp() override
    {
        directory_ = fs::current_path();
        ASSERT_FALSE(fs::exists(directory_ / "missing"));
        for (const auto* filename : {"20261027T120000Z_gt_370_3150_0.osi",
                                     "20261027T120000Z_tc_370_3150_0.osi",
                                     "20261027T120000Z_gt_370_3150_2.osi",
                                     "20261027T120000Z_tc_370_3150_3.osi",
                                     "20261027T120000Z_gt_370_3150_0_first.osi",
                                     "20261027T120000Z_tc_370_3150_0_second.osi",
                                     "20261027T120000Z_gt_370_3150_1_first.osi",
                                     "20261027T120000Z_tc_370_3150_2_second.osi"})
        {
            const auto path = directory_ / filename;
            if (fs::exists(path))
            {
                ASSERT_TRUE(fs::is_regular_file(path)) << path;
                ASSERT_TRUE(fs::remove(path)) << path;
            }
            output_files_.push_back(path);
        }
    }

    void TearDown() override
    {
        for (const auto& path : output_files_)
        {
            if (fs::exists(path))
            {
                EXPECT_TRUE(fs::remove(path)) << path;
            }
        }
    }

    void ExpectMessages(const fs::path& path, bool compressed, const std::vector<std::string>& messages)
    {
        // Check the file format and exact payload bytes, not OSI message semantics.
        // The writer accepts arbitrary serialized bytes, so real protobuf messages are unnecessary here.
        std::ifstream file(path.string(), std::ios::binary);
        ASSERT_TRUE(file.good());
        google::protobuf::io::IstreamInputStream               raw_input(&file);
        std::unique_ptr<google::protobuf::io::GzipInputStream> gzip_input;
        google::protobuf::io::ZeroCopyInputStream*             input = &raw_input;
        if (compressed)
        {
            // Decompress before reading the same size-prefixed records used by uncompressed files.
            gzip_input = std::make_unique<google::protobuf::io::GzipInputStream>(&raw_input);
            input      = gzip_input.get();
        }
        google::protobuf::io::CodedInputStream coded_input(input);
        for (const auto& expected : messages)
        {
            // Each record is [unsigned int payload length][that many payload bytes].
            unsigned int size = 0;
            ASSERT_TRUE(coded_input.ReadRaw(&size, sizeof(size)));
            ASSERT_EQ(size, expected.size());
            std::string message(size, '\0');
            if (size > 0)
            {
                ASSERT_TRUE(coded_input.ReadRaw(&message[0], static_cast<int>(size)));
            }
            EXPECT_EQ(message, expected);
        }
        unsigned int size = 0;
        // There must not be another record after the expected messages.
        EXPECT_FALSE(coded_input.ReadRaw(&size, sizeof(size)));
    }

    fs::path              directory_;
    std::vector<fs::path> output_files_;
};

TEST_P(OSITraceWriterTest, IndependentFilesAndFinalization)
{
    // The "_0" field is a placeholder that Close() replaces with this file's frame count.
    const fs::path    gt_path = directory_ / "20261027T120000Z_gt_370_3150_0.osi";
    const fs::path    tc_path = directory_ / "20261027T120000Z_tc_370_3150_0.osi";
    const std::string gt_message("ground\0truth", 12);  // Embedded NUL detects accidental C-string truncation.
    {
        OSITraceWriter gt_writer;
        OSITraceWriter tc_writer;
        ASSERT_TRUE(gt_writer.Open(gt_path.string(), true, GetParam()));
        ASSERT_TRUE(gt_writer.Write(gt_message));
        // Open and interleave a second writer to expose accidentally shared file/compression state.
        ASSERT_TRUE(tc_writer.Open(tc_path.string(), true, GetParam()));
        ASSERT_TRUE(tc_writer.Write("command1"));
        ASSERT_TRUE(gt_writer.Write("groundtruth2"));
        ASSERT_TRUE(gt_writer.Flush());
        ASSERT_TRUE(tc_writer.Flush());
        // Closing GT must not close TC or prevent further TC writes.
        ASSERT_TRUE(gt_writer.Close());
        EXPECT_FALSE(gt_writer.IsOpen());
        EXPECT_TRUE(tc_writer.IsOpen());
        ASSERT_TRUE(tc_writer.Write("command2"));
        ASSERT_TRUE(tc_writer.Write("command3"));
    }
    // TC was not explicitly closed: its destructor must finalize compression and rename the file.
    // The separate counts (GT=2, TC=3) and payload checks detect mixed counters or output streams.
    EXPECT_FALSE(fs::exists(gt_path));
    EXPECT_FALSE(fs::exists(tc_path));
    ExpectMessages(directory_ / "20261027T120000Z_gt_370_3150_2.osi", GetParam(), {gt_message, "groundtruth2"});
    ExpectMessages(directory_ / "20261027T120000Z_tc_370_3150_3.osi", GetParam(), {"command1", "command2", "command3"});
}

TEST_P(OSITraceWriterTest, ReopenResetsStateAndRecoversFromOpenFailure)
{
    OSITraceWriter writer;
    // A missing parent directory forces Open() to fail; the same writer must remain reusable.
    ASSERT_FALSE(writer.Open((directory_ / "missing" / "trace.osi").string(), false, GetParam()));
    ASSERT_TRUE(writer.Open((directory_ / "20261027T120000Z_gt_370_3150_0_first.osi").string(), true, GetParam()));
    ASSERT_TRUE(writer.Write("first"));
    // Reopening must finalize the first file, reset the frame count, and switch compression mode.
    // !GetParam() exercises both compressed -> plain and plain -> compressed across the two runs.
    ASSERT_TRUE(writer.Open((directory_ / "20261027T120000Z_tc_370_3150_0_second.osi").string(), true, !GetParam()));
    ASSERT_TRUE(writer.Write("second"));
    ASSERT_TRUE(writer.Write("third"));
    ASSERT_TRUE(writer.Close());
    ASSERT_TRUE(writer.Close());  // Repeated close must succeed without another rename/finalization.
    // Both files must retain their own payloads, compression mode, frame count, and filename suffix.
    ExpectMessages(directory_ / "20261027T120000Z_gt_370_3150_1_first.osi", GetParam(), {"first"});
    ExpectMessages(directory_ / "20261027T120000Z_tc_370_3150_2_second.osi", !GetParam(), {"second", "third"});
}

// Run both test bodies with GetParam()=false and true: four test cases in total.
INSTANTIATE_TEST_SUITE_P(OSITraceWriter, OSITraceWriterTest, ::testing::Bool());
#endif

TEST(DistanceTest, CalcDistanceVariations)
{
    double dist = 0.0;
    Position::GetOpenDrive()->LoadOpenDriveFile("../../../resources/xodr/curve_r100.xodr");
    OpenDrive* odr = Position::GetOpenDrive();

    ASSERT_NE(odr, nullptr);
    EXPECT_EQ(odr->GetNumOfRoads(), 1);

    Position pos0 = Position(0, -1, 400.0, 0);
    pos0.SetHeading(0.0);

    // another point some meters ahead, still on the same straight segment
    Position pos1 = Position(0, -1, 410.0, 0);
    pos1.SetHeading(0.0);
    ASSERT_EQ(pos0.Distance(&pos1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, dist), 0);
    EXPECT_NEAR(dist, 10.0, 1e-5);

    // same point but measure now in road coordinates
    Vehicle obj0;
    obj0.boundingbox_.center_     = {1.0, 0.0, 0.0};
    obj0.boundingbox_.dimensions_ = {2.0, 2.0, 2.0};
    obj0.pos_                     = pos0;

    Vehicle obj1;
    obj1.pos_                     = pos1;
    obj1.boundingbox_.center_     = {1.0, 0.0, 0.0};
    obj1.boundingbox_.dimensions_ = {2.0, 2.0, 2.0};

    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, true, dist), 0);
    EXPECT_NEAR(dist, 8.0, 1e-5);

    // Modify boundingbox center
    obj1.boundingbox_.center_ = {1.5, 0.0, 0.0};
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, true, dist), 0);
    EXPECT_NEAR(dist, 8.5, 1e-5);

    // Move object to curve
    obj0.pos_.SetLanePos(0, -1, 510.0, 0.0);
    obj1.pos_.SetLanePos(0, -1, 550.0, 2.5);

    // ref point to ref point (no freespace)
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, dist), 0);
    EXPECT_NEAR(dist, 40.0, 1e-5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, false, dist), 0);
    EXPECT_NEAR(dist, 2.5, 1e-5);

    // freespace
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, true, dist), 0);
    EXPECT_NEAR(dist, 38.510726, 1e-5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, true, dist), 0);
    EXPECT_NEAR(dist, 0.468766, 1e-5);

    // freespace with overlap
    obj0.pos_.SetMode(Position::PosModeType::UPDATE,
                      Position::PosMode::Z_REL | Position::PosMode::H_REL | Position::PosMode::P_REL | Position::PosMode::R_REL);
    obj0.pos_.SetLanePos(0, -1, 549.0, 0.0);
    obj0.pos_.SetMode(Position::PosModeType::UPDATE,
                      Position::PosMode::Z_REL | Position::PosMode::H_REL | Position::PosMode::P_REL | Position::PosMode::R_REL);
    obj1.pos_.SetLanePos(0, -1, 550.0, 0.0);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, true, dist), 0);
    EXPECT_NEAR(dist, 0.0, 1e-5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, true, dist), 0);
    EXPECT_NEAR(dist, 0.0, 1e-5);

    // Create a lateral gap
    obj1.pos_.SetLanePos(0, -1, 550.0, 2.5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, false, dist), 0);
    EXPECT_NEAR(dist, 2.5, 1e-5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, true, dist), 0);
    EXPECT_NEAR(dist, 0.4687658, 1e-5);

    // Move to straight segment and do same measurement
    obj0.pos_.SetLanePos(0, -1, 50.0, 0.0);
    obj1.pos_.SetLanePos(0, -1, 51.0, 2.5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, false, dist), 0);
    EXPECT_NEAR(dist, 2.5, 1e-5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, true, dist), 0);
    EXPECT_NEAR(dist, 0.5, 1e-5);

    // Move second object behind first one
    obj0.pos_.SetLanePos(0, -1, 50.0, 0.0);
    obj1.pos_.SetLanePos(0, -1, 49.0, 2.5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, false, dist), 0);
    EXPECT_NEAR(dist, 2.5, 1e-5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, true, dist), 0);
    EXPECT_NEAR(dist, 0.5, 1e-5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, dist), 0);
    EXPECT_NEAR(dist, -1.0, 1e-5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, true, dist), 0);
    EXPECT_NEAR(dist, 0.0, 1e-5);

    // Move to other side of road, sign of relative distances should be the same
    obj0.pos_.SetLanePos(0, 1, 49.0, 0.0);
    obj0.pos_.SetHeadingRelative(M_PI);
    obj1.pos_.SetLanePos(0, 1, 50.0, -2.5);
    obj1.pos_.SetHeadingRelative(M_PI);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, false, dist), 0);
    EXPECT_NEAR(dist, -2.5, 1e-5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, true, dist), 0);
    EXPECT_NEAR(dist, -0.5, 1e-5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, dist), 0);
    EXPECT_NEAR(dist, -1.0, 1e-5);
    ASSERT_EQ(obj0.Distance(&obj1, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, true, dist), 0);
    EXPECT_NEAR(dist, 0.0, 1e-5);
}

TEST(DistanceTest, CalcDistancePoint)
{
    Position::GetOpenDrive()->LoadOpenDriveFile("../../../resources/xodr/curve_r100.xodr");
    OpenDrive* odr = Position::GetOpenDrive();

    ASSERT_NE(odr, nullptr);
    EXPECT_EQ(odr->GetNumOfRoads(), 1);

    Position pos0 = Position(0, -1, 400.0, 0);
    pos0.SetHeading(0.0);

    Vehicle obj0;
    obj0.boundingbox_.center_     = {1.0, 0.0, 0.0};
    obj0.boundingbox_.dimensions_ = {2.0, 2.0, 2.0};
    obj0.pos_                     = pos0;

    // Measure from X, Y point to object in road coordinates
    double latDist  = 0.0;
    double longDist = 0.0;

    Position pointPos = pos0;
    pointPos.SetInertiaPos(pos0.GetX() + 20.0, pos0.GetY(), 0.0);
    ASSERT_EQ(obj0.FreeSpaceDistancePointRoadLane(pointPos, &latDist, &longDist, CoordinateSystem::CS_ROAD), 0);
    EXPECT_NEAR(longDist, 18.0, 1e-5);

    pointPos.SetInertiaPos(pos0.GetX() - 20.0, pos0.GetY(), 0.0);
    ASSERT_EQ(obj0.FreeSpaceDistancePointRoadLane(pointPos, &latDist, &longDist, CoordinateSystem::CS_ROAD), 0);
    EXPECT_NEAR(longDist, -20.0, 1e-5);

    obj0.boundingbox_.dimensions_ = {2.0, 5.0, 2.0};
    ASSERT_EQ(obj0.FreeSpaceDistancePointRoadLane(pointPos, &latDist, &longDist, CoordinateSystem::CS_ROAD), 0);
    EXPECT_NEAR(longDist, -18.5, 1e-5);

    obj0.boundingbox_.center_ = {2.0, 4.0, 0.0};
    ASSERT_EQ(obj0.FreeSpaceDistancePointRoadLane(pointPos, &latDist, &longDist, CoordinateSystem::CS_ROAD), 0);
    EXPECT_NEAR(longDist, -19.5, 1e-5);

    obj0.boundingbox_.center_ = {2.0, 4.0, 0.0};
    const Position tmpPos(0, 600, obj0.pos_.GetT());
    EXPECT_NEAR(tmpPos.GetX(), 585.438756, 1e-5);
    EXPECT_NEAR(tmpPos.GetY(), 45.140405, 1e-5);
    ASSERT_EQ(obj0.FreeSpaceDistancePointRoadLane(tmpPos, &latDist, &longDist, CoordinateSystem::CS_ROAD), 0);
    EXPECT_NEAR(longDist, 195.5, 1e-5);
    EXPECT_NEAR(latDist, -3.0, 1e-5);

    double dist = 0.0;
    ASSERT_EQ(obj0.Distance(tmpPos, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, true, dist), 0);
    EXPECT_NEAR(dist, longDist, 1e-5);
    ASSERT_EQ(obj0.Distance(tmpPos, CoordinateSystem::CS_LANE, RelativeDistanceType::REL_DIST_LATERAL, true, dist), 0);
    EXPECT_NEAR(dist, latDist, 1e-5);
    ASSERT_EQ(obj0.Distance(tmpPos, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, dist), 0);
    EXPECT_NEAR(dist, 200.0, 1e-5);
    ASSERT_EQ(obj0.Distance(tmpPos, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LATERAL, false, dist), 0);
    EXPECT_NEAR(dist, 0.0, 1e-5);
    EXPECT_EQ(obj0.Distance(tmpPos, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, dist, 100.0), -1);
    EXPECT_EQ(tmpPos.GetTrackId(), 0);
    EXPECT_DOUBLE_EQ(tmpPos.GetS(), 600.0);
    EXPECT_DOUBLE_EQ(tmpPos.GetT(), obj0.pos_.GetT());
}

TEST(DistanceTest, CalcDistancePointPreservesRoadIdentity)
{
    ASSERT_TRUE(Position::LoadOpenDriveFromXMLString(R"(
        <OpenDRIVE>
            <header revMajor="1" revMinor="4"/>
            <road name="first" length="100" id="1" junction="-1">
                <planView><geometry s="0" x="0" y="0" hdg="0" length="100"><line/></geometry></planView>
                <lanes><laneSection s="0">
                    <center><lane id="0" type="none" level="false"/></center>
                    <right><lane id="-1" type="driving" level="false">
                        <width sOffset="0" a="4" b="0" c="0" d="0"/>
                    </lane></right>
                </laneSection></lanes>
            </road>
            <road name="second" length="100" id="2" junction="-1">
                <planView><geometry s="0" x="0" y="0" hdg="0" length="100"><line/></geometry></planView>
                <lanes><laneSection s="0">
                    <center><lane id="0" type="none" level="false"/></center>
                    <right><lane id="-1" type="driving" level="false">
                        <width sOffset="0" a="4" b="0" c="0" d="0"/>
                    </lane></right>
                </laneSection></lanes>
            </road>
        </OpenDRIVE>)"));

    Vehicle obj;
    obj.pos_.SetLanePos(1, -1, 20.0, 0.0);
    obj.boundingbox_.center_     = {1.0, 0.0, 0.0};
    obj.boundingbox_.dimensions_ = {2.0, 2.0, 2.0};
    const Position target(2, -1, 30.0, 0.0);

    double latDist  = 0.0;
    double longDist = 0.0;
    double dist     = 0.0;
    EXPECT_EQ(obj.FreeSpaceDistancePointRoadLane(target, &latDist, &longDist, CoordinateSystem::CS_ROAD), -1);
    EXPECT_EQ(obj.Distance(target, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, true, dist), -1);
    EXPECT_EQ(obj.Distance(target, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, dist), -1);
    ASSERT_EQ(obj.Distance(target, CoordinateSystem::CS_ENTITY, RelativeDistanceType::REL_DIST_LONGITUDINAL, true, dist), 0);
    EXPECT_NEAR(dist, 8.0, 1e-5);
    ASSERT_EQ(obj.Distance(target, CoordinateSystem::CS_ENTITY, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, dist), 0);
    EXPECT_NEAR(dist, 10.0, 1e-5);
    EXPECT_EQ(target.GetTrackId(), 2);
    EXPECT_DOUBLE_EQ(target.GetS(), 30.0);
    EXPECT_DOUBLE_EQ(target.GetT(), -2.0);
}

TEST(DistanceTest, CalcDistancePointAcrossIntersection)
{
    Position::GetOpenDrive()->LoadOpenDriveFile("../../../resources/xodr/fabriksgatan.xodr");
    OpenDrive* odr = Position::GetOpenDrive();

    ASSERT_NE(odr, nullptr);
    EXPECT_EQ(odr->GetNumOfRoads(), 16);

    Position pos0 = Position(0, 1, 10.0, 0);
    pos0.SetHeading(0.0);

    Vehicle obj0;
    obj0.boundingbox_.center_     = {1.0, 0.0, 0.0};
    obj0.boundingbox_.dimensions_ = {2.0, 2.0, 2.0};
    obj0.pos_                     = pos0;

    // another point some meters ahead, still on the same straight segment
    Position pos1 = Position(2, 1, 290.0, 0);

    // Measure from X, Y point to object in road coordinates
    double latDist  = 0.0;
    double longDist = 0.0;

    ASSERT_EQ(obj0.FreeSpaceDistancePointRoadLane(pos1, &latDist, &longDist, CoordinateSystem::CS_ROAD), 0);
    EXPECT_NEAR(longDist, -38.5861, 1e-3);
    EXPECT_NEAR(latDist, -0.2212, 1e-3);
}

TEST(DistanceTest, CalcEntityDistanceFreespace)
{
    Position::GetOpenDrive()->LoadOpenDriveFile("../../../resources/xodr/straight_500m.xodr");
    OpenDrive* odr = Position::GetOpenDrive();

    ASSERT_NE(odr, nullptr);
    EXPECT_EQ(odr->GetNumOfRoads(), 1);

    Vehicle obj0;
    obj0.boundingbox_.center_     = {1.5, 0.0, 0.0};
    obj0.boundingbox_.dimensions_ = {2.0, 5.0, 2.0};
    obj0.pos_.SetLanePos(1, -1, 20.0, 0);
    obj0.pos_.SetHeading(0.0);

    Vehicle obj1;
    obj1.boundingbox_.center_     = {1.5, 0.0, 0.0};
    obj1.boundingbox_.dimensions_ = {2.0, 5.0, 2.0};
    obj1.pos_.SetLanePos(1, -1, 30.0, 0);
    obj1.pos_.SetHeading(0.0);

    // Measure from X, Y point to object in cartesian coordinates
    double latDist  = 0.0;
    double longDist = 0.0;
    double dist     = 0.0;
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, 0, 0), false);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, &latDist, &longDist), false);
    EXPECT_NEAR(latDist, 0.0, 1e-5);
    EXPECT_NEAR(longDist, 5.0, 1e-5);
    EXPECT_NEAR(dist = obj0.FreeSpaceDistance(&obj1, &latDist, &longDist), 5.0, 1e-3);

    obj1.pos_.SetLanePos(1, -1, 15.1, 1.9);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, 0, 0), true);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, &latDist, &longDist), true);
    EXPECT_NEAR(latDist, 0.0, 1e-5);
    EXPECT_NEAR(longDist, 0.0, 1e-5);
    EXPECT_NEAR(dist = obj0.FreeSpaceDistance(&obj1, &latDist, &longDist), 0.0, 1e-3);

    obj1.pos_.SetLanePos(1, -1, 15.1, 2.9);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, 0, 0), false);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, &latDist, &longDist), false);
    EXPECT_NEAR(latDist, 0.9, 1e-5);
    EXPECT_NEAR(longDist, 0.0, 1e-5);
    EXPECT_NEAR(dist = obj0.FreeSpaceDistance(&obj1, &latDist, &longDist), 0.9, 1e-3);

    obj1.pos_.SetLanePos(1, -1, 10.0, 0.0);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, 0, 0), false);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, &latDist, &longDist), false);
    EXPECT_NEAR(latDist, 0.0, 1e-5);
    EXPECT_NEAR(longDist, -5.0, 1e-5);
    EXPECT_NEAR(dist = obj0.FreeSpaceDistance(&obj1, &latDist, &longDist), 5.0, 1e-3);

    obj1.pos_.SetLanePos(1, -1, 10.0, 0.0);
    obj1.pos_.SetHeadingRelative(M_PI);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, 0, 0), false);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, &latDist, &longDist), false);
    EXPECT_NEAR(latDist, 0.0, 1e-5);
    EXPECT_NEAR(longDist, -8.0, 1e-5);
    EXPECT_NEAR(dist = obj0.FreeSpaceDistance(&obj1, &latDist, &longDist), 8.0, 1e-3);

    obj1.pos_.SetLanePos(1, -1, 30.0, 5.0);
    obj1.pos_.SetHeadingRelative(0.5);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, 0, 0), false);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, &latDist, &longDist), false);
    EXPECT_NEAR(latDist, 2.64299, 1e-5);
    EXPECT_NEAR(longDist, 4.64299, 1e-5);
    EXPECT_NEAR(dist = obj0.FreeSpaceDistance(&obj1, &latDist, &longDist), 6.183198, 1e-3);

    obj1.pos_.SetHeadingRelative(-0.5);
    EXPECT_EQ(obj0.CollisionAndRelativeDistLatLong(&obj1, &latDist, &longDist), false);
    EXPECT_NEAR(latDist, 1.204715, 1e-5);
    EXPECT_NEAR(longDist, 4.64299, 1e-5);
    EXPECT_NEAR(dist = obj0.FreeSpaceDistance(&obj1, &latDist, &longDist), 5.876278, 1e-3);
}

TEST(DistanceTest, DistanceWithTrailers)
{
    double dt       = 0.1;
    double distance = LARGE_NUMBER;

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/distance_with_trailers.xosc");

    ASSERT_NE(se, nullptr);
    EXPECT_EQ(se->entities_.object_.size(), 7);

    // initialize
    scenario_step(se, 0.0);

    ASSERT_EQ(se->entities_.object_[2]->GetType(), Object::Type::VEHICLE);
    ASSERT_EQ(se->entities_.object_[0]->GetType(), Object::Type::VEHICLE);
    ASSERT_EQ(se->entities_.object_[6]->GetType(), Object::Type::VEHICLE);
    ASSERT_EQ(se->entities_.object_[3]->GetType(), Object::Type::VEHICLE);

    Vehicle* car1            = static_cast<Vehicle*>(se->entities_.object_[2]);
    Vehicle* truck1          = static_cast<Vehicle*>(se->entities_.object_[0]);
    Vehicle* car2            = static_cast<Vehicle*>(se->entities_.object_[6]);
    Vehicle* truck2          = static_cast<Vehicle*>(se->entities_.object_[3]);
    Vehicle* truck2_trailer2 = static_cast<Vehicle*>(se->entities_.object_[5]);

    // first check some reference point distance variants

    // euclidian reference point distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, false, distance);
    EXPECT_NEAR(distance, 68.887, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, false, distance);
    EXPECT_NEAR(distance, 68.887, 1e-3);

    // longitudinal reference point distance, in entity coordinate system, between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, false, distance);
    EXPECT_NEAR(distance, 66.230, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, false, distance);
    EXPECT_NEAR(distance, 67.207, 1e-3);

    // longitudinal road reference point distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ROAD, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, false, distance);
    EXPECT_NEAR(distance, 70.0, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ROAD, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, false, distance);
    EXPECT_NEAR(distance, 70.0, 1e-3);

    // longitudinal lane reference point distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_LANE, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, false, distance);
    EXPECT_NEAR(distance, 70.0, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_LANE, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, false, distance);
    EXPECT_NEAR(distance, 70.0, 1e-3);

    // lateral road reference point distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ROAD, roadmanager::RelativeDistanceType::REL_DIST_LATERAL, false, distance);
    EXPECT_NEAR(distance, -3.07, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ROAD, roadmanager::RelativeDistanceType::REL_DIST_LATERAL, false, distance);
    EXPECT_NEAR(distance, 3.07, 1e-3);

    // lateral lane reference point distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_LANE, roadmanager::RelativeDistanceType::REL_DIST_LATERAL, false, distance);
    EXPECT_NEAR(distance, -3.07, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_LANE, roadmanager::RelativeDistanceType::REL_DIST_LATERAL, false, distance);
    EXPECT_NEAR(distance, 3.07, 1e-3);

    // then check some freespace variants

    // euclidian freespace distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 59.6319, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 59.6319, 1e-3);

    // longitudinal freespace distance, in entity coordinate system, between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 57.2550, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 58.2370, 1e-3);

    // longitudinal road freespace distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ROAD, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 60.9302, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ROAD, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 60.9302, 1e-3);

    // longitudinal lane freespace distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_LANE, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 60.9302, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_LANE, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 60.9302, 1e-3);

    // lateral road freespace distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ROAD, roadmanager::RelativeDistanceType::REL_DIST_LATERAL, true, distance);
    EXPECT_NEAR(distance, -0.692, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ROAD, roadmanager::RelativeDistanceType::REL_DIST_LATERAL, true, distance);
    EXPECT_NEAR(distance, 0.692, 1e-3);

    // lateral lane freespace distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_LANE, roadmanager::RelativeDistanceType::REL_DIST_LATERAL, true, distance);
    EXPECT_NEAR(distance, -0.692, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_LANE, roadmanager::RelativeDistanceType::REL_DIST_LATERAL, true, distance);
    EXPECT_NEAR(distance, 0.692, 1e-3);

    // move forward in time a bit
    while (se->getSimulationTime() < 1.2 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(car1->pos_.GetX(), 513.193, 1e-3);
    EXPECT_NEAR(car1->pos_.GetY(), 2.423, 1e-3);

    // euclidian freespace distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 24.3254, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 24.3254, 1e-3);

    // longitudinal freespace distance, in entity coordinate system, between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 24.3250, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 24.1240, 1e-3);

    // move forward until car1 is very close to truck1
    while (se->getSimulationTime() < 2.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(car1->pos_.GetX(), 489.205, 1e-3);
    EXPECT_NEAR(car1->pos_.GetY(), 1.535, 1e-3);

    // euclidian freespace distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 0.8050, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 0.8050, 1e-3);

    // longitudinal freespace distance, in entity coordinate system, between car1 and truck1, should now be same since straight road segment
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 0.2349, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 0.2349, 1e-3);

    // move forward until car1 is overlapping truck1 longitudinally
    while (se->getSimulationTime() < 2.1 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // euclidian freespace distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 0.7700, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 0.7700, 1e-3);

    // longitudinal freespace distance, in entity coordinate system, between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 0.0, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 0.0, 1e-3);

    // move forward until car1 is behind truck1 longitudinally
    while (se->getSimulationTime() < 2.7 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // euclidian freespace distance between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, -1.7937, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, -1.7937, 1e-3);

    // longitudinal freespace distance, in entity coordinate system, between car1 and truck1
    car1->Distance(truck1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, -1.6200, 1e-3);
    truck1->Distance(car1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, -1.6200, 1e-3);

    // move forward until car2 is close to truck2 longitudinally
    while (se->getSimulationTime() < 3.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // euclidian freespace distance between car2 and truck2
    car2->Distance(truck2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 1.0500, 1e-3);
    truck2->Distance(car2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 1.0500, 1e-3);

    // longitudinal freespace distance, in entity coordinate system, between car2 and truck2
    // image: https://drive.google.com/file/d/12FFP8DBfNpJgCpjdIpk7_kbd6xczWy79/view?usp=sharing
    car2->Distance(truck2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 0.4782, 1e-3);
    truck2->Distance(car2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 0.8017, 1e-3);

    // move forward until car2 is overlapping truck2 longitudinally, and close laterally at corner of trailer
    while (se->getSimulationTime() < 3.2 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // euclidian freespace distance between car2 and truck2
    car2->Distance(truck2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 0.6629, 1e-3);
    truck2->Distance(car2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 0.6629, 1e-3);

    // longitudinal freespace distance, in entity coordinate system, between car2 and truck2
    car2->Distance(truck2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 0.0, 1e-3);
    truck2->Distance(car2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 0.0, 1e-3);

    // move forward until car2 is at longitudinal middle of trailer body, hence less close laterally since in curve
    while (se->getSimulationTime() < 3.5 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // euclidian freespace distance between car2 and truck2
    car2->Distance(truck2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 1.0767, 1e-3);
    truck2->Distance(car2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 1.0767, 1e-3);

    // longitudinal freespace distance, in entity coordinate system, between car2 and truck2
    car2->Distance(truck2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 0.0, 1e-3);
    truck2->Distance(car2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 0.0, 1e-3);

    // move forward until car2 is behind truck2
    while (se->getSimulationTime() < 4.1 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // euclidian freespace distance between car2 and truck2
    car2->Distance(truck2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, -1.9655, 1e-3);
    truck2->Distance(car2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, -1.9655, 1e-3);

    // longitudinal freespace distance, in entity coordinate system, between car2 and truck2
    car2->Distance(truck2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, -0.9049, 1e-3);
    truck2->Distance(car2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, -1.0600, 1e-3);

    // Finally test point distance with and without trailers involved
    const Position point1(468.8, 1.53, 0.0, 0.0, 0.0, 0.0);
    const Position point2(597.83, 72.84, 0.0, 0.0, 0.0, 0.0);
    truck1->Distance(point1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, -2.1450, 1e-3);
    truck1->Distance(point1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, -2.7778, 1e-3);
    truck2->Distance(point1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, 122.8735, 1e-3);
    truck2->Distance(point1, roadmanager::CoordinateSystem::CS_ROAD, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, 132.2590, 1e-3);

    truck2->Distance(point2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, true, distance);
    EXPECT_NEAR(distance, -3.3915, 1e-3);
    truck2_trailer2->Distance(point2,
                              roadmanager::CoordinateSystem::CS_ENTITY,
                              roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN,
                              true,
                              distance);
    EXPECT_NEAR(distance, -3.3915, 1e-3);

    truck2->Distance(point2, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, -2.1645, 1e-3);
    truck2_trailer2->Distance(point2,
                              roadmanager::CoordinateSystem::CS_ENTITY,
                              roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL,
                              true,
                              distance);
    EXPECT_NEAR(distance, -2.1645, 1e-3);

    truck2->Distance(point2, roadmanager::CoordinateSystem::CS_ROAD, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, distance);
    EXPECT_NEAR(distance, -2.0509, 1e-3);
    truck2_trailer2->Distance(point2,
                              roadmanager::CoordinateSystem::CS_ROAD,
                              roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL,
                              true,
                              distance);
    EXPECT_NEAR(distance, -2.0509, 1e-3);

    car1->Distance(Position(300.0, 1.53, 0.0, 0.0, 0.0, 0.0),
                   roadmanager::CoordinateSystem::CS_ENTITY,
                   roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL,
                   true,
                   distance);
    EXPECT_NEAR(distance, 122.2849, 1e-3);
    car1->Distance(Position(420.0, 1.53, 0.0, 0.0, 0.0, 0.0),
                   roadmanager::CoordinateSystem::CS_ENTITY,
                   roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL,
                   true,
                   distance);
    EXPECT_NEAR(distance, 2.2849, 1e-3);

    delete se;
}

TEST(DistanceTest, TestTrajectoryDistance)
{
    double dt = 0.1;

    ScenarioEngine* se = new ScenarioEngine("../../../resources/xosc/lane-change_clothoid_based_trajectory.xosc");
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 1);
    Object* obj0 = entities->object_[0];

    while (se->getSimulationTime() < 3.1 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // Check car position at given time at end phase of the scenario
    // Correct position indicates all trajectories have been evaluated correctly
    EXPECT_NEAR(obj0->pos_.GetX(), 93.0109, 1E-3);
    EXPECT_NEAR(obj0->pos_.GetY(), -0.5720, 1E-3);
    EXPECT_NEAR(obj0->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(obj0->pos_.GetH(), 0.1388), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(obj0->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(obj0->pos_.GetR(), 0.0), 0.0, 1E-3);

    Object obj1(Object::Type::VEHICLE);
    obj1.pos_.SetTrackPos(1, 93, 0);

    double dist = LARGE_NUMBER;
    EXPECT_EQ(obj0->Distance(&obj1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, false, dist), 0);
    EXPECT_NEAR(dist, 0.5721, 1E-3);
    EXPECT_EQ(
        obj0->Distance(&obj1, roadmanager::CoordinateSystem::CS_TRAJECTORY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, false, dist),
        0);
    EXPECT_NEAR(dist, 0.0661, 1E-3);

    // test with same trajectory in both objects
    obj1.pos_.SetTrajectory(obj0->pos_.GetTrajectory()->Copy());
    obj1.pos_.SetTrajectoryS(obj0->pos_.GetTrajectoryS() + 0.9);
    EXPECT_EQ(
        obj0->Distance(&obj1, roadmanager::CoordinateSystem::CS_TRAJECTORY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, false, dist),
        0);
    EXPECT_NEAR(dist, 0.9, 1E-3);

    delete (obj1.pos_.GetTrajectory());  // normally deleted by followTrajectoryAction destructor
    obj1.pos_.SetTrajectory(nullptr);
    obj1.pos_.MoveAlongS(2.0);
    EXPECT_EQ(obj0->Distance(&obj1, roadmanager::CoordinateSystem::CS_ENTITY, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN, false, dist), 0);
    EXPECT_NEAR(dist, 2.8936, 1E-3);

    // while obj1 has passed beyond the trajectory, it's trajectory related pos will be stuck at end of the trajectory
    EXPECT_EQ(
        obj0->Distance(&obj1, roadmanager::CoordinateSystem::CS_TRAJECTORY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, false, dist),
        0);
    EXPECT_NEAR(dist, 1.1111, 1E-3);

    // trajectory distance with freespace not supported yet
    EXPECT_EQ(
        obj0->Distance(&obj1, roadmanager::CoordinateSystem::CS_TRAJECTORY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, true, dist),
        -1);

    delete se;
}

struct RelSpeedTestState
{
    double x;
    double y;
    double h;
    double vx;
    double vy;
};

static void SetRelSpeedTestState(Object& obj, const RelSpeedTestState& s, double time)
{
    obj.pos_.SetInertiaPos(s.x + s.vx * time, s.y + s.vy * time, s.h);
    obj.SetVel(s.vx, s.vy, 0.0);
}

// Verify that relative speed equals the rate of change of the corresponding ref-point distance
static void CheckRelativeSpeedByFiniteDiff(const RelSpeedTestState&          state_a,
                                           const RelSpeedTestState&          state_b,
                                           roadmanager::CoordinateSystem     cs,
                                           roadmanager::RelativeDistanceType rel_dist_type,
                                           double                            expected_speed)
{
    const double dt = 1e-3;
    Vehicle      obj_a;
    Vehicle      obj_b;
    double       speed  = 0.0;
    double       dist_0 = 0.0;
    double       dist_1 = 0.0;

    SetRelSpeedTestState(obj_a, state_a, 0.0);
    SetRelSpeedTestState(obj_b, state_b, 0.0);
    ASSERT_EQ(obj_a.RelativeSpeed(&obj_b, cs, rel_dist_type, speed), 0);
    EXPECT_NEAR(speed, expected_speed, 1e-3);

    SetRelSpeedTestState(obj_a, state_a, -dt);
    SetRelSpeedTestState(obj_b, state_b, -dt);
    ASSERT_EQ(obj_a.Distance(&obj_b, cs, rel_dist_type, false, dist_0), 0);

    SetRelSpeedTestState(obj_a, state_a, dt);
    SetRelSpeedTestState(obj_b, state_b, dt);
    ASSERT_EQ(obj_a.Distance(&obj_b, cs, rel_dist_type, false, dist_1), 0);

    EXPECT_NEAR(speed, (dist_1 - dist_0) / (2 * dt), 1e-3);
}

TEST(RelativeSpeedTest, RefPointRelativeSpeed)
{
    ASSERT_EQ(Position::GetOpenDrive()->LoadOpenDriveFile("../../../EnvironmentSimulator/Unittest/xodr/oppositeLaneRoad.xodr"), true);

    using CS  = roadmanager::CoordinateSystem;
    using RDT = roadmanager::RelativeDistanceType;

    // same road, both facing road direction, target ahead and to the left
    RelSpeedTestState a = {50.0, -1.5, 0.0, 10.0, 0.0};
    RelSpeedTestState b = {80.0, 1.5, 0.0, 5.0, 1.0};
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ROAD, RDT::REL_DIST_LONGITUDINAL, -5.0);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ROAD, RDT::REL_DIST_LATERAL, 1.0);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_LANE, RDT::REL_DIST_LONGITUDINAL, -5.0);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ENTITY, RDT::REL_DIST_LONGITUDINAL, -5.0);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ENTITY, RDT::REL_DIST_LATERAL, 1.0);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ENTITY, RDT::REL_DIST_EUCLIDIAN, (30.0 * -5.0 + 3.0 * 1.0) / sqrt(30.0 * 30.0 + 3.0 * 3.0));

    // pivot object facing opposite road direction, target behind it
    a = {50.0, -1.5, M_PI, -10.0, 0.0};
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ROAD, RDT::REL_DIST_LONGITUDINAL, -15.0);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ROAD, RDT::REL_DIST_LATERAL, 1.0);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ENTITY, RDT::REL_DIST_LONGITUDINAL, -15.0);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ENTITY, RDT::REL_DIST_LATERAL, -1.0);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ENTITY, RDT::REL_DIST_EUCLIDIAN, -(30.0 * 15.0 + 3.0 * 1.0) / sqrt(30.0 * 30.0 + 3.0 * 3.0));

    // skewed headings and lateral velocity components
    a = {50.0, -1.5, 0.2, 9.0, 1.5};
    b = {70.0, 1.0, -0.3, 6.0, -2.0};
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ROAD, RDT::REL_DIST_LONGITUDINAL, -3.0);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ROAD, RDT::REL_DIST_LATERAL, -3.5);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ENTITY, RDT::REL_DIST_LONGITUDINAL, -3.0 * cos(0.2) - 3.5 * sin(0.2));
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ENTITY, RDT::REL_DIST_LATERAL, 3.0 * sin(0.2) - 3.5 * cos(0.2));

    // objects on connected roads with opposite s-direction (road 0 -> end of road 1)
    a = {150.0, -1.5, 0.0, 10.0, 0.5};
    b = {250.0, -1.5, 0.0, 8.0, -0.3};
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ROAD, RDT::REL_DIST_LONGITUDINAL, -2.0);
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ROAD, RDT::REL_DIST_LATERAL, 0.3 + 0.5);

    // same as above, pivot facing opposite direction
    // Note: Not checked by finite difference since Distance() sign is not consistent for this case across roads
    // (RoadPath::Calculate() flips sign twice). Relative speed is positive along the pivot heading, as for same road case.
    a = {150.0, -1.5, M_PI, 10.0, 0.5};
    {
        Vehicle obj_a;
        Vehicle obj_b;
        double  speed = 0.0;
        SetRelSpeedTestState(obj_a, a, 0.0);
        SetRelSpeedTestState(obj_b, b, 0.0);
        ASSERT_EQ(obj_a.RelativeSpeed(&obj_b, CS::CS_ROAD, RDT::REL_DIST_LONGITUDINAL, speed), 0);
        EXPECT_NEAR(speed, 2.0, 1e-3);
    }
    CheckRelativeSpeedByFiniteDiff(a, b, CS::CS_ROAD, RDT::REL_DIST_LATERAL, 0.3 + 0.5);

    // unsupported combination
    Vehicle obj_a;
    Vehicle obj_b;
    double  speed = 0.0;
    EXPECT_EQ(obj_a.RelativeSpeed(&obj_b, CS::CS_WORLD, RDT::REL_DIST_LONGITUDINAL, speed), -1);
    EXPECT_EQ(obj_a.RelativeSpeed(nullptr, CS::CS_ROAD, RDT::REL_DIST_LONGITUDINAL, speed), -1);
}

TEST(RelativeSpeedTest, TimeToCollisionSign)
{
    ASSERT_TRUE(Position::GetOpenDrive()->LoadOpenDriveFile("../../../resources/xodr/curve_r100.xodr"));
    Vehicle ego;
    Vehicle target;
    ego.pos_.SetLanePos(0, -1, 20.0, 0.0);
    target.pos_.SetLanePos(0, -1, 100.0, 0.0);
    ego.pos_.SetHeading(0.0);
    target.pos_.SetHeading(0.0);

    const double ego_speed    = 120.0 / 3.6;
    const double target_speed = 10.0 / 3.6;
    for (auto cs : {CoordinateSystem::CS_ENTITY, CoordinateSystem::CS_ROAD})
    {
        SCOPED_TRACE(static_cast<int>(cs));
        double speed = 0.0;
        double ttc   = 0.0;
        ego.SetVel(ego_speed, 0.0, 0.0);
        target.SetVel(target_speed, 0.0, 0.0);
        ASSERT_EQ(ego.RelativeSpeed(&target, cs, RelativeDistanceType::REL_DIST_LONGITUDINAL, speed), 0);
        EXPECT_NEAR(speed, target_speed - ego_speed, 1e-6);
        ASSERT_EQ(ego.TimeToCollision(&target, cs, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, ttc), 0);
        EXPECT_NEAR(ttc, 80.0 / (ego_speed - target_speed), 1e-6);
        ASSERT_EQ(target.TimeToCollision(&ego, cs, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, ttc), 0);
        EXPECT_NEAR(ttc, 80.0 / (ego_speed - target_speed), 1e-6);

        ego.SetVel(target_speed, 0.0, 0.0);
        ASSERT_EQ(ego.TimeToCollision(&target, cs, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, ttc), 0);
        EXPECT_EQ(ttc, -1.0);

        target.SetVel(ego_speed, 0.0, 0.0);
        ASSERT_EQ(ego.TimeToCollision(&target, cs, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, ttc), 0);
        EXPECT_EQ(ttc, -1.0);

        target.SetVel(0.0, 0.0, 0.0);
        ASSERT_EQ(ego.TimeToCollision(&target, cs, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, ttc), 0);
        EXPECT_NEAR(ttc, 80.0 / target_speed, 1e-6);
    }

    double ttc = 0.0;
    EXPECT_EQ(ego.TimeToCollision(&target, CoordinateSystem::CS_WORLD, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, ttc), -1);
    EXPECT_EQ(ttc, -1.0);
    EXPECT_EQ(ego.TimeToCollision(&target, CoordinateSystem::CS_ROAD, RelativeDistanceType::REL_DIST_LONGITUDINAL, false, ttc, 10.0), -1);
    EXPECT_EQ(ttc, -1.0);
}

TEST(RelativeSpeedTest, TrajectoryRelativeSpeed)
{
    double dt = 0.1;

    std::unique_ptr<ScenarioEngine> se = std::make_unique<ScenarioEngine>("../../../resources/xosc/lane-change_clothoid_based_trajectory.xosc");
    ASSERT_NE(se, nullptr);
    scenario_step(se.get(), 0.0);
    ASSERT_EQ(se->entities_.object_.size(), 1);
    Object* obj0 = se->entities_.object_[0];

    while (se->getSimulationTime() < 3.1 - SMALL_NUMBER)
    {
        scenario_step(se.get(), dt);
    }
    ASSERT_NE(obj0->pos_.GetTrajectory(), nullptr);
    ASSERT_GT(obj0->GetSpeed(), 1.0);

    // stationary target outside trajectory
    Object obj1(Object::Type::VEHICLE);
    obj1.pos_.SetTrackPos(1, 93, 0);
    obj1.SetVel(0.0, 0.0, 0.0);

    double speed = 0.0;
    EXPECT_EQ(
        obj0->RelativeSpeed(&obj1, roadmanager::CoordinateSystem::CS_TRAJECTORY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, speed),
        0);
    EXPECT_NEAR(speed, -obj0->GetSpeed(), 0.05);

    // target on same trajectory, same velocity
    obj1.pos_.SetTrajectory(obj0->pos_.GetTrajectory()->Copy());
    obj1.pos_.SetTrajectoryS(obj0->pos_.GetTrajectoryS() + 0.9);
    obj1.SetVel(obj0->pos_.GetVelX(), obj0->pos_.GetVelY(), 0.0);
    EXPECT_EQ(
        obj0->RelativeSpeed(&obj1, roadmanager::CoordinateSystem::CS_TRAJECTORY, roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL, speed),
        0);
    EXPECT_NEAR(speed, 0.0, 0.05);
    EXPECT_EQ(obj0->RelativeSpeed(&obj1, roadmanager::CoordinateSystem::CS_TRAJECTORY, roadmanager::RelativeDistanceType::REL_DIST_LATERAL, speed),
              0);
    EXPECT_NEAR(speed, 0.0, 0.05);

    delete (obj1.pos_.GetTrajectory());
    obj1.pos_.SetTrajectory(nullptr);
}

TEST(TrajectoryTest, EnsureContinuation)
{
    double          dt = 0.01;
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/trajectory-continuity.xosc");
    ASSERT_NE(se, nullptr);

    for (int i = 0; i < static_cast<int>(1.0 / dt); i++)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 4.95, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.535, 1e-5);

    for (int i = 0; i < static_cast<int>(2.0 / dt); i++)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 14.92868, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.19375, 1e-5);

    for (int i = 0; i < static_cast<int>(1.5 / dt); i++)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 21.33548, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), 2.520955, 1e-5);

    for (int i = 0; i < static_cast<int>(1.0 / dt); i++)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 26.18538, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), 2.917931, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetH(), 0.0, 1e-5);

    delete se;
}

TEST(TrajectoryTest, PolyLineContinuosSpeed)
{
    double          dt = 0.05;
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/brake_by_trajectory_100-0.xosc");
    ASSERT_NE(se, nullptr);

    while (se->getSimulationTime() < 1.05)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 77.77778, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.535, 1e-5);

    while (se->getSimulationTime() < 1.10)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 79.154167, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.535, 1e-5);

    while (se->getSimulationTime() < 2.45)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 107.55053, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.535, 1e-5);

    while (se->getSimulationTime() < 2.50)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 108.21914, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.535, 1e-5);

    while (se->getSimulationTime() < 4.75)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 122.78807, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.535, 1e-5);

    while (se->getSimulationTime() < 4.80)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 122.78806, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.535, 1e-5);

    delete se;
}

TEST(TrajectoryTest, FollowTrajectoryReverse)
{
    double          dt = 0.05;
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/follow_trajectory_reverse.xosc");
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    while (se->getSimulationTime() < 4.36)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 248.8579, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), 1.465, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->GetSpeed(), 0.0, 1e-3);

    while (se->getSimulationTime() < 8.76)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 201.098, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.468, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->GetSpeed(), 22.000, 1e-3);

    while (se->getSimulationTime() < 9.96)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 174.700, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.535, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->GetSpeed(), 22.000, 1e-3);

    delete se;
}

TEST(TrajectoryTest, PullAwayFromEndOfRoad)
{
    // Car stands still at end of road (before start of road), then pulls away along a trajectory
    double          dt = 0.1;
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/trajectory_start_before_road.xosc");
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);
    Object* obj = se->entities_.object_[0];

    while (se->getSimulationTime() < 0.85)
    {
        scenario_step(se, dt);
    }
    EXPECT_TRUE(obj->IsEndOfRoad());
    EXPECT_NEAR(obj->pos_.GetX(), -2.0, 1e-5);
    EXPECT_NEAR(obj->GetSpeed(), 0.0, 1e-5);

    while (se->getSimulationTime() < 1.95)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 3.0, 1e-5);
    EXPECT_NEAR(obj->GetSpeed(), 5.0, 1e-5);

    delete se;
}

TEST(TrajectoryTest, TestIgnoreHeadingAndInterpolationByVehicleProperty)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/traj_heading_and_interpolation.xosc");
    const double    dt = 0.1;
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 4);

    // check initial pose
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 104.903, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -8.019, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 3.142, 1E-2);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 5.0, 1E-2);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 104.903, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -3.019, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 3.142, 1E-2);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 5.0, 1E-2);

    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), 104.903, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), 1.981, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetH(), 3.863, 1E-2);
    EXPECT_NEAR(entities->object_[2]->GetSpeed(), 5.0, 1E-2);

    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 104.903, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), 6.981, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetH(), 3.142, 1E-2);
    EXPECT_NEAR(entities->object_[3]->GetSpeed(), 5.0, 1E-2);

    // Check expected position and orientation at some specific time stamps
    while (se->getSimulationTime() < 5.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 129.417, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -6.883, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 6.086, 1E-2);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 80.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -4.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 3.142, 1E-2);

    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), 129.417, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), 3.117, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetH(), 6.272, 1E-2);

    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 129.417, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), 8.117, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetH(), 6.086, 1E-2);

    // just before second corner
    while (se->getSimulationTime() < 7.1 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 139.714, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -8.943, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 6.254, 1E-2);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 69.500, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -4.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 3.142, 1E-2);

    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), 139.714, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), 1.057, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetH(), 0.192, 1E-2);

    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 139.714, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), 6.057, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetH(), 6.086, 1E-2);

    // just after second corner
    while (se->getSimulationTime() < 7.3 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 140.694, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -8.861, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.070, 1E-2);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 68.500, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -4.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 3.142, 1E-2);

    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), 140.694, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), 1.139, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetH(), 0.197, 1E-2);

    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 140.694, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), 6.139, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetH(), 0.197, 1E-2);

    delete se;
}

TEST(TrajectoryTest, TestIgnoreHeadingAndInterpolationByOption)
{
    SE_Env::Inst().GetOptions().AddOption("pline_interpolation", "", "mode", "segment", true);
    SE_Env::Inst().GetOptions().ApplyDefaultValues();

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/traj_heading_and_interpolation.xosc");
    const double    dt = 0.1;
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 4);

    // check initial pose
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 104.903, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -8.019, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 3.863, 1E-2);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 5.0, 1E-2);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 104.903, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -3.019, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 3.863, 1E-2);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 5.0, 1E-2);

    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), 104.903, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), 1.981, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetH(), 3.863, 1E-2);
    EXPECT_NEAR(entities->object_[2]->GetSpeed(), 5.0, 1E-2);

    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 104.903, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), 6.981, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetH(), 3.863, 1E-2);
    EXPECT_NEAR(entities->object_[3]->GetSpeed(), 5.0, 1E-2);

    // Check expected position and orientation at some specific time stamps
    while (se->getSimulationTime() < 3.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 119.612, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -5.078, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 6.029, 1E-2);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 90.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -4.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 3.142, 1E-2);

    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), 119.612, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), 4.922, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetH(), 6.029, 1E-2);

    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 119.612, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), 9.922, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetH(), 6.029, 1E-2);

    while (se->getSimulationTime() < 5.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 129.417, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -6.883, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 6.272, 1E-2);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 80.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -4.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 3.142, 1E-2);

    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), 129.417, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), 3.117, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetH(), 6.272, 1E-2);

    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 129.417, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), 8.117, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetH(), 6.272, 1E-2);

    delete se;
    SE_Env::Inst().GetOptions().Reset();
}

TEST(TrajectoryTest, TestUseCases)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/traj_use_cases.xosc");
    const double    dt = 0.1;
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 6);

    // check initial pose
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 65.000, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -9.000, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 3.142, 1E-2);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), -5.000, 1E-2);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 65.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -5.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 0.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), -5.000, 1E-2);

    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), 65.000, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), -1.000, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetH(), 3.142, 1E-2);
    EXPECT_NEAR(entities->object_[2]->GetSpeed(), -5.000, 1E-2);

    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 65.000, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), 3.000, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetH(), 3.142, 1E-2);
    EXPECT_NEAR(entities->object_[3]->GetSpeed(), -2.500, 1E-2);

    EXPECT_NEAR(entities->object_[4]->pos_.GetX(), 65.000, 1E-2);
    EXPECT_NEAR(entities->object_[4]->pos_.GetY(), -13.000, 1E-2);
    EXPECT_NEAR(entities->object_[4]->pos_.GetH(), 2.356, 1E-2);
    EXPECT_NEAR(entities->object_[4]->GetSpeed(), 5.0, 1E-2);

    EXPECT_NEAR(entities->object_[5]->pos_.GetX(), 65.000, 1E-2);
    EXPECT_NEAR(entities->object_[5]->pos_.GetY(), -17.000, 1E-2);
    EXPECT_NEAR(entities->object_[5]->pos_.GetH(), 2.356, 1E-2);
    EXPECT_NEAR(entities->object_[5]->GetSpeed(), -2.500, 1E-2);

    // Check expected position and orientation at some specific time stamps
    while (se->getSimulationTime() < 2.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 75.000, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -9.000, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 3.142, 1E-2);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), -5.000, 1E-2);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 55.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -5.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 0.000, 1E-2);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), -5.000, 1E-2);

    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), 75.000, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), -1.000, 1E-2);
    EXPECT_NEAR(entities->object_[2]->pos_.GetH(), 3.142, 1E-2);
    EXPECT_NEAR(entities->object_[2]->GetSpeed(), -5.000, 1E-2);

    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 75.000, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), 3.000, 1E-2);
    EXPECT_NEAR(entities->object_[3]->pos_.GetH(), 3.142, 1E-2);
    EXPECT_NEAR(entities->object_[3]->GetSpeed(), -5.000, 1E-2);

    EXPECT_NEAR(entities->object_[4]->pos_.GetX(), 75.000, 1E-2);
    EXPECT_NEAR(entities->object_[4]->pos_.GetY(), -13.000, 1E-2);
    EXPECT_NEAR(entities->object_[4]->pos_.GetH(), 2.356, 1E-2);
    EXPECT_NEAR(entities->object_[4]->GetSpeed(), 5.000, 1E-2);

    EXPECT_NEAR(entities->object_[5]->pos_.GetX(), 75.000, 1E-2);
    EXPECT_NEAR(entities->object_[5]->pos_.GetY(), -17.000, 1E-2);
    EXPECT_NEAR(entities->object_[5]->pos_.GetH(), 2.356, 1E-2);
    EXPECT_NEAR(entities->object_[5]->GetSpeed(), -5.000, 1E-2);

    delete se;
}

TEST(ExpressionTest, ConcatenateStrings)
{
    ExprReturnStruct rs;

    rs = eval_expr("2 + 45 + ab c +  5 +   61");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 10);
    EXPECT_STREQ(rs._string.string, "245ab c561");
    clear_expr_result(&rs);

    rs = eval_expr("1 + a + 2 * 6");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 7);
    EXPECT_STREQ(rs._string.string, "1a2 * 6");
    clear_expr_result(&rs);

    rs = eval_expr("AC/DC 23 + 1 + ABBA * 7");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 17);
    EXPECT_STREQ(rs._string.string, "AC/DC 231ABBA * 7");
    clear_expr_result(&rs);

    rs = eval_expr("2 + 4 + a + 5 + 6");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 5);
    EXPECT_STREQ(rs._string.string, "24a56");
    clear_expr_result(&rs);

    rs = eval_expr("1 + a + 2");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 3);
    EXPECT_STREQ(rs._string.string, "1a2");
    clear_expr_result(&rs);

    rs = eval_expr("ab + cde");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 5);
    EXPECT_STREQ(rs._string.string, "abcde");
    clear_expr_result(&rs);

    rs = eval_expr("123 + _cde");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 7);
    EXPECT_STREQ(rs._string.string, "123_cde");
    clear_expr_result(&rs);

    rs = eval_expr("_abc + 456");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 7);
    EXPECT_STREQ(rs._string.string, "_abc456");
    clear_expr_result(&rs);

    rs = eval_expr("a + 7");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 2);
    EXPECT_STREQ(rs._string.string, "a7");
    clear_expr_result(&rs);

    rs = eval_expr("7 + a");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 2);
    EXPECT_STREQ(rs._string.string, "7a");
    clear_expr_result(&rs);

    rs = eval_expr("1 + a + 2");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 3);
    EXPECT_STREQ(rs._string.string, "1a2");
    clear_expr_result(&rs);

    // missing 1st operand returns nan
    rs = eval_expr(" + cde");
    EXPECT_EQ(rs.type, EXPR_RETURN_UNDEFINED);
    EXPECT_EQ(std::isnan(rs._double), true);
    clear_expr_result(&rs);

    // missing 2nd operand will still return first string
    rs = eval_expr("abc + ");
    EXPECT_EQ(rs.type, EXPR_RETURN_STRING);
    EXPECT_EQ(rs._string.len, 3);
    EXPECT_STREQ(rs._string.string, "abc");
    clear_expr_result(&rs);

    return;
}

TEST(ExpressionTest, EnsureResult)
{
    ASSERT_DOUBLE_EQ(eval_expr("1 + 1")._double, 2.0);
    ASSERT_DOUBLE_EQ(eval_expr("5 + 10 + 1")._double, 16.0);
    ASSERT_DOUBLE_EQ(eval_expr("5 * 10 + 1")._double, 51.0);
    ASSERT_DOUBLE_EQ(eval_expr("5 * (10 + 1)")._double, 55.0);
    ASSERT_DOUBLE_EQ(eval_expr("15/3.5")._double, 15.0 / 3.5);
    ASSERT_DOUBLE_EQ(eval_expr("15 % 6")._double, 3.0);
    ASSERT_DOUBLE_EQ(eval_expr("-15 % 6")._double, -3.0);
    ASSERT_DOUBLE_EQ(eval_expr("180 % 360")._double, 180.0);
    ASSERT_DOUBLE_EQ(eval_expr("-15 % 360")._double, -15.0);
    ASSERT_DOUBLE_EQ(eval_expr("345 % 360")._double, -15.0);
    ASSERT_DOUBLE_EQ(eval_expr("-345 % 360")._double, 15.0);
    ASSERT_DOUBLE_EQ(eval_expr("705 % 360")._double, -15.0);
    ASSERT_DOUBLE_EQ(eval_expr("-705 % 360")._double, 15.0);
    ASSERT_DOUBLE_EQ(eval_expr("1 == 1")._double, 1.0);
    ASSERT_DOUBLE_EQ(eval_expr("1 == 2")._double, 0.0);
    ASSERT_DOUBLE_EQ(eval_expr("(4 == 4) && (10 == 10)")._double, 1.0);
    ASSERT_DOUBLE_EQ(eval_expr("4 == 4 && 10 == 10")._double, 1.0);
    ASSERT_DOUBLE_EQ(eval_expr("4 == 4 && 9 < 10")._double, 1.0);
    ASSERT_DOUBLE_EQ(eval_expr("4 == 4 || 11 == 10")._double, 1.0);
    ASSERT_DOUBLE_EQ(eval_expr("4 == 3 || 9 < 8")._double, 0.0);
    ASSERT_DOUBLE_EQ(eval_expr("ceil(11.1) == 12")._double, 1.0);
    ASSERT_DOUBLE_EQ(eval_expr("round(11.1) == 11")._double, 1.0);
    ASSERT_DOUBLE_EQ(eval_expr("floor(11.9) == 11")._double, 1.0);
    ASSERT_DOUBLE_EQ(eval_expr("ceil(-11.1) == -11")._double, 1.0);
    ASSERT_DOUBLE_EQ(eval_expr("round(-11.1) == -11")._double, 1.0);
    ASSERT_DOUBLE_EQ(eval_expr("floor(-11.9) == -12")._double, 1.0);
    ASSERT_DOUBLE_EQ(eval_expr("pow(2,3)")._double, 8.0);
    ASSERT_DOUBLE_EQ(eval_expr("2**3")._double, 8.0);
    ASSERT_DOUBLE_EQ(eval_expr("13.88888888888889 - 1.0")._double, 12.88888888888889);
    ASSERT_DOUBLE_EQ(eval_expr("13.88888888888889 - 0.0")._double, 13.88888888888889);

    // round returns the integral value that is nearest to x, with halfway cases rounded away from zero.
    ASSERT_DOUBLE_EQ(eval_expr("round(-2.5)")._double, -2.0);
    ASSERT_DOUBLE_EQ(eval_expr("round(-3.5)")._double, -4.0);
    ASSERT_DOUBLE_EQ(eval_expr("round(2.5)")._double, 2.0);
    ASSERT_DOUBLE_EQ(eval_expr("round(3.5)")._double, 4.0);

    // additional expressions not specified in OSC <=1.2
    // may not work in other OpenSCENARIO compliant tools
    EXPECT_DOUBLE_EQ(eval_expr("min(7,7.1)")._double, 7.0);
    EXPECT_DOUBLE_EQ(eval_expr("max(7,7.1)")._double, 7.1);
    EXPECT_DOUBLE_EQ(eval_expr("min(-7,-7.1)")._double, -7.1);
    EXPECT_DOUBLE_EQ(eval_expr("max(-7,-7.1)")._double, -7.0);
    EXPECT_DOUBLE_EQ(eval_expr("sign(7)")._double, 1);
    EXPECT_DOUBLE_EQ(eval_expr("sign(-7)")._double, -1);
    EXPECT_NEAR(eval_expr("sin(1.1)")._double, 0.89120, 1e-5);
    EXPECT_NEAR(eval_expr("sin(7.0)")._double, 0.65698, 1e-5);
    EXPECT_NEAR(eval_expr("cos(-2.0)")._double, -0.41614, 1e-5);
    EXPECT_NEAR(eval_expr("atan(20.0)")._double, 1.52083, 1e-5);
    EXPECT_NEAR(eval_expr("atan(-20.0)")._double, -1.52083, 1e-5);
    EXPECT_NEAR(eval_expr("asin(0.5)")._double, 0.523598, 1e-5);
    EXPECT_NEAR(eval_expr("acos(-0.5)")._double, 2.09440, 1e-5);
    EXPECT_NEAR(eval_expr("abs(-0.5)")._double, 0.5, 1e-5);
    EXPECT_NEAR(eval_expr("abs(0.5)")._double, 0.5, 1e-5);
    EXPECT_NEAR(eval_expr("abs(2.9)")._double, 2.9, 1e-5);
    EXPECT_NEAR(eval_expr("abs(-2.9)")._double, 2.9, 1e-5);

    // constants
    EXPECT_NEAR(eval_expr("pi")._double, 3.141592, 1e-5);
    EXPECT_NEAR(eval_expr("e")._double, 2.718281, 1e-5);
    EXPECT_NEAR(eval_expr("2*pi")._double, 6.283185, 1e-5);
    EXPECT_NEAR(eval_expr("2 * e")._double, 5.436563, 1e-5);
    EXPECT_NEAR(eval_expr("2*pi*pi+e")._double, 22.457490, 1e-5);
    EXPECT_NEAR(eval_expr("pow(pi,3) / e")._double, 11.406571, 1e-5);
}

TEST(OptionsTest, TestOptionHandling)
{
    SE_Options opt;

    // define arguments - need to use registered option names
    opt.AddOption("osc", "Scenario file", "filename");
    opt.AddOption("odr", "Roadnetwork file", "filename", "default_road.xodr");
    opt.AddOption("trail_mode", "Car trail mode", "mode", "", false, false);
    opt.AddOption("density", "Car density", "density", "5", true);
    opt.AddOption("text_scale", "Text scale");
    opt.AddOption("traj_filter", "Trajectory filter", "size");
    opt.AddOption("collision", "Activate collision detection");
    // opt.PrintUsage();

    // set arguments
    std::array<const char*, 14> args = {"my_app",
                                        "--osc",
                                        "my_scenario.xosc",
                                        "--odr",
                                        "my_road_first.xodr",
                                        "--odr",
                                        "my_road_second.xodr",
                                        "--collision",
                                        "--trail_mode",
                                        "TrailMode",
                                        "--trail_mode",
                                        "TrailMode2",
                                        "--car_density",
                                        "--text_scale"};
    int                         argc = static_cast<int>(args.size());

    ASSERT_EQ(argc, 14);
    ASSERT_EQ(opt.ParseArgs(argc, args.data()), 0);

    ASSERT_EQ(opt.GetOptionSet("no_arg"), false);
    ASSERT_EQ(opt.GetOptionSet("osc"), true);
    ASSERT_EQ(opt.GetOptionSet("collision"), true);
    ASSERT_EQ(opt.GetOptionSet("trail_mode"), true);
    ASSERT_EQ(opt.GetOptionSet("density"), true);
    ASSERT_EQ(opt.GetOptionSet("text_scale"), true);
    ASSERT_EQ(opt.GetOptionSet("traj_filter"), false);
    ASSERT_EQ(opt.GetOptionValue("window"), "");
    ASSERT_EQ(opt.GetOptionValue("osc"), "my_scenario.xosc");
    ASSERT_EQ(opt.GetOptionValue("odr"), "my_road_second.xodr");
    ASSERT_EQ(opt.GetOptionValue("trail_mode"), "TrailMode2");
    ASSERT_EQ(opt.GetOptionValue("trail_mode", 1), "TrailMode");
    ASSERT_EQ(opt.GetOptionValue("density"), "5");

    // test without last argument, should return OK
    int argc_minus_one = static_cast<int>(args.size() - 1);
    ASSERT_EQ(opt.ParseArgs(argc_minus_one, args.data()), 0);
}

TEST(ParameterTest, ResolveParameterTest)
{
    Parameters& params = ScenarioReader::parameters;

    params.parameterDeclarations_.Parameter.push_back({"speed", OSCParameterDeclarations::ParameterType::PARAM_TYPE_DOUBLE, 5.0, "5.0"});
    params.parameterDeclarations_.Parameter.push_back({"acc", OSCParameterDeclarations::ParameterType::PARAM_TYPE_DOUBLE, 3.0, "3.0"});
    params.parameterDeclarations_.Parameter.push_back({"turnsignal", OSCParameterDeclarations::ParameterType::PARAM_TYPE_DOUBLE, 0, "true", true});

    ASSERT_EQ(params.ResolveParametersInString("$speed + 1.0"), "5.0 + 1.0");
    ASSERT_EQ(params.ResolveParametersInString("$speed $acc"), "5.0 3.0");
    ASSERT_EQ(params.ResolveParametersInString("$speed $acc "), "5.0 3.0 ");
    ASSERT_EQ(params.ResolveParametersInString(" $speed $acc "), " 5.0 3.0 ");
    ASSERT_EQ(params.ResolveParametersInString(" speed $acc "), " speed 3.0 ");
    ASSERT_EQ(params.ResolveParametersInString(" $turnsignal "), " true ");
}

TEST(ParameterTest, ParseParameterTest)
{
    // Create parameter declarations
    pugi::xml_document xml_doc;
    pugi::xml_node     paramDeclsNode = xml_doc.append_child("paramDeclsNode");

    pugi::xml_node paramDeclNode0                    = paramDeclsNode.append_child("paramDeclNode0");
    paramDeclNode0.append_attribute("name")          = "param0";
    paramDeclNode0.append_attribute("parameterType") = "double";
    paramDeclNode0.append_attribute("value")         = "17.0";

    pugi::xml_node paramDeclNode1                    = paramDeclsNode.append_child("paramDeclNode1");
    paramDeclNode1.append_attribute("name")          = "param1";
    paramDeclNode1.append_attribute("parameterType") = "boolean";
    paramDeclNode1.append_attribute("value")         = "true";

    Parameters& params = ScenarioReader::parameters;
    params.addParameterDeclarations(paramDeclsNode);

    // Create an XML element with attributes referring to parameters
    pugi::xml_node someNode0            = xml_doc.append_child("someNode0");
    someNode0.append_attribute("speed") = "5.1";
    someNode0.append_attribute("acc")   = "$param0";
    someNode0.append_attribute("attr2") = "${$param0 + 0.5}";
    someNode0.append_attribute("attr3") = "${$param1 && (1==1)}";
    someNode0.append_attribute("attr4") = "${$param1 || (0==1)}";
    someNode0.append_attribute("attr5") = "${$param1 and (0==1)}";
    someNode0.append_attribute("attr6") = "${$param1 and not(0==1)}";
    someNode0.append_attribute("attr7") = "${$param1 and not (0==1)}";
    someNode0.append_attribute("attr8") = "${$param1 and (26 == $param0 + 9)}";
    someNode0.append_attribute("attr9") = "${(2 + ($param0- 9)/2)/3}";

    // verify correct parameter lookup
    ASSERT_EQ(params.ReadAttribute(someNode0, "speed", false), "5.1");
    ASSERT_EQ(params.ReadAttribute(someNode0, "acc", false), "17.0");
    ASSERT_EQ(params.ReadAttribute(someNode0, "attr2", false), "17.500000");
    ASSERT_EQ(params.ReadAttribute(someNode0, "attr3", false), "1.000000");
    ASSERT_EQ(params.ReadAttribute(someNode0, "attr4", false), "1.000000");
    ASSERT_EQ(params.ReadAttribute(someNode0, "attr5", false), "0.000000");
    ASSERT_EQ(params.ReadAttribute(someNode0, "attr6", false), "1.000000");
    ASSERT_EQ(params.ReadAttribute(someNode0, "attr7", false), "1.000000");
    ASSERT_EQ(params.ReadAttribute(someNode0, "attr8", false), "1.000000");
    ASSERT_EQ(params.ReadAttribute(someNode0, "attr9", false), "2.000000");
}

TEST(ParameterTest, VariantValuesStayConsistent)
{
    pugi::xml_document xml_doc;
    pugi::xml_node     declarations = xml_doc.append_child("ParameterDeclarations");
    for (const auto& entry : {std::array<const char*, 3>{"number", "double", "1.25"},
                              std::array<const char*, 3>{"flag", "boolean", "true"},
                              std::array<const char*, 3>{"text", "string", "initial"},
                              std::array<const char*, 3>{"integer", "integer", "-42"},
                              std::array<const char*, 3>{"uint", "unsignedInt", "4000000000"},
                              std::array<const char*, 3>{"ushort", "unsignedShort", "65535"},
                              std::array<const char*, 3>{"datetime", "dateTime", "2025-01-01T10:00:00Z"}})
    {
        pugi::xml_node declaration                    = declarations.append_child("ParameterDeclaration");
        declaration.append_attribute("name")          = entry[0];
        declaration.append_attribute("parameterType") = entry[1];
        declaration.append_attribute("value")         = entry[2];
    }

    Parameters params;
    params.parseGlobalParameterDeclarations(declarations);

    double number = 0.0;
    ASSERT_EQ(params.getParameterValue("number", number), 0);
    EXPECT_DOUBLE_EQ(number, 1.25);
    EXPECT_EQ(params.setParameterValue("number", true), -1);
    EXPECT_FALSE(params.getParameterEntry("number")->dirty);
    EXPECT_EQ(params.getParameterValue("number", number), 0);
    EXPECT_DOUBLE_EQ(number, 1.25);
    const char* wrong_type = "unchanged";
    EXPECT_EQ(params.getParameterValue("number", wrong_type), -1);
    EXPECT_STREQ(wrong_type, "unchanged");

    ASSERT_EQ(params.setParameter("number", "3.5"), 0);
    EXPECT_EQ(params.getParameterValue("number", number), 0);
    EXPECT_DOUBLE_EQ(number, 3.5);
    EXPECT_FALSE(params.getParameterEntry("number")->dirty);

    ASSERT_EQ(params.setParameterValue("flag", false), 0);
    EXPECT_EQ(params.getParameterEntry("flag")->str_value, "false");
    bool flag = true;
    ASSERT_EQ(params.getParameterValue("flag", flag), 0);
    EXPECT_FALSE(flag);
    flag = true;
    ASSERT_EQ(params.setParameterValue("flag", flag), 0);
    EXPECT_EQ(params.getParameterEntry("flag")->str_value, "true");

    ASSERT_EQ(params.setParameter("text", "updated"), 0);
    std::string text;
    ASSERT_EQ(params.getParameterValue("text", text), 0);
    EXPECT_EQ(text, "updated");
    ASSERT_EQ(params.setParameterValue("text", "typed"), 0);
    const char* borrowed = nullptr;
    ASSERT_EQ(params.getParameterValue("text", borrowed), 0);
    EXPECT_STREQ(borrowed, "typed");
    EXPECT_EQ(params.setParameterValue("text", static_cast<const char*>(nullptr)), -1);
    EXPECT_EQ(params.getParameterEntry("text")->str_value, "typed");

    int integer = 0;
    ASSERT_EQ(params.getParameterValue("integer", integer), 0);
    EXPECT_EQ(integer, -42);
    ASSERT_EQ(params.setParameterValue("integer", -17), 0);
    EXPECT_EQ(params.getParameterEntry("integer")->str_value, "-17");
    ASSERT_EQ(params.setParameter("integer", "42"), 0);
    ASSERT_EQ(params.getParameterValue("integer", integer), 0);
    EXPECT_EQ(integer, 42);
    EXPECT_EQ(params.getParameterEntry("integer")->str_value, "42");

    unsigned int uint_value = 0;
    ASSERT_EQ(params.getParameterValue("uint", uint_value), 0);
    EXPECT_EQ(uint_value, 4000000000u);
    ASSERT_EQ(params.setParameterValue("uint", 42u), 0);
    EXPECT_EQ(params.getParameterEntry("uint")->str_value, "42");
    ASSERT_EQ(params.setParameter("uint", "4294967295"), 0);
    ASSERT_EQ(params.getParameterValue("uint", uint_value), 0);
    EXPECT_EQ(uint_value, 4294967295u);
    EXPECT_EQ(params.getParameterEntry("uint")->str_value, "4294967295");

    unsigned short ushort_value = 0;
    ASSERT_EQ(params.getParameterValue("ushort", ushort_value), 0);
    EXPECT_EQ(ushort_value, 65535u);
    ASSERT_EQ(params.setParameterValue("ushort", static_cast<unsigned short>(123)), 0);
    EXPECT_EQ(params.getParameterEntry("ushort")->str_value, "123");
    ASSERT_EQ(params.setParameter("ushort", "456"), 0);
    ASSERT_EQ(params.getParameterValue("ushort", ushort_value), 0);
    EXPECT_EQ(ushort_value, 456u);
    EXPECT_EQ(params.getParameterEntry("ushort")->str_value, "456");

    std::string datetime;
    ASSERT_EQ(params.getParameterValue("datetime", datetime), 0);
    EXPECT_EQ(datetime, "2025-01-01T10:00:00Z");
    ASSERT_EQ(params.setParameterValue("datetime", "2026-02-03T11:12:13.456+01:00"), 0);
    EXPECT_EQ(params.getParameterEntry("datetime")->str_value, "2026-02-03T11:12:13.456+01:00");
    ASSERT_EQ(params.setParameter("datetime", "2024-02-29T12:00:00Z"), 0);
    ASSERT_EQ(params.getParameterValue("datetime", datetime), 0);
    EXPECT_EQ(datetime, "2024-02-29T12:00:00Z");
    EXPECT_EQ(params.getParameterEntry("datetime")->str_value, "2024-02-29T12:00:00Z");
    EXPECT_EQ(params.setParameterValue("datetime", "2025-02-29T12:00:00Z"), -1);
    ASSERT_EQ(params.getParameterValue("datetime", datetime), 0);
    EXPECT_EQ(datetime, "2024-02-29T12:00:00Z");
    EXPECT_EQ(params.getParameterEntry("datetime")->str_value, "2024-02-29T12:00:00Z");
}

// Set constraint error mode for a test and restore the previous global option on scope exit, including early ASSERT failures.
class ScopedConstraintErrorMode
{
public:
    ScopedConstraintErrorMode()
        : option_(*SE_Env::Inst().GetOptions().GetOptionByEnum(esmini_options::CONFIG_ENUM::VALUE_CONSTRAINT_MODE)),
          previous_(option_)
    {
        option_.opt_arg_   = "mode";
        option_.arg_value_ = {"error"};
    }

    ~ScopedConstraintErrorMode()
    {
        option_ = previous_;
    }

private:
    SE_Option& option_;
    SE_Option  previous_;
};

TEST(ParameterTest, ValueConstraints)
{
    // test will exercise the parseGlobalParameterDeclarations function
    ScopedConstraintErrorMode constraint_mode;
    Parameters&               params = ScenarioReader::parameters;
    params.Clear();
    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_string(R"(
        <ParameterDeclarations>
          <ParameterDeclaration name="limit" parameterType="double" value="10"/>
          <ParameterDeclaration name="number" parameterType="double" value="5">
            <ConstraintGroup>
              <ValueConstraint rule="greaterOrEqual" value="2"/>
              <ValueConstraint rule="lessThan" value="${$limit + 1}"/>
            </ConstraintGroup>
            <ConstraintGroup><ValueConstraint rule="equalTo" value="20"/></ConstraintGroup>
          </ParameterDeclaration>
          <ParameterDeclaration name="text" parameterType="string" value="hello">
            <ConstraintGroup><ValueConstraint rule="notEqualTo" value="world"/></ConstraintGroup>
          </ParameterDeclaration>
          <ParameterDeclaration name="flag" parameterType="boolean" value="true">
            <ConstraintGroup><ValueConstraint rule="equalTo" value="true"/></ConstraintGroup>
          </ParameterDeclaration>
          <ParameterDeclaration name="time" parameterType="dateTime" value="2025-01-01T10:00:00.123Z">
            <ConstraintGroup><ValueConstraint rule="equalTo" value="2025-01-01T11:00:00.1230+01:00"/></ConstraintGroup>
          </ParameterDeclaration>
          <ParameterDeclaration name="count" parameterType="unsignedInt" value="4294967295">
            <ConstraintGroup><ValueConstraint rule="greaterThan" value="4294967294"/></ConstraintGroup>
          </ParameterDeclaration>
        </ParameterDeclarations>)"));
    pugi::xml_node declarations = doc.child("ParameterDeclarations");
    params.parseGlobalParameterDeclarations(declarations);
    EXPECT_NO_THROW(params.validateValueConstraints(declarations));  // Check all constraints are valid

    // Checks if "number" works in different groups and correctly violates
    ASSERT_EQ(params.setParameterValue("number", 20.0), 0);
    EXPECT_NO_THROW(params.validateValueConstraints(declarations));
    ASSERT_EQ(params.setParameterValue("number", 11.0), 0);
    EXPECT_THROW(params.validateValueConstraints(declarations), ConstraintViolation);
    ASSERT_EQ(params.setParameterValue("number", 5.0), 0);

    pugi::xml_node time_constraint =
        declarations.find_child_by_attribute("ParameterDeclaration", "name", "time").child("ConstraintGroup").child("ValueConstraint");
    EXPECT_NO_THROW(params.validateValueConstraints(declarations));
    time_constraint.attribute("value") = "2025-01-01T10:00:00.124Z";
    // constraint timestamp > parameter timestamp and rule is equalTo, we throw
    EXPECT_THROW(params.validateValueConstraints(declarations), ConstraintViolation);
    time_constraint.attribute("rule") = "notEqualTo";
    // constraint timestamp > parameter timestamp and rule notEqualTo, we dont throw
    EXPECT_NO_THROW(params.validateValueConstraints(declarations));
    time_constraint.attribute("rule") = "lessThan";
    // constraint timestamp > parameter timestamp and rule lessThan, we dont throw
    EXPECT_NO_THROW(params.validateValueConstraints(declarations));
    time_constraint.attribute("rule") = "greaterThan";
    // constraint timestamp > parameter timestamp and rule greaterThan, we throw
    EXPECT_THROW(params.validateValueConstraints(declarations), ConstraintViolation);
    params.Clear();
}

TEST(ParameterTest, LocalValueConstraintsAndInvalidDefinitions)
{
    // Test will exercise the addParameterDeclarations function
    ScopedConstraintErrorMode constraint_mode;
    Parameters&               params = ScenarioReader::parameters;
    params.Clear();
    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_string(R"(
        <ParameterDeclarations>
          <ParameterDeclaration name="local" parameterType="integer" value="3">
            <ConstraintGroup><ValueConstraint rule="lessOrEqual" value="4"/></ConstraintGroup>
          </ParameterDeclaration>
        </ParameterDeclarations>)"));
    pugi::xml_node                            declarations = doc.child("ParameterDeclarations");
    OSCParameterDeclarations::ParameterStruct assignment;
    assignment.name      = "local";
    assignment.str_value = "5";
    params.catalog_param_assignments.push_back(assignment);
    EXPECT_THROW(params.addParameterDeclarations(declarations), ConstraintViolation);
    params.Clear();
    assignment.str_value = "4";
    params.catalog_param_assignments.push_back(assignment);
    EXPECT_NO_THROW(params.addParameterDeclarations(declarations));
    params.RestoreParameterDeclarations();

    pugi::xml_node constraint     = declarations.child("ParameterDeclaration").child("ConstraintGroup").child("ValueConstraint");
    constraint.attribute("value") = "${1 + 2}";
    constraint.attribute("rule")  = "equalTo";
    EXPECT_NO_THROW(params.addParameterDeclarations(declarations));
    params.RestoreParameterDeclarations();
    constraint.attribute("value") = "4";
    constraint.attribute("rule")  = "invalid";
    EXPECT_THROW(params.addParameterDeclarations(declarations), std::runtime_error);
    params.Clear();
    declarations.child("ParameterDeclaration").child("ConstraintGroup").remove_child("ValueConstraint");
    EXPECT_THROW(params.addParameterDeclarations(declarations), std::runtime_error);
    params.Clear();
}

TEST(ParameterTest, ValueConstraintParameterConditionVariableConditionIsSame)
{
    ScopedConstraintErrorMode constraint_mode;
    Parameters&               params = ScenarioReader::parameters;
    params.Clear();
    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_string(R"(
        <ParameterDeclarations>
          <ParameterDeclaration name="number" parameterType="double" value="1">
            <ConstraintGroup><ValueConstraint rule="equalTo" value="1"/></ConstraintGroup>
          </ParameterDeclaration>
        </ParameterDeclarations>)"));
    pugi::xml_node declarations = doc.child("ParameterDeclarations");
    pugi::xml_node constraint   = declarations.child("ParameterDeclaration").child("ConstraintGroup").child("ValueConstraint");
    params.parseGlobalParameterDeclarations(declarations);

    TrigByParameter condition;
    condition.parameters_                                   = &params;
    condition.parameterRef_                                 = "number";
    const std::array<std::pair<const char*, Rule>, 6> rules = {{{"equalTo", Rule::EQUAL_TO},
                                                                {"notEqualTo", Rule::NOT_EQUAL_TO},
                                                                {"greaterThan", Rule::GREATER_THAN},
                                                                {"greaterOrEqual", Rule::GREATER_OR_EQUAL},
                                                                {"lessThan", Rule::LESS_THAN},
                                                                {"lessOrEqual", Rule::LESS_OR_EQUAL}}};
    TrigByVariable                                    variable_condition;
    variable_condition.variables_   = &params;
    variable_condition.variableRef_ = "number";
    for (const auto& entry : rules)
    {
        constraint.attribute("rule") = entry.first;
        condition.rule_              = entry.second;
        variable_condition.rule_     = entry.second;
        for (const char* value : {"1", "1.0000005", "1.000002", "0.9999995", "0.999998"})
        {
            constraint.attribute("value") = value;
            condition.value_              = value;
            variable_condition.value_     = value;
            EXPECT_EQ(variable_condition.CheckCondition(0), condition.CheckCondition(0));
            if (condition.CheckCondition(0))
                EXPECT_NO_THROW(params.validateValueConstraints(declarations)) << entry.first << " " << value;
            else
                EXPECT_THROW(params.validateValueConstraints(declarations), ConstraintViolation) << entry.first << " " << value;
        }
    }
    params.Clear();
}

TEST(ParameterTest, ConstraintsUseStartupCallbackValues)
{
    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_file("../../../EnvironmentSimulator/Unittest/xosc/parameter_overwrite.xosc"));
    pugi::xml_node declaration                    = doc.child("OpenSCENARIO").child("ParameterDeclarations").append_child("ParameterDeclaration");
    declaration.append_attribute("name")          = "constrained";
    declaration.append_attribute("parameterType") = "double";
    declaration.append_attribute("value")         = "0";
    pugi::xml_node constraint                     = declaration.append_child("ConstraintGroup").append_child("ValueConstraint");
    constraint.append_attribute("rule")           = "greaterThan";
    constraint.append_attribute("value")          = "1";

    RegisterParameterDeclarationCallback([](void*) { ScenarioReader::parameters.setParameterValue("constrained", 2.0); }, nullptr);

    {  // Inside scope for automatic cleanup
        ScenarioEngine engine(doc);
        // Make sure we have value set at callback
        EXPECT_EQ(ScenarioReader::parameters.getParameterEntry("constrained")->str_value, "2.000000");
    }

    RegisterParameterDeclarationCallback(nullptr, nullptr);
}

TEST(ParameterTest, DateTimeAndUnsignedConditionsAndWrapping)
{
    pugi::xml_document xml_doc;
    pugi::xml_node     declarations = xml_doc.append_child("ParameterDeclarations");
    for (const auto& entry : {std::array<const char*, 3>{"count", "unsignedInt", "4294967295"},
                              std::array<const char*, 3>{"small", "unsignedShort", "65535"},
                              std::array<const char*, 3>{"time", "dateTime", "2025-01-01T10:00:00Z"}})
    {
        pugi::xml_node declaration                    = declarations.append_child("ParameterDeclaration");
        declaration.append_attribute("name")          = entry[0];
        declaration.append_attribute("parameterType") = entry[1];
        declaration.append_attribute("value")         = entry[2];
    }
    Parameters params;
    params.parseGlobalParameterDeclarations(declarations);

    unsigned int   count       = 0;
    unsigned short small_value = 0;
    ASSERT_EQ(params.setParameterValueByString("count", "4294967296"), 0);
    ASSERT_EQ(params.setParameterValueByString("small", "-1"), 0);
    ASSERT_EQ(params.getParameterValue("count", count), 0);
    EXPECT_EQ(count, 0u);
    ASSERT_EQ(params.getParameterValue("small", small_value), 0);
    EXPECT_EQ(small_value, 65535u);

    ASSERT_EQ(params.setParameterValue("count", 42u), 0);
    ASSERT_EQ(params.setParameterValue("small", static_cast<unsigned short>(10)), 0);
    ASSERT_EQ(params.setParameterValue("time", "2025-01-01T11:00:00+01:00"), 0);
    const char* borrowed_time = nullptr;
    ASSERT_EQ(params.getParameterValue("time", borrowed_time), 0);
    EXPECT_STREQ(borrowed_time, "2025-01-01T11:00:00+01:00");

    TrigByParameter condition;
    condition.parameters_   = &params;
    condition.parameterRef_ = "time";
    condition.value_        = "2025-01-01T10:00:00";
    condition.rule_         = Rule::EQUAL_TO;
    EXPECT_TRUE(condition.CheckCondition(0));
    condition.value_ = "2025-01-01T10:00:00.001Z";
    EXPECT_FALSE(condition.CheckCondition(0));
    condition.value_ = "2025-01-01T10:00:01Z";
    condition.rule_  = Rule::LESS_THAN;
    EXPECT_TRUE(condition.CheckCondition(0));
    condition.parameterRef_ = "count";
    condition.value_        = "41";
    condition.rule_         = Rule::GREATER_THAN;
    EXPECT_TRUE(condition.CheckCondition(0));

    VariableAddAction add(nullptr);
    add.variables_ = &params;
    add.name_      = "small";
    add.value_     = 3;
    add.Start(0);
    ASSERT_EQ(params.getParameterValue("small", small_value), 0);
    EXPECT_EQ(small_value, 13);
    add.value_ = -14;
    add.Start(0);
    ASSERT_EQ(params.getParameterValue("small", small_value), 0);
    EXPECT_EQ(small_value, 65535);  // It was 13, we subtract 14 so it wrapped back around
}

// Verify additional declarations of the same parameter will overwrite the previous one
TEST(ParameterTest, KeepLastParameterValueTest)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/parameter_overwrite.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_.size(), 1);
    ASSERT_EQ(se->GetScenarioReader()->parameters.GetNumberOfParameters(), 2);
    EXPECT_STREQ(se->GetScenarioReader()->parameters.parameterDeclarations_.Parameter[0].name.c_str(), "posX");
    EXPECT_NEAR(std::get<double>(se->GetScenarioReader()->parameters.parameterDeclarations_.Parameter[0].value), 20.0, 1e-3);
    EXPECT_STREQ(se->GetScenarioReader()->parameters.parameterDeclarations_.Parameter[1].name.c_str(), "posX");
    EXPECT_NEAR(std::get<double>(se->GetScenarioReader()->parameters.parameterDeclarations_.Parameter[1].value), 10.0, 1e-3);

    scenario_step(se, 0.0);

    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 20.0, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), 0.0, 1e-3);

    delete se;
}

// Verify modification of variables via actions
TEST(VariableTest, TestMultipleAndAddVariableValue)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/variable_modify.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_.size(), 1);
    ASSERT_EQ(se->GetScenarioReader()->variables.GetNumberOfParameters(), 1);
    EXPECT_STREQ(se->GetScenarioReader()->variables.parameterDeclarations_.Parameter[0].name.c_str(), "MyVariable1");
    EXPECT_EQ(std::get<int>(se->GetScenarioReader()->variables.parameterDeclarations_.Parameter[0].value), 4);

    scenario_step(se, 0.0);

    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 50.0, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.5349, 1e-3);

    double dt = 0.1;
    while (se->getSimulationTime() < 4.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_EQ(std::get<int>(se->GetScenarioReader()->variables.parameterDeclarations_.Parameter[0].value), 19);  // 4 * 3 + 7
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 89.1488, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.5349, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->GetSpeed(), 0.0, 1e-3);

    delete se;
}

// Test junction selector functionality
// Utilizing fabriksgatan 4 way intersection
// Car will always drive on road 0, north towards the intersection
// 4 loops:
//   1. 270 degrees -> take right (road 1)
//   2. -90 degrees -> take right (road 1)
//   3. 0 degrees -> go straight (road 2)
//   4. 90 degrees -> go left (road 3)

TEST(JunctionTest, JunctionSelectorTest)
{
    double dt = 0.01;

    double       angles[]    = {3 * M_PI_2, -M_PI_2, 0.0, M_PI_2};
    int          roadIds[]   = {1, 1, 2, 3};
    const double durations[] = {2.5, 2.5, 2.6, 2.8};  // Make sure car gets gets out of the intersection

    for (int i = 0; i < static_cast<int>(sizeof(angles) / sizeof(double)); i++)
    {
        ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/junction-selector.xosc");
        scenario_step(se, 0.0);
        ASSERT_NE(se, nullptr);

        se->entities_.object_[0]->SetJunctionSelectorStrategy(roadmanager::Junction::JunctionStrategyType::SELECTOR_ANGLE);
        se->entities_.object_[0]->SetJunctionSelectorAngle(angles[i]);
        while (se->getSimulationTime() < durations[i] && se->GetQuitFlag() != true)
        {
            scenario_step(se, dt);
        }
        ASSERT_EQ(se->entities_.object_[0]->pos_.GetTrackId(), roadIds[i]);
        delete se;
    }
}

// Verify cars move correctly through connected junctions, reaching expected position
TEST(JunctionTest, TestConnectivityTroughHeadToHeadJunctions)
{
    double dt = 0.1;

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/connected_junctions_simple.xosc");
    scenario_step(se, 0.0);
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_.size(), 2);

    while (se->getSimulationTime() < 12.0 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_EQ(se->entities_.object_[0]->pos_.GetTrackId(), 2);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetLaneId(), -2);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetS(), 55.277, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 255.2777, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -6.0, 1e-3);

    EXPECT_EQ(se->entities_.object_[1]->pos_.GetTrackId(), 1);
    EXPECT_EQ(se->entities_.object_[1]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetS(), 44.7222, 1e-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetX(), 44.7222, 1e-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetY(), -2.0, 1e-3);

    delete se;
}

TEST(ConditionTest, CollisionTest)
{
    double       dt           = 0.01;
    const double timestamps[] = {5.24, 5.25, 6.25, 6.26, 7.10, 8.78};

    ASSERT_EQ(SE_Env::Inst().GetCollisionDetection(), false);  // Should be disabled by default

    SE_Env::Inst().SetCollisionDetection(true);

    // Initialize the scenario and disable interactive controller
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/test-collision-detection.xosc", true);
    scenario_step(se, 0.0);
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(SE_Env::Inst().GetCollisionDetection(), true);  // Should be enabled by now

    while (se->getSimulationTime() < timestamps[0] - SMALL_NUMBER && se->GetQuitFlag() != true)
    {
        scenario_step(se, dt);
    }
    EXPECT_EQ(se->entities_.object_[0]->collisions_.size(), 0);
    EXPECT_EQ(se->entities_.object_[1]->collisions_.size(), 0);
    EXPECT_EQ(se->entities_.object_[2]->collisions_.size(), 0);

    while (se->getSimulationTime() < timestamps[1] - SMALL_NUMBER && se->GetQuitFlag() != true)
    {
        scenario_step(se, dt);
    }
    EXPECT_EQ(se->entities_.object_[0]->collisions_.size(), 1);
    EXPECT_EQ(se->entities_.object_[0]->collisions_[0], se->entities_.object_[2]);
    EXPECT_EQ(se->entities_.object_[1]->collisions_.size(), 0);
    EXPECT_EQ(se->entities_.object_[2]->collisions_.size(), 1);
    EXPECT_EQ(se->entities_.object_[2]->collisions_[0], se->entities_.object_[0]);

    while (se->getSimulationTime() < timestamps[2] - SMALL_NUMBER && se->GetQuitFlag() != true)
    {
        scenario_step(se, dt);
    }
    EXPECT_EQ(se->entities_.object_[0]->collisions_.size(), 1);
    EXPECT_EQ(se->entities_.object_[0]->collisions_[0], se->entities_.object_[2]);
    EXPECT_EQ(se->entities_.object_[1]->collisions_.size(), 0);
    EXPECT_EQ(se->entities_.object_[2]->collisions_.size(), 1);
    EXPECT_EQ(se->entities_.object_[2]->collisions_[0], se->entities_.object_[0]);

    while (se->getSimulationTime() < timestamps[3] - SMALL_NUMBER && se->GetQuitFlag() != true)
    {
        scenario_step(se, dt);
    }
    EXPECT_EQ(se->entities_.object_[0]->collisions_.size(), 2);
    EXPECT_EQ(se->entities_.object_[0]->collisions_[0], se->entities_.object_[2]);
    EXPECT_EQ(se->entities_.object_[0]->collisions_[1], se->entities_.object_[1]);
    EXPECT_EQ(se->entities_.object_[1]->collisions_.size(), 1);
    EXPECT_EQ(se->entities_.object_[1]->collisions_[0], se->entities_.object_[0]);
    EXPECT_EQ(se->entities_.object_[2]->collisions_.size(), 1);
    EXPECT_EQ(se->entities_.object_[2]->collisions_[0], se->entities_.object_[0]);

    while (se->getSimulationTime() < timestamps[4] - SMALL_NUMBER && se->GetQuitFlag() != true)
    {
        scenario_step(se, dt);
    }
    EXPECT_EQ(se->entities_.object_[0]->Collision(se->entities_.object_[1]), true);
    EXPECT_EQ(se->entities_.object_[0]->Collision(se->entities_.object_[2]), false);
    EXPECT_EQ(se->entities_.object_[0]->collisions_.size(), 1);
    EXPECT_EQ(se->entities_.object_[0]->collisions_[0], se->entities_.object_[1]);
    EXPECT_EQ(se->entities_.object_[1]->collisions_.size(), 1);
    EXPECT_EQ(se->entities_.object_[1]->collisions_[0], se->entities_.object_[0]);
    EXPECT_EQ(se->entities_.object_[2]->collisions_.size(), 0);

    while (se->getSimulationTime() < timestamps[5] - SMALL_NUMBER && se->GetQuitFlag() != true)
    {
        scenario_step(se, dt);
    }
    EXPECT_EQ(se->entities_.object_[0]->Collision(se->entities_.object_[1]), false);
    EXPECT_EQ(se->entities_.object_[0]->Collision(se->entities_.object_[2]), false);
    EXPECT_EQ(se->entities_.object_[0]->collisions_.size(), 0);
    EXPECT_EQ(se->entities_.object_[1]->collisions_.size(), 0);
    EXPECT_EQ(se->entities_.object_[2]->collisions_.size(), 0);

    delete se;
}

TEST(ControllerTest, UDPDriverModelTestAsynchronous)
{
    double dt = 0.01;

    ScenarioEngine* se = new ScenarioEngine("../../../scripts/udp_driver/two_cars_in_open_space.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_.size(), 2);

    // unique ports to prevent conflicts between CI images and runs
    unsigned short base_port = 61900;

#ifdef _WIN32
    base_port = 61900;
#elif defined __APPLE__
    base_port = 61904;
#elif defined __linux__
    base_port = 61908;
#endif
#ifdef _DEBUG
    base_port = static_cast<unsigned short>(base_port + 2);
#endif
#ifdef _USE_OSG  // separate CI runs for slim vs full esmini, to avoid port conflicts
    base_port = static_cast<unsigned short>(base_port + 1);
#endif

    // Replace controllers
    for (size_t i = 0; i < 2; i++)
    {
        scenarioengine::Controller::InitArgs args;
        args.name            = "UDPDriverModel Controller";
        args.type            = CONTROLLER_UDP_DRIVER_TYPE_NAME;
        args.parameters      = 0;
        args.scenario_engine = se;
        args.properties      = new OSCProperties();
        OSCProperties::Property property;
        property.name_  = "port";
        property.value_ = std::to_string(0);
        args.properties->property_.push_back(property);
        property.name_  = "basePort";
        property.value_ = std::to_string(base_port);
        args.properties->property_.push_back(property);
        property.name_  = "inputMode";
        property.value_ = "vehicleStateXYH";
        args.properties->property_.push_back(property);
        ControllerUDPDriver* controller = reinterpret_cast<ControllerUDPDriver*>(InstantiateControllerUDPDriver(&args));

        for (auto ctrl : se->entities_.object_[i]->controllers_)
        {
            se->entities_.object_[i]->UnassignController(ctrl);
            delete ctrl;
        }
        delete args.properties;
        se->scenarioReader->controller_[i] = controller;
        se->entities_.object_[i]->AssignController(controller);
        controller->LinkObject(se->entities_.object_[i]);
    }

    // assign controllers
    scenario_step(se, dt);

    // stimulate driver input
    UDPClient* udpClient = new UDPClient(base_port, "127.0.0.1");

    ControllerUDPDriver::DMMessage msg;

    msg.header.frameNumber = 0;
    msg.header.version     = 1;
    msg.header.objectId    = 0;
    msg.header.inputMode   = static_cast<int>(ControllerUDPDriver::InputMode::VEHICLE_STATE_XYH);

    msg.message.stateXYH.x          = 20.0;
    msg.message.stateXYH.y          = 30.0;
    msg.message.stateXYH.h          = 0.3;
    msg.message.stateXYH.speed      = 30.0;
    msg.message.stateXYH.wheelAngle = 0.1;
    msg.message.stateXYH.deadReckon = 0;

    udpClient->Send(reinterpret_cast<char*>(&msg), sizeof(msg));

    // Make sure last message is applied
    msg.message.stateXYZHPR.y = 40;
    udpClient->Send(reinterpret_cast<char*>(&msg), sizeof(msg));

    // read messages and report updated states
    scenario_step(se, dt);

    EXPECT_DOUBLE_EQ(se->entities_.object_[0]->pos_.GetY(), 40.0);

    // another step, make sure no dead-reckoning happen
    scenario_step(se, dt);
    EXPECT_DOUBLE_EQ(se->entities_.object_[0]->pos_.GetX(), 20.0);
    EXPECT_DOUBLE_EQ(se->entities_.object_[0]->pos_.GetY(), 40.0);

    // now, do not update position but enable dead reckoning
    msg.message.stateXYH.deadReckon = 1;
    udpClient->Send(reinterpret_cast<char*>(&msg), sizeof(msg));

    scenario_step(se, dt);
    EXPECT_DOUBLE_EQ(se->entities_.object_[0]->pos_.GetX(), 20.0);

    scenario_step(se, dt);
    // Now, the dead reckoning should have kicked in
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 20.287, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), 40.089, 1E-3);

    delete se;
    delete udpClient;

    // make a pause before launcing next test to allow socket port to be fully released
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
}

TEST(ControllerTest, UDPDriverModelTestSynchronous)
{
    double dt = 0.01;

    ScenarioEngine* se = new ScenarioEngine("../../../scripts/udp_driver/two_cars_in_open_space.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_.size(), 2);

    // unique ports to prevent conflicts between CI images and runs
    unsigned short base_port = 61912;
#ifdef _WIN32
    base_port = 61912;
#elif defined __APPLE__
    base_port = 61916;
#elif defined __linux__
    base_port = 61920;
#endif
#ifdef _DEBUG
    base_port = static_cast<unsigned short>(base_port + 2);
#endif
#ifdef _USE_OSG  // separate CI runs for slim vs full esmini, to avoid port conflicts
    base_port = static_cast<unsigned short>(base_port + 1);
#endif

    // Replace controllers
    for (size_t i = 0; i < 2; i++)
    {
        scenarioengine::Controller::InitArgs args;
        args.name            = "UDPDriverModel Controller";
        args.type            = CONTROLLER_UDP_DRIVER_TYPE_NAME;
        args.parameters      = 0;
        args.scenario_engine = se;
        args.properties      = new OSCProperties();
        OSCProperties::Property property;
        property.name_  = "execMode";
        property.value_ = "synchronous";
        args.properties->property_.push_back(property);
        property.name_  = "port";
        property.value_ = std::to_string(0);
        args.properties->property_.push_back(property);
        property.name_  = "basePort";
        property.value_ = std::to_string(base_port);
        args.properties->property_.push_back(property);
        property.name_  = "inputMode";
        property.value_ = "vehicleStateXYZHPR";
        args.properties->property_.push_back(property);
        property.name_  = "timoutMs";
        property.value_ = std::to_string(500);
        args.properties->property_.push_back(property);
        ControllerUDPDriver* controller = reinterpret_cast<ControllerUDPDriver*>(InstantiateControllerUDPDriver(&args));

        for (auto ctrl : se->entities_.object_[i]->controllers_)
        {
            se->entities_.object_[i]->UnassignController(ctrl);
            delete ctrl;
        }
        delete args.properties;
        se->scenarioReader->controller_[i] = controller;
        se->entities_.object_[i]->AssignController(controller);
        controller->LinkObject(se->entities_.object_[i]);
    }

    // assign controllers
    scenario_step(se, dt);

    // stimulate driver input
    UDPClient* udpClient = new UDPClient(base_port, "127.0.0.1");

    ControllerUDPDriver::DMMessage msg;

    msg.header.frameNumber = 0;
    msg.header.version     = 1;
    msg.header.objectId    = 0;
    msg.header.inputMode   = static_cast<int>(ControllerUDPDriver::InputMode::VEHICLE_STATE_XYZHPR);

    msg.message.stateXYZHPR.h          = 0.3;
    msg.message.stateXYZHPR.x          = 20.0;
    msg.message.stateXYZHPR.y          = 30.0;
    msg.message.stateXYZHPR.deadReckon = 0;

    udpClient->Send(reinterpret_cast<char*>(&msg), sizeof(msg));

    // Put another message on queue of first vehicle
    msg.header.frameNumber++;
    msg.message.stateXYZHPR.y = 40;
    udpClient->Send(reinterpret_cast<char*>(&msg), sizeof(msg));

    // read messages and report updated states
    scenario_step(se, dt);

    // In synchronous mode one message is consumed each time step
    // Expect the first message to be applied, the second has not
    // yet been processed
    EXPECT_DOUBLE_EQ(se->entities_.object_[0]->pos_.GetY(), 30.0);

    // another step for scenarioengine to fetch and apply the second message
    scenario_step(se, dt);
    EXPECT_DOUBLE_EQ(se->entities_.object_[0]->pos_.GetY(), 40.0);

    // second vehicle has not been updated (no message sent)
    scenario_step(se, dt);
    EXPECT_DOUBLE_EQ(se->entities_.object_[1]->pos_.GetY(), 6.5);

    // Create a sender for second vehicle as well
    UDPClient* udpClient2 = new UDPClient(static_cast<unsigned short>(base_port + 1), "127.0.0.1");

    msg.header.frameNumber = 0;
    msg.header.version     = 1;
    msg.header.objectId    = 1;
    msg.header.inputMode   = static_cast<int>(ControllerUDPDriver::InputMode::VEHICLE_STATE_XYZHPR);

    msg.message.stateXYZHPR.h          = 0.3;
    msg.message.stateXYZHPR.x          = 90.0;
    msg.message.stateXYZHPR.y          = -10.0;
    msg.message.stateXYZHPR.deadReckon = 0;

    udpClient2->Send(reinterpret_cast<char*>(&msg), sizeof(msg));

    msg.header.frameNumber    = 2;
    msg.header.objectId       = 0;
    msg.message.stateXYZHPR.x = 150.0;
    udpClient->Send(reinterpret_cast<char*>(&msg), sizeof(msg));

    scenario_step(se, dt);
    EXPECT_DOUBLE_EQ(se->entities_.object_[0]->pos_.GetX(), 150.0);
    EXPECT_DOUBLE_EQ(se->entities_.object_[1]->pos_.GetX(), 90.0);
    EXPECT_DOUBLE_EQ(se->entities_.object_[1]->pos_.GetY(), -10.0);

    delete se;
    delete udpClient;
    delete udpClient2;

    std::this_thread::sleep_for(std::chrono::milliseconds(50));
}

TEST(ControllerTest, TestFollowReferenceController)
{
    double dt = 0.05;

    ScenarioEngine* se = new ScenarioEngine("../../../resources/xosc/follow_reference.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_.size(), 2);

    scenario_step(se, 0.0);

    // check initial state of Ego and reference/ghost
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 10.0, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.5349, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->GetSpeed(), 0.0, 1e-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetX(), 10.0, 1e-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetY(), -1.5349, 1e-3);
    EXPECT_NEAR(se->entities_.object_[1]->GetSpeed(), 0.0, 1e-3);
    ASSERT_TRUE(se->entities_.object_[1]->IsGhost());
    const Vehicle* ghost = static_cast<const Vehicle*>(se->entities_.object_[1]);
    ASSERT_EQ(ghost->GetWheelData().size(), 4);
    EXPECT_EQ(ghost->GetWheelData()[0].axle, 0);
    EXPECT_EQ(ghost->GetWheelData()[0].index, 0);
    EXPECT_NEAR(ghost->GetWheelData()[0].x, 2.98, 1e-3);

    // move forward to just after the linear lane change started, check state sample at that point
    while (se->getSimulationTime() < 9.2 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 119.5221, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), 1.3554, 1e-3);
    EXPECT_NEAR(se->entities_.object_[0]->GetSpeed(), 13.8862, 1e-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetX(), 118.8163, 1e-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetY(), 1.2280, 1e-3);
    EXPECT_NEAR(se->entities_.object_[1]->GetSpeed(), 13.8888, 1e-3);

    delete se;
}

class FollowGhostOverrideTest : public ::testing::TestWithParam<const char*>
{
};

TEST_P(FollowGhostOverrideTest, IndependentDomainsAndRelease)
{
    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_file("../../../EnvironmentSimulator/Unittest/xosc/follow_ghost_override_test.xosc"));
    auto parameters = doc.child("OpenSCENARIO").child("ParameterDeclarations");
    parameters.find_child_by_attribute("name", "follow_mode").attribute("value").set_value(GetParam());
    for (const char* rate : {"steering_rate", "throttle_rate", "brake_rate"})
    {
        parameters.find_child_by_attribute("name", rate).attribute("value").set_value(-1.0);
    }

    ScenarioEngine engine(doc);
    scenario_step(&engine, 0.0);
    ASSERT_EQ(engine.entities_.object_.size(), 2);
    auto* ego   = engine.entities_.object_[0];
    auto* ghost = ego->GetGhost();
    ASSERT_NE(ghost, nullptr);
    const double dt = 0.1;
    while (engine.getSimulationTime() < 2.2 - SMALL_NUMBER)
    {
        scenario_step(&engine, dt);
    }

    EXPECT_NEAR(ego->wheel_angle_, 0.1, 1e-6);
    EXPECT_NEAR(ego->GetSpeed(), 10.0, 1e-6);
    EXPECT_GT(ego->pos_.GetY(), -1.5);
    EXPECT_NEAR(ghost->pos_.GetY(), -1.535, 1e-3);
    EXPECT_FALSE(ghost->overrideActionList[Object::OVERRIDE_STEERING_WHEEL].active);

    auto& steering  = ego->overrideActionList[Object::OVERRIDE_STEERING_WHEEL];
    auto& throttle  = ego->overrideActionList[Object::OVERRIDE_THROTTLE];
    auto& brake     = ego->overrideActionList[Object::OVERRIDE_BRAKE];
    throttle.active = true;
    throttle.value  = 0.5;
    brake.active    = true;
    brake.value     = 0.5;
    double speed    = ego->GetSpeed();
    scenario_step(&engine, dt);
    EXPECT_NEAR(ego->GetSpeed(), speed - 0.5, 1e-6);
    EXPECT_NEAR(ego->wheel_angle_, 0.1, 1e-6);

    throttle.active = false;
    brake.value     = 0.0;
    speed           = ego->GetSpeed();
    scenario_step(&engine, dt);
    EXPECT_NEAR(ego->GetSpeed(), speed, 1e-6);
    brake.active    = false;
    throttle.active = true;
    throttle.value  = 0.0;
    scenario_step(&engine, dt);
    EXPECT_NEAR(ego->GetSpeed(), speed, 1e-6);

    throttle.active = false;
    brake.active    = true;
    brake.value     = 1.0;
    while (engine.getSimulationTime() < 3.9 - SMALL_NUMBER)
    {
        scenario_step(&engine, dt);
    }
    EXPECT_DOUBLE_EQ(ego->GetSpeed(), 0.0);
    EXPECT_NEAR(ego->wheel_angle_, 0.1, 1e-6);

    while (engine.getSimulationTime() < 5.5 - SMALL_NUMBER)
    {
        scenario_step(&engine, dt);
    }
    EXPECT_FALSE(steering.active);
    EXPECT_FALSE(throttle.active);
    EXPECT_FALSE(brake.active);
    EXPECT_NEAR(ego->GetSpeed(), ghost->GetSpeed(), 1e-3);
    EXPECT_GT(fabs(ego->wheel_angle_ - 0.1), 0.01);
}

TEST_P(FollowGhostOverrideTest, InactiveDomains)
{
    for (bool lateral_active : {false, true})
    {
        SCOPED_TRACE(lateral_active);
        pugi::xml_document doc;
        ASSERT_TRUE(doc.load_file("../../../EnvironmentSimulator/Unittest/xosc/follow_ghost_override_test.xosc"));
        auto parameters = doc.child("OpenSCENARIO").child("ParameterDeclarations");
        parameters.find_child_by_attribute("name", "follow_mode").attribute("value").set_value(GetParam());
        parameters.find_child_by_attribute("name", "steering_rate").attribute("value").set_value(-1.0);
        parameters.find_child_by_attribute("name", "throttle_active").attribute("value").set_value(lateral_active);
        parameters.find_child_by_attribute("name", "brake_active").attribute("value").set_value(lateral_active);
        if (lateral_active)
        {
            doc.select_node("//OverrideControllerValueAction/Brake/BrakePercent").node().set_name("BrakeForce");
        }
        auto activation = doc.child("OpenSCENARIO")
                              .child("Storyboard")
                              .child("Init")
                              .child("Actions")
                              .child("Private")
                              .last_child()
                              .child("ControllerAction")
                              .first_child();
        activation.attribute("lateral").set_value(lateral_active);
        activation.attribute("longitudinal").set_value(!lateral_active);
        ScenarioEngine engine(doc);
        auto&          logger          = txtLogger;
        const auto     buffer_capacity = logger.GetBufferCapacity();
        logger.SetBufferCapacity(1024);
        scenario_step(&engine, 0.0);
        while (engine.getSimulationTime() < 3.0 - SMALL_NUMBER)
        {
            scenario_step(&engine, 0.1);
        }
        bool brake_force_warning = false;
        for (const auto& message : logger.GetBuffer())
        {
            brake_force_warning |= message.find("FollowGhost only supports BrakePercent overrides") != std::string::npos;
        }
        logger.SetBufferCapacity(buffer_capacity);
        EXPECT_FALSE(brake_force_warning);
        auto* ego = engine.entities_.object_[0];
        EXPECT_NEAR(ego->GetSpeed(), 10.0, 1e-6);
        EXPECT_NEAR(ego->wheel_angle_, lateral_active ? 0.1 : 0.0, 1e-6);
        if (!lateral_active)
        {
            EXPECT_NEAR(ego->pos_.GetY(), -1.535, 1e-3);
        }
    }
}

TEST_P(FollowGhostOverrideTest, SteeringRate)
{
    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_file("../../../EnvironmentSimulator/Unittest/xosc/follow_ghost_override_test.xosc"));
    auto parameters = doc.child("OpenSCENARIO").child("ParameterDeclarations");
    parameters.find_child_by_attribute("name", "follow_mode").attribute("value").set_value(GetParam());
    parameters.find_child_by_attribute("name", "steering_value").attribute("value").set_value(0.03);
    ScenarioEngine engine(doc);
    scenario_step(&engine, 0.0);
    while (engine.getSimulationTime() < 2.0 - SMALL_NUMBER)
    {
        scenario_step(&engine, 0.1);
    }
    auto* ego      = engine.entities_.object_[0];
    auto& steering = ego->overrideActionList[Object::OVERRIDE_STEERING_WHEEL];
    ASSERT_TRUE(steering.active);
    EXPECT_NEAR(ego->wheel_angle_, 0.0, 1e-6);
    for (int step = 1; step <= 7; step++)
    {
        scenario_step(&engine, 0.1);
        EXPECT_NEAR(ego->wheel_angle_, std::min(0.005 * step, 0.03), 1e-6);
        EXPECT_NEAR(ego->GetSpeed(), 10.0, 1e-6);
    }

    steering.value = -0.02;
    scenario_step(&engine, 0.2);
    EXPECT_NEAR(ego->wheel_angle_, 0.02, 1e-6);
    scenario_step(&engine, 0.05);
    EXPECT_NEAR(ego->wheel_angle_, 0.0175, 1e-6);
    steering.maxRate = 0.0;
    scenario_step(&engine, 0.1);
    EXPECT_NEAR(ego->wheel_angle_, 0.0175, 1e-6);
    steering.maxRate = 1.0;
    scenario_step(&engine, 0.1);
    EXPECT_NEAR(ego->wheel_angle_, -0.02, 1e-6);
    steering.value   = 0.5;
    steering.maxRate = 0.05;
    scenario_step(&engine, 0.0);
    EXPECT_NEAR(ego->wheel_angle_, -0.02, 1e-6);
    steering.maxRate = -1.0;
    scenario_step(&engine, 0.1);
    EXPECT_NEAR(ego->wheel_angle_, 0.5, 1e-6);
    steering.value   = 2.0;
    steering.maxRate = 100.0;
    scenario_step(&engine, 0.1);
    EXPECT_NEAR(ego->wheel_angle_, M_PI / 3.0, 1e-6);
}

TEST_P(FollowGhostOverrideTest, PedalRates)
{
    for (auto type : {Object::OVERRIDE_THROTTLE, Object::OVERRIDE_BRAKE})
    {
        SCOPED_TRACE(type);
        pugi::xml_document doc;
        ASSERT_TRUE(doc.load_file("../../../EnvironmentSimulator/Unittest/xosc/follow_ghost_override_test.xosc"));
        auto parameters = doc.child("OpenSCENARIO").child("ParameterDeclarations");
        parameters.find_child_by_attribute("name", "follow_mode").attribute("value").set_value(GetParam());
        parameters.find_child_by_attribute("name", "steering_active").attribute("value").set_value(false);
        parameters.find_child_by_attribute("name", type == Object::OVERRIDE_THROTTLE ? "throttle_active" : "brake_active")
            .attribute("value")
            .set_value(true);
        ScenarioEngine engine(doc);
        scenario_step(&engine, 0.0);
        while (engine.getSimulationTime() < 2.0 - SMALL_NUMBER)
        {
            scenario_step(&engine, 0.1);
        }
        auto*        ego            = engine.entities_.object_[0];
        auto&        pedal          = ego->overrideActionList[type];
        auto&        other          = ego->overrideActionList[type == Object::OVERRIDE_THROTTLE ? Object::OVERRIDE_BRAKE : Object::OVERRIDE_THROTTLE];
        const double scale          = type == Object::OVERRIDE_THROTTLE ? 10.0 : -20.0;
        const auto   step_and_check = [&](double dt, double level)
        {
            const double speed = ego->GetSpeed();
            scenario_step(&engine, dt);
            EXPECT_NEAR(ego->GetSpeed(), speed + scale * level * dt, 1e-6);
            EXPECT_NEAR(ego->wheel_angle_, 0.0, 1e-6);
        };

        ASSERT_TRUE(pedal.active);
        for (int step = 1; step <= 7; step++)
        {
            step_and_check(0.1, std::min(0.05 * step, 0.3));
        }
        pedal.value = 0.1;
        step_and_check(0.2, 0.2);
        step_and_check(0.0, 0.2);
        pedal.maxRate = 0.0;
        step_and_check(0.1, 0.2);
        pedal.maxRate = -1.0;
        pedal.value   = 0.05;
        step_and_check(0.1, 0.05);

        pedal.active = false;
        other.active = true;
        other.value  = 0.0;
        step_and_check(0.1, 0.0);
        pedal.active  = true;
        pedal.value   = 0.3;
        pedal.maxRate = 0.5;
        step_and_check(0.1, 0.05);

        other.value        = 0.2;
        other.maxRate      = 0.25;
        const double speed = ego->GetSpeed();
        scenario_step(&engine, 0.1);
        const double other_scale = type == Object::OVERRIDE_THROTTLE ? -20.0 : 10.0;
        EXPECT_NEAR(ego->GetSpeed(), speed + (scale * 0.1 + other_scale * 0.025) * 0.1, 1e-6);
    }
}

TEST_P(FollowGhostOverrideTest, IndependentDomainsOnChangingGhostTrail)
{
    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_file("../../../EnvironmentSimulator/Unittest/xosc/follow_ghost_override_domains.xosc"));
    doc.child("OpenSCENARIO").child("ParameterDeclarations").find_child_by_attribute("name", "follow_mode").attribute("value").set_value(GetParam());

    ScenarioEngine engine(doc);
    scenario_step(&engine, 0.0);
    ASSERT_EQ(engine.entities_.object_.size(), 2);
    auto* ego   = engine.entities_.object_[0];
    auto* ghost = ego->GetGhost();
    ASSERT_NE(ghost, nullptr);
    bool       check_ghost_gap = false;
    const auto advance_to      = [&](double time)
    {
        int steps = 0;
        while (engine.getSimulationTime() < time - SMALL_NUMBER && steps++ < 250)
        {
            scenario_step(&engine, 0.1);
            if (check_ghost_gap)
            {
                EXPECT_GT(ghost->pos_.GetX() - ego->pos_.GetX(), 5.0) << "time " << engine.getSimulationTime();
            }
        }
        EXPECT_GE(engine.getSimulationTime(), time - SMALL_NUMBER);
    };

    advance_to(0.5);
    EXPECT_TRUE(ego->overrideActionList[Object::OVERRIDE_STEERING_WHEEL].active);
    EXPECT_FALSE(ego->overrideActionList[Object::OVERRIDE_THROTTLE].active);
    EXPECT_NEAR(ego->wheel_angle_, 0.0, 1e-6);
    EXPECT_NEAR(ego->pos_.GetY(), -6.0, 0.05);
    EXPECT_GT(ghost->pos_.GetY(), -5.0);
    EXPECT_LT(ghost->pos_.GetY(), -2.1);
    EXPECT_NEAR(ego->GetSpeed(), 10.0, 1e-6);

    advance_to(3.0);
    EXPECT_NEAR(ego->pos_.GetY(), -6.0, 0.05);
    EXPECT_NEAR(ghost->pos_.GetY(), -2.0, 0.05);
    EXPECT_NEAR(ego->GetSpeed(), 10.0, 1e-6);

    advance_to(4.5);
    EXPECT_NEAR(ego->wheel_angle_, -0.045, 1e-6);
    EXPECT_LT(ego->pos_.GetY(), -6.2);
    EXPECT_NEAR(ego->GetSpeed(), 10.0, 1e-6);

    advance_to(4.9);
    EXPECT_TRUE(ego->overrideActionList[Object::OVERRIDE_STEERING_WHEEL].active);
    EXPECT_LT(ego->pos_.GetY(), -6.8);

    advance_to(5.5);
    EXPECT_FALSE(ego->overrideActionList[Object::OVERRIDE_STEERING_WHEEL].active);
    EXPECT_TRUE(ego->overrideActionList[Object::OVERRIDE_THROTTLE].active);
    EXPECT_GT(ego->wheel_angle_, 0.01);
    check_ghost_gap = true;

    advance_to(6.0);
    const double ghost_y_before_lane_change = ghost->pos_.GetY();
    const double ego_y_before_lane_change   = ego->pos_.GetY();
    advance_to(7.0);
    EXPECT_GT(ghost->pos_.GetY(), ghost_y_before_lane_change + 2.0);
    EXPECT_NEAR(ego->pos_.GetY(), ego_y_before_lane_change, 0.3);
    const double lateral_error = fabs(ego->pos_.GetY() - ghost->pos_.GetY());
    EXPECT_GT(lateral_error, 2.0);
    EXPECT_NEAR(ego->GetSpeed(), 10.0, 1e-6);

    advance_to(8.5);
    EXPECT_FALSE(ego->overrideActionList[Object::OVERRIDE_STEERING_WHEEL].active);
    EXPECT_TRUE(ego->overrideActionList[Object::OVERRIDE_THROTTLE].active);
    EXPECT_GT(ego->wheel_angle_, 0.04);
    EXPECT_GT(ego->pos_.GetY(), ego_y_before_lane_change + 1.0);
    EXPECT_NEAR(ghost->pos_.GetY(), -2.0, 0.05);
    EXPECT_NEAR(ego->GetSpeed(), 10.0, 1e-6);

    advance_to(10.5);
    EXPECT_LT(fabs(ego->pos_.GetY() - ghost->pos_.GetY()), 0.2);
    EXPECT_LT(fabs(ego->pos_.GetY() - ghost->pos_.GetY()), lateral_error);
    EXPECT_NEAR(ghost->GetSpeed(), 20.0, 1e-6);
    EXPECT_NEAR(ego->GetSpeed(), 10.0, 1e-6);

    advance_to(13.5);
    EXPECT_NEAR(ghost->GetSpeed(), 5.0, 1e-6);
    EXPECT_NEAR(ego->GetSpeed(), 10.0, 1e-6);
    EXPECT_FALSE(ego->overrideActionList[Object::OVERRIDE_BRAKE].active);

    advance_to(14.0);
    EXPECT_NEAR(ghost->GetSpeed(), 0.0, 1e-6);
    EXPECT_NEAR(ego->GetSpeed(), 10.0, 1e-6);

    advance_to(14.5);
    EXPECT_TRUE(ego->overrideActionList[Object::OVERRIDE_BRAKE].active);
    EXPECT_NEAR(ego->GetSpeed(), 7.5, 1e-6);
    advance_to(16.5);
    EXPECT_NEAR(ego->GetSpeed(), 0.0, 1e-6);
}

INSTANTIATE_TEST_SUITE_P(FollowModes, FollowGhostOverrideTest, ::testing::Values("time", "position"));

TEST(RoadOrientationTest, TestElevationPitchRoll)
{
    double dt = 0.1;

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/elevations.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_.size(), 4);

    // Fast forward
    while (se->getSimulationTime() < (5.0 - SMALL_NUMBER))
    {
        scenario_step(se, dt);
    }

    // Check vehicle orientation
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetZ(), -0.56818, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetP(), 0.00930, 1e-5);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetR(), 0.37918, 1e-5);

    // Fast forward
    while (se->getSimulationTime() < (6.0 - SMALL_NUMBER))
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetZ(), 0.47815, 1e-4);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetP(), 6.27260, 1e-4);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetR(), 5.96639, 1e-4);

    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetZ(), 13.24676, 1e-4);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetP(), 0.27808, 1e-4);
    EXPECT_NEAR(GetAngleDifference(se->entities_.object_[2]->pos_.GetR(), 0.0), 0.0, 1e-5);

    delete se;
}

TEST(ActionDynamicsTest, TestDynamicsTimeDimension)
{
    OSCPrivateAction::TransitionDynamics td;
    double                               p_target = 0.0;
    double                               v_start  = 0.0;
    double                               v_target = 0.0;

    td.dimension_ = OSCPrivateAction::DynamicsDimension::TIME;
    td.shape_     = OSCPrivateAction::DynamicsShape::LINEAR;

    p_target = 10.0;
    v_start  = 0.0;
    v_target = 100.0;
    td.SetParamTargetVal(p_target);
    td.SetStartVal(v_start);
    td.SetTargetVal(v_target);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(1.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (1.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(4.0);  // to 5.0s
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (5.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(5.0);  // to 10.0s
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (10.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));

    p_target = 5.0;
    v_start  = 10.0;
    v_target = 50.0;
    td.Reset();
    td.SetParamTargetVal(p_target);
    td.SetStartVal(v_start);
    td.SetTargetVal(v_target);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(1.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (1.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(2.0);  // to 3.0s
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (3.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(2.0);  // to 5.0s
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (5.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));

    p_target = 8.0;
    v_start  = 10.0;
    v_target = -50.0;
    td.Reset();
    td.SetParamTargetVal(p_target);
    td.SetStartVal(v_start);
    td.SetTargetVal(v_target);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(1.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (1.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(4.0);  // to 5.0s
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (5.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(3.0);  // to 8.0s
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (8.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));

    td.dimension_ = OSCPrivateAction::DynamicsDimension::TIME;
    td.shape_     = OSCPrivateAction::DynamicsShape::SINUSOIDAL;
    td.Reset();
    p_target = 10.0;
    v_start  = 0.0;
    v_target = 100.0;
    td.SetParamTargetVal(p_target);
    td.SetStartVal(v_start);
    td.SetTargetVal(v_target);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(1.0);
    EXPECT_NEAR(td.Evaluate(), 2.44717, 1e-5);
    td.Step(4.0);  // to 5.0s
    EXPECT_NEAR(td.Evaluate(), 50.00000, 1e-5);
    td.Step(2.0);  // to 7.0s
    EXPECT_NEAR(td.Evaluate(), 79.38926, 1e-5);
    td.Step(3.0);  // to 10.0s
    EXPECT_NEAR(td.Evaluate(), 100.00000, 1e-5);

    td.dimension_ = OSCPrivateAction::DynamicsDimension::TIME;
    td.shape_     = OSCPrivateAction::DynamicsShape::CUBIC;
    td.Reset();
    p_target = 10.0;
    v_start  = 110.0;
    v_target = 10.0;
    td.SetParamTargetVal(p_target);
    td.SetStartVal(v_start);
    td.SetTargetVal(v_target);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(1.0);
    EXPECT_NEAR(td.Evaluate(), 107.20000, 1e-5);
    td.Step(4.0);  // to 5.0s
    EXPECT_NEAR(td.Evaluate(), 60.00000, 1e-5);
    td.Step(2.0);  // to 7.0s
    EXPECT_NEAR(td.Evaluate(), 31.60000, 1e-5);
    td.Step(3.0);  // to 10.0s
    EXPECT_NEAR(td.Evaluate(), 10.00000, 1e-5);
}

TEST(ActionDynamicsTest, TestDynamicsDistanceDimension)
{
    OSCPrivateAction::TransitionDynamics td;
    double                               p_target = 0.0;
    double                               v_start  = 0.0;
    double                               v_target = 0.0;

    td.dimension_ = OSCPrivateAction::DynamicsDimension::DISTANCE;
    td.shape_     = OSCPrivateAction::DynamicsShape::LINEAR;

    p_target = 100.0;
    v_start  = 0.0;
    v_target = 100.0;
    td.SetParamTargetVal(p_target);
    td.SetStartVal(v_start);
    td.SetTargetVal(v_target);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(10.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (10.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(40.0);  // to 50.0m
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (50.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(50.0);  // to 100.0m
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (100.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));

    p_target = 50.0;
    v_start  = 10.0;
    v_target = 50.0;
    td.Reset();
    td.SetParamTargetVal(p_target);
    td.SetStartVal(v_start);
    td.SetTargetVal(v_target);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(10.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (10.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(20.0);  // to 30.0m
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (30.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(20.0);  // to 50.0m
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (50.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));

    p_target = 80.0;
    v_start  = 10.0;
    v_target = -50.0;
    td.Reset();
    td.SetParamTargetVal(p_target);
    td.SetStartVal(v_start);
    td.SetTargetVal(v_target);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(10.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (10.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(40.0);  // to 5.0m
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (50.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));
    td.Step(30.0);  // to 8.0m
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal() + (80.0 / td.GetParamTargetVal()) * (td.GetTargetVal() - td.GetStartVal()));

    td.dimension_ = OSCPrivateAction::DynamicsDimension::DISTANCE;
    td.shape_     = OSCPrivateAction::DynamicsShape::SINUSOIDAL;
    td.Reset();
    td.SetParamTargetVal(100.0);
    td.SetStartVal(0.0);
    td.SetTargetVal(100.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(10.0);
    EXPECT_NEAR(td.Evaluate(), 2.44717, 1e-5);
    td.Step(40.0);  // to 50.0
    EXPECT_NEAR(td.Evaluate(), 50.00000, 1e-5);
    td.Step(20.0);  // to 70.0m
    EXPECT_NEAR(td.Evaluate(), 79.38926, 1e-5);
    td.Step(30.0);  // to 100.0m
    EXPECT_NEAR(td.Evaluate(), 100.00000, 1e-5);

    td.dimension_ = OSCPrivateAction::DynamicsDimension::DISTANCE;
    td.shape_     = OSCPrivateAction::DynamicsShape::CUBIC;
    td.Reset();
    td.SetParamTargetVal(100.0);
    td.SetStartVal(110.0);
    td.SetTargetVal(10.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(10.0);
    EXPECT_NEAR(td.Evaluate(), 107.20000, 1e-5);
    td.Step(40.0);  // to 50.0m
    EXPECT_NEAR(td.Evaluate(), 60.00000, 1e-5);
    td.Step(20.0);  // to 70.0m
    EXPECT_NEAR(td.Evaluate(), 31.60000, 1e-5);
    td.Step(30.0);  // to 100.0m
    EXPECT_NEAR(td.Evaluate(), 10.00000, 1e-5);
}

TEST(ActionDynamicsTest, TestDynamicsRateDimension)
{
    OSCPrivateAction::TransitionDynamics td;
    td.dimension_ = OSCPrivateAction::DynamicsDimension::RATE;
    td.shape_     = OSCPrivateAction::DynamicsShape::LINEAR;

    td.SetParamTargetVal(10.0);
    td.SetStartVal(0.0);
    td.SetTargetVal(100.0);
    td.SetRate(2.0);
    EXPECT_DOUBLE_EQ(50.0, td.GetParamTargetVal());  // param target is overriden by SetRate()
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(1.0);
    EXPECT_NEAR(td.Evaluate(), 2.00000, 1e-5);
    td.Step(4.0);  // to 5.0s
    EXPECT_NEAR(td.Evaluate(), 10.00000, 1e-5);
    td.Step(5.0);  // to 10.0s
    EXPECT_NEAR(td.Evaluate(), 20.00000, 1e-5);

    td.Reset();
    td.SetStartVal(10.0);
    td.SetTargetVal(50.0);
    td.SetRate(2.0);
    EXPECT_DOUBLE_EQ(td.GetStartVal(), 10.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), 10.0);
    td.Step(1.0);
    EXPECT_NEAR(td.Evaluate(), 12.00000, 1e-5);
    td.Step(2.0);  // to 3.0s
    EXPECT_NEAR(td.Evaluate(), 16.00000, 1e-5);
    td.Step(2.0);  // to 5.0s
    EXPECT_NEAR(td.Evaluate(), 20.00000, 1e-5);

    td.Reset();
    td.SetStartVal(10.0);
    td.SetTargetVal(50.0);
    EXPECT_DOUBLE_EQ(td.GetStartVal(), 10.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), 10.0);
    td.SetRate(-2.0);  // sign of rate should not matter
    td.Step(1.0);
    EXPECT_NEAR(td.Evaluate(), 12.00000, 1e-5);
    td.Step(2.0);  // to 3.0s
    EXPECT_NEAR(td.Evaluate(), 16.00000, 1e-5);
    td.Step(2.0);  // to 5.0s
    EXPECT_NEAR(td.Evaluate(), 20.00000, 1e-5);

    td.Reset();
    td.SetStartVal(10.0);
    td.SetTargetVal(-50.0);
    td.SetRate(5.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(10.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), -40.0);
    td.Step(2.0);  // at end of param span
    EXPECT_DOUBLE_EQ(td.Evaluate(), -50.0);
    td.Step(30.0);  // clamp at 50.0s
    EXPECT_DOUBLE_EQ(td.Evaluate(), -50.0);

    td.dimension_ = OSCPrivateAction::DynamicsDimension::RATE;
    td.shape_     = OSCPrivateAction::DynamicsShape::SINUSOIDAL;
    td.Reset();
    td.SetStartVal(0.0);
    td.SetTargetVal(100.0);
    td.SetRate(5.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(5.0);
    EXPECT_NEAR(td.Evaluate(), 6.12087, 1e-5);
    td.Step(10.0);
    EXPECT_NEAR(td.Evaluate(), 46.46314, 1e-5);

    td.dimension_ = OSCPrivateAction::DynamicsDimension::RATE;
    td.shape_     = OSCPrivateAction::DynamicsShape::CUBIC;
    td.Reset();
    td.SetStartVal(0.0);
    td.SetTargetVal(100.0);
    td.SetRate(5.0);
    EXPECT_DOUBLE_EQ(td.Evaluate(), td.GetStartVal());
    td.Step(5.0);
    EXPECT_NEAR(td.Evaluate(), 7.40741, 1e-5);
    td.Step(10.0);
    EXPECT_NEAR(td.Evaluate(), 50.0000, 1e-5);
}

TEST(OrientationTest, TestRelativeRoadHeading)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/four_roads.xosc");
    ASSERT_NE(se, nullptr);

    scenario_step(se, 0.1);

    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetX(), 5.000, 1e-3);
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetY(), 1.535, 1e-3);
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetH(), 0.000, 1e-3);

    ASSERT_NEAR(se->entities_.object_[1]->pos_.GetX(), -1.531, 1e-3);
    ASSERT_NEAR(se->entities_.object_[1]->pos_.GetY(), -24.999, 1e-3);
    ASSERT_NEAR(se->entities_.object_[1]->pos_.GetH(), 1.570, 1e-3);

    ASSERT_NEAR(se->entities_.object_[2]->pos_.GetX(), -5.000, 1e-3);
    ASSERT_NEAR(se->entities_.object_[2]->pos_.GetY(), -41.535, 1e-3);
    ASSERT_NEAR(se->entities_.object_[2]->pos_.GetH(), 3.142, 1e-3);

    ASSERT_NEAR(se->entities_.object_[3]->pos_.GetX(), 1.539, 1e-3);
    ASSERT_NEAR(se->entities_.object_[3]->pos_.GetY(), -54.999, 1e-3);
    ASSERT_NEAR(se->entities_.object_[3]->pos_.GetH(), 4.713, 1e-3);

    delete se;
}

TEST(SpeedProfileTest, TestSpeedProfileFirstEntryOffset)
{
    LongSpeedProfileAction        sp_action(nullptr);
    DynamicConstraints            dynamics;  // initalized with default values
    LongSpeedProfileAction::Entry entry;

    Object obj(Object::Type::VEHICLE);
    obj.SetSpeed(10.0);

    sp_action.following_mode_ = FollowingMode::POSITION;
    sp_action.dynamics_       = dynamics;
    sp_action.object_         = &obj;

    ASSERT_EQ(sp_action.entity_ref_, nullptr);
    ASSERT_EQ(sp_action.segment_.size(), 0);

    // Add entries
    entry.speed_ = 4.0;
    entry.time_  = 2.0;
    sp_action.AddEntry(entry);

    sp_action.Start(0.1);

    // Evaluate at a time before first entry time, speed should interpolate towards first entry
    sp_action.Step(1.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 7.30, 1E-5);
}

TEST(SpeedProfileTest, TestSpeedProfileLinear)
{
    LongSpeedProfileAction        sp_action(nullptr);
    DynamicConstraints            dynamics;  // initalized with default values
    LongSpeedProfileAction::Entry entry;

    Object obj(Object::Type::VEHICLE);
    obj.SetSpeed(10.0);
    double sim_time = 5.0;

    sp_action.following_mode_ = FollowingMode::POSITION;
    sp_action.dynamics_       = dynamics;
    sp_action.object_         = &obj;

    ASSERT_EQ(sp_action.entity_ref_, nullptr);
    ASSERT_EQ(sp_action.entry_.size(), 0);

    // One entry at time = 10
    sp_action.AddEntry(LongSpeedProfileAction::Entry(10, 0.0));
    sp_action.Start(sim_time);
    EXPECT_NEAR(sp_action.GetSpeed(), 10.0, 1E-5);
    sp_action.Step(sim_time);
    EXPECT_NEAR(sp_action.GetSpeed(), 10.0, 1E-5);
    sp_action.Step(8.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 7.0, 1E-5);
    sp_action.Step(14.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 1.0, 1E-5);
    sp_action.Step(17.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 0.0, 1E-5);

    // Add another entry
    sp_action.AddEntry(LongSpeedProfileAction::Entry(5, 30.0));
    sp_action.Start(5.0);
    sp_action.Step(17.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 12.0, 1E-5);
    sp_action.Step(20.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 30.0, 1E-5);
    sp_action.Step(25.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 30.0, 1E-5);

    // Duplicate entry time
    sp_action.object_->SetSpeed(10);
    sp_action.AddEntry(LongSpeedProfileAction::Entry(0, 40.0));  // 15, 40
    sp_action.Start(0.0);
    sp_action.Step(14.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 24.0, 1E-5);
    sp_action.Step(15.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 40.0, 1E-5);
    sp_action.Step(16.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 40.0, 1E-5);
}

TEST(SpeedProfileTest, TestSpeedProfileConstraints)
{
    LongSpeedProfileAction        sp_action(nullptr);
    LongSpeedProfileAction::Entry entry;
    DynamicConstraints            dynamics;

    dynamics.max_acceleration_      = 4.0;
    dynamics.max_acceleration_rate_ = 1.0;
    dynamics.max_deceleration_      = 5.0;
    dynamics.max_deceleration_rate_ = 2.0;
    dynamics.max_speed_             = 30.0;

    Object obj(Object::Type::VEHICLE);
    obj.SetSpeed(10.0);

    sp_action.following_mode_ = FollowingMode::POSITION;
    sp_action.dynamics_       = dynamics;
    sp_action.object_         = &obj;

    ASSERT_EQ(sp_action.entity_ref_, nullptr);
    ASSERT_EQ(sp_action.entry_.size(), 0);

    // Add some entries
    sp_action.AddEntry(LongSpeedProfileAction::Entry(0.0, 0.0));
    sp_action.AddEntry(LongSpeedProfileAction::Entry(10.0, 10.0));
    sp_action.AddEntry(LongSpeedProfileAction::Entry(10.0, 5.0));
    sp_action.Start(0.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 10.0, 1E-5);
    sp_action.Step(0.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 0.0, 1E-5);
    sp_action.Step(1.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 1.0, 1E-5);
    sp_action.Step(11.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 9.5, 1E-5);

    obj.SetSpeed(10.0);
    sp_action.following_mode_ = FollowingMode::FOLLOW;
    sp_action.Start(0.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 10.0, 1E-5);
    sp_action.Step(0.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 10.0, 1E-5);
    sp_action.Step(9.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 10.0, 1E-5);
    sp_action.Step(11.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 9.5, 1E-5);
}

TEST(SpeedProfileTest, TestSpeedProfileSingleEntry)
{
    LongSpeedProfileAction        sp_action(nullptr);
    LongSpeedProfileAction::Entry entry;

    sp_action.dynamics_.max_acceleration_      = 4.0;
    sp_action.dynamics_.max_acceleration_rate_ = 1.0;
    sp_action.dynamics_.max_deceleration_      = 5.0;
    sp_action.dynamics_.max_deceleration_rate_ = 2.0;
    sp_action.dynamics_.max_speed_             = 30.0;

    Object obj(Object::Type::VEHICLE);
    obj.SetSpeed(1.0);

    sp_action.following_mode_ = FollowingMode::FOLLOW;
    sp_action.object_         = &obj;

    ASSERT_EQ(sp_action.entity_ref_, nullptr);
    ASSERT_EQ(sp_action.entry_.size(), 0);

    // Add some entries
    sp_action.AddEntry(LongSpeedProfileAction::Entry(10.0, 20.0));
    sp_action.Start(0.0);
    sp_action.Step(0.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 1.0, 1E-5);
    sp_action.Step(9.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 19.0, 1E-5);
    sp_action.Step(12.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 20.0, 1E-5);

    sp_action.dynamics_.max_acceleration_ = 1.0;
    obj.SetSpeed(1.0);
    sp_action.Start(0.0);
    sp_action.Step(0.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 1.0, 1E-5);
    sp_action.Step(9.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 9.5, 1E-5);
    sp_action.Step(17.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 17.5, 1E-5);
    sp_action.Step(20.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 20.0, 1E-5);

    sp_action.entry_[0].speed_ = 0.0;

    obj.SetSpeed(19.0);
    sp_action.Start(0.0);
    sp_action.Step(0.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 19.0, 1E-5);
    sp_action.Step(4.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 11.13664, 1E-5);
    sp_action.Step(8.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 2.0, 1E-5);
    sp_action.Step(10.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 0.0, 1E-5);
}

TEST(SpeedProfileTest, TestSpeedProfileNoTime)
{
    LongSpeedProfileAction        sp_action(nullptr);
    LongSpeedProfileAction::Entry entry;

    Object obj(Object::Type::VEHICLE);

    sp_action.object_ = &obj;
    ASSERT_EQ(sp_action.entity_ref_, nullptr);
    ASSERT_EQ(sp_action.entry_.size(), 0);
    sp_action.dynamics_.max_acceleration_      = 5.0;
    sp_action.dynamics_.max_deceleration_      = 10.0;
    sp_action.dynamics_.max_acceleration_rate_ = 5.0;
    sp_action.dynamics_.max_deceleration_rate_ = 5.0;
    sp_action.dynamics_.max_speed_             = 30.0;

    // Add only one entry
    sp_action.AddEntry(LongSpeedProfileAction::Entry(-1.0, 10.0));

    sp_action.following_mode_ = FollowingMode::POSITION;
    obj.SetSpeed(0.0);
    sp_action.Start(0.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 0.0, 1E-5);
    sp_action.Step(2.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 10.0, 1E-5);

    sp_action.following_mode_ = FollowingMode::FOLLOW;
    obj.SetSpeed(0.0);
    sp_action.Start(0.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 0.0, 1E-5);
    sp_action.Step(2.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 7.5, 1E-5);

    // Two entries
    sp_action.entry_.clear();
    sp_action.AddEntry(LongSpeedProfileAction::Entry(0.0, 0.0));
    sp_action.AddEntry(LongSpeedProfileAction::Entry(-1.0, 10.0));

    obj.SetSpeed(0.0);
    sp_action.following_mode_ = FollowingMode::FOLLOW;
    sp_action.Start(0.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 0.0, 1E-5);
    sp_action.Step(2.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 7.5, 1E-5);
    sp_action.Step(4.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 10.0, 1E-5);
}

TEST(SpeedProfileTest, TestSpeedProfileFromNonZeroTime)
{
    LongSpeedProfileAction        sp_action(nullptr);
    LongSpeedProfileAction::Entry entry;

    Object obj(Object::Type::VEHICLE);

    sp_action.object_ = &obj;
    ASSERT_EQ(sp_action.entity_ref_, nullptr);
    ASSERT_EQ(sp_action.entry_.size(), 0);
    sp_action.dynamics_.max_acceleration_      = 4.0;
    sp_action.dynamics_.max_deceleration_      = 10.0;
    sp_action.dynamics_.max_acceleration_rate_ = 5.0;
    sp_action.dynamics_.max_deceleration_rate_ = 4.0;
    sp_action.dynamics_.max_speed_             = 30.0;

    // Add some entries
    sp_action.AddEntry(LongSpeedProfileAction::Entry(0.0, 0.0));
    sp_action.AddEntry(LongSpeedProfileAction::Entry(4.0, 6.0));

    for (int i = 0; i < 2; i++)
    {
        if (i == 0)
        {
            sp_action.following_mode_ = FollowingMode::POSITION;
        }
        else
        {
            sp_action.following_mode_ = FollowingMode::FOLLOW;
        }

        obj.SetSpeed(0.0);

        sp_action.Start(3.0);
        EXPECT_NEAR(sp_action.GetSpeed(), 0.0, 1E-5);
        sp_action.Step(3.2);
        EXPECT_NEAR(sp_action.GetSpeed(), i == 0 ? 0.3 : 0.1, 1E-5);
        sp_action.Step(4.0);
        EXPECT_NEAR(sp_action.GetSpeed(), i == 0 ? 1.5 : 1.38033, 1E-5);
        sp_action.Step(5.0);
        EXPECT_NEAR(sp_action.GetSpeed(), i == 0 ? 3.0 : 3.03419, 1E-5);
        sp_action.Step(6.0);
        EXPECT_NEAR(sp_action.GetSpeed(), i == 0 ? 4.5 : 4.68805, 1E-5);
        sp_action.Step(8.0);
        EXPECT_NEAR(sp_action.GetSpeed(), 6.0, 1E-5);
    }
}

TEST(SpeedProfileTest, TestSpeedProfileNonZeroInitalAcc)
{
    LongSpeedProfileAction        sp_action(nullptr);
    DynamicConstraints            dynamics;  // initalized with default values
    LongSpeedProfileAction::Entry entry;

    Object obj(Object::Type::VEHICLE);
    obj.SetSpeed(10.0);
    obj.SetAcc(1.0, 0.0, 0.0);

    sp_action.following_mode_ = FollowingMode::FOLLOW;
    sp_action.dynamics_       = dynamics;
    sp_action.object_         = &obj;

    sp_action.dynamics_.max_acceleration_      = 4.0;
    sp_action.dynamics_.max_deceleration_      = 10.0;
    sp_action.dynamics_.max_acceleration_rate_ = 5.0;
    sp_action.dynamics_.max_deceleration_rate_ = 4.0;
    sp_action.dynamics_.max_speed_             = 30.0;

    ASSERT_EQ(sp_action.entity_ref_, nullptr);
    ASSERT_EQ(sp_action.segment_.size(), 0);

    // Add entries
    entry.speed_ = 4.0;
    entry.time_  = 5.0;
    sp_action.AddEntry(entry);

    sp_action.Start(0.1);

    // Evaluate small time step ahead. Although the speed profile entry slope is negative,
    // the speed is still increasing due to inital positive acceleration.
    sp_action.Step(0.4);
    EXPECT_NEAR(sp_action.GetSpeed(), 10.12, 1E-5);

    // Evaluate at end of the speed profile. Acceleration should approach target value.
    sp_action.Step(5.0);
    EXPECT_NEAR(sp_action.GetSpeed(), 4.025, 1E-3);

    // Evaluate slightly past end of the speed profile. Acceleration should have reached the target value.
    sp_action.Step(5.2);
    EXPECT_NEAR(sp_action.GetSpeed(), 4.0, 1E-3);
}

TEST(ControllerTest, ALKS_R157_TestR157RegulationMinDist)
{
    double dt = 0.01;

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/alks_r157_test.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_.size(), 2);

    // Set controller
    scenarioengine::Controller::InitArgs args;
    args.name            = "ALKS_R157SM_Controller";
    args.type            = CONTROLLER_ALKS_R157SM_TYPE_NAME;
    args.parameters      = 0;
    args.scenario_engine = se;
    args.properties      = new OSCProperties();
    OSCProperties::Property property;
    property.name_  = "model";
    property.value_ = "Regulation";
    args.properties->property_.push_back(property);
    ControllerALKS_R157SM* controller = reinterpret_cast<ControllerALKS_R157SM*>(InstantiateControllerALKS_R157SM(&args));

    Object* obj = se->entities_.object_[0];

    for (auto ctrl : obj->controllers_)
    {
        obj->UnassignController(ctrl);
        delete ctrl;
    }
    delete args.properties;
    se->scenarioReader->controller_[0] = controller;
    obj->AssignController(controller);
    controller->LinkObject(obj);

    // assign controllers
    scenario_step(se, dt);

    obj->SetSpeed(0);
    EXPECT_EQ(controller->model_->MinDist(), 2.0);

    obj->SetSpeed(1.9);
    EXPECT_EQ(controller->model_->MinDist(), 2.0);

    obj->SetSpeed(2.0);
    EXPECT_EQ(controller->model_->MinDist(), 2.0);

    obj->SetSpeed(2.5);
    EXPECT_NEAR(controller->model_->MinDist(), 2.660, 1E-3);

    obj->SetSpeed(10.0 / 3.6);  // break point
    EXPECT_NEAR(controller->model_->MinDist(), 3.056, 1E-3);

    obj->SetSpeed(13.0 / 3.6);
    EXPECT_NEAR(controller->model_->MinDist(), 4.081, 1E-3);

    obj->SetSpeed(20.0 / 3.6);
    EXPECT_NEAR(controller->model_->MinDist(), 6.667, 1E-3);

    obj->SetSpeed(40.0 / 3.6);
    EXPECT_NEAR(controller->model_->MinDist(), 15.556, 1E-3);

    obj->SetSpeed(58.0 / 3.6);
    EXPECT_NEAR(controller->model_->MinDist(), 25.456, 1E-3);

    obj->SetSpeed(60.0 / 3.6);
    EXPECT_NEAR(controller->model_->MinDist(), 26.667, 1E-3);

    obj->SetSpeed(90.0 / 3.6);  // Outside range, but supported anyway
    EXPECT_NEAR(controller->model_->MinDist(), 47.500, 1E-3);

    delete se;
}

static void alksRefDriverParamDeclCallback(void* arg)
{
    bool aeb_available = *(static_cast<bool*>(arg));

    ScenarioReader::parameters.setParameterValue("AEBAvailableInEgo", aeb_available);
}

TEST(ControllerTest, ALKS_R157_TestR157RefDriverBrakeRate)
{
    double dt               = 0.05;
    bool   aeb_available[2] = {true, false};

    // Run first with AEB enabled, then without
    for (int i = 0; i < 2; i++)
    {
        RegisterParameterDeclarationCallback(alksRefDriverParamDeclCallback, &(aeb_available[i]));
        ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/alks_r157_quick_stop_test.xosc");
        ASSERT_NE(se, nullptr);
        ASSERT_EQ(se->entities_.object_.size(), 3);
        Object* obj = se->entities_.object_[0];

        int state = 0;
        while (se->getSimulationTime() < 7.5)
        {
            scenario_step(se, dt);

            if (state == 0 && se->getSimulationTime() > 2.0)
            {
                EXPECT_NEAR(obj->pos_.GetX(), 49.250, 1e-3);
                EXPECT_NEAR(obj->pos_.GetY(), -1.535, 1e-3);
                state++;
            }
            else if (state == 1 && se->getSimulationTime() > 3.4)
            {
                EXPECT_NEAR(obj->pos_.GetX(), 70.322, 1e-3);
                EXPECT_NEAR(obj->pos_.GetY(), -1.535, 1e-3);
                state++;
            }
            else if (state == 2 && se->getSimulationTime() > 5.0)
            {
                if (i == 0)
                {
                    EXPECT_NEAR(obj->pos_.GetX(), 81.982, 1e-3);
                    EXPECT_NEAR(obj->pos_.GetY(), -1.535, 1e-3);
                }
                else
                {
                    EXPECT_NEAR(obj->pos_.GetX(), 87.362, 1e-3);
                    EXPECT_NEAR(obj->pos_.GetY(), -1.535, 1e-3);
                }
                state++;
            }
            else if (state == 3 && se->getSimulationTime() > 8.0)
            {
                if (i == 0)
                {
                    EXPECT_NEAR(obj->pos_.GetX(), 82.571, 1e-3);
                    EXPECT_NEAR(obj->pos_.GetY(), -1.535, 1e-3);
                }
                else
                {
                    EXPECT_NEAR(obj->pos_.GetX(), 89.908, 1e-3);
                    EXPECT_NEAR(obj->pos_.GetY(), -1.535, 1e-3);
                }
                state++;
            }
        }

        delete se;
    }

    RegisterParameterDeclarationCallback(nullptr, nullptr);
}

TEST(OverlapTest, TestOverlapCalculations)
{
    SE_Vector line_v0(2.0, 1.0);
    SE_Vector line_v1(2.0, -1.0);

    SE_Vector point_to_test(5, -0.5);
    double    projected_point[2];
    double    s_norm    = 0.0;
    bool      is_within = false;

    ProjectPointOnLine2D(point_to_test.x(),
                         point_to_test.y(),
                         line_v0.x(),
                         line_v0.y(),
                         line_v1.x(),
                         line_v1.y(),
                         projected_point[0],
                         projected_point[1]);
    is_within = PointInBetweenVectorEndpoints(projected_point[0], projected_point[1], line_v0.x(), line_v0.y(), line_v1.x(), line_v1.y(), s_norm);
    EXPECT_EQ(is_within, true);
    EXPECT_NEAR(s_norm, 0.75, 1e-3);

    point_to_test = {-5, -0.5};
    ProjectPointOnLine2D(point_to_test.x(),
                         point_to_test.y(),
                         line_v0.x(),
                         line_v0.y(),
                         line_v1.x(),
                         line_v1.y(),
                         projected_point[0],
                         projected_point[1]);
    is_within = PointInBetweenVectorEndpoints(projected_point[0], projected_point[1], line_v0.x(), line_v0.y(), line_v1.x(), line_v1.y(), s_norm);
    EXPECT_EQ(is_within, true);
    EXPECT_NEAR(s_norm, 0.75, 1e-3);

    point_to_test = {-5, -1.1};
    ProjectPointOnLine2D(point_to_test.x(),
                         point_to_test.y(),
                         line_v0.x(),
                         line_v0.y(),
                         line_v1.x(),
                         line_v1.y(),
                         projected_point[0],
                         projected_point[1]);
    is_within = PointInBetweenVectorEndpoints(projected_point[0], projected_point[1], line_v0.x(), line_v0.y(), line_v1.x(), line_v1.y(), s_norm);
    EXPECT_EQ(is_within, false);
    EXPECT_NEAR(s_norm, 0.1, 1e-3);

    point_to_test = {-5, 1.1};
    ProjectPointOnLine2D(point_to_test.x(),
                         point_to_test.y(),
                         line_v0.x(),
                         line_v0.y(),
                         line_v1.x(),
                         line_v1.y(),
                         projected_point[0],
                         projected_point[1]);
    is_within = PointInBetweenVectorEndpoints(projected_point[0], projected_point[1], line_v0.x(), line_v0.y(), line_v1.x(), line_v1.y(), s_norm);
    EXPECT_EQ(is_within, false);
    EXPECT_NEAR(s_norm, -0.1, 1e-3);

    line_v0       = {-1.0, 0.0};
    line_v1       = {1.0, 0.0};
    point_to_test = {-0.5, 2.0};
    ProjectPointOnLine2D(point_to_test.x(),
                         point_to_test.y(),
                         line_v0.x(),
                         line_v0.y(),
                         line_v1.x(),
                         line_v1.y(),
                         projected_point[0],
                         projected_point[1]);
    is_within = PointInBetweenVectorEndpoints(projected_point[0], projected_point[1], line_v0.x(), line_v0.y(), line_v1.x(), line_v1.y(), s_norm);
    EXPECT_EQ(is_within, true);
    EXPECT_NEAR(s_norm, 0.25, 1e-3);

    point_to_test = {-20.5, 2.0};
    ProjectPointOnLine2D(point_to_test.x(),
                         point_to_test.y(),
                         line_v0.x(),
                         line_v0.y(),
                         line_v1.x(),
                         line_v1.y(),
                         projected_point[0],
                         projected_point[1]);
    is_within = PointInBetweenVectorEndpoints(projected_point[0], projected_point[1], line_v0.x(), line_v0.y(), line_v1.x(), line_v1.y(), s_norm);
    EXPECT_EQ(is_within, false);
    EXPECT_NEAR(s_norm, -19.5, 1e-3);
}

class StraightRoadTest : public testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        ASSERT_EQ(roadmanager::Position::LoadOpenDrive("../../../resources/xodr/straight_500m.xodr"), true);
        static OpenDrive* odr = Position::GetOpenDrive();
        ASSERT_NE(odr, nullptr);
        EXPECT_EQ(odr->GetNumOfRoads(), 1);
    }

    static void TearDownTestSuite()
    {
    }
};

TEST_F(StraightRoadTest, TestRoadPosition)
{
    OSCOrientation o(Position::OrientationType::ORIENTATION_RELATIVE, 0.1, 0.0, 0.0);

    OSCPositionRoad road_pos1(1, 50, 1.5, o);
    EXPECT_NEAR(reinterpret_cast<OSCPosition&>(road_pos1).GetRMPos()->GetH(), 0.1, 1e-3);

    OSCPositionRoad road_pos2(1, 50, -1.5, o);
    EXPECT_NEAR(reinterpret_cast<OSCPosition&>(road_pos2).GetRMPos()->GetH(), 0.1, 1e-3);
}

TEST(DistributionTest, TestDeterministicDistribution)
{
    OSCParameterDistribution& dist = OSCParameterDistribution::Inst();

    EXPECT_EQ(dist.Load("../../../resources/xosc/cut-in_parameter_set.xosc"), 0);

    dist.SetIndex(0);
    EXPECT_EQ(dist.GetNumParameters(), 4);
    EXPECT_EQ(dist.GetNumPermutations(), 12);

    EXPECT_EQ(dist.GetParamName(0), "HostVehicle");
    EXPECT_EQ(dist.GetParamName(1), "TargetVehicle");
    EXPECT_EQ(dist.GetParamName(2), "EgoSpeed");
    EXPECT_EQ(dist.GetParamName(3), "TargetSpeedFactor");
    EXPECT_EQ(dist.GetParamName(4), "");

    // check some samples
    EXPECT_EQ(dist.SetIndex(4), 0);
    EXPECT_EQ(dist.GetParamName(0), "HostVehicle");
    EXPECT_EQ(dist.GetParamValue(0), "car_blue");
    EXPECT_EQ(dist.GetParamName(1), "TargetVehicle");
    EXPECT_EQ(dist.GetParamValue(1), "car_yellow");
    EXPECT_EQ(dist.SetIndex(12), -1);
    EXPECT_EQ(dist.SetIndex(13), -1);
    EXPECT_EQ(dist.SetIndex(7), 0);
    EXPECT_EQ(dist.GetNumParameters(), 3);
    EXPECT_EQ(dist.GetParamName(0), "TargetVehicle");
    EXPECT_EQ(dist.GetParamValue(0), "van_red");
    EXPECT_EQ(dist.SetIndex(5), 0);
    EXPECT_NEAR(std::atof(dist.GetParamValue(2).c_str()), 110.0, 1e-3);
    EXPECT_NEAR(std::atof(dist.GetParamValue(3).c_str()), 1.5, 1e-3);
    EXPECT_EQ(dist.SetIndex(3), 0);
    EXPECT_NEAR(std::atof(dist.GetParamValue(2).c_str()), 110.0, 1e-3);
    EXPECT_NEAR(std::atof(dist.GetParamValue(3).c_str()), 1.1, 1e-3);
    EXPECT_EQ(dist.SetIndex(1), 0);
    EXPECT_NEAR(std::atof(dist.GetParamValue(2).c_str()), 70.0, 1e-3);
    EXPECT_NEAR(std::atof(dist.GetParamValue(3).c_str()), 1.3, 1e-3);
    dist.Reset();
}

TEST(DistributionTest, TestStochasticDistribution)
{
    OSCParameterDistribution dist;
    ASSERT_EQ(dist.Load("../../../resources/xosc/cut-in_parameter_set_stochastic.xosc"), 0);
    EXPECT_FALSE(dist.isDeterministic);
    ASSERT_EQ(dist.GetNumPermutations(), 5);

    const std::array<std::string, 7> names =
        {"HostVehicle", "MorningTime", "TargetSpeedFactor", "EgoStartS", "HeadwayTime_LaneChange", "HeadwayTime_Brake", "EgoSpeed"};
    const std::set<std::string> vehicles      = {"car_red", "car_blue", "car_yellow", "car_white"};
    const std::set<std::string> morning_times = {"2025-06-13T05:00:00.000+00:00", "2025-06-13T06:00:00.000+00:00"};
    const std::array<double, 5> lower_limits  = {1.2, 45.0, 0.2, 0.6, 100.0};
    const std::array<double, 5> upper_limits  = {2.0, 55.0, 0.6, 1.0, 112.0};

    for (unsigned int run = 0; run < dist.GetNumPermutations(); run++)
    {
        SCOPED_TRACE(run);  // Adds extra context to failures
        ASSERT_EQ(dist.SetIndex(run), 0);
        ASSERT_EQ(dist.GetNumParameters(), names.size());
        for (unsigned int parameter = 0; parameter < names.size(); parameter++)
        {
            EXPECT_EQ(dist.GetParamName(parameter), names[parameter]);
        }
        EXPECT_EQ(vehicles.count(dist.GetParamValue(0)), 1);
        EXPECT_EQ(morning_times.count(dist.GetParamValue(1)), 1);
        for (unsigned int parameter = 2; parameter < names.size(); parameter++)
        {
            SCOPED_TRACE(names[parameter]);
            const double value = std::stod(dist.GetParamValue(parameter));
            EXPECT_GE(value, lower_limits[parameter - 2]);
            EXPECT_LE(value, upper_limits[parameter - 2]);
            if (parameter == 3)  // Value is a Poisson distribution, make sure its sampled as an integer
            {
                EXPECT_DOUBLE_EQ(value, std::floor(value));
            }
        }
        EXPECT_EQ(dist.GetParamName(static_cast<unsigned int>(names.size())), "");
        EXPECT_EQ(dist.GetParamValue(static_cast<unsigned int>(names.size())), "");
    }
    EXPECT_EQ(dist.SetIndex(dist.GetNumPermutations()), -1);
    EXPECT_EQ(dist.IncrementIndex(), -1);
}

TEST(DistributionTest, TestStochasticDistributionReproducibility)
{
    OSCParameterDistribution dist;
    ASSERT_EQ(dist.Load("../../../resources/xosc/cut-in_parameter_set_stochastic.xosc"), 0);
    ASSERT_EQ(dist.GetNumPermutations(), 5);
    std::vector<std::vector<std::string>> samples;
    for (unsigned int run = 0; run < dist.GetNumPermutations(); run++)
    {
        ASSERT_EQ(dist.SetIndex(run), 0);
        ASSERT_EQ(dist.GetNumParameters(), 7);
        std::vector<std::string> values;
        for (unsigned int parameter = 0; parameter < dist.GetNumParameters(); parameter++)
        {
            values.push_back(dist.GetParamValue(parameter));
            EXPECT_EQ(dist.GetParamValue(parameter), values.back());
        }
        samples.push_back(values);
    }
    EXPECT_NE(samples.front(), samples.back());

    for (int run = static_cast<int>(samples.size()) - 1; run >= 0; run--)
    {
        ASSERT_EQ(dist.SetIndex(static_cast<unsigned int>(run)), 0);
        for (unsigned int parameter = 0; parameter < samples[static_cast<size_t>(run)].size(); parameter++)
        {
            EXPECT_EQ(dist.GetParamValue(parameter), samples[static_cast<size_t>(run)][parameter]);
        }
    }

    const unsigned int seed = dist.GetStochastic().random_seed;
    dist.SetStochasticSeed(seed + 1);
    std::vector<std::string> reseeded_values;
    for (unsigned int parameter = 0; parameter < samples.front().size(); parameter++)
    {
        reseeded_values.push_back(dist.GetParamValue(parameter));
    }
    EXPECT_NE(reseeded_values, samples.front());
    dist.SetStochasticSeed(seed);
    for (unsigned int parameter = 0; parameter < samples.front().size(); parameter++)
    {
        EXPECT_EQ(dist.GetParamValue(parameter), samples.front()[parameter]);
    }
}

// Each simulation run has an index and a repeatable set of sampled parameter values.
// If the values violate a constraint, Resample requests another attempt at the same run index.
// SetIndex accepts that request; the next read produces new values for the retry.
// Samples are deterministic for the distribution seed, run index and retry count.
// Switching runs resets the retry count, so returning to a run reproduces its first sample, not its last retry.
TEST(DistributionTest, TestStochasticResampling)
{
    OSCParameterDistribution dist;
    ASSERT_EQ(dist.Load("../../../resources/xosc/cut-in_parameter_set_stochastic.xosc"), 0);
    ASSERT_EQ(dist.SetIndex(0), 0);

    auto sample = [&dist]()
    {
        std::vector<std::string> values;
        for (unsigned int i = 0; i < dist.GetNumParameters(); ++i)
        {
            values.push_back(dist.GetParamValue(i));
        }
        return values;
    };

    const auto initial = sample();
    ASSERT_EQ(dist.Resample(), 0);
    EXPECT_EQ(dist.GetIndex(), 0);
    EXPECT_TRUE(dist.HasPendingResample());
    ASSERT_EQ(dist.GetRequestedIndex(), 0);
    ASSERT_EQ(dist.SetIndex(static_cast<unsigned int>(dist.GetRequestedIndex())), 0);
    EXPECT_FALSE(dist.HasPendingResample());
    const auto retry = sample();
    EXPECT_NE(retry, initial);
    EXPECT_EQ(sample(), retry);

    ASSERT_EQ(dist.SetIndex(1), 0);
    const auto next = sample();
    ASSERT_EQ(dist.SetIndex(0), 0);
    EXPECT_EQ(sample(), initial);
    ASSERT_EQ(dist.Resample(), 0);
    EXPECT_EQ(sample(), retry);
    ASSERT_EQ(dist.IncrementIndex(), 1);
    EXPECT_EQ(sample(), next);

    for (unsigned int i = 0; i < 1000; ++i)
    {
        ASSERT_EQ(dist.Resample(), 0);
        ASSERT_EQ(dist.SetIndex(static_cast<unsigned int>(dist.GetRequestedIndex())), 0);
    }
    EXPECT_EQ(dist.Resample(), -1);
    EXPECT_FALSE(dist.HasPendingResample());
    ASSERT_EQ(dist.IncrementIndex(), 2);
    EXPECT_EQ(dist.Resample(), 0);

    dist.Reset();
    ASSERT_EQ(dist.Load("../../../resources/xosc/cut-in_parameter_set.xosc"), 0);
    ASSERT_EQ(dist.SetIndex(0), 0);
    EXPECT_EQ(dist.Resample(), -1);
}

class DistributionOpenDriveTest : public testing::Test
{
protected:
    void SetUp() override
    {
        auto& dist = OSCParameterDistribution::Inst();
        dist.Reset();
        ASSERT_EQ(dist.Load("../../../resources/xosc/cut-in_parameter_set.xosc"), 0);
        ASSERT_EQ(dist.SetIndex(0), 0);
        Position::GetOpenDrive()->Reset();
    }

    void TearDown() override
    {
        OSCParameterDistribution::Inst().Reset();
        Position::GetOpenDrive()->Reset();
    }

    void LoadScenario(const char* odr_filename)
    {
        pugi::xml_document doc;
        ASSERT_TRUE(doc.load_string(R"(
            <OpenSCENARIO>
                <FileHeader revMajor="1" revMinor="4"/>
                <ParameterDeclarations/>
                <CatalogLocations/>
                <RoadNetwork/>
                <Entities/>
                <Storyboard><Init><Actions/></Init><StopTrigger/></Storyboard>
            </OpenSCENARIO>)"));
        if (odr_filename != nullptr)
        {
            doc.child("OpenSCENARIO").child("RoadNetwork").append_child("LogicFile").append_attribute("filepath") = odr_filename;
        }
        ScenarioEngine engine(doc);
        ASSERT_EQ(engine.GetInitStatus(), 0);
    }
};

TEST_F(DistributionOpenDriveTest, ReuseSameOpenDrive)
{
    const char* filename = "../../../resources/xodr/straight_500m.xodr";
    ASSERT_NO_FATAL_FAILURE(LoadScenario(filename));
    auto* odr  = Position::GetOpenDrive();
    auto* road = odr->GetRoadByIdx(0);
    // Deliberatly set marker to the wrong value, later test to make sure next permutation doesn't overwrite the speed value
    const auto marker = odr->GetSpeedUnit() == SpeedUnit::MPH ? SpeedUnit::MS : SpeedUnit::MPH;
    odr->SetSpeedUnit(marker);
    const id_t id_counter_after_load = odr->GetGlobalIdCounterAfterLoad();
    EXPECT_GT(id_counter_after_load, 0);
    // Consume some IDs, as entities would, to verify the counter is restored on reuse
    GetNewGlobalId();
    GetNewGlobalId();

    ASSERT_EQ(OSCParameterDistribution::Inst().SetIndex(1), 0);
    ASSERT_NO_FATAL_FAILURE(LoadScenario(filename));
    EXPECT_EQ(odr->GetRoadByIdx(0), road);
    EXPECT_EQ(odr->GetSpeedUnit(), marker);
    EXPECT_EQ(odr->GetOpenDriveFilename(), filename);
    EXPECT_EQ(GetGlobalIdCounter(), id_counter_after_load);
}

TEST_F(DistributionOpenDriveTest, ReloadChangedOpenDrive)
{
    ASSERT_NO_FATAL_FAILURE(LoadScenario("../../../resources/xodr/straight_500m.xodr"));
    ASSERT_EQ(OSCParameterDistribution::Inst().SetIndex(1), 0);
    const char* filename = "../../../resources/xodr/curve_r100.xodr";
    ASSERT_NO_FATAL_FAILURE(LoadScenario(filename));
    EXPECT_EQ(Position::GetOpenDrive()->GetOpenDriveFilename(), filename);
    EXPECT_GT(Position::GetOpenDrive()->GetNumOfRoads(), 0);
}

TEST_F(DistributionOpenDriveTest, ClearMissingOpenDriveAndReload)
{
    const char* filename = "../../../resources/xodr/straight_500m.xodr";
    ASSERT_NO_FATAL_FAILURE(LoadScenario(filename));
    ASSERT_EQ(OSCParameterDistribution::Inst().SetIndex(1), 0);
    ASSERT_NO_FATAL_FAILURE(LoadScenario(nullptr));
    EXPECT_EQ(Position::GetOpenDrive()->GetNumOfRoads(), 0);

    ASSERT_EQ(OSCParameterDistribution::Inst().SetIndex(2), 0);
    ASSERT_NO_FATAL_FAILURE(LoadScenario(filename));
    EXPECT_GT(Position::GetOpenDrive()->GetNumOfRoads(), 0);
}

TEST_F(DistributionOpenDriveTest, ReloadFirstPermutationAndStandaloneScenario)
{
    const char* filename = "../../../resources/xodr/straight_500m.xodr";
    ASSERT_NO_FATAL_FAILURE(LoadScenario(filename));
    auto*      odr           = Position::GetOpenDrive();
    const auto original_unit = odr->GetSpeedUnit();
    const auto marker        = original_unit == SpeedUnit::MPH ? SpeedUnit::MS : SpeedUnit::MPH;
    odr->SetSpeedUnit(marker);

    ASSERT_NO_FATAL_FAILURE(LoadScenario(filename));
    EXPECT_EQ(odr->GetSpeedUnit(), original_unit);

    OSCParameterDistribution::Inst().Reset();
    odr->SetSpeedUnit(marker);
    ASSERT_NO_FATAL_FAILURE(LoadScenario(filename));
    EXPECT_EQ(odr->GetSpeedUnit(), original_unit);
}

TEST_F(DistributionOpenDriveTest, ResetTrafficLightsBetweenPermutations)
{
    const char* filename = "../../../EnvironmentSimulator/Unittest/xodr/straight_500m_signs_lht.xodr";
    ASSERT_NO_FATAL_FAILURE(LoadScenario(filename));
    auto signals = Position::GetOpenDrive()->GetDynamicSignals();
    ASSERT_FALSE(signals.empty());
    auto* light = dynamic_cast<TrafficLight*>(signals.front());
    ASSERT_NE(light, nullptr);
    ASSERT_GT(light->GetNrLamps(), 0);
    const auto  lamp_id = light->GetLamp(0)->GetId();
    std::string state   = "broken";
    for (size_t i = 1; i < light->GetNrLamps(); i++)
    {
        state += ";on";
    }
    light->UpdateState(state);
    light->SetHasOSCAction(true);

    ASSERT_EQ(OSCParameterDistribution::Inst().SetIndex(1), 0);
    ASSERT_NO_FATAL_FAILURE(LoadScenario(filename));
    signals = Position::GetOpenDrive()->GetDynamicSignals();
    ASSERT_FALSE(signals.empty());
    light = dynamic_cast<TrafficLight*>(signals.front());
    ASSERT_NE(light, nullptr);
    EXPECT_EQ(light->GetLamp(0)->GetId(), lamp_id);
    EXPECT_FALSE(light->GetHasOSCAction());
    EXPECT_TRUE(light->GetStateString().empty());
    EXPECT_TRUE(light->GetStateVector().empty());
    for (size_t i = 0; i < light->GetNrLamps(); i++)
    {
        EXPECT_EQ(light->GetLamp(i)->GetMode(), roadmanager::Signal::LampMode::MODE_OFF);
        EXPECT_FALSE(light->GetLamp(i)->IsBroken());
    }
}

TEST_F(StraightRoadTest, TestObjectOverlap)
{
    Object ego(Object::Type::VEHICLE);
    Object target(Object::Type::VEHICLE);

    ego.boundingbox_ = {{1.0, 0.0, 0.0}, {2.0, 5.0, 1.5}};
    ego.pos_.SetInertiaPos(10, 1.5, 0.0);
    target.boundingbox_ = {{0.5, 0.0, 0.0}, {1.0, 1.0, 1.5}};
    target.pos_.SetInertiaPos(10, 1.5, 0.0);
    EXPECT_EQ(ego.OverlappingFront(&target, 0.1), Object::OverlapType::INSIDE);

    target.boundingbox_ = {{0.5, 0.0, 0.0}, {6.0, 2.0, 1.5}};
    EXPECT_EQ(ego.OverlappingFront(&target, 0.1), Object::OverlapType::FULL);

    ego.pos_.SetInertiaPos(10, 0.0, 0.0);
    target.pos_.SetInertiaPos(10, 3.0, 0.0);
    EXPECT_EQ(ego.OverlappingFront(&target, 0.1), Object::OverlapType::PART);

    ego.boundingbox_ = {{0.0, 0.0, 0.0}, {1.0, 1.0, 1.0}};
    ego.pos_.SetInertiaPos(0.0, 0.0, 0.0);
    target.boundingbox_ = {{0.0, 0.0, 0.0}, {1.0, 1.0, 1.0}};
    target.pos_.SetInertiaPos(10.0, 1.01, 0.0);
    EXPECT_EQ(ego.OverlappingFront(&target, 0.0), Object::OverlapType::NONE);

    EXPECT_EQ(ego.OverlappingFront(&target, 0.02), Object::OverlapType::PART);

    // Rotate ego 90 deg
    ego.pos_.SetHeading(M_PI_2, false);
    target.pos_.SetInertiaPos(0.0, 10.0, 0.0);
    EXPECT_EQ(ego.OverlappingFront(&target, 0.01), Object::OverlapType::INSIDE_AND_FULL);
}

TEST_F(StraightRoadTest, AngleConditionTest)
{
    Object obj(scenarioengine::Object::Type::VEHICLE);
    obj.SetActive(true);

    TrigByAngle cond;
    cond.triggering_entity_rule_ = scenarioengine::TrigByEntity::TriggeringEntitiesRule::ANY;
    cond.triggering_entities_.entity_.push_back({&obj});

    obj.pos_.SetLanePos(1, -1, 10, 0.0);
    cond.cs_         = roadmanager::CoordinateSystem::CS_WORLD;
    cond.angle_type_ = AngleType::HEADING;
    cond.tolerance_  = 0.02;
    cond.value_      = 0.5;
    EXPECT_EQ(cond.Evaluate(0.0), false);

    cond.value_ = 0.019;
    EXPECT_EQ(cond.Evaluate(0.0), true);

    cond.value_ = 0.3;
    cond.cs_    = roadmanager::CoordinateSystem::CS_ROAD;
    obj.pos_.SetInertiaPos(50, -1.5, 0.321);
    EXPECT_EQ(cond.Evaluate(0.0), false);
    obj.pos_.SetInertiaPos(50, -1.5, 0.320);
    EXPECT_EQ(cond.Evaluate(0.0), true);

    cond.value_ = -0.3;
    cond.cs_    = roadmanager::CoordinateSystem::CS_ROAD;
    obj.pos_.SetInertiaPos(50, -1.5, -0.321);
    EXPECT_EQ(cond.Evaluate(0.0), false);
    obj.pos_.SetInertiaPos(50, -1.5, -0.320);
    EXPECT_EQ(cond.Evaluate(0.0), true);

    cond.cs_ = roadmanager::CoordinateSystem::CS_LANE;
    obj.pos_.SetInertiaPos(50, 1.5, M_PI);
    EXPECT_NEAR(obj.pos_.GetH(), M_PI, 1e-3);
    cond.value_ = 0.01;
    EXPECT_EQ(cond.Evaluate(0.0), true);
    cond.value_ = 0.021;
    EXPECT_EQ(cond.Evaluate(0.0), false);

    cond.cs_    = roadmanager::CoordinateSystem::CS_ROAD;
    cond.value_ = M_PI + 0.01;
    EXPECT_EQ(cond.Evaluate(0.0), true);
    cond.value_ = M_PI + 0.021;
    EXPECT_EQ(cond.Evaluate(0.0), false);

    cond.cs_ = roadmanager::CoordinateSystem::CS_ROAD;
    obj.pos_.SetInertiaPos(50, 1.5, 0.0);
    EXPECT_NEAR(obj.pos_.GetH(), 0.0, 1e-3);
    cond.value_ = 0.01;
    EXPECT_EQ(cond.Evaluate(0.0), true);
    cond.value_ = 0.021;
    EXPECT_EQ(cond.Evaluate(0.0), false);
}

TEST(SpeedTest, TestAbsoluteSpeed)
{
    double          dt = 0.05;
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/lateral_maneuvers_test.xosc");
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    double time = 0.0;

    while (time < 7.5)
    {
        scenario_step(se, dt);

        time = se->getSimulationTime();

        if (time > 1.1 + SMALL_NUMBER && time < 3.00 + SMALL_NUMBER)
        {
            // Lane change action
            EXPECT_NEAR(se->entities_.object_[0]->pos_.GetVelY(), 1.535, 1e-3);
        }
        else if (time > 4.15 + SMALL_NUMBER && time < 7.05 + SMALL_NUMBER)
        {
            // Lane change action
            EXPECT_NEAR(se->entities_.object_[0]->pos_.GetVelY(), -1.0116, 1e-4);
        }
        else if (time > 7.2)
        {
            ASSERT_NEAR(se->entities_.object_[0]->pos_.GetVelY(), 0.0, 1e-4);
        }
    }

    delete se;
}

TEST(SpeedTest, TestChangeSpeedOverDistance)
{
    LongSpeedAction action(nullptr);
    Object          obj(Object::Type::VEHICLE);
    action.object_ = &obj;

    std::shared_ptr<LongSpeedAction::TargetAbsolute> target = std::make_shared<LongSpeedAction::TargetAbsolute>();
    action.target_                                          = target;

    action.transition_.dimension_ = OSCPrivateAction::DynamicsDimension::DISTANCE;
    action.transition_.shape_     = OSCPrivateAction::DynamicsShape::LINEAR;

    double       v0[6]   = {5.0, -5.0, 0.0, -5.0, 5.0, 1.5};
    const double v1[6]   = {10.0, -10.0, 0.0, 5.0, -5.0, -0.5};
    double       dist[6] = {20.0, 20.0, 20.0, 20.0, 20.0, 1.25};
    double       time[6] = {2.66667, 2.66667, 0.0, 8.0, 8.0, 2.0};

    for (unsigned int i = 0; i < static_cast<unsigned int>(sizeof(v0) / sizeof(double)); i++)
    {
        obj.SetSpeed(v0[i]);
        target->value_ = v1[i];
        action.transition_.SetParamTargetVal(dist[i]);  // distance

        action.Start(0.0);
        EXPECT_NEAR(action.transition_.GetParamTargetVal(), time[i], 1E-5);
    }
}

TEST(ControllerTest, TestLoomingControllerSimple)
{
    double          dt = 0.05;
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/loomingTest.xosc");
    ASSERT_NE(se, nullptr);

    while (se->getSimulationTime() < 5.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetS(), 41.4061, 1E-3);
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetT(), -1.0844, 1E-3);
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetH(), 0.2065, 1e-3);

    while (se->getSimulationTime() < 10.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetS(), 82.8457, 1E-3);
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetT(), -1.0642, 1E-3);

    while (se->getSimulationTime() < 15.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetS(), 4.2868, 1e-3);
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetT(), -1.0630, 1e-3);

    while (se->getSimulationTime() < 20.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetS(), 45.7279, 1e-3);
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetT(), -1.0638, 1e-3);

    while (se->getSimulationTime() < 25.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetS(), 87.1630, 1e-3);
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetT(), -1.2576, 1e-3);
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetH(), 1.0125, 1e-3);

    delete se;
}

TEST(ControllerTest, TestLoomingSimpleFarTan)
{
    double          dt = 0.05;
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/loomingTest.xosc");
    ASSERT_NE(se, nullptr);

    // Get handle to first controller, which we know is a looming controller
    ASSERT_EQ(se->scenarioReader->controller_[0]->GetType(), scenarioengine::Controller::Type::CONTROLLER_TYPE_LOOMING);

    ControllerLooming* ctrl = reinterpret_cast<ControllerLooming*>(se->scenarioReader->controller_[0]);
    ASSERT_NE(ctrl, nullptr);

    while (se->getSimulationTime() < 5.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);

        EXPECT_EQ(ctrl->getHasFarTan(), true);
    }
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetS(), 41.4061, 1E-3);
    ASSERT_NEAR(se->entities_.object_[0]->pos_.GetT(), -1.0843, 1E-3);

    delete se;
}

static void clearanceFreeSpaceParamDeclCallback(void*)
{
    static int counter = 0;

    if (counter < 2)
    {
        bool value[2] = {true, false};
        ScenarioReader::parameters.setParameterValue("FreeSpace", value[counter]);
    }

    counter++;
}

TEST(RelativeClearanceTest, TestRelativeClearanceFreeSpace)
{
    double dt = 0.05;

    RegisterParameterDeclarationCallback(clearanceFreeSpaceParamDeclCallback, 0);
    for (int i = 0; i < 2; i++)
    {
        ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/relative_clearance_freeSpace.xosc");
        ASSERT_NE(se, nullptr);

        while (se->getSimulationTime() < 5.0 - SMALL_NUMBER)
        {
            scenario_step(se, dt);
        }

        ASSERT_NEAR(se->entities_.object_[2]->pos_.GetT(), -4.500000, 1E-3);
        ASSERT_EQ(se->entities_.object_[2]->GetName(), "TargetRef");

        while (se->getSimulationTime() < 10.5 - SMALL_NUMBER)
        {
            scenario_step(se, dt);
        }

        if (i == 1)
        {
            ASSERT_NEAR(se->entities_.object_[2]->pos_.GetT(), -3.000, 1E-3);
            ASSERT_EQ(se->entities_.object_[2]->GetName(), "TargetRef");
        }
        delete se;
    }
    RegisterParameterDeclarationCallback(nullptr, 0);
}

TEST(TwoPlusOneRoadTest, TestTwoPlusOneRoad)
{
    double          dt = 0.05;
    ScenarioEngine* se = new ScenarioEngine("../../../resources/xosc/two_plus_one_road.xosc");
    struct
    {
        double time;
        double s;
        double t;
        double h;
        int    lane_id;
    } exp_values[6] = {{3.95, 115.0, -1.75, 0.0, -1},
                       {5.2, 134.19, -1.478, 0.054, -2},
                       {5.95, 147.72, -0.44, 0.09, -2},
                       {6.95, 168.88, 1.201, 0.05, -1},
                       {8.95, 218.22, 1.75, 0.0, -1},
                       {11.2, 274.39, -0.617, 6.20, -2}};

    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    for (int i = 0; i < 6; i++)
    {
        while (se->getSimulationTime() < exp_values[i].time + SMALL_NUMBER)
        {
            scenario_step(se, dt);
        }
        EXPECT_NEAR(se->entities_.object_[1]->pos_.GetS(), exp_values[i].s, 1E-2);
        EXPECT_NEAR(se->entities_.object_[1]->pos_.GetT(), exp_values[i].t, 1E-2);
        EXPECT_NEAR(se->entities_.object_[1]->pos_.GetH(), exp_values[i].h, 1E-2);
        EXPECT_EQ(se->entities_.object_[1]->pos_.GetLaneId(), exp_values[i].lane_id);
    }

    delete se;
}

static void clearanceParamDeclCallback(void*)
{
    static int counter = 0;

    if (counter < 2)
    {
        bool value[2] = {false, true};
        ScenarioReader::parameters.setParameterValue("OppositeLanes", value[counter]);
    }

    counter++;
}

TEST(RelativeClearanceTest, TestRelativeClearanceOppositeLane)
{
    double dt = 0.05;

    RegisterParameterDeclarationCallback(clearanceParamDeclCallback, 0);

    for (int i = 0; i < 2; i++)
    {
        ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/relative_clearance_oppositLane.xosc");
        ASSERT_NE(se, nullptr);
        scenario_step(se, 0.0);

        while (se->getSimulationTime() < 1.6 - SMALL_NUMBER)
        {
            scenario_step(se, dt);
        }
        if (i == 0)
        {
            EXPECT_NEAR(se->entities_.object_[2]->pos_.GetT(), 0.150, 1E-3);
            EXPECT_EQ(se->entities_.object_[2]->GetName(), "TargetRef");
        }

        while (se->getSimulationTime() < 5.7 - SMALL_NUMBER)
        {
            scenario_step(se, dt);
        }

        if (i == 1)
        {
            EXPECT_NEAR(se->entities_.object_[2]->pos_.GetT(), 0.298, 1E-3);
            EXPECT_EQ(se->entities_.object_[2]->GetName(), "TargetRef");
        }

        delete se;
    }

    RegisterParameterDeclarationCallback(nullptr, 0);
}

TEST(ControllerTest, TestLoomingControllerAdvanced)
{
    double          dt = 0.05;
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/loomingAdvancedTest.xosc");
    ASSERT_NE(se, nullptr);

    // Get handle to first controller, which we know is a looming controller
    ASSERT_EQ(se->scenarioReader->controller_[0]->GetType(), scenarioengine::Controller::Type::CONTROLLER_TYPE_LOOMING);

    ControllerLooming* ctrl = reinterpret_cast<ControllerLooming*>(se->scenarioReader->controller_[0]);
    ASSERT_NE(ctrl, nullptr);

    while (se->getSimulationTime() < 2.5 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_EQ(ctrl->getHasFarTan(), false);

    while (se->getSimulationTime() < 6.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_EQ(ctrl->getHasFarTan(), true);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetS(), 85.3214, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetT(), -1.4444, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetH(), 5.7631, 1e-3);

    while (se->getSimulationTime() < 31.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_EQ(ctrl->getHasFarTan(), false);

    delete se;
}

static void EvaluateRelativeSpeed(Object& trig_obj, Object& obj, TrigByTimeToCollision& t, double heading)
{
    // object in front of triggering object
    double obj_pos[2]      = {0.0, 0.0};
    double trig_obj_pos[2] = {0.0, 0.0};
    RotateVec2D(0.0, 0.0, heading, trig_obj_pos[0], trig_obj_pos[1]);
    trig_obj.pos_.SetInertiaPos(trig_obj_pos[0], trig_obj_pos[1], heading, false);
    RotateVec2D(100.0, 0.0, heading, obj_pos[0], obj_pos[1]);
    obj.pos_.SetInertiaPos(obj_pos[0], obj_pos[1], heading, false);

    trig_obj.SetSpeed(10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    obj.SetSpeed(0.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, 10.0, 1e-3);

    obj.SetSpeed(-20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, 3.33333, 1e-3);

    obj.SetSpeed(10.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(50.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), true);
    EXPECT_NEAR(t.ttc_, 2.5, 1e-3);

    obj.SetSpeed(20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, -1.0, 1e-3);

    obj.SetSpeed(20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(-10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, -1.0, 1e-3);

    // triggering object in front of object
    RotateVec2D(100.0, 0.0, heading, trig_obj_pos[0], trig_obj_pos[1]);
    trig_obj.pos_.SetInertiaPos(trig_obj_pos[0], trig_obj_pos[1], heading, false);
    RotateVec2D(0.0, 0.0, heading, obj_pos[0], obj_pos[1]);
    obj.pos_.SetInertiaPos(obj_pos[0], obj_pos[1], heading, false);

    trig_obj.SetSpeed(10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    obj.SetSpeed(0.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, -1.0, 1e-3);

    obj.SetSpeed(-20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, -1.0, 1e-3);

    obj.SetSpeed(10.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(50.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, -1, 1e-3);

    obj.SetSpeed(20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, 10.0, 1e-3);

    obj.SetSpeed(20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(-10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, 3.33333, 1e-3);

    // object in front of object and opposite direction
    RotateVec2D(0.0, 0.0, heading, trig_obj_pos[0], trig_obj_pos[1]);
    trig_obj.pos_.SetInertiaPos(trig_obj_pos[0], trig_obj_pos[1], heading, false);
    RotateVec2D(100.0, 0.0, heading, obj_pos[0], obj_pos[1]);
    obj.pos_.SetInertiaPos(obj_pos[0], obj_pos[1], heading + M_PI, false);

    trig_obj.SetSpeed(10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    obj.SetSpeed(0.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, 10.0, 1e-3);

    obj.SetSpeed(-20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, -1, 1e-3);

    obj.SetSpeed(10.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(50.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), true);
    EXPECT_NEAR(t.ttc_, 1.66667, 1e-3);

    obj.SetSpeed(20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, 3.33333, 1e-3);

    obj.SetSpeed(20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(-10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, 10.0, 1e-3);

    // Trig obj in front of object and opposite direction
    RotateVec2D(100.0, 0.0, heading, trig_obj_pos[0], trig_obj_pos[1]);
    trig_obj.pos_.SetInertiaPos(trig_obj_pos[0], trig_obj_pos[1], heading + M_PI, false);
    RotateVec2D(0.0, 0.0, heading, obj_pos[0], obj_pos[1]);
    obj.pos_.SetInertiaPos(obj_pos[0], obj_pos[1], heading, false);

    trig_obj.SetSpeed(10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    obj.SetSpeed(0.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, 10.0, 1e-3);

    obj.SetSpeed(-20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, -1.0, 1e-3);

    obj.SetSpeed(10.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(50.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), true);
    EXPECT_NEAR(t.ttc_, 1.66667, 1e-3);

    obj.SetSpeed(20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, 3.33333, 1e-3);

    obj.SetSpeed(20.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    trig_obj.SetSpeed(-10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, 10.0, 1e-3);
}

TEST(ConditionTest, TestTTC)
{
    Object trig_obj(Object::Type::VEHICLE);
    Object obj(Object::Type::VEHICLE);

    TrigByTimeToCollision t;
    t.object_                 = &obj;
    t.triggering_entity_rule_ = TrigByTimeToCollision::TriggeringEntitiesRule::ANY;
    t.triggering_entities_.entity_.push_back({&trig_obj});
    t.value_       = 3.0;
    t.freespace_   = false;
    t.cs_          = roadmanager::CoordinateSystem::CS_ENTITY;
    t.relDistType_ = roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL;
    t.rule_        = Rule::LESS_OR_EQUAL;

    trig_obj.SetActive(true);
    obj.SetActive(true);

    EvaluateRelativeSpeed(trig_obj, obj, t, 0.0 * M_PI_4);
    EvaluateRelativeSpeed(trig_obj, obj, t, 1.0 * M_PI_4);
    EvaluateRelativeSpeed(trig_obj, obj, t, 2.0 * M_PI_4);
    EvaluateRelativeSpeed(trig_obj, obj, t, 3.0 * M_PI_4);
    EvaluateRelativeSpeed(trig_obj, obj, t, 4.0 * M_PI_4);
    EvaluateRelativeSpeed(trig_obj, obj, t, 5.0 * M_PI_4);
    EvaluateRelativeSpeed(trig_obj, obj, t, 6.0 * M_PI_4);
    EvaluateRelativeSpeed(trig_obj, obj, t, 7.0 * M_PI_4);
}

static void EvaluateCrossingPair(Object& trig_obj, Object& obj, TrigByTimeToCollision& t, double heading)
{
    double obj_pos[2]      = {0.0, 0.0};
    double trig_obj_pos[2] = {0.0, 0.0};

    // Object is behind and moves perpendicular to the triggering object. The
    // triggering object is moving away along the line of sight.
    RotateVec2D(0.0, 0.0, heading, trig_obj_pos[0], trig_obj_pos[1]);
    trig_obj.pos_.SetInertiaPos(trig_obj_pos[0], trig_obj_pos[1], heading, false);
    RotateVec2D(-100.0, 0.0, heading, obj_pos[0], obj_pos[1]);
    obj.pos_.SetInertiaPos(obj_pos[0], obj_pos[1], heading + M_PI_2, false);

    trig_obj.SetSpeed(10.0);
    trig_obj.SetVel(trig_obj.GetSpeed() * cos(trig_obj.pos_.GetH()), trig_obj.GetSpeed() * sin(trig_obj.pos_.GetH()), 0.0);
    obj.SetSpeed(10.0);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);

    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, -1.0, 1e-3);

    // The paths cross at a right angle and both objects reach the intersection
    // after 10 seconds.
    RotateVec2D(100.0, -100.0, heading, obj_pos[0], obj_pos[1]);
    obj.pos_.SetInertiaPos(obj_pos[0], obj_pos[1], heading + M_PI_2, false);
    obj.SetVel(obj.GetSpeed() * cos(obj.pos_.GetH()), obj.GetSpeed() * sin(obj.pos_.GetH()), 0.0);
    EXPECT_EQ(t.CheckCondition(0.0), false);
    EXPECT_NEAR(t.ttc_, 10.0, 1e-3);
}

TEST(ConditionTest, TestTTCCrossingPaths)
{
    Object trig_obj(Object::Type::VEHICLE);
    Object obj(Object::Type::VEHICLE);

    TrigByTimeToCollision t;
    t.object_                 = &obj;
    t.triggering_entity_rule_ = TrigByTimeToCollision::TriggeringEntitiesRule::ANY;
    t.triggering_entities_.entity_.push_back({&trig_obj});
    t.value_       = 3.0;
    t.freespace_   = false;
    t.cs_          = roadmanager::CoordinateSystem::CS_ENTITY;
    t.relDistType_ = roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN;
    t.rule_        = Rule::LESS_OR_EQUAL;

    trig_obj.SetActive(true);
    obj.SetActive(true);

    EvaluateCrossingPair(trig_obj, obj, t, 0.0 * M_PI_4);
    EvaluateCrossingPair(trig_obj, obj, t, 1.0 * M_PI_4);
    EvaluateCrossingPair(trig_obj, obj, t, 2.0 * M_PI_4);
    EvaluateCrossingPair(trig_obj, obj, t, 3.0 * M_PI_4);
    EvaluateCrossingPair(trig_obj, obj, t, 4.0 * M_PI_4);
    EvaluateCrossingPair(trig_obj, obj, t, 5.0 * M_PI_4);
    EvaluateCrossingPair(trig_obj, obj, t, 6.0 * M_PI_4);
    EvaluateCrossingPair(trig_obj, obj, t, 7.0 * M_PI_4);
}

static void TTCAndLateralDistParamDeclCallback(void*)
{
    static int counter = 0;

    if (counter < 2)
    {
        double value[2] = {0.2, 5.0};
        ScenarioReader::parameters.setParameterValue("LateralDist", value[counter]);
    }

    counter++;
}

TEST(ConditionTest, TestTTCAndLateralDist)
{
    double dt = 0.05;

    RegisterParameterDeclarationCallback(TTCAndLateralDistParamDeclCallback, 0);
    for (int i = 0; i < 2; i++)
    {
        ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/ttc_condition.xosc");
        ASSERT_NE(se, nullptr);
        ASSERT_EQ(se->entities_.object_[0]->GetName(), "Ego");
        ASSERT_EQ(se->entities_.object_[1]->GetName(), "Target");

        while (se->getSimulationTime() < 2.0 - SMALL_NUMBER)
        {
            scenario_step(se, dt);
        }

        if (i == 0)
        {
            EXPECT_NEAR(se->entities_.object_[0]->pos_.GetVelX(), 10.0, 1E-3);
        }
        else
        {
            EXPECT_NEAR(se->entities_.object_[0]->pos_.GetVelX(), 1.0, 1E-3);
        }

        delete se;
    }
    RegisterParameterDeclarationCallback(nullptr, 0);
}

TEST(ConditionTest, TestConditionDelayBasic)
{
    ConditionDelay                                     cd;
    const std::vector<ConditionDelay::ConditionValue>& cdv = cd.GetValues();

    // Replace previous value at same time
    cd.RegisterValue(-1, false);
    EXPECT_EQ(cd.GetValueAtTime(4.0), false);
    cd.RegisterValue(-1, true);
    EXPECT_EQ(cdv.size(), 1);
    EXPECT_EQ(cdv[0].value_, true);
    EXPECT_EQ(cd.GetValueAtTime(-2.0), false);
    EXPECT_EQ(cd.GetValueAtTime(4.0), true);
    EXPECT_EQ(cd.GetValueAtTime(-2), false);
    EXPECT_EQ(cd.GetValueAtTime(-1), true);

    // Overwrite existing value at timestamp and remove next with same value
    cd.RegisterValue(-1, true);
    EXPECT_EQ(cdv.size(), 1);
    EXPECT_EQ(cdv[0].value_, true);

    // Overwrite existing value at timestamp
    cd.RegisterValue(-1, false);
    EXPECT_EQ(cdv.size(), 1);
    EXPECT_EQ(cdv[0].value_, false);

    // insert new value and remove next with same value
    cd.RegisterValue(-2, false);
    EXPECT_EQ(cdv.size(), 1);
    EXPECT_EQ(cdv[0].time_, -2);
    EXPECT_EQ(cdv[0].value_, false);

    // insert new unique value
    cd.RegisterValue(-3, true);
    EXPECT_EQ(cdv.size(), 2);
    EXPECT_EQ(cdv[0].time_, -3);
    EXPECT_EQ(cdv[0].value_, true);
    EXPECT_EQ(cdv[1].time_, -2);
    EXPECT_EQ(cdv[1].value_, false);

    // new value at existing timestamp, entry will be removed since value exists at previous timestamp
    cd.RegisterValue(-2, true);
    EXPECT_EQ(cdv.size(), 1);
    EXPECT_EQ(cdv[0].time_, -3);
    EXPECT_EQ(cdv[0].value_, true);

    // insert new unique value
    cd.RegisterValue(0, false);
    EXPECT_EQ(cdv.size(), 2);
    EXPECT_EQ(cdv[0].time_, -3);
    EXPECT_EQ(cdv[0].value_, true);
    EXPECT_EQ(cdv[1].time_, 0);
    EXPECT_EQ(cdv[1].value_, false);

    // insert duplicate value at larger timestap, ensure it's ignored
    cd.RegisterValue(5, false);
    EXPECT_EQ(cdv.size(), 2);
    EXPECT_EQ(cdv[0].time_, -3);
    EXPECT_EQ(cdv[0].value_, true);
    EXPECT_EQ(cdv[1].time_, 0);
    EXPECT_EQ(cdv[1].value_, false);

    // insert new value at larger timestap, ensure it's added at back
    cd.RegisterValue(5, true);
    EXPECT_EQ(cdv.size(), 3);
    EXPECT_EQ(cdv[0].time_, -3);
    EXPECT_EQ(cdv[0].value_, true);
    EXPECT_EQ(cdv[1].time_, 0);
    EXPECT_EQ(cdv[1].value_, false);
    EXPECT_EQ(cdv[2].time_, 5);
    EXPECT_EQ(cdv[2].value_, true);

    // replace value at existing timestap, ensure both previous and next elements are removed
    cd.RegisterValue(0, true);
    EXPECT_EQ(cdv.size(), 1);
    EXPECT_EQ(cdv[0].time_, -3);
    EXPECT_EQ(cdv[0].value_, true);

    // add some new values again
    cd.RegisterValue(0, false);
    cd.RegisterValue(5, true);
    EXPECT_EQ(cdv.size(), 3);
    EXPECT_EQ(cdv[0].time_, -3);
    EXPECT_EQ(cdv[0].value_, true);
    EXPECT_EQ(cdv[1].time_, 0);
    EXPECT_EQ(cdv[1].value_, false);
    EXPECT_EQ(cdv[2].time_, 5);
    EXPECT_EQ(cdv[2].value_, true);

    // add duplicate value at earlier timestamp, ensure timestamp is updated
    cd.RegisterValue(2, true);
    EXPECT_EQ(cdv.size(), 3);
    EXPECT_EQ(cdv[0].time_, -3);
    EXPECT_EQ(cdv[0].value_, true);
    EXPECT_EQ(cdv[1].time_, 0);
    EXPECT_EQ(cdv[1].value_, false);
    EXPECT_EQ(cdv[2].time_, 2);
    EXPECT_EQ(cdv[2].value_, true);

    // add duplicate value at later timestamp, ensure it's ignored
    cd.RegisterValue(1, false);
    EXPECT_EQ(cdv.size(), 3);
    EXPECT_EQ(cdv[0].time_, -3);
    EXPECT_EQ(cdv[0].value_, true);
    EXPECT_EQ(cdv[1].time_, 0);
    EXPECT_EQ(cdv[1].value_, false);
    EXPECT_EQ(cdv[2].time_, 2);
    EXPECT_EQ(cdv[2].value_, true);

    // add duplicate value at later timestamp than last element, ensure it's ignored
    cd.RegisterValue(7, true);
    EXPECT_EQ(cdv.size(), 3);
    EXPECT_EQ(cdv[0].time_, -3);
    EXPECT_EQ(cdv[0].value_, true);
    EXPECT_EQ(cdv[1].time_, 0);
    EXPECT_EQ(cdv[1].value_, false);
    EXPECT_EQ(cdv[2].time_, 2);
    EXPECT_EQ(cdv[2].value_, true);

    // some checks retriving values from the condition delay registry
    EXPECT_EQ(cd.GetValueAtTime(-5), false);
    EXPECT_EQ(cd.GetValueAtTime(-3.1), false);
    EXPECT_EQ(cd.GetValueAtTime(-3.0), true);
    EXPECT_EQ(cd.GetValueAtTime(-2.9), true);
    EXPECT_EQ(cd.GetValueAtTime(-5), false);
    EXPECT_EQ(cd.GetValueAtTime(-0.1), true);
    EXPECT_EQ(cd.GetValueAtTime(0.0), false);
    EXPECT_EQ(cd.GetValueAtTime(0.0), false);
    EXPECT_EQ(cd.GetValueAtTime(2.0), true);
    EXPECT_EQ(cd.GetValueAtTime(10.0), true);
}

TEST(ConditionTest, TestConditionDelayScenario)
{
    double dt = 0.1;

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/condition_delay.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_.size(), 1);
    ASSERT_EQ(se->entities_.object_[0]->GetName(), "Ego");
    StoryBoardElement* event = se->storyBoard.FindChildByTypeAndName(StoryBoardElement::ElementType::EVENT, "LaneChangeEvent")[0];
    ASSERT_NE(event, nullptr);
    EXPECT_EQ(event->GetName(), "LaneChangeEvent");

    while (se->getSimulationTime() < 7.1 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // expect the lane change to not have been triggered yet
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.535, 1e-3);
    EXPECT_EQ(event->GetCurrentState(), StoryBoardElement::State::STANDBY);

    // do another step
    scenario_step(se, dt);

    // expect the lane change to have been triggered by now
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -1.5349, 1e-3);
    EXPECT_EQ(event->GetCurrentState(), StoryBoardElement::State::RUNNING);

    while (se->getSimulationTime() < 9.2 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // expect the lane change to be completed by now
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), 1.535, 1e-3);
    EXPECT_EQ(event->GetCurrentState(), StoryBoardElement::State::COMPLETE);

    delete se;
}

TEST(ActionTest, TestRelativeLaneChangeAction)
{
    double dt = 0.1;

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/relative_lane_change.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_[0]->GetName(), "Ego");
    ASSERT_EQ(se->entities_.object_[1]->GetName(), "Target1");
    ASSERT_EQ(se->entities_.object_[2]->GetName(), "Target2");
    ASSERT_EQ(se->entities_.object_[3]->GetName(), "Target3");

    while (se->getSimulationTime() < 4.5 + dt - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 109.483, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -4.425, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetX(), 140.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetY(), -8.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetX(), 290.547, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetY(), 11.7, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetX(), 260.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetY(), 8.0, 1E-3);

    while (se->getSimulationTime() < 8.5 + dt - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 188.965, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -11.5, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetX(), 220.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetY(), -8.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetX(), 211.095, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetY(), 4.425, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetX(), 180.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetY(), 8.0, 1E-3);

    delete se;
}

TEST(ActionTest, TestRelativeLaneOffsetAction)
{
    double dt = 0.1;

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/relative_lane_offset.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_[0]->GetName(), "Ego");
    ASSERT_EQ(se->entities_.object_[1]->GetName(), "Target1");
    ASSERT_EQ(se->entities_.object_[2]->GetName(), "Target2");
    ASSERT_EQ(se->entities_.object_[3]->GetName(), "Target3");

    while (se->getSimulationTime() < 4.5 + dt - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 110.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -7.1, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetX(), 140.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetY(), -8.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetX(), 290.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetY(), 8.9, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetX(), 260.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetY(), 8.0, 1E-3);

    while (se->getSimulationTime() < 8.5 + dt - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 190.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -3.5, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetX(), 220.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetY(), -8.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetX(), 210.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetY(), 4.1, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetX(), 180.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetY(), 8.0, 1E-3);

    delete se;
}

TEST(ActionTest, TestRelativeLanePosition)
{
    const int    n         = 8;
    const double pos[n][5] = {{1.5, 75.833, -5.250, 78.730, -2.332},
                              {4.2, 158.333, -5.250, 162.940, -7.848},
                              {7.0, 243.889, -5.250, 251.529, -3.292},
                              {9.6, 323.333, -5.250, 330.973, -7.207},
                              {12.5, 439.444, 5.250, 428.770, 3.932},
                              {15.2, 356.944, 5.250, 344.754, 6.247},
                              {17.8, 277.500, 5.250, 265.302, 4.375},
                              {20.5, 195.000, 5.250, 181.283, 5.844}};

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/relative_lane_pos_trajectories.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_[0]->GetName(), "Ego");
    ASSERT_EQ(se->entities_.object_[1]->GetName(), "Target");

    scenario_step(se, 0.0);

    double dt = 0.1;
    for (int i = 0; i < n; i++)
    {
        while (se->getSimulationTime() < pos[i][0] - SMALL_NUMBER)
        {
            scenario_step(se, dt);
        }
        EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), pos[i][1], 1E-3);
        EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), pos[i][2], 1E-3);
        EXPECT_NEAR(se->entities_.object_[1]->pos_.GetX(), pos[i][3], 1E-3);
        EXPECT_NEAR(se->entities_.object_[1]->pos_.GetY(), pos[i][4], 1E-3);
    }

    delete se;
}

TEST(ActionTest, TestRelativeLaneOffsetPosition)
{
    const int    n         = 8;
    const double pos[n][5] = {{1.5, 75.833, -5.250, 78.730, -2.332},
                              {4.2, 158.333, -5.250, 162.940, -7.848},
                              {7.0, 243.889, -5.250, 251.529, -3.292},
                              {9.6, 323.333, -5.250, 330.973, -7.207},
                              {12.5, 439.444, 5.250, 428.770, 3.932},
                              {15.2, 356.944, 5.250, 344.754, 6.247},
                              {17.8, 277.500, 5.250, 265.302, 4.375},
                              {20.5, 195.000, 5.250, 181.283, 5.844}};

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/relative_lane_pos_offset_trajectories.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_[0]->GetName(), "Ego");
    ASSERT_EQ(se->entities_.object_[1]->GetName(), "Target");

    scenario_step(se, 0.0);

    double dt = 0.1;
    for (int i = 0; i < n; i++)
    {
        while (se->getSimulationTime() < pos[i][0] - SMALL_NUMBER)
        {
            scenario_step(se, dt);
        }
        EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), pos[i][1], 1E-3);
        EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), pos[i][2], 1E-3);
        EXPECT_NEAR(se->entities_.object_[1]->pos_.GetX(), pos[i][3], 1E-3);
        EXPECT_NEAR(se->entities_.object_[1]->pos_.GetY(), pos[i][4], 1E-3);
    }

    delete se;
}

TEST(PositionTest, TestPositionMode)
{
    double dt = 0.1;

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/positioning_slope_up_leaning_right.xosc");
    ASSERT_NE(se, nullptr);
    EXPECT_EQ(se->entities_.object_[0]->GetName(), "Ego");

    scenario_step(se, dt);

    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 10.1162, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -2.7631, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetZ(), -0.1624, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetP(), 6.184, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetR(), 0.4, 1E-3);

    se->entities_.object_[0]->pos_.SetInertiaPosMode(35.0,
                                                     -3.0,
                                                     0.0,
                                                     1.0,
                                                     0.0,
                                                     0.0,
                                                     roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_REL |
                                                         roadmanager::Position::PosMode::R_REL | roadmanager::Position::PosMode::P_REL);

    scenario_step(se, dt);

    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 35.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -3.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetZ(), 2.2252, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetH(), 0.993, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetP(), 5.894, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetR(), 0.136, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetS(), 34.8737, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetT(), -3.2571, 1E-3);

    se->entities_.object_[0]->pos_.SetInertiaPosMode(30.0,
                                                     -2.0,
                                                     1.0,
                                                     -0.5,
                                                     0.3,
                                                     0.5,
                                                     roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_ABS |
                                                         roadmanager::Position::PosMode::R_REL | roadmanager::Position::PosMode::P_ABS);

    scenario_step(se, dt);

    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 30.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -2.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetZ(), 3.1501, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetH(), 5.932, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetP(), 0.467, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetR(), 0.893, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetS(), 29.9158, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetT(), -2.1714, 1E-3);

    se->entities_.object_[0]->pos_.SetInertiaPosMode(30.0,
                                                     -2.0,
                                                     0.0,
                                                     -0.5,
                                                     0.3,
                                                     0.0,
                                                     roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_ABS |
                                                         roadmanager::Position::PosMode::R_REL | roadmanager::Position::PosMode::P_REL);

    scenario_step(se, dt);

    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 30.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -2.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetZ(), 2.1501, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetH(), 5.947, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetP(), 0.374, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetR(), 0.430, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetS(), 29.9158, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetT(), -2.1714, 1E-3);

    delete se;
}

TEST(PositionTest, TestPositionTypes)
{
    double dt = 0.1;

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/position_types.xosc");
    ASSERT_NE(se, nullptr);

    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;

    ASSERT_NE(entities, nullptr);

    EXPECT_EQ(entities->object_.size(), 8);
    EXPECT_EQ(entities->object_[0]->GetName(), "Car0");
    EXPECT_EQ(entities->object_[1]->GetName(), "Car1");
    EXPECT_EQ(entities->object_[2]->GetName(), "Car2");
    EXPECT_EQ(entities->object_[3]->GetName(), "Car3");

    // Check lane position in lane along s-axis
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 14.329, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 200.519, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 10.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetH(), 3.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetP(), 5.991), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetR(), 0.0), 0.0, 1E-3);

    // Check lane position in opposite lane
    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 9.006, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), 198.052, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetZ(), 11.495, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[1]->pos_.GetH(), 6.192), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[1]->pos_.GetP(), 0.289), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[1]->pos_.GetR(), 6.283), 0.0, 1E-3);

    // Check relative lane position in lane along s-axis
    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), entities->object_[0]->pos_.GetX(), 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), entities->object_[0]->pos_.GetY(), 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetZ(), entities->object_[0]->pos_.GetZ(), 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[2]->pos_.GetH(), entities->object_[0]->pos_.GetH()), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[2]->pos_.GetP(), entities->object_[0]->pos_.GetP()), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[2]->pos_.GetR(), entities->object_[0]->pos_.GetR()), 0.0, 1E-3);

    // Check relative lane position in opposite lane
    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), entities->object_[1]->pos_.GetX(), 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), entities->object_[1]->pos_.GetY(), 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetZ(), entities->object_[1]->pos_.GetZ(), 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[3]->pos_.GetH(), entities->object_[1]->pos_.GetH()), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[3]->pos_.GetP(), entities->object_[1]->pos_.GetP()), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[3]->pos_.GetR(), entities->object_[1]->pos_.GetR()), 0.0, 1E-3);

    // Check corresponding variants with RoadPosition instead of LanePosition
    for (unsigned int i = 0; i < 4; i++)
    {
        EXPECT_NEAR(entities->object_[4 + i]->pos_.GetX(), entities->object_[i]->pos_.GetX(), 1E-3);
        EXPECT_NEAR(entities->object_[4 + i]->pos_.GetY(), entities->object_[i]->pos_.GetY(), 1E-3);
        EXPECT_NEAR(entities->object_[4 + i]->pos_.GetZ(), entities->object_[i]->pos_.GetZ(), 1E-3);
        EXPECT_NEAR(GetAngleDifference(entities->object_[4 + i]->pos_.GetH(), entities->object_[i]->pos_.GetH()), 0.0, 1E-3);
        EXPECT_NEAR(GetAngleDifference(entities->object_[4 + i]->pos_.GetP(), entities->object_[i]->pos_.GetP()), 0.0, 1E-3);
        EXPECT_NEAR(GetAngleDifference(entities->object_[4 + i]->pos_.GetR(), entities->object_[i]->pos_.GetR()), 0.0, 1E-3);
    }

    scenario_step(se, dt);

    delete se;
}

TEST(PositionTest, TestTrajectoryLanePosRoll)
{
    double dt = 0.1;

    ScenarioEngine* se = new ScenarioEngine("../../../resources/xosc/bicycle_fall_over.xosc");
    ASSERT_NE(se, nullptr);

    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;

    ASSERT_NE(entities, nullptr);
    EXPECT_EQ(entities->object_.size(), 1);

    while (se->getSimulationTime() < 2.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 120.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetH(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetR(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 10.0, 1E-3);

    while (se->getSimulationTime() < 2.3 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 123.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetH(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetR(), 0.9), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 10.0, 1E-3);

    while (se->getSimulationTime() < 2.5 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 125.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetH(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetR(), 1.5), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 10.0, 1E-3);

    while (se->getSimulationTime() < 3.4 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 129.95, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetH(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetR(), 1.5), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 1.5, 1E-3);

    while (se->getSimulationTime() < 3.6 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 130.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetH(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetR(), 1.5), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 0.0, 1E-3);

    delete se;
}

TEST(PositionTest, TestHeadingWRTLaneWidthAndOffsetPolynomials)
{
    double dt = 0.1;

    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/lane_width_and_offset.xosc");
    ASSERT_NE(se, nullptr);

    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    EXPECT_EQ(entities->object_.size(), 1);

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 10.0011, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -9.9888, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetH(), 1.4636), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetR(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 2.0, 1E-3);

    while (se->getSimulationTime() < 1.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 10.2403, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -7.7656, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetH(), 1.4636), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetR(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 2.0, 1E-3);

    delete se;
}

TEST(PositionTest, TestClosestPosOnPitchedAndRolledRoadsFromXY)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/two_pitched_and_rolled_roads.xosc");
    ASSERT_NE(se, nullptr);

    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    EXPECT_EQ(entities->object_.size(), 1);
    se->GetScenarioReader()->controller_[0]->Deactivate();

    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 9.439, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 8.378, 1E-3);

    se->entities_.object_[0]->pos_.SetInertiaPosMode(11.5, 1.5, 10.0, 0.0, 0.0, 0.0, Position::PosMode::Z_REL);

    scenario_step(se, 0.0);

    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 2);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 11.5, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 1.5, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 0.4393, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 19.378, 1E-3);

    delete se;
}

TEST(PositionTest, TestPitchAsEffectOfSuperElevation)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/pitch_by_super_elevation.xosc");
    ASSERT_NE(se, nullptr);

    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    EXPECT_EQ(entities->object_.size(), 4);

    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 1.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 1.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 11.2449, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), -0.3374, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 6.2730, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.3254, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 6.2515, 1E-3);

    EXPECT_EQ(entities->object_[1]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[1]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(entities->object_[1]->pos_.GetS(), 36.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 36.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), 5.3024, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetZ(), -9.9220, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 5.9937, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetP(), 0.1513, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetR(), 5.1810, 1E-3);

    EXPECT_EQ(entities->object_[2]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[2]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[2]->pos_.GetS(), 1.0, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), 1.0, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), -11.2449, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetZ(), 0.3374, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetH(), 0.0101, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetP(), 5.9577, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetR(), 6.2515, 1E-3);

    EXPECT_EQ(entities->object_[3]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[3]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[3]->pos_.GetS(), 36.0, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 36.0, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), -5.3024, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetZ(), 9.9220, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetH(), 0.2893, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetP(), 6.1318, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetR(), 5.1810, 1E-3);

    while (se->getSimulationTime() < 10.0 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }

    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 10.9999, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 10.9999, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 10.6429, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), -3.6454, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 6.1742, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.3074, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 5.9362, 1E-3);

    EXPECT_EQ(entities->object_[1]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[1]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(entities->object_[1]->pos_.GetS(), 36.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 36.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), 5.3024, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetZ(), -9.9220, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 5.9937, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetP(), 0.1513, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetR(), 5.1810, 1E-3);

    EXPECT_EQ(entities->object_[2]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[2]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[2]->pos_.GetS(), 10.9999, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), 10.9999, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), -10.6429, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetZ(), 3.6454, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetH(), 0.1089, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetP(), 5.9757, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetR(), 5.9362, 1E-3);

    EXPECT_EQ(entities->object_[3]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[3]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[3]->pos_.GetS(), 36.0, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 36.0, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), -5.3024, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetZ(), 9.9220, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetH(), 0.2893, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetP(), 6.1318, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetR(), 5.1810, 1E-3);

    delete se;
}

// Verify Z is fixed relative object while pitch will align to road surface beneath
TEST(PositionTest, TestZRelativeObjectInTrajectoryVertex)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/trajectory_with_z_relative_obj.xosc");
    ASSERT_NE(se, nullptr);

    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    EXPECT_EQ(entities->object_.size(), 1);

    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 350.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 350.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 20.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(GetAbsAngleDifference(entities->object_[0]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.0, 1E-3);

    while (se->getSimulationTime() < 4.0 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }

    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 360.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 360.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 25.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.1075, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.0, 1E-3);

    while (se->getSimulationTime() < 4.9 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }

    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 362.25, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 362.25, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 24.733, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.1282, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.0, 1E-3);

    delete se;
}

TEST(ClothoidSplineTest, TestTrajectoryShape)
{
    double dt = 0.05;

    ScenarioEngine* se = new ScenarioEngine("../../../resources/xosc/lane-change_clothoid_spline_based_trajectory.xosc");
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 1);

    while (se->getSimulationTime() < 26.4)
    {
        scenario_step(se, dt);
    }

    // Check car position at given time at end phase of the scenario
    // Correct position indicates all trajectories have been evaluated correctly
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 242.101, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 1.085, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetH(), 6.262), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetR(), 0.0), 0.0, 1E-3);

    delete se;
}

TEST(RelativePositionRouting, TestRelativePositionWithRoutes)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/relative_pos_over_intersection.xosc");
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 6);

    // Check car position at given time at end phase of the scenario
    // Correct position indicates all trajectories have been evaluated correctly
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 40.210, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -58.518, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetH(), 1.793), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetR(), 0.0), 0.0, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 19.690, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), 39.310, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[1]->pos_.GetH(), 1.752), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[1]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[1]->pos_.GetR(), 0.0), 0.0, 1E-3);

    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), -16.886, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), -7.189, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[2]->pos_.GetH(), 3.287), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[2]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[2]->pos_.GetR(), 0.0), 0.0, 1E-3);

    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 44.132, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), -0.885, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[3]->pos_.GetH(), 0.193), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[3]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[3]->pos_.GetR(), 0.0), 0.0, 1E-3);

    EXPECT_NEAR(entities->object_[4]->pos_.GetX(), 16.064, 1E-3);
    EXPECT_NEAR(entities->object_[4]->pos_.GetY(), 58.981, 1E-3);
    EXPECT_NEAR(entities->object_[4]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[4]->pos_.GetH(), 1.754), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[4]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[4]->pos_.GetR(), 0.0), 0.0, 1E-3);

    EXPECT_NEAR(entities->object_[5]->pos_.GetX(), 46.198, 1E-3);
    EXPECT_NEAR(entities->object_[5]->pos_.GetY(), -88.003, 1E-3);
    EXPECT_NEAR(entities->object_[5]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[5]->pos_.GetH(), 1.742), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[5]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[5]->pos_.GetR(), 0.0), 0.0, 1E-3);

    while (se->getSimulationTime() < 1.0 + SMALL_NUMBER)
    {
        scenario_step(se, 0.5);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 40.210, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -58.518, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetH(), 1.793), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[0]->pos_.GetR(), 0.0), 0.0, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 16.248, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), 38.678, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[1]->pos_.GetH(), 1.752), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[1]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[1]->pos_.GetR(), 0.0), 0.0, 1E-3);

    EXPECT_NEAR(entities->object_[2]->pos_.GetX(), -16.378, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetY(), -10.652, 1E-3);
    EXPECT_NEAR(entities->object_[2]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[2]->pos_.GetH(), 0.146), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[2]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[2]->pos_.GetR(), 0.0), 0.0, 1E-3);

    EXPECT_NEAR(entities->object_[3]->pos_.GetX(), 43.461, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetY(), 2.550, 1E-3);
    EXPECT_NEAR(entities->object_[3]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[3]->pos_.GetH(), 0.193), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[3]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[3]->pos_.GetR(), 0.0), 0.0, 1E-3);

    EXPECT_NEAR(entities->object_[4]->pos_.GetX(), 16.064, 1E-3);
    EXPECT_NEAR(entities->object_[4]->pos_.GetY(), 58.981, 1E-3);
    EXPECT_NEAR(entities->object_[4]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[4]->pos_.GetH(), 1.754), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[4]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[4]->pos_.GetR(), 0.0), 0.0, 1E-3);

    EXPECT_NEAR(entities->object_[5]->pos_.GetX(), 45.6760, 1E-3);
    EXPECT_NEAR(entities->object_[5]->pos_.GetY(), -85.0483, 1E-3);
    EXPECT_NEAR(entities->object_[5]->pos_.GetZ(), 0.0010, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[5]->pos_.GetH(), 1.7490), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[5]->pos_.GetP(), 0.0), 0.0, 1E-3);
    EXPECT_NEAR(GetAngleDifference(entities->object_[5]->pos_.GetR(), 0.0), 0.0, 1E-3);

    delete se;
}

TEST(StoryboardTest, TestStoryboardElementNaming)
{
    StoryBoard sb;

    // Create a storyboard hierarchy as:
    // story1
    //    act1
    //       mg1
    //       mg1 (duplicate maneuvergroup name)
    //    act1   (duplicate act name)
    //       mg1 (duplicate maneuvergroup name)
    // story2
    //    act3
    //       mg1 (duplicate maneuvergroup name)
    //       mg4

    Story* story1 = new Story(&sb);
    Story* story2 = new Story(&sb);
    story1->SetName("story1");
    story2->SetName("story2");
    sb.story_.push_back(story1);
    sb.story_.push_back(story2);

    Act* act1 = new Act(story1);
    Act* act2 = new Act(story1);
    Act* act3 = new Act(story2);
    act1->SetName("act1");
    act2->SetName("act1");  // duplicate name
    act3->SetName("act3");
    story1->act_.push_back(act1);
    story1->act_.push_back(act2);
    story2->act_.push_back(act3);

    ManeuverGroup* mg1 = new ManeuverGroup(act1);
    ManeuverGroup* mg2 = new ManeuverGroup(act2);
    ManeuverGroup* mg3 = new ManeuverGroup(act3);
    ManeuverGroup* mg4 = new ManeuverGroup(act3);
    mg1->SetName("mg1");
    mg2->SetName("mg1");  // duplicate name
    mg3->SetName("mg1");  // duplicate name
    mg4->SetName("mg4");
    act1->maneuverGroup_.push_back(mg1);
    act2->maneuverGroup_.push_back(mg2);
    act3->maneuverGroup_.push_back(mg3);
    act3->maneuverGroup_.push_back(mg4);

    EXPECT_EQ(mg1->GetName(), "mg1");
    EXPECT_EQ(mg2->GetName(), "mg1");
    EXPECT_EQ(mg3->GetName(), "mg1");
    EXPECT_EQ(mg4->GetName(), "mg4");
    EXPECT_EQ(act1->GetName(), "act1");
    EXPECT_EQ(act2->GetName(), "act1");
    EXPECT_EQ(act3->GetName(), "act3");

    std::vector<StoryBoardElement*> elements = sb.FindChildByTypeAndName(StoryBoardElement::ElementType::MANEUVER_GROUP, "mg1");
    EXPECT_EQ(elements.size(), 3);

    elements = sb.FindChildByTypeAndName(StoryBoardElement::ElementType::MANEUVER_GROUP, "act1::mg1");
    EXPECT_EQ(elements.size(), 2);

    elements = sb.FindChildByTypeAndName(StoryBoardElement::ElementType::MANEUVER_GROUP, "story1::act1::mg1");
    EXPECT_EQ(elements.size(), 2);

    elements = sb.FindChildByTypeAndName(StoryBoardElement::ElementType::MANEUVER_GROUP, "story2::act3::mg1");
    EXPECT_EQ(elements.size(), 1);

    elements = sb.FindChildByTypeAndName(StoryBoardElement::ElementType::MANEUVER_GROUP, "act1");
    EXPECT_EQ(elements.size(), 0);

    elements = sb.FindChildByTypeAndName(StoryBoardElement::ElementType::ACT, "act1");
    EXPECT_EQ(elements.size(), 2);

    elements = sb.FindChildByTypeAndName(StoryBoardElement::ElementType::MANEUVER_GROUP, "");
    EXPECT_EQ(elements.size(), 0);
}

TEST(Friction, TestFrictionPerWheel)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/friction_and_lane_change_edge_case.xosc");
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    const scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 2);

    // Check friction per wheel at some key time stamps

    // time = 0.0
    ASSERT_EQ(entities->object_[0]->GetType(), Object::Type::VEHICLE);
    ASSERT_EQ(entities->object_[1]->GetType(), Object::Type::VEHICLE);

    Vehicle* obj = static_cast<Vehicle*>(entities->object_[0]);
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 0.3, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    obj = static_cast<Vehicle*>(entities->object_[1]);
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 0.8, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 0.8, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    while (se->getSimulationTime() < 0.3 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    obj = static_cast<Vehicle*>(entities->object_[0]);
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 0.7, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    while (se->getSimulationTime() < 0.4 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    obj = static_cast<Vehicle*>(entities->object_[0]);
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 0.3, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 0.7, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    while (se->getSimulationTime() < 0.5 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    obj = static_cast<Vehicle*>(entities->object_[0]);
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 0.7, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 0.7, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    while (se->getSimulationTime() < 1.2 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    obj = static_cast<Vehicle*>(entities->object_[0]);
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 0.7, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 0.7, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 0.3, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 0.3, 1E-3);

    while (se->getSimulationTime() < 2.2 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    obj = static_cast<Vehicle*>(entities->object_[0]);
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 0.7, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 0.7, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 0.3, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    while (se->getSimulationTime() < 2.5 + SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    obj = static_cast<Vehicle*>(entities->object_[0]);
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 0.7, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 0.8, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 0.3, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    while (se->getSimulationTime() < 3.2 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 0.8, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 0.7, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    while (se->getSimulationTime() < 4.0 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 0.7, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    while (se->getSimulationTime() < 7.7 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 0.8, 1E-3);

    while (se->getSimulationTime() < 7.8 + SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    while (se->getSimulationTime() < 12.1 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 0.4, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 0.4, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    while (se->getSimulationTime() < 13.8 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 0.4, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 0.4, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 0.4, 1E-3);

    while (se->getSimulationTime() < 20.1 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->GetWheelData()[0].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].friction_coefficient, 1.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].friction_coefficient, 1.0, 1E-3);

    delete se;
}

TEST(WheelData, TestWheelData)
{
    ScenarioEngine* se = new ScenarioEngine("../../../resources/xosc/lane_change_crest.xosc");
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 3);

    // Check friction per wheel at some key time stamps

    // time = 0.0
    ASSERT_EQ(entities->object_[0]->GetType(), Object::Type::VEHICLE);
    Vehicle* obj = static_cast<Vehicle*>(entities->object_[0]);
    EXPECT_EQ(obj->GetWheelData()[0].axle, 0);
    EXPECT_EQ(obj->GetWheelData()[1].axle, 0);
    EXPECT_EQ(obj->GetWheelData()[2].axle, 1);
    EXPECT_EQ(obj->GetWheelData()[3].axle, 1);

    EXPECT_NEAR(obj->GetWheelData()[0].h, 0.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].h, 0.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].h, 0.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].h, 0.0, 1E-3);

    EXPECT_EQ(obj->GetWheelData()[0].index, 0);
    EXPECT_EQ(obj->GetWheelData()[1].index, 1);
    EXPECT_EQ(obj->GetWheelData()[2].index, 0);
    EXPECT_EQ(obj->GetWheelData()[3].index, 1);

    EXPECT_NEAR(obj->GetWheelData()[0].p, 0.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].p, 0.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].p, 0.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].p, 0.0, 1E-3);

    EXPECT_NEAR(obj->GetWheelData()[0].x, 2.98, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].x, 2.98, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].x, 0.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].x, 0.0, 1E-3);

    EXPECT_NEAR(obj->GetWheelData()[0].y, -0.840, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].y, 0.840, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].y, -0.840, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].y, 0.840, 1E-3);

    EXPECT_NEAR(obj->GetWheelData()[0].z, 0.4, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].z, 0.4, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].z, 0.4, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].z, 0.4, 1E-3);

    while (se->getSimulationTime() < 5.8 + SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }

    // check overtaking car, some wheel heading expected
    ASSERT_EQ(entities->object_[2]->GetType(), Object::Type::VEHICLE);
    obj = static_cast<Vehicle*>(se->entities_.object_[2]);

    EXPECT_EQ(obj->GetWheelData()[0].axle, 0);
    EXPECT_EQ(obj->GetWheelData()[1].axle, 0);
    EXPECT_EQ(obj->GetWheelData()[2].axle, 1);
    EXPECT_EQ(obj->GetWheelData()[3].axle, 1);

    EXPECT_NEAR(obj->GetWheelData()[0].h, 0.0507, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].h, 0.0507, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].h, 0.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].h, 0.0, 1E-3);

    EXPECT_EQ(obj->GetWheelData()[0].index, 0);
    EXPECT_EQ(obj->GetWheelData()[1].index, 1);
    EXPECT_EQ(obj->GetWheelData()[2].index, 0);
    EXPECT_EQ(obj->GetWheelData()[3].index, 1);

    EXPECT_NEAR(obj->GetWheelData()[0].p, 1.989, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].p, 1.989, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].p, 1.989, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].p, 1.989, 1E-3);

    EXPECT_NEAR(obj->GetWheelData()[0].x, 2.98, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].x, 2.98, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].x, 0.0, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].x, 0.0, 1E-3);

    EXPECT_NEAR(obj->GetWheelData()[0].y, -0.840, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].y, 0.840, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].y, -0.840, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].y, 0.840, 1E-3);

    // ensure z=0 even when the car is on a crest
    EXPECT_NEAR(obj->GetWheelData()[0].z, 0.4, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[1].z, 0.4, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[2].z, 0.4, 1E-3);
    EXPECT_NEAR(obj->GetWheelData()[3].z, 0.4, 1E-3);

    delete se;
}

TEST(LaneChange, TestLaneChangeEdgeCase)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/friction_and_lane_change_edge_case.xosc");
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 2);

    ASSERT_EQ(entities->object_[0]->GetType(), Object::Type::VEHICLE);
    Vehicle* obj = static_cast<Vehicle*>(entities->object_[0]);

    // Check expected position and orientation at some specific time stamps
    while (se->getSimulationTime() < 21.0 + SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 121.059, 1E-3);
    EXPECT_NEAR(obj->pos_.GetY(), 5.245, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetH(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetP(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetR(), 0.000, 1E-3);

    while (se->getSimulationTime() < 21.6 + SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 121.604, 1E-3);
    EXPECT_NEAR(obj->pos_.GetY(), 4.992, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetH(), 5.609, 1E-3);
    EXPECT_NEAR(obj->pos_.GetP(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetR(), 0.000, 1E-3);

    while (se->getSimulationTime() < 22.3 + SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 121.802, 1E-3);
    EXPECT_NEAR(obj->pos_.GetY(), 3.987, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetH(), 4.712, 1E-3);
    EXPECT_NEAR(obj->pos_.GetP(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetR(), 0.000, 1E-3);

    while (se->getSimulationTime() < 22.3 + SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 121.802, 1E-3);
    EXPECT_NEAR(obj->pos_.GetY(), 3.987, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetH(), 4.712, 1E-3);
    EXPECT_NEAR(obj->pos_.GetP(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetR(), 0.000, 1E-3);

    while (se->getSimulationTime() < 25.7 + SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 123.581, 1E-3);
    EXPECT_NEAR(obj->pos_.GetY(), 1.751, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetH(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetP(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetR(), 0.000, 1E-3);

    while (se->getSimulationTime() < 26.7 + SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 124.400, 1E-3);
    EXPECT_NEAR(obj->pos_.GetY(), 2.263, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetH(), 1.103, 1E-3);
    EXPECT_NEAR(obj->pos_.GetP(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetR(), 0.000, 1E-3);

    while (se->getSimulationTime() < 28.4 + SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 124.424, 1E-3);
    EXPECT_NEAR(obj->pos_.GetY(), 4.313, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetH(), 1.571, 1E-3);
    EXPECT_NEAR(obj->pos_.GetP(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetR(), 0.000, 1E-3);

    while (se->getSimulationTime() < 29.5 + SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 125.203, 1E-3);
    EXPECT_NEAR(obj->pos_.GetY(), 5.250, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetH(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetP(), 0.000, 1E-3);
    EXPECT_NEAR(obj->pos_.GetR(), 0.000, 1E-3);

    delete se;
}

TEST(Trajectory, TestOrientationInterpolation)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/bike_tilt_smooth.xosc");
    const double    dt = 0.05;
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 1);

    ASSERT_EQ(entities->object_[0]->GetType(), Object::Type::VEHICLE);
    Vehicle* obj = static_cast<Vehicle*>(entities->object_[0]);

    // Check expected position and orientation at some specific time stamps
    while (se->getSimulationTime() < 2.95 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 120.83, 1E-2);
    EXPECT_NEAR(obj->pos_.GetY(), -2.54, 1E-2);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetH(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetP(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetR(), 0.00, 1E-2);
    EXPECT_NEAR(obj->GetSpeed(), 6.94, 1E-2);

    while (se->getSimulationTime() < 3.85 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 127.08, 1E-2);
    EXPECT_NEAR(obj->pos_.GetY(), -2.54, 1E-2);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetH(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetP(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetR(), 1.31, 1E-2);
    EXPECT_NEAR(obj->GetSpeed(), 6.94, 1E-2);

    while (se->getSimulationTime() < 4.75 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 130.61, 1E-2);
    EXPECT_NEAR(obj->pos_.GetY(), -2.54, 1E-2);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetH(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetP(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetR(), 1.57, 1E-2);
    EXPECT_NEAR(obj->GetSpeed(), 0.54, 1E-2);

    while (se->getSimulationTime() < 4.95 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(obj->pos_.GetX(), 130.62, 1E-2);
    EXPECT_NEAR(obj->pos_.GetY(), -2.54, 1E-2);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetH(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetP(), 0.00, 1E-2);
    EXPECT_NEAR(obj->pos_.GetR(), 1.57, 1E-2);
    EXPECT_NEAR(obj->GetSpeed(), 0.0, 1E-2);

    delete se;
}

TEST(PositionTest, TestRelativePositionPhases)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/relative_speed_phases.xosc");
    const double    dt = 0.05;
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 2);

    // Check expected position and orientation at some specific time stamps
    while (se->getSimulationTime() < 7.15 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 129.500, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 20.0, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 53.688, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetR(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 18.613, 1E-3);

    while (se->getSimulationTime() < 7.2 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 130.512, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 20.250, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 54.628, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 18.813, 1E-3);

    while (se->getSimulationTime() < 7.2 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 130.512, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 20.250, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 54.628, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 18.813, 1E-3);

    while (se->getSimulationTime() < 9.95 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 203.750, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 30.0, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 121.741, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 29.538, 1E-3);

    while (se->getSimulationTime() < 10.95 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 233.750, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 30.0, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 151.666, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 30.0, 1E-3);

    while (se->getSimulationTime() < 11.45 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 249.438, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 32.500, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 167.216, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 32.0, 1E-3);

    while (se->getSimulationTime() < 12.20 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 275.125, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 35.0, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 192.416, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 35.0, 1E-3);

    while (se->getSimulationTime() < 18.40 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 431.750, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 0.500, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 367.154, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 10.850, 1E-3);

    while (se->getSimulationTime() < 19.95 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 431.750, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 0.0, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 375.291, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetR(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 0.0, 1E-3);

    delete se;
}

class LaneOffsetIntersectionTest : public ::testing::Test
{
protected:
    LaneOffsetIntersectionTest()
    {
        se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/lane_offset_intersection.xosc");
    }

    ~LaneOffsetIntersectionTest()
    {
        delete se;
    }

    ScenarioEngine* se = nullptr;
};

TEST_F(LaneOffsetIntersectionTest, AssertInitialization)
{
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_.size(), 6);
    ASSERT_EQ(se->entities_.object_[0]->GetName(), "RoadUser1");
    ASSERT_EQ(se->entities_.object_[1]->GetName(), "RoadUser2");
    ASSERT_EQ(se->entities_.object_[2]->GetName(), "RoadUser3");
    ASSERT_EQ(se->entities_.object_[3]->GetName(), "RoadUser4");
    ASSERT_EQ(se->entities_.object_[4]->GetName(), "RoadUser5");
    ASSERT_EQ(se->entities_.object_[5]->GetName(), "RoadUser6");
}

TEST_F(LaneOffsetIntersectionTest, TestLaneOffsetOfMovingObjects)
{
    scenario_step(se, 0.0);

    // Check initial positions
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), -68.0103, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -14.4175, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetH(), 0.5300, 1E-3);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetTrackId(), 6);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetLaneId(), -2);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetT(), -1.7500, 1E-3);

    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetX(), -77.6025, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetY(), -17.8277, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetH(), 0.5593, 1E-3);
    EXPECT_EQ(se->entities_.object_[1]->pos_.GetTrackId(), 6);
    EXPECT_EQ(se->entities_.object_[1]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetT(), 0.1575, 1E-3);

    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetX(), 2.3015, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetY(), -1.3783, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetH(), 2.6030, 1E-3);
    EXPECT_EQ(se->entities_.object_[2]->pos_.GetTrackId(), 1);
    EXPECT_EQ(se->entities_.object_[2]->pos_.GetLaneId(), -2);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetT(), -1.75, 1E-3);

    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetX(), -7.6699, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetY(), 1.4288, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetH(), 2.6952, 1E-3);
    EXPECT_EQ(se->entities_.object_[3]->pos_.GetTrackId(), 1);
    EXPECT_EQ(se->entities_.object_[3]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetT(), 0.9539, 1E-3);

    EXPECT_NEAR(se->entities_.object_[4]->pos_.GetX(), -36.3563, 1E-3);
    EXPECT_NEAR(se->entities_.object_[4]->pos_.GetY(), 55.7786, 1E-3);
    EXPECT_NEAR(se->entities_.object_[4]->pos_.GetH(), 4.8018, 1E-3);
    EXPECT_EQ(se->entities_.object_[4]->pos_.GetTrackId(), 7);
    EXPECT_EQ(se->entities_.object_[4]->pos_.GetLaneId(), -2);
    EXPECT_NEAR(se->entities_.object_[4]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[4]->pos_.GetT(), -1.75, 1E-3);

    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetX(), -33.1141, 1E-3);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetY(), 46.0291, 1E-3);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetH(), 4.8676, 1E-3);
    EXPECT_EQ(se->entities_.object_[5]->pos_.GetTrackId(), 7);
    EXPECT_EQ(se->entities_.object_[5]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetT(), 0.6087, 1E-3);

    while (se->getSimulationTime() < 3.0 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }

    // At time=3.0, three vehicles are in the intersection
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetX(), -19.1442, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetY(), 11.4437, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetH(), 2.5871, 1E-3);
    EXPECT_EQ(se->entities_.object_[2]->pos_.GetTrackId(), 9);
    EXPECT_EQ(se->entities_.object_[2]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetT(), -1.75, 1E-3);

    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetX(), -30.2390, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetY(), 12.1042, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetH(), 3.0023, 1E-3);
    EXPECT_EQ(se->entities_.object_[3]->pos_.GetTrackId(), 10);
    EXPECT_EQ(se->entities_.object_[3]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetT(), -1.75, 1E-3);

    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetX(), -29.7425, 1E-3);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetY(), 21.2292, 1E-3);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetH(), 4.8049, 1E-3);
    EXPECT_EQ(se->entities_.object_[5]->pos_.GetTrackId(), 13);
    EXPECT_EQ(se->entities_.object_[5]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetT(), -1.75, 1E-3);

    while (se->getSimulationTime() < 9.0 - SMALL_NUMBER)
    {
        scenario_step(se, 0.1);
    }

    // At time=9.0, all vehicles has passed through the intersection
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), -0.7407, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -4.1387, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetH(), 5.8709, 1E-3);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetTrackId(), 1);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetT(), 2.1799, 1E-3);

    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetX(), -27.2357, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetY(), 29.7535, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetH(), 1.7347, 1E-3);
    EXPECT_EQ(se->entities_.object_[1]->pos_.GetTrackId(), 7);
    EXPECT_EQ(se->entities_.object_[1]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[1]->pos_.GetT(), 5.0103, 1E-3);

    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetX(), -33.0036, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetY(), 58.2209, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetH(), 1.6991, 1E-3);
    EXPECT_EQ(se->entities_.object_[2]->pos_.GetTrackId(), 7);
    EXPECT_EQ(se->entities_.object_[2]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[2]->pos_.GetT(), 1.8074, 1E-3);

    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetX(), -72.9814, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetY(), -12.3456, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetH(), 3.7546, 1E-3);
    EXPECT_EQ(se->entities_.object_[3]->pos_.GetTrackId(), 6);
    EXPECT_EQ(se->entities_.object_[3]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[3]->pos_.GetT(), 2.5509, 1E-3);

    EXPECT_NEAR(se->entities_.object_[4]->pos_.GetX(), -62.1094, 1E-3);
    EXPECT_NEAR(se->entities_.object_[4]->pos_.GetY(), -4.5303, 1E-3);
    EXPECT_NEAR(se->entities_.object_[4]->pos_.GetH(), 3.7672, 1E-3);
    EXPECT_EQ(se->entities_.object_[4]->pos_.GetTrackId(), 6);
    EXPECT_EQ(se->entities_.object_[4]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(se->entities_.object_[4]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[4]->pos_.GetT(), 3.7968, 1E-3);

    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetX(), 6.3723, 1E-3);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetY(), -7.8872, 1E-3);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetH(), 5.7446, 1E-3);
    EXPECT_EQ(se->entities_.object_[5]->pos_.GetTrackId(), 3);
    EXPECT_EQ(se->entities_.object_[5]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[5]->pos_.GetT(), -1.75, 1E-3);
}

TEST_F(LaneOffsetIntersectionTest, TestLaneOffsetOfSomeLocations)
{
    // check a few specific locations with and without lane offset
    // correlation between track and interial coordinates should be close
    // not perfect since the X,Y to S,T conversion is based on OSI points
    // first point is outside intersection, non zero lane offset
    double point1[2] = {-43.8969, 3.7701};
    se->entities_.object_[0]->pos_.SetTrackPos(6, 50.0, 1.75);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), point1[0], 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), point1[1], 1E-3);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetTrackId(), 6);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetOffset(), 0.0279, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetT(), 1.75, 1E-3);

    se->entities_.object_[0]->pos_.SetInertiaPos(point1[0], point1[1], 0.0);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), point1[0], 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), point1[1], 1E-3);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetTrackId(), 6);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetOffset(), 0.0, 0.05);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetS(), 50.0, 0.05);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetT(), 1.75, 0.05);

    // second point is inside intersection, zero lane offset
    double point2[2] = {-36.0975, 8.3355};
    se->entities_.object_[0]->pos_.SetTrackPos(12, 5.0, -1.75);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), point2[0], 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), point2[1], 1E-3);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetTrackId(), 12);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetT(), -1.75, 1E-3);

    se->entities_.object_[0]->pos_.SetInertiaPos(point2[0], point2[1], 0.0);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), point2[0], 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), point2[1], 1E-3);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetTrackId(), 12);
    EXPECT_EQ(se->entities_.object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetOffset(), 0.0, 1E-3);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetS(), 5.0, 0.07);
    EXPECT_NEAR(se->entities_.object_[0]->pos_.GetT(), -1.75, 0.05);
}

TEST_F(LaneOffsetIntersectionTest, TestGetClosestLaneIdx)
{
    // Exercise GetClosestLaneIdx() with this road involving lane offset
    Road*        road         = Position::GetOpenDrive()->GetRoadById(6);
    LaneSection* lane_section = road->GetLaneSectionByIdx(0);
    double       offset       = 0.0;
    double       s            = 50.0;
    idx_t        lane_idx     = IDX_UNDEFINED;

    lane_idx = lane_section->GetClosestLaneIdx(s, -0.1, road->GetLaneOffset(s), -1, offset, true);
    EXPECT_EQ(lane_section->GetLaneIdByIdx(lane_idx), -2);
    EXPECT_NEAR(offset, 1.65, 1e-3);

    lane_idx = lane_section->GetClosestLaneIdx(s, -1.75, road->GetLaneOffset(s), -1, offset, true);
    EXPECT_EQ(lane_section->GetLaneIdByIdx(lane_idx), -2);
    EXPECT_NEAR(offset, 0.0, 1e-3);

    lane_idx = lane_section->GetClosestLaneIdx(s, 0.1, road->GetLaneOffset(s), -1, offset, true);
    EXPECT_EQ(lane_section->GetLaneIdByIdx(lane_idx), -1);
    EXPECT_NEAR(offset, -1.6220, 1e-3);

    lane_idx = lane_section->GetClosestLaneIdx(s, 1.7, road->GetLaneOffset(s), -1, offset, true);
    EXPECT_EQ(lane_section->GetLaneIdByIdx(lane_idx), -1);
    EXPECT_NEAR(offset, -0.022, 1e-3);

    lane_idx = lane_section->GetClosestLaneIdx(s, 3.4, road->GetLaneOffset(s), -1, offset, true);
    EXPECT_EQ(lane_section->GetLaneIdByIdx(lane_idx), -1);
    EXPECT_NEAR(offset, 1.6779, 1e-3);

    lane_idx = lane_section->GetClosestLaneIdx(s, 3.6, road->GetLaneOffset(s), -1, offset, true);
    EXPECT_EQ(lane_section->GetLaneIdByIdx(lane_idx), -1);
    EXPECT_NEAR(offset, 1.8779, 1e-3);

    lane_idx = lane_section->GetClosestLaneIdx(s, 3.6, road->GetLaneOffset(s), 0, offset, true);
    EXPECT_EQ(lane_section->GetLaneIdByIdx(lane_idx), 1);
    EXPECT_NEAR(offset, -1.5941, 1e-3);

    lane_idx = lane_section->GetClosestLaneIdx(s, 3.6, road->GetLaneOffset(s), 1, offset, true);
    EXPECT_EQ(lane_section->GetLaneIdByIdx(lane_idx), 1);
    EXPECT_NEAR(offset, -1.5941, 1e-3);
}

TEST_F(LaneOffsetIntersectionTest, TestRoadMarkTypeNone)
{
    // Verify that also roadmarks of type none is included for road border detection
    Road*        road         = Position::GetOpenDrive()->GetRoadById(1);
    LaneSection* lane_section = road->GetLaneSectionByIdx(0);
    Lane*        lane         = lane_section->GetLaneById(-3);

    EXPECT_EQ(lane->GetOSIPoints()->GetNumOfOSIPoints(), 2);
    ASSERT_EQ(lane->GetNumberOfRoadMarks(), 1);
    EXPECT_EQ(lane->GetLaneRoadMarkByIdx(0)->GetType(), roadmanager::LaneRoadMark::RoadMarkType::NONE_TYPE);
    ASSERT_EQ(lane->GetLaneRoadMarkByIdx(0)->GetNumberOfRoadMarkTypes(), 1);
    ASSERT_EQ(lane->GetLaneRoadMarkByIdx(0)->GetLaneRoadMarkTypeByIdx(0)->GetNumberOfRoadMarkTypeLines(), 1);
    EXPECT_EQ(lane->GetLaneRoadMarkByIdx(0)->GetLaneRoadMarkTypeByIdx(0)->GetLaneRoadMarkTypeLineByIdx(0)->GetOSIPoints()->GetNumOfOSIPoints(), 2);
}

TEST(ActionTest, TestInstantLaneChange)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/instant_lane_change.xosc");
    const double    dt = 0.05;
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 1);

    // Check expected position and orientation at some specific time stamps
    while (se->getSimulationTime() < 0.90 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 49.75, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 5.0, 1E-3);

    while (se->getSimulationTime() < 0.95 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 50.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 1.535, 1E-3);

    while (se->getSimulationTime() < 1.90 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 54.75, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 1.535, 1E-3);

    while (se->getSimulationTime() < 1.95 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 55.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);

    while (se->getSimulationTime() < 2.90 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 59.75, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.535, 1E-3);

    while (se->getSimulationTime() < 2.95 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 60.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 1.535, 1E-3);

    delete se;
}

TEST(RoutingTest, ReferencePointOffsetPreservesRouteMovement)
{
    for (double dt : {0.01, 0.1})
    {
        for (double offset : {0.0, 3.1018})
        {
            SCOPED_TRACE(testing::Message() << "dt=" << dt << ", offset=" << offset);
            pugi::xml_document doc;
            ASSERT_TRUE(doc.load_file("../../../EnvironmentSimulator/Unittest/xosc/route_detour.xosc"));
            doc.child("OpenSCENARIO").child("RoadNetwork").child("LogicFile").attribute("filepath") =
                "../../../EnvironmentSimulator/Unittest/xodr/route_strategy_test_road.xodr";
            auto storyboard = doc.child("OpenSCENARIO").child("Storyboard");
            storyboard.remove_child("Story");
            auto actions = storyboard.child("Init").child("Actions").child("Private");
            for (auto action : actions.children("PrivateAction"))
            {
                auto position = action.child("TeleportAction").child("Position").child("LanePosition");
                if (position)
                {
                    position.attribute("roadId") = 200;
                    position.attribute("s")      = 0.5;
                }
                auto speed = action.child("LongitudinalAction").child("SpeedAction").child("SpeedActionTarget").child("AbsoluteTargetSpeed");
                if (speed)
                {
                    speed.attribute("value") = 2.7777777777777777;
                }
            }
            auto route                = actions.child("PrivateAction").child("RoutingAction").child("AssignRouteAction").child("Route");
            auto first                = route.child("Waypoint").child("Position").child("LanePosition");
            first.attribute("roadId") = 2;
            first.attribute("s")      = 25.0;
            auto last                 = route.child("Waypoint").next_sibling("Waypoint").child("Position").child("LanePosition");
            last.attribute("roadId")  = 3;
            last.attribute("s")       = 100.0;
            route.remove_child(route.last_child());

            ScenarioEngine engine(doc, true);
            ASSERT_EQ(engine.GetInitStatus(), 0);
            ASSERT_EQ(engine.entities_.object_.size(), 1);
            auto* vehicle = static_cast<Vehicle*>(engine.entities_.object_[0]);
            vehicle->SetRefpointXOffset(offset);
            vehicle->AlignRearAxlePosition();
            scenario_step(&engine, 0.0);

            for (int i = 0; i < static_cast<int>(3.0 / dt); i++)
            {
                Position expected = vehicle->pos_;
                expected.SetRoute(nullptr);
                ASSERT_GE(expected.MoveAlongS(vehicle->GetSpeed() * dt,
                                              0.0,
                                              vehicle->GetJunctionSelectorAngle(),
                                              true,
                                              Position::MoveDirectionMode::HEADING_DIRECTION,
                                              false),
                          Position::ReturnCode::OK);
                scenario_step(&engine, dt);
                ASSERT_EQ(vehicle->pos_.GetTrackId(), expected.GetTrackId());
                ASSERT_NEAR(vehicle->pos_.GetS(), expected.GetS(), 1e-9);
                ASSERT_NEAR(vehicle->pos_.GetT(), expected.GetT(), 1e-9);
                ASSERT_NEAR(vehicle->pos_.GetX(), expected.GetX(), 1e-9);
                ASSERT_NEAR(vehicle->pos_.GetY(), expected.GetY(), 1e-9);
                ASSERT_TRUE(vehicle->pos_.route_->OnRoute());
                ASSERT_NEAR(vehicle->pos_.route_->currentPos_.GetS(), vehicle->pos_.GetS(), 1e-9);
            }
        }
    }
}

TEST(RoutingTest, TestPositionOffRoute)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/route_detour.xosc", true);
    const double    dt = 0.05;
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 1);

    // Check expected position and orientation at some specific time stamps
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 221.5, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 45.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 1.5708, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 40.0, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetTrackId(), 2);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.route_->currentPos_.GetS(), 25.0, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->OnRoute(), true);

    while (se->getSimulationTime() < 0.95 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 216.982, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 86.012, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 200);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetTrackId(), 201);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.route_->currentPos_.GetS(), 16.012, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->OnRoute(), false);

    while (se->getSimulationTime() < 3.10 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 132.565, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 91.5, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 3);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetTrackId(), 201);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.route_->currentPos_.GetS(), 21.5, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->OnRoute(), false);

    while (se->getSimulationTime() < 3.15 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 130.565, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 91.5, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 3);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetTrackId(), 4);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.route_->currentPos_.GetS(), 150.851, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->OnRoute(), false);

    while (se->getSimulationTime() < 5.70 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 28.565, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 91.5, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 3);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetTrackId(), 4);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.route_->currentPos_.GetS(), 252.851, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->OnRoute(), false);

    while (se->getSimulationTime() < 5.75 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 26.565, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 91.5, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 3);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetTrackId(), 302);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.route_->currentPos_.GetS(), 18.5, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->OnRoute(), false);

    while (se->getSimulationTime() < 7.90 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), -58.592, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 83.938, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 301);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetTrackId(), 302);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.route_->currentPos_.GetS(), 26.062, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->OnRoute(), false);

    while (se->getSimulationTime() < 8.30 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), -61.500, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 68.564, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 6);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetTrackId(), 6);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.route_->currentPos_.GetS(), 1.435, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->OnRoute(), true);

    while (se->getSimulationTime() < 11.15 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), -61.500, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -45.435, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 5);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 25.435, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetTrackId(), 5);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.route_->currentPos_.GetS(), 25.435, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->OnRoute(), true);

    while (se->getSimulationTime() < 11.40 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), -61.500, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -55.435, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 5);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 35.435, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetTrackId(), 5);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.route_->currentPos_.GetS(), 30.0, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->OnRoute(), false);

    while (se->getSimulationTime() < 11.50 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), -61.500, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -59.435, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 5);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 39.435, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetTrackId(), 5);
    EXPECT_EQ(entities->object_[0]->pos_.route_->currentPos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.route_->currentPos_.GetS(), 30.0, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.route_->OnRoute(), false);

    delete se;
}

TEST(RoutingTest, TestRandomRouteAction)
{
    SE_Env::Inst().GetRand().SetSeed(4116646194);
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/random_route_action.xosc", true);
    const double    dt = 0.05;
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 2);

    // Confirm initial states
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 90, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.5, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 10.0, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 0);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 90.0, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 114.0127, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -22.5127, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 1.5708, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetR(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 10.0, 1E-3);
    EXPECT_EQ(entities->object_[1]->pos_.GetTrackId(), 1);
    EXPECT_EQ(entities->object_[1]->pos_.GetLaneId(), 1);
    EXPECT_NEAR(entities->object_[1]->pos_.GetS(), 10.0, 1E-3);

    while (se->getSimulationTime() < 4.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // confirm states after expected decisions taken in intersection
    // first car going straight (default), second car going right (random)
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 130.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.5, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 10.0, 1E-3);
    EXPECT_EQ(entities->object_[0]->pos_.GetTrackId(), 2);
    EXPECT_EQ(entities->object_[0]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[0]->pos_.GetS(), 4.9744, 1E-3);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 136.4377, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -1.5, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->pos_.GetR(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 10.0, 1E-3);
    EXPECT_EQ(entities->object_[1]->pos_.GetTrackId(), 2);
    EXPECT_EQ(entities->object_[1]->pos_.GetLaneId(), -1);
    EXPECT_NEAR(entities->object_[1]->pos_.GetS(), 11.4121, 1E-3);

    delete se;
    SE_Env::Inst().GetRand().ResetSeed();  // reset seed
}

TEST(PositioningTest, TestElevationMapping)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/test_elevation_mapping.xosc", false);
    const double    dt = 0.1;
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 1);

    // Check expected position and orientation at some specific time stamps
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 8.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.75, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 3.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.0, 1E-3);

    ControllerInteractive* ctrl = static_cast<ControllerInteractive*>(entities->object_[0]->GetController("interactiveDriver"));
    ASSERT_NE(ctrl, nullptr);

    // drive car forward, so that it reaches end of top road, dropping to the below road
    while (se->getSimulationTime() < 1.0 + SMALL_NUMBER)
    {
        ctrl->ReportKeyEvent(static_cast<int>(KeyType::KEY_Up), true);
        scenario_step(se, dt);
    }

    // Verify that car has moved to lower road
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 11.3, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -1.75, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 0.0, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.0, 1E-3);

    delete se;
}

TEST(PositioningTest, TestPitchAndRollCombined)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/tilted_crest.xosc", false);
    const double    dt = 0.1;
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 1);

    // Check initial expected position and orientation
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 1.7677, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 1.4845, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), -1.5550, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 1.5707, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 6.0055, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.7853, 1E-3);

    // step simulation until bike is roughly midway
    while (se->getSimulationTime() < 5.0 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // Check pose
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 1.7677, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 10.7686, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 7.9677, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 1.5707, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 5.3026, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.7853, 1E-3);

    // step simulation until bike is almost at top
    while (se->getSimulationTime() < 9.0 + SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    // Check pose
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 1.7677, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), 18.3143, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetZ(), 17.5571, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 1.5707, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetP(), 5.6720, 1E-3);
    EXPECT_NEAR(entities->object_[0]->pos_.GetR(), 0.7853, 1E-3);

    delete se;
}

TEST(StringIds, TestRoadStringIdsEdgeCases)
{
    pugi::xml_document  doc;
    pugi::xml_node      parent = doc.append_child("parent");
    pugi::xml_node      child1 = parent.append_child("road");
    pugi::xml_node      child2 = parent.append_child("road");
    pugi::xml_node      child3 = parent.append_child("road");
    pugi::xml_attribute attr1  = child1.append_attribute("id");
    pugi::xml_attribute attr2  = child2.append_attribute("id");
    pugi::xml_attribute attr3  = child3.append_attribute("id");

    std::vector<std::pair<id_t, std::string>> ids;
    bool                                      exception_found = false;

    // check overflow
    attr1.set_value("4294967294");
    attr2.set_value("4294967295");
    attr3.set_value("5");
    try
    {
        roadmanager::Position::GetOpenDrive()->EstablishUniqueIds(parent, "road", ids);
    }
    catch (const std::exception&)
    {
        exception_found = true;
    }
    EXPECT_EQ(ids.size(), 1);
    EXPECT_EQ(ids[0].first, 4294967294);
    EXPECT_EQ(exception_found, true);

    // Another round with unique and valid numbers
    ids.clear();
    exception_found = false;
    attr1.set_value("1000");
    attr2.set_value("4294967294");
    attr3.set_value("22");
    try
    {
        roadmanager::Position::GetOpenDrive()->EstablishUniqueIds(parent, "road", ids);
    }
    catch (const std::exception&)
    {
        exception_found = true;
    }
    EXPECT_EQ(ids.size(), 3);
    EXPECT_EQ(exception_found, false);
    EXPECT_EQ(ids[0].first, 1000);
    EXPECT_EQ(ids[1].first, 4294967294);
    EXPECT_EQ(ids[2].first, 22);

    // Check latest id wins
    ids.clear();
    exception_found = false;
    attr1.set_value("4294967291");
    attr2.set_value("4294967291");
    attr3.set_value("44");
    try
    {
        roadmanager::Position::GetOpenDrive()->EstablishUniqueIds(parent, "road", ids);
    }
    catch (const std::exception&)
    {
        exception_found = true;
    }
    EXPECT_EQ(ids.size(), 3);
    EXPECT_EQ(exception_found, false);
    EXPECT_EQ(ids[0].first, 4294967292);
    EXPECT_EQ(ids[1].first, 4294967291);
    EXPECT_EQ(ids[2].first, 44);

    // Another round with unique but invalid numbers
    ids.clear();
    exception_found = false;
    attr1.set_value("5");
    attr2.set_value("12j12");
    attr3.set_value("4");
    try
    {
        roadmanager::Position::GetOpenDrive()->EstablishUniqueIds(parent, "road", ids);
    }
    catch (const std::exception&)
    {
        exception_found = true;
    }
    EXPECT_EQ(ids.size(), 3);
    EXPECT_EQ(exception_found, false);
    EXPECT_EQ(ids[0].first, 5);
    EXPECT_EQ(ids[1].first, 6);
    EXPECT_EQ(ids[2].first, 4);

    // Check handling of reserved ID
    ids.clear();
    exception_found = false;
    attr1.set_value("5");
    attr2.set_value("4294967295");
    attr3.set_value("3");
    try
    {
        roadmanager::Position::GetOpenDrive()->EstablishUniqueIds(parent, "road", ids);
    }
    catch (const std::exception&)
    {
        exception_found = true;
    }
    EXPECT_EQ(ids.size(), 3);
    EXPECT_EQ(exception_found, false);
    EXPECT_EQ(ids[0].first, 5);
    EXPECT_EQ(ids[1].first, 6);
    EXPECT_EQ(ids[2].first, 3);
}

TEST(GhostConcept, OverrideRestartsPreserveEvents)
{
    ScenarioEngine engine("../../../EnvironmentSimulator/Unittest/xosc/ghost_restart_multiple_overrides.xosc");
    scenario_step(&engine, 0.0);
    auto* maneuver = engine.storyBoard.story_[0]->act_[0]->maneuverGroup_[0]->maneuver_[0];
    ASSERT_EQ(maneuver->event_.size(), 3);

    int restarts = 0;
    for (int step = 0; step < 200 && engine.getSimulationTime() < 9.0; step++)
    {
        scenario_step(&engine, 0.1);
        if (SE_Env::Inst().GetGhostMode() == GhostMode::RESTART)
        {
            restarts++;
        }
        for (auto event : maneuver->event_)
        {
            ASSERT_EQ(event->action_.size(), 1) << event->GetName();
            EXPECT_LE(event->num_executions_, 1) << event->GetName();
        }
    }

    EXPECT_GE(engine.getSimulationTime(), 9.0);
    EXPECT_EQ(restarts, 2);
    for (auto event : maneuver->event_)
    {
        EXPECT_EQ(event->num_executions_, 1) << event->GetName();
        EXPECT_EQ(event->action_[0]->num_executions_, 1) << event->GetName();
        EXPECT_EQ(event->GetCurrentState(), StoryBoardElement::State::COMPLETE) << event->GetName();
    }
    auto* ego = engine.entities_.object_[0];
    EXPECT_FALSE(ego->overrideActionList[Object::OVERRIDE_THROTTLE].active);
    EXPECT_FALSE(ego->overrideActionList[Object::OVERRIDE_BRAKE].active);
    EXPECT_FALSE(ego->overrideActionList[Object::OVERRIDE_STEERING_WHEEL].active);
}

TEST(GhostConcept, TestMultipleRestartAtCorrectPosition)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/driver_lane_bouncing_scenario.xosc");
    const double    dt = 0.1;
    ASSERT_NE(se, nullptr);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 2);

    // Check expected position and orientation at some specific time stamps
    while (se->getSimulationTime() < 28.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }
    EXPECT_NEAR(entities->object_[0]->pos_.GetX(), 609.80, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetY(), -3.66, 1E-2);
    EXPECT_NEAR(entities->object_[0]->pos_.GetH(), 0.03, 1E-2);
    EXPECT_NEAR(entities->object_[0]->GetSpeed(), 72.0 / 3.6, 1E-2);

    EXPECT_NEAR(entities->object_[1]->pos_.GetX(), 660.00, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetY(), -1.92, 1E-2);
    EXPECT_NEAR(entities->object_[1]->pos_.GetH(), 0.04, 1E-3);
    EXPECT_NEAR(entities->object_[1]->GetSpeed(), 72.0 / 3.6, 1E-3);

    delete se;
}

TEST(ParsingLightState, ValidLightStates)
{
    // Test using ScenarioReader
    Entities       entities;
    Catalogs       catalogs;
    ScenarioReader reader(&entities, &catalogs, nullptr);

    std::vector<const char*> xml = {R"(
    <PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="indicatorLeft"/>
            </LightType>
            <LightState mode="on"/>
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)",
                                    R"(<PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="indicatorLeft"/>
            </LightType>
            <LightState mode="on" flashingOffDuration="0.1"/>
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)",
                                    R"(<PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="indicatorLeft"/>
            </LightType>
            <LightState mode="on" flashingOnDuration="0.1"/>
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)",
                                    R"(<PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="indicatorLeft"/>
            </LightType>
            <LightState mode="on" flashingOnDuration="0.1" luminousIntensity="1000"/>
                <Color colorType="red"/>
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)",
                                    R"(<PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="indicatorLeft"/>
            </LightType>
            <LightState mode="on" flashingOnDuration="0.1" luminousIntensity="1000"/>
                <Color colorType="red">
                    <ColorRgb red="1.0" green="0.0" blue="0.8"/>
                </Color
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)"};

    for (size_t i = 0; i < xml.size(); i++)
    {
        pugi::xml_document doc;
        doc.load_string(xml[i]);
        pugi::xml_node privateNode = doc.child("PrivateAction");

        OSCPrivateAction* privateAct = reader.parseOSCPrivateAction(privateNode, nullptr, nullptr);

        ASSERT_NE(privateAct, nullptr);

        delete privateAct;
    }
}

TEST(ParsingLightState, MissingMandatoryFields)
{
    // Test using ScenarioReader
    Entities          entities;
    Catalogs          catalogs;
    ScenarioReader    reader(&entities, &catalogs, nullptr);
    OSCPrivateAction* privateAct = nullptr;

    /* Bad xml:
        [0]: Missing "LightState"
        [1]: Invalid "vehicleLightType"
        [2]: Missing "LightType"
        [3]: "LightState" missing "mode"
        [4]: "Color" misspelled as "Bolor"
        [5]: Missing "blue"
        [6]: "Red" out of valid range
        [7]: Invalid with both Cmyk and Rgb
    */
    std::vector<const char*> xml = {R"(
    <PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="indicatorLeft"/>
            </LightType>
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)",
                                    R"(<PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="superTrooper"/>
            </LightType>
            <LightState mode="on"/>
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)",
                                    R"(<PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightState mode="on"/>
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)",
                                    R"(<PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="indicatorRight"/>
            </LightType>
            <LightState />
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)",
                                    R"(<PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="warningLights"/>
            </LightType>
            <LightState mode="on">
                <Bolor colorType="red"/>
            </LightState>
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)",
                                    R"(<PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="fogLights"/>
            </LightType>
            <LightState mode="on">
                <Color colorType="red">
                    <ColorRgb red="1.0" green="0.0"/>
                </Color
            </LightState>
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)",
                                    R"(<PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="fogLightsRear"/>
            </LightType>
            <LightState mode="on">
                <Color colorType="red">
                    <ColorRgb red="-1.0" green="0.0" blue="0.8"/>
                </Color
            </LightState>
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)",
                                    R"(<PrivateAction>
       <AppearanceAction>
          <LightStateAction>
            <LightType>
                <VehicleLight vehicleLightType="fogLightsFront"/>
            </LightType>
            <LightState mode="on">
                <Color colorType="red">
                    <ColorRgb red="-1.0" green="0.0" blue="0.8"/>
                    <ColorCmyk red="-1.0" green="0.0" blue="0.8"/>
                </Color
            </LightState>
          </LightStateAction>
       </AppearanceAction>
    </PrivateAction>)"};

    for (size_t i = 0; i < xml.size(); i++)
    {
        pugi::xml_document doc;
        doc.load_string(xml[i]);
        pugi::xml_node privateNode = doc.child("PrivateAction");

        privateAct = reader.parseOSCPrivateAction(privateNode, nullptr, nullptr);

        EXPECT_EQ(privateAct, nullptr);
    }
}

TEST(EnvironmentTest, Basic)
{
    OSCEnvironment environment;
    OSCEnvironment new_environment;

    new_environment.SetAtmosphericPressure(100000);
    environment.UpdateEnvironment(new_environment);
    EXPECT_EQ(new_environment.GetAtmosphericPressure(), 100000);
    EXPECT_EQ(new_environment.GetAtmosphericPressure(), environment.GetAtmosphericPressure());
    EXPECT_TRUE(new_environment.IsAtmosphericPressureSet());
    EXPECT_TRUE(environment.IsAtmosphericPressureSet());

    new_environment.SetTemperature(293);
    environment.UpdateEnvironment(new_environment);
    EXPECT_EQ(new_environment.GetTemperature(), 293);
    EXPECT_EQ(new_environment.GetTemperature(), environment.GetTemperature());
    EXPECT_TRUE(new_environment.IsTemperatureSet());
    EXPECT_TRUE(environment.IsTemperatureSet());

    new_environment.SetCloudState(scenarioengine::CloudState::RAINY);
    environment.UpdateEnvironment(new_environment);
    EXPECT_EQ(new_environment.GetFractionalCloudState(), "sixOktas");
    EXPECT_EQ(new_environment.GetFractionalCloudState(), environment.GetFractionalCloudState());
    EXPECT_TRUE(new_environment.IsFractionalCloudStateSet());
    EXPECT_TRUE(environment.IsFractionalCloudStateSet());
    EXPECT_EQ(new_environment.GetFractionalCloudStateFactor(), 0.75);

    new_environment.SetFog(1000.0);
    environment.UpdateEnvironment(new_environment);
    EXPECT_EQ(new_environment.GetFog().visibility_range, 1000.0);
    EXPECT_NEAR(new_environment.GetFogVisibilityRangeFactor(), 0.00099, 1E-5);
    EXPECT_EQ(new_environment.GetFog().visibility_range, environment.GetFog().visibility_range);
    EXPECT_TRUE(new_environment.IsFogSet());
    EXPECT_TRUE(environment.IsFogSet());

    new_environment.SetPrecipitation(scenarioengine::Precipitation{0.1, scenarioengine::PrecipitationType::SNOW});
    environment.UpdateEnvironment(new_environment);
    EXPECT_EQ(new_environment.GetPrecipitation().precipitationintensity, 0.1);
    EXPECT_EQ(new_environment.GetPrecipitation().precipitationtype, scenarioengine::PrecipitationType::SNOW);
    EXPECT_EQ(new_environment.GetPrecipitation().precipitationintensity, environment.GetPrecipitation().precipitationintensity);
    EXPECT_EQ(new_environment.GetPrecipitation().precipitationtype, environment.GetPrecipitation().precipitationtype);
    EXPECT_TRUE(new_environment.IsPrecipitationSet());
    EXPECT_TRUE(environment.IsPrecipitationSet());

    new_environment.SetSun(scenarioengine::Sun{2, 1, 10000});
    environment.UpdateEnvironment(new_environment);
    EXPECT_EQ(new_environment.GetSun().azimuth, 2);
    EXPECT_EQ(new_environment.GetSun().elevation, 1);
    EXPECT_EQ(new_environment.GetSunIntensity(), 10000);
    EXPECT_EQ(new_environment.GetSunIntensityFactor(), 0.1);
    EXPECT_EQ(new_environment.GetSun().azimuth, environment.GetSun().azimuth);
    EXPECT_EQ(new_environment.GetSunIntensity(), environment.GetSunIntensity());
    EXPECT_EQ(new_environment.GetSun().elevation, environment.GetSun().elevation);
    EXPECT_TRUE(new_environment.IsSunSet());
    EXPECT_TRUE(environment.IsSunSet());

    new_environment.SetWind(scenarioengine::Wind{2, 10});
    environment.UpdateEnvironment(new_environment);
    EXPECT_EQ(new_environment.GetWind().direction, 2);
    EXPECT_EQ(new_environment.GetWind().speed, 10);
    EXPECT_EQ(new_environment.GetWind().direction, environment.GetWind().direction);
    EXPECT_EQ(new_environment.GetWind().speed, environment.GetWind().speed);
    EXPECT_TRUE(new_environment.IsWindSet());
    EXPECT_TRUE(environment.IsWindSet());

    new_environment.SetRoadCondition(1);
    environment.UpdateEnvironment(new_environment);
    EXPECT_EQ(new_environment.GetRoadCondition().friction_scale_factor, 1);
    EXPECT_EQ(new_environment.GetRoadCondition().friction_scale_factor, environment.GetRoadCondition().friction_scale_factor);
    EXPECT_TRUE(new_environment.IsRoadConditionSet());
    EXPECT_TRUE(environment.IsRoadConditionSet());
}

TEST(EnvironmentTest, Parsing)
{
    // Set up mock xml_node
    pugi::xml_document doc;
    pugi::xml_node     actionNode    = doc.append_child("Action");
    pugi::xml_node     envActionNode = actionNode.append_child("EnvironmentAction");
    pugi::xml_node     envNode       = envActionNode.append_child("Environment");
    // Time of day
    pugi::xml_node todNode = envNode.append_child("TimeOfDay");
    todNode.append_attribute("animation").set_value(false);
    todNode.append_attribute("dateTime").set_value("2021-12-02T11:30:30.000+01:00");

    // Weather and attributes
    pugi::xml_node weatherNode = envNode.append_child("Weather");
    weatherNode.append_attribute("cloudState").set_value("cloudy");
    weatherNode.append_attribute("temperature").set_value("4");
    weatherNode.append_attribute("atmosphericPressure").set_value("1000");
    // Sun
    pugi::xml_node sunNode = weatherNode.append_child("Sun");
    sunNode.append_attribute("azimuth").set_value(0.5);
    sunNode.append_attribute("intensity").set_value(300.1);
    sunNode.append_attribute("elevation").set_value(3.2);
    // Fog
    pugi::xml_node fogNode = weatherNode.append_child("Fog");
    fogNode.append_attribute("visualRange").set_value(1000);
    pugi::xml_node fogBoundingboxNode = fogNode.append_child("BoundingBox");
    pugi::xml_node bbCenterNode       = fogBoundingboxNode.append_child("Center");
    bbCenterNode.append_attribute("x").set_value(1);
    bbCenterNode.append_attribute("y").set_value(1);
    bbCenterNode.append_attribute("z").set_value(1.1);
    pugi::xml_node bbDimNode = fogBoundingboxNode.append_child("Dimensions");
    bbDimNode.append_attribute("width").set_value(1.2);
    bbDimNode.append_attribute("length").set_value(1.3);
    bbDimNode.append_attribute("height").set_value(1.4);
    // Precipitation
    pugi::xml_node precipNode = weatherNode.append_child("Precipitation");
    precipNode.append_attribute("precipitationType").set_value("dry");
    precipNode.append_attribute("precipitationIntensity").set_value(0.0);
    // Wind
    pugi::xml_node windNode = weatherNode.append_child("Wind");
    windNode.append_attribute("direction").set_value(1.1);
    windNode.append_attribute("speed").set_value(10);

    // Road condition
    pugi::xml_node roadCondNode = envNode.append_child("RoadCondition");
    roadCondNode.append_attribute("frictionScaleFactor").set_value(0.5);
    roadCondNode.append_attribute("wetness").set_value("wetWithPuddles");

    // Test using ScenarioReader
    Entities       entities;
    Catalogs       catalogs;
    OSCEnvironment environment;
    ScenarioReader reader(&entities, &catalogs, &environment);

    OSCGlobalAction*   globalAct = reader.parseOSCGlobalAction(actionNode, nullptr);
    EnvironmentAction* envAct    = static_cast<EnvironmentAction*>(globalAct);
    OSCEnvironment     oscEnv    = envAct->new_environment_;

    EXPECT_TRUE(oscEnv.IsAtmosphericPressureSet());
    EXPECT_TRUE(oscEnv.IsTemperatureSet());
    EXPECT_TRUE(oscEnv.IsFractionalCloudStateSet());
    EXPECT_TRUE(oscEnv.IsFogSet());
    EXPECT_TRUE(oscEnv.IsPrecipitationSet());
    EXPECT_TRUE(oscEnv.IsSunSet());
    EXPECT_TRUE(oscEnv.IsWindSet());
    EXPECT_TRUE(oscEnv.IsRoadConditionSet());
    EXPECT_TRUE(oscEnv.IsFogBoundingBoxSet());
    EXPECT_TRUE(oscEnv.IsTimeOfDaySet());

    EXPECT_EQ(oscEnv.GetTimeOfDay().animation, todNode.attribute("animation").as_bool());
    EXPECT_EQ(oscEnv.GetTimeOfDay().datetime, todNode.attribute("dateTime").value());

    EXPECT_EQ(oscEnv.GetFractionalCloudState(), "fourOktas");
    EXPECT_NEAR(oscEnv.GetTemperature(), scenarioengine::OSCTemperatureMin, 1e-5);          // clamp to min
    EXPECT_NEAR(oscEnv.GetAtmosphericPressure(), scenarioengine::OSCAtmosphericMin, 1e-5);  // clamp to min

    EXPECT_NEAR(oscEnv.GetSun().azimuth, sunNode.attribute("azimuth").as_double(), 1e-5);
    EXPECT_NEAR(oscEnv.GetSunIntensity(), sunNode.attribute("intensity").as_double(), 1e-5);
    EXPECT_NEAR(oscEnv.GetSun().elevation, MIN(sunNode.attribute("elevation").as_double(), OSCSunElevationMax), 1e-5);

    EXPECT_NEAR(oscEnv.GetFog().visibility_range, fogNode.attribute("visualRange").as_float(), 1e-5);
    EXPECT_NEAR(oscEnv.GetFog().boundingbox->center_.x_, bbCenterNode.attribute("x").as_float(), 1e-5);
    EXPECT_NEAR(oscEnv.GetFog().boundingbox->center_.y_, bbCenterNode.attribute("y").as_float(), 1e-5);
    EXPECT_NEAR(oscEnv.GetFog().boundingbox->center_.z_, bbCenterNode.attribute("z").as_float(), 1e-5);
    EXPECT_NEAR(oscEnv.GetFog().boundingbox->dimensions_.width_, bbDimNode.attribute("width").as_float(), 1e-5);
    EXPECT_NEAR(oscEnv.GetFog().boundingbox->dimensions_.length_, bbDimNode.attribute("length").as_float(), 1e-5);
    EXPECT_NEAR(oscEnv.GetFog().boundingbox->dimensions_.height_, bbDimNode.attribute("height").as_float(), 1e-5);

    EXPECT_EQ(oscEnv.GetPrecipitation().precipitationtype, scenarioengine::PrecipitationType::DRY);
    EXPECT_NEAR(oscEnv.GetPrecipitation().precipitationintensity.value(), precipNode.attribute("precipitationIntensity").as_double(), 1e-5);

    EXPECT_NEAR(oscEnv.GetWind().direction, windNode.attribute("direction").as_double(), 1e-5);
    EXPECT_NEAR(oscEnv.GetWind().speed, windNode.attribute("speed").as_double(), 1e-5);

    EXPECT_NEAR(oscEnv.GetRoadCondition().friction_scale_factor, roadCondNode.attribute("frictionScaleFactor").as_double(), 1e-5);

    EXPECT_TRUE(oscEnv.IsWetnessSet());
    EXPECT_EQ(oscEnv.GetWetness(), scenarioengine::WetnessType::WETWITHPUDDLES);
    EXPECT_NEAR(oscEnv.GetWaterFilmHeight(), scenarioengine::OSCWetnessWetWithPuddlesWaterFilm, 1e-5);

    delete globalAct;
}

TEST(EnvironmentTest, Wetness)
{
    // Set up mock xml_node
    pugi::xml_document doc;
    pugi::xml_node     actionNode    = doc.append_child("Action");
    pugi::xml_node     envActionNode = actionNode.append_child("EnvironmentAction");
    pugi::xml_node     envNode       = envActionNode.append_child("Environment");
    pugi::xml_node     roadCondNode  = envNode.append_child("RoadCondition");
    roadCondNode.append_attribute("frictionScaleFactor").set_value(1.0);
    pugi::xml_attribute wetnessAttr = roadCondNode.append_attribute("wetness");

    Entities       entities;
    Catalogs       catalogs;
    OSCEnvironment environment;
    ScenarioReader reader(&entities, &catalogs, &environment);

    // wetness level of OpenSCENARIO mapped to water film height in mm, as reported in OSI lane road condition
    const std::vector<std::tuple<std::string, scenarioengine::WetnessType, double>> wetness_levels = {
        {"dry", scenarioengine::WetnessType::DRY, scenarioengine::OSCWetnessDryWaterFilm},
        {"moist", scenarioengine::WetnessType::MOIST, scenarioengine::OSCWetnessMoistWaterFilm},
        {"wetWithPuddles", scenarioengine::WetnessType::WETWITHPUDDLES, scenarioengine::OSCWetnessWetWithPuddlesWaterFilm},
        {"lowFlooded", scenarioengine::WetnessType::LOWFLOODED, scenarioengine::OSCWetnessLowFloodedWaterFilm},
        {"highFlooded", scenarioengine::WetnessType::HIGHFLOODED, scenarioengine::OSCWetnessHighFloodedWaterFilm}};

    for (const auto& [wetness_str, wetness_type, water_film] : wetness_levels)
    {
        wetnessAttr.set_value(wetness_str.c_str());

        OSCGlobalAction*   globalAct = reader.parseOSCGlobalAction(actionNode, nullptr);
        EnvironmentAction* envAct    = static_cast<EnvironmentAction*>(globalAct);
        OSCEnvironment     oscEnv    = envAct->new_environment_;

        EXPECT_TRUE(oscEnv.IsWetnessSet());
        EXPECT_EQ(oscEnv.GetWetness(), wetness_type);
        EXPECT_NEAR(oscEnv.GetWaterFilmHeight(), water_film, 1e-5);

        delete globalAct;
    }

    // no wetness given, expect dry road
    roadCondNode.remove_attribute(wetnessAttr);
    OSCGlobalAction*   globalAct = reader.parseOSCGlobalAction(actionNode, nullptr);
    EnvironmentAction* envAct    = static_cast<EnvironmentAction*>(globalAct);
    OSCEnvironment     oscEnv    = envAct->new_environment_;

    EXPECT_TRUE(oscEnv.IsRoadConditionSet());
    EXPECT_FALSE(oscEnv.IsWetnessSet());
    EXPECT_NEAR(oscEnv.GetWaterFilmHeight(), scenarioengine::OSCWetnessDryWaterFilm, 1e-5);
    delete globalAct;

    // invalid wetness, expect it to be ignored
    roadCondNode.append_attribute("wetness").set_value("verySoaked");
    globalAct = reader.parseOSCGlobalAction(actionNode, nullptr);
    envAct    = static_cast<EnvironmentAction*>(globalAct);
    oscEnv    = envAct->new_environment_;

    EXPECT_TRUE(oscEnv.IsRoadConditionSet());
    EXPECT_FALSE(oscEnv.IsWetnessSet());
    delete globalAct;
}

TEST(EnvironmentTest, ParsingV1_3_1)
{
    // Set up mock xml_node
    pugi::xml_document doc;
    pugi::xml_node     actionNode    = doc.append_child("Action");
    pugi::xml_node     envActionNode = actionNode.append_child("EnvironmentAction");
    pugi::xml_node     envNode       = envActionNode.append_child("Environment");

    // Weather and attributes
    pugi::xml_node weatherNode = envNode.append_child("Weather");
    weatherNode.append_attribute("fractionalCloudCover").set_value("zeroOktas");

    // Test using ScenarioReader
    Entities       entities;
    Catalogs       catalogs;
    OSCEnvironment environment;
    ScenarioReader reader(&entities, &catalogs, &environment);

    EnvironmentAction* envAct = static_cast<EnvironmentAction*>(reader.parseOSCGlobalAction(actionNode, nullptr));
    OSCEnvironment     oscEnv = envAct->new_environment_;
    EXPECT_TRUE(oscEnv.IsEnvironment());
    EXPECT_TRUE(oscEnv.IsWeatherSet());
    EXPECT_TRUE(oscEnv.IsFractionalCloudStateSet());

    EXPECT_EQ(oscEnv.GetFractionalCloudState(), "zeroOktas");

    delete envAct;
}

TEST(EnvironmentTest, ParsingMissingWeatherAttribute)
{
    // Set up mock xml_node
    pugi::xml_document doc;
    pugi::xml_node     actionNode    = doc.append_child("Action");
    pugi::xml_node     envActionNode = actionNode.append_child("EnvironmentAction");
    pugi::xml_node     envNode       = envActionNode.append_child("Environment");

    pugi::xml_node todNode = envNode.append_child("TimeOfDay");
    todNode.append_attribute("animation").set_value(false);
    todNode.append_attribute("dateTime").set_value("2021-12-02T11:30");  // Invalid datetime entry

    // Weather and attributes
    pugi::xml_node weatherNode = envNode.append_child("Weather");
    weatherNode.append_attribute("temperature").set_value("");
    weatherNode.append_attribute("atmosphericPressure").set_value("");
    // Sun
    pugi::xml_node sunNode = weatherNode.append_child("Sun");
    sunNode.append_attribute("azimuth").set_value(0.5);
    sunNode.append_attribute("intensity").set_value(300.1);  // missing elevation

    // Fog
    pugi::xml_node fogNode = weatherNode.append_child("Fog");
    // missing visualRange
    pugi::xml_node fogBoundingboxNode = fogNode.append_child("BoundingBox");
    pugi::xml_node bbCenterNode       = fogBoundingboxNode.append_child("Center");
    bbCenterNode.append_attribute("x").set_value(1);
    bbCenterNode.append_attribute("y").set_value(1);
    bbCenterNode.append_attribute("z").set_value(1.1);
    pugi::xml_node bbDimNode = fogBoundingboxNode.append_child("Dimensions");
    bbDimNode.append_attribute("width").set_value(1.2);
    bbDimNode.append_attribute("length").set_value(1.3);
    bbDimNode.append_attribute("height").set_value(1.4);

    // Precipitation
    pugi::xml_node precipNode = weatherNode.append_child("Precipitation");
    // missing precipitationType
    precipNode.append_attribute("precipitationIntensity").set_value(0.0);

    // Wind
    pugi::xml_node windNode = weatherNode.append_child("Wind");
    windNode.append_attribute("direction").set_value(1.1);
    // missing speed

    // Road condition
    pugi::xml_node roadCondNode = envNode.append_child("RoadCondition");
    roadCondNode.append_attribute("frictionScaleFactor1").set_value(0.5);
    // missing frictionScaleFactor

    // Test using ScenarioReader
    Entities       entities;
    Catalogs       catalogs;
    OSCEnvironment environment;
    ScenarioReader reader(&entities, &catalogs, &environment);

    OSCGlobalAction*   globalAct = reader.parseOSCGlobalAction(actionNode, nullptr);
    EnvironmentAction* envAct    = static_cast<EnvironmentAction*>(globalAct);
    OSCEnvironment     oscEnv    = envAct->new_environment_;

    EXPECT_FALSE(oscEnv.IsEnvironment());
    EXPECT_FALSE(oscEnv.IsAtmosphericPressureSet());
    EXPECT_FALSE(oscEnv.IsTemperatureSet());
    EXPECT_FALSE(oscEnv.IsFractionalCloudStateSet());
    EXPECT_FALSE(oscEnv.IsFogSet());
    EXPECT_FALSE(oscEnv.IsPrecipitationSet());
    EXPECT_FALSE(oscEnv.IsSunSet());
    EXPECT_FALSE(oscEnv.IsWindSet());
    EXPECT_FALSE(oscEnv.IsRoadConditionSet());
    EXPECT_FALSE(oscEnv.IsFogBoundingBoxSet());
    EXPECT_FALSE(oscEnv.IsTimeOfDaySet());

    delete globalAct;
}

TEST(EnvironmentTest, TimeOfDayFormat)
{
    std::string dateTime1 = "2011-03-10T11:23:56.000+01:00";
    EXPECT_TRUE(IsValidDateTimeFormat(dateTime1));
    std::string dateTime2 = "2023-12-25T15:30:00.123-05:00";
    EXPECT_TRUE(IsValidDateTimeFormat(dateTime2));
    std::string leapYear = "2024-02-29T12:00:00.000-08:00";  // Leap year
    EXPECT_TRUE(IsValidDateTimeFormat(leapYear));
    std::string dateTime3 = "invalid-date";
    EXPECT_FALSE(IsValidDateTimeFormat(dateTime3));
    std::string dateTime4 = "2024-01-01T25:00:00.000+00:00";  // invalid hour
    EXPECT_FALSE(IsValidDateTimeFormat(dateTime4));
    std::string dateTime5 = "2024-01-01T23:60:00.000+00:00";  // invalid minute
    EXPECT_FALSE(IsValidDateTimeFormat(dateTime5));
    std::string dateTime6 = "2024-01-01T23:59:61.000+00:00";  // invalid second
    EXPECT_FALSE(IsValidDateTimeFormat(dateTime6));
    std::string dateTime7 = "2024-01-01T23:59:59.1234+00:00";
    EXPECT_TRUE(IsValidDateTimeFormat(dateTime7));
    std::string dateTime8 = "2024-01-01T23:59:59.123+0:00";
    EXPECT_FALSE(IsValidDateTimeFormat(dateTime8));
    std::string dateTime9 = "2011-03-10T11:23:56.000+0100";
    EXPECT_FALSE(IsValidDateTimeFormat(dateTime9));
    std::string yearMonthSwapped1 = "03-2023-10T12:00:00.000+00:00";  // MM-YYYY-DD
    EXPECT_FALSE(IsValidDateTimeFormat(yearMonthSwapped1));
    std::string yearDaySwapped1 = "10-03-2023T12:00:00.000+00:00";  // DD-MM-YYYY
    EXPECT_FALSE(IsValidDateTimeFormat(yearDaySwapped1));
    std::string monthDaySwapped1 = "2023-13-03T12:00:00.000+00:00";  // YYYY-DD-MM
    EXPECT_FALSE(IsValidDateTimeFormat(monthDaySwapped1));
    std::string wrongFromat1 = "2011/03/10T11:23:56.000+01:00";  // wrong separator
    EXPECT_FALSE(IsValidDateTimeFormat(wrongFromat1));
    std::string invalidFormat2 = "2023-11-15 10:30:00.123+05:30";  // Missing T
    EXPECT_FALSE(IsValidDateTimeFormat(invalidFormat2));
    std::string invalidFormat3 = "2023-11-15T10:30:00.123+05:30Z";
    EXPECT_FALSE(IsValidDateTimeFormat(invalidFormat3));
    std::string invalidFormat4 = "2023-11-15T10:30:00.123+0530+05:30";  // Invalid timezone
    EXPECT_FALSE(IsValidDateTimeFormat(invalidFormat4));
    std::string invalidValue2 = "2023-11-31T10:30:00.123+05:30";  // Invalid day (November)
    EXPECT_FALSE(IsValidDateTimeFormat(invalidValue2));
    EXPECT_TRUE(IsValidDateTimeFormat("2023-11-15T10:30:00Z"));
    EXPECT_TRUE(IsValidDateTimeFormat("2023-11-15T10:30:00"));
    EXPECT_FALSE(IsValidDateTimeFormat("2023-11-15T10:30:00+14:01"));
}

TEST(EnvironmentTest, SecondsSinceMidnight)
{
    std::string dateTime1 = "2023-11-15T10:30:00.123+05:30";
    EXPECT_EQ(GetSecondsSinceMidnight(dateTime1), 37800);
    std::string dateTime2 = "2023-11-15T00:00:00.123+05:30";
    EXPECT_EQ(GetSecondsSinceMidnight(dateTime2), 0);
    std::string dateTime3 = "2023-11-15T23:59:59.123+05:30";
    EXPECT_EQ(GetSecondsSinceMidnight(dateTime3), 86399);
    std::string dateTime4 = "2023-11-15T12:00:00.000+05:30";
    EXPECT_EQ(GetSecondsSinceMidnight(dateTime4), 43200);
    std::string dateTime5 = "2023-11-15T12:00:00.000-05:30";
    EXPECT_EQ(GetSecondsSinceMidnight(dateTime5), 43200);
    std::string dateTime6 = "2023-11-15T12:00:00.000+00:00";
    EXPECT_EQ(GetSecondsSinceMidnight(dateTime6), 43200);
    std::string dateTime7 = "2023-11-15T00:00:00.000+00:00";
    EXPECT_EQ(GetSecondsSinceMidnight(dateTime7), 0);
    EXPECT_EQ(GetSecondsSinceMidnight("2023-11-15T24:00:00Z"), 0);
}

TEST(EnvironmentTest, SecondsToFactor)
{
    std::string dateTime1 = "2023-11-15T00:00:00.000+00:00";
    EXPECT_EQ(GetSecondsToFactor(static_cast<int>(GetSecondsSinceMidnight(dateTime1))), 0.0);
    std::string dateTime2 = "2023-11-15T06:00:00.000+00:00";
    EXPECT_EQ(GetSecondsToFactor(static_cast<int>(GetSecondsSinceMidnight(dateTime2))), 0.5);
    std::string dateTime3 = "2023-11-15T12:00:00.000+00:00";
    EXPECT_EQ(GetSecondsToFactor(static_cast<int>(GetSecondsSinceMidnight(dateTime3))), 1.0);
    std::string dateTime4 = "2023-11-15T18:00:00.000+00:00";
    EXPECT_EQ(GetSecondsToFactor(static_cast<int>(GetSecondsSinceMidnight(dateTime4))), 0.5);
    std::string dateTime5 = "2023-11-15T23:59:59.000+00:00";
    EXPECT_NEAR(GetSecondsToFactor(static_cast<int>(GetSecondsSinceMidnight(dateTime5))), 0.000, 1E-3);
}

TEST(DeltaDirection, DistanceDiffDirection)
{
    std::unique_ptr<ScenarioEngine> se = std::make_unique<ScenarioEngine>("../../../EnvironmentSimulator/Unittest/xosc/lat_dist_road_test.xosc");
    ASSERT_NE(se, nullptr);
    const double dt = 0.1;
    scenario_step(se.get(), 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 2);
    roadmanager::Position& pos_1 = entities->object_[0]->pos_;
    roadmanager::Position& pos_2 = entities->object_[1]->pos_;

    ASSERT_EQ(pos_1.GetTrackId(), 0);
    ASSERT_EQ(pos_2.GetTrackId(), 0);

    roadmanager::PositionDiff pos_diff;
    pos_1.Delta(&pos_2, pos_diff);
    ASSERT_EQ(pos_diff.dDirection, true);

    while (se->getSimulationTime() < 1.6)
    {
        scenario_step(se.get(), dt);
    }

    ASSERT_EQ(pos_1.GetTrackId(), 1);
    ASSERT_EQ(pos_2.GetTrackId(), 0);

    pos_1.Delta(&pos_2, pos_diff);
    ASSERT_EQ(pos_diff.dDirection, true);

    while (se->getSimulationTime() < 2.2)
    {
        scenario_step(se.get(), dt);
    }

    pos_1.Delta(&pos_2, pos_diff);
    ASSERT_EQ(pos_diff.dDirection, false);

    while (se->getSimulationTime() < 13.5)
    {
        scenario_step(se.get(), dt);
    }

    pos_1.Delta(&pos_2, pos_diff);
    ASSERT_EQ(pos_diff.dDirection, false);
}

TEST(LatDistAction, EntityCoordinates)
{
    std::unique_ptr<ScenarioEngine> se = std::make_unique<ScenarioEngine>("../../../EnvironmentSimulator/Unittest/xosc/lat_dist_entity_basic.xosc");
    ASSERT_NE(se, nullptr);
    const double dt = 0.1;
    scenario_step(se.get(), 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 5);

    roadmanager::Position& pos_0 = entities->object_[0]->pos_;
    roadmanager::Position& pos_1 = entities->object_[1]->pos_;
    roadmanager::Position& pos_2 = entities->object_[2]->pos_;
    roadmanager::Position& pos_3 = entities->object_[3]->pos_;
    roadmanager::Position& pos_4 = entities->object_[4]->pos_;

    EXPECT_NEAR(pos_0.GetX(), 100.0, 1e-3);
    EXPECT_NEAR(pos_0.GetY(), -1.535, 1e-3);
    EXPECT_NEAR(pos_0.GetH(), 0.0, 1e-3);
    EXPECT_NEAR(pos_1.GetX(), 115.0, 1e-3);
    EXPECT_NEAR(pos_1.GetY(), -9.0, 1e-3);
    EXPECT_NEAR(pos_1.GetH(), 1.5708, 1e-3);
    EXPECT_NEAR(pos_2.GetX(), 135.0, 1e-3);
    EXPECT_NEAR(pos_2.GetY(), -9.0, 1e-3);
    EXPECT_NEAR(pos_2.GetH(), 0.7854, 1e-3);
    EXPECT_NEAR(pos_3.GetX(), 149.0, 1e-3);
    EXPECT_NEAR(pos_3.GetY(), -5.0, 1e-3);
    EXPECT_NEAR(pos_3.GetH(), 5.4977, 1e-3);
    EXPECT_NEAR(pos_4.GetX(), 177.0, 1e-3);
    EXPECT_NEAR(pos_4.GetY(), -1.5, 1e-3);
    EXPECT_NEAR(pos_4.GetH(), 1.5707, 1e-3);

    while (se->getSimulationTime() < 1.0 - SMALL_NUMBER)
    {
        scenario_step(se.get(), dt);
    }

    EXPECT_NEAR(pos_0.GetX(), 100.0, 1e-3);
    EXPECT_NEAR(pos_0.GetY(), -1.535, 1e-3);
    EXPECT_NEAR(pos_0.GetH(), 0.0, 1e-3);
    EXPECT_NEAR(pos_1.GetX(), 115.0718, 1e-3);
    EXPECT_NEAR(pos_1.GetY(), -4.0023, 1e-3);
    EXPECT_NEAR(pos_1.GetH(), 1.4850, 1e-3);
    EXPECT_NEAR(pos_2.GetX(), 136.3312, 1e-3);
    EXPECT_NEAR(pos_2.GetY(), -4.3221, 1e-3);
    EXPECT_NEAR(pos_2.GetH(), 1.5141, 1e-3);
    EXPECT_NEAR(pos_3.GetX(), 153.6639, 1e-3);
    EXPECT_NEAR(pos_3.GetY(), -6.1186, 1e-3);
    EXPECT_NEAR(pos_3.GetH(), 0.2146, 1e-3);
    EXPECT_NEAR(pos_4.GetX(), 179.5069, 1e-3);
    EXPECT_NEAR(pos_4.GetY(), 2.5889, 1e-3);
    EXPECT_NEAR(pos_4.GetH(), 0.5707, 1e-3);

    while (se->getSimulationTime() < 5.0 - SMALL_NUMBER)
    {
        scenario_step(se.get(), dt);
    }

    EXPECT_NEAR(pos_0.GetX(), 100.0, 1e-3);
    EXPECT_NEAR(pos_0.GetY(), -1.535, 1e-3);
    EXPECT_NEAR(pos_0.GetH(), 0.0, 1e-3);
    EXPECT_NEAR(pos_1.GetX(), 132.3449, 1e-3);
    EXPECT_NEAR(pos_1.GetY(), 1.4591, 1e-3);
    EXPECT_NEAR(pos_1.GetH(), 0.0011, 1e-3);
    EXPECT_NEAR(pos_2.GetX(), 153.3136, 1e-3);
    EXPECT_NEAR(pos_2.GetY(), 1.4587, 1e-3);
    EXPECT_NEAR(pos_2.GetH(), 0.0012, 1e-3);
    EXPECT_NEAR(pos_3.GetX(), 170.3916, 1e-3);
    EXPECT_NEAR(pos_3.GetY(), 1.4508, 1e-3);
    EXPECT_NEAR(pos_3.GetH(), 0.0046, 1e-3);
    EXPECT_NEAR(pos_4.GetX(), 199.1407, 1e-3);
    EXPECT_NEAR(pos_4.GetY(), 1.4706, 1e-3);
    EXPECT_NEAR(pos_4.GetH(), 6.2821, 1e-3);
}

TEST(LaneChange, InternalPositionHandling)
{
    std::unique_ptr<ScenarioEngine> se = std::make_unique<ScenarioEngine>("../../../EnvironmentSimulator/Unittest/xosc/lane_change_road_split.xosc");
    ASSERT_NE(se, nullptr);
    const double dt = 0.1;
    scenario_step(se.get(), 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 1);

    roadmanager::Position& pos = entities->object_[0]->pos_;

    EXPECT_NEAR(pos.GetX(), 50.0, 1e-3);
    EXPECT_NEAR(pos.GetY(), -1.5, 1e-3);
    EXPECT_NEAR(pos.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos.GetTrackId(), 0);
    EXPECT_EQ(pos.GetLaneId(), -1);

    while (se->getSimulationTime() < 3.5 - SMALL_NUMBER)
    {
        scenario_step(se.get(), dt);
    }

    // Lane change ongoing, still on original lane -1
    EXPECT_NEAR(pos.GetX(), 166.6489, 1e-3);
    EXPECT_NEAR(pos.GetY(), -2.882, 1e-3);
    EXPECT_NEAR(pos.GetH(), 6.2482, 1e-3);
    EXPECT_EQ(pos.GetTrackId(), 0);
    EXPECT_EQ(pos.GetLaneId(), -1);

    scenario_step(se.get(), dt);

    // Lane change still ongoing, passed lane border, snapped to lane -2
    EXPECT_NEAR(pos.GetX(), 169.98, 1e-3);
    EXPECT_NEAR(pos.GetY(), -3.0, 1e-3);
    EXPECT_NEAR(pos.GetH(), 6.2482, 1e-3);
    EXPECT_EQ(pos.GetTrackId(), 0);
    EXPECT_EQ(pos.GetLaneId(), -2);

    while (se->getSimulationTime() < 7.5 - SMALL_NUMBER)
    {
        scenario_step(se.get(), dt);
    }

    // Second lane change started, still on road 0, lane -2
    EXPECT_NEAR(pos.GetX(), 299.9557, 1e-3);
    EXPECT_NEAR(pos.GetY(), -4.9545, 1e-3);
    EXPECT_NEAR(pos.GetH(), 6.2658, 1e-3);
    EXPECT_EQ(pos.GetTrackId(), 0);
    EXPECT_EQ(pos.GetLaneId(), -2);

    scenario_step(se.get(), dt);

    // Second lane change still ongoing, on road 11, lane -1
    EXPECT_NEAR(pos.GetX(), 303.2898, 1e-3);
    EXPECT_NEAR(pos.GetY(), -5.0192, 1e-3);
    EXPECT_NEAR(pos.GetH(), 6.2633, 1e-3);
    EXPECT_EQ(pos.GetTrackId(), 11);
    EXPECT_EQ(pos.GetLaneId(), -1);

    while (se->getSimulationTime() < 10.5 - SMALL_NUMBER)
    {
        scenario_step(se.get(), dt);
    }

    // Second lane change almost done, now on connected road 2, lane -1 with less lane offset
    EXPECT_NEAR(pos.GetX(), 396.1240, 1e-3);
    EXPECT_NEAR(pos.GetY(), -28.9264, 1e-3);
    EXPECT_NEAR(pos.GetH(), 5.9165, 1e-3);
    EXPECT_EQ(pos.GetTrackId(), 2);
    EXPECT_EQ(pos.GetLaneId(), -1);
    EXPECT_NEAR(pos.GetOffset(), 0.2864, 1e-3);

    while (se->getSimulationTime() < 11.8 - SMALL_NUMBER)
    {
        scenario_step(se.get(), dt);
    }

    // Second lane change done, still on road 2, lane -1 zero lane offset
    EXPECT_NEAR(pos.GetX(), 436.7251, 1e-3);
    EXPECT_NEAR(pos.GetY(), -44.0680, 1e-3);
    EXPECT_NEAR(pos.GetH(), 5.9328, 1e-3);
    EXPECT_EQ(pos.GetTrackId(), 2);
    EXPECT_EQ(pos.GetLaneId(), -1);
    EXPECT_NEAR(pos.GetOffset(), 0.0, 1e-3);
}

TEST(InitActions, TestInitActionsReorderingRelativeRoad)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/relative_road_init_order.xosc");
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->GetInitStatus(), 0);
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_EQ(entities->object_.size(), 3);
    Object* car1 = entities->GetObjectByName("Car1");
    Object* car2 = entities->GetObjectByName("Car2");
    Object* car3 = entities->GetObjectByName("Car3");
    ASSERT_NE(car1, nullptr);
    ASSERT_NE(car2, nullptr);
    ASSERT_NE(car3, nullptr);

    EXPECT_EQ(car1->pos_.GetTrackId(), 1);
    EXPECT_NEAR(car1->pos_.GetS(), 100.0, 1e-3);
    EXPECT_NEAR(car1->pos_.GetT(), -1.5, 1e-3);
    EXPECT_EQ(car2->pos_.GetTrackId(), 1);
    EXPECT_NEAR(car2->pos_.GetS(), 110.0, 1e-3);
    EXPECT_NEAR(car2->pos_.GetT(), -1.6, 1e-3);
    EXPECT_EQ(car3->pos_.GetTrackId(), 1);
    EXPECT_NEAR(car3->pos_.GetS(), 105.0, 1e-3);
    EXPECT_NEAR(car3->pos_.GetT(), -1.4, 1e-3);

    delete se;
}

TEST(InitActions, TestInitActionsReorderingGhost)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/init_actions_reorder.xosc");
    ASSERT_NE(se, nullptr);
    const double dt = 0.1;
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 4);

    roadmanager::Position& pos0 = entities->object_[0]->pos_;
    roadmanager::Position& pos1 = entities->object_[1]->pos_;
    roadmanager::Position& pos2 = entities->object_[2]->pos_;
    roadmanager::Position& pos3 = entities->object_[3]->pos_;

    EXPECT_NEAR(pos0.GetX(), 80.0, 1e-3);
    EXPECT_NEAR(pos0.GetY(), 3.865, 1e-3);
    EXPECT_NEAR(pos0.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos0.GetTrackId(), 1);
    EXPECT_EQ(pos0.GetLaneId(), 1);

    EXPECT_NEAR(pos1.GetX(), 90.0, 1e-3);
    EXPECT_NEAR(pos1.GetY(), 1.165, 1e-3);
    EXPECT_NEAR(pos1.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos1.GetTrackId(), 1);
    EXPECT_EQ(pos1.GetLaneId(), 1);

    EXPECT_NEAR(pos2.GetX(), 100.0, 1e-3);
    EXPECT_NEAR(pos2.GetY(), -1.535, 1e-3);
    EXPECT_NEAR(pos2.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos2.GetTrackId(), 1);
    EXPECT_EQ(pos2.GetLaneId(), -1);

    EXPECT_NEAR(pos3.GetX(), 80.0, 1e-3);
    EXPECT_NEAR(pos3.GetY(), 3.8650, 1e-3);
    EXPECT_NEAR(pos3.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos3.GetTrackId(), 1);
    EXPECT_EQ(pos3.GetLaneId(), 1);

    while (se->getSimulationTime() < 2.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(pos0.GetX(), 96.6666, 1e-3);
    EXPECT_NEAR(pos0.GetY(), 3.865, 1e-3);
    EXPECT_NEAR(pos0.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos0.GetTrackId(), 1);
    EXPECT_EQ(pos0.GetLaneId(), 1);

    EXPECT_NEAR(pos1.GetX(), 111.2444, 1e-3);
    EXPECT_NEAR(pos1.GetY(), 1.165, 1e-3);
    EXPECT_NEAR(pos1.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos1.GetTrackId(), 1);
    EXPECT_EQ(pos1.GetLaneId(), 1);

    EXPECT_NEAR(pos2.GetX(), 115.6888, 1e-3);
    EXPECT_NEAR(pos2.GetY(), -1.535, 1e-3);
    EXPECT_NEAR(pos2.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos2.GetTrackId(), 1);
    EXPECT_EQ(pos2.GetLaneId(), -1);

    EXPECT_NEAR(pos3.GetX(), 131.8000, 1e-3);
    EXPECT_NEAR(pos3.GetY(), 3.8650, 1e-3);
    EXPECT_NEAR(pos3.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos3.GetTrackId(), 1);
    EXPECT_EQ(pos3.GetLaneId(), 1);

    delete se;
}

TEST(InitActions, TestInitActionsReorderingNoGhost)
{
    ScenarioEngine* se = new ScenarioEngine("../../../EnvironmentSimulator/Unittest/xosc/init_actions_reorder.xosc", true);
    ASSERT_NE(se, nullptr);
    const double dt = 0.1;
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 3);

    roadmanager::Position& pos0 = entities->object_[0]->pos_;
    roadmanager::Position& pos1 = entities->object_[1]->pos_;
    roadmanager::Position& pos2 = entities->object_[2]->pos_;

    EXPECT_NEAR(pos0.GetX(), 80.0, 1e-3);
    EXPECT_NEAR(pos0.GetY(), 3.865, 1e-3);
    EXPECT_NEAR(pos0.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos0.GetTrackId(), 1);
    EXPECT_EQ(pos0.GetLaneId(), 1);

    EXPECT_NEAR(pos1.GetX(), 90.0, 1e-3);
    EXPECT_NEAR(pos1.GetY(), 1.165, 1e-3);
    EXPECT_NEAR(pos1.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos1.GetTrackId(), 1);
    EXPECT_EQ(pos1.GetLaneId(), 1);

    EXPECT_NEAR(pos2.GetX(), 100.0, 1e-3);
    EXPECT_NEAR(pos2.GetY(), -1.5349, 1e-3);
    EXPECT_NEAR(pos2.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos2.GetTrackId(), 1);
    EXPECT_EQ(pos2.GetLaneId(), -1);

    while (se->getSimulationTime() < 2.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(pos0.GetX(), 123.8333, 1e-3);
    EXPECT_NEAR(pos0.GetY(), 3.865, 1e-3);
    EXPECT_NEAR(pos0.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos0.GetTrackId(), 1);
    EXPECT_EQ(pos0.GetLaneId(), 1);

    EXPECT_NEAR(pos1.GetX(), 128.2777, 1e-3);
    EXPECT_NEAR(pos1.GetY(), 1.165, 1e-3);
    EXPECT_NEAR(pos1.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos1.GetTrackId(), 1);
    EXPECT_EQ(pos1.GetLaneId(), 1);

    EXPECT_NEAR(pos2.GetX(), 132.7222, 1e-3);
    EXPECT_NEAR(pos2.GetY(), -1.5349, 1e-3);
    EXPECT_NEAR(pos2.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos2.GetTrackId(), 1);
    EXPECT_EQ(pos2.GetLaneId(), -1);

    delete se;
}

TEST(LaneLayer, TestLaneTempLayerWithAction)
{
    ScenarioEngine* se = new ScenarioEngine("../../../resources/xosc/roadworks_permanent_temporary_layers.xosc", true);
    ASSERT_NE(se, nullptr);
    const double dt = 0.1;
    scenario_step(se, 0.0);

    scenarioengine::Entities* entities = &se->entities_;
    ASSERT_NE(entities, nullptr);
    ASSERT_EQ(entities->object_.size(), 2);

    roadmanager::Position& pos0 = entities->object_[0]->pos_;
    roadmanager::Position& pos1 = entities->object_[1]->pos_;

    EXPECT_NEAR(pos0.GetX(), -90.0, 1e-3);
    EXPECT_NEAR(pos0.GetY(), -8.375, 1e-3);
    EXPECT_NEAR(pos0.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos0.GetTrackId(), 1);
    EXPECT_EQ(pos0.GetLaneId(), -4);
    EXPECT_EQ(pos0.GetCurrentLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);
    EXPECT_EQ(pos0.GetExplicitLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);

    EXPECT_NEAR(pos1.GetX(), -75.0, 1e-3);
    EXPECT_NEAR(pos1.GetY(), -4.625, 1e-3);
    EXPECT_NEAR(pos1.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos1.GetTrackId(), 1);
    EXPECT_EQ(pos1.GetLaneId(), -3);
    EXPECT_EQ(pos1.GetCurrentLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);
    EXPECT_EQ(pos1.GetExplicitLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);

    while (se->getSimulationTime() < 2.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(pos0.GetX(), -62.2222, 1e-3);
    EXPECT_NEAR(pos0.GetY(), -8.375, 1e-3);
    EXPECT_NEAR(pos0.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos0.GetTrackId(), 1);
    EXPECT_EQ(pos0.GetLaneId(), -4);
    EXPECT_EQ(pos0.GetCurrentLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);
    EXPECT_EQ(pos0.GetExplicitLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);

    EXPECT_NEAR(pos1.GetX(), -47.2222, 1e-3);
    EXPECT_NEAR(pos1.GetY(), -4.625, 1e-3);
    EXPECT_NEAR(pos1.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos1.GetTrackId(), 1);
    EXPECT_EQ(pos1.GetLaneId(), -3);
    EXPECT_EQ(pos1.GetCurrentLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);
    EXPECT_EQ(pos1.GetExplicitLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);

    while (se->getSimulationTime() < 4.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(pos0.GetX(), -34.4444, 1e-3);
    EXPECT_NEAR(pos0.GetY(), -9.5999, 1e-3);
    EXPECT_NEAR(pos0.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos0.GetTrackId(), 1);
    EXPECT_EQ(pos0.GetLaneId(), -2);
    EXPECT_EQ(pos0.GetCurrentLaneLayer(), roadmanager::Layer::LAYER_TEMPORARY);
    EXPECT_EQ(pos0.GetExplicitLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);

    EXPECT_NEAR(pos1.GetX(), -19.4444, 1e-3);
    EXPECT_NEAR(pos1.GetY(), -4.625, 1e-3);
    EXPECT_NEAR(pos1.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos1.GetTrackId(), 1);
    EXPECT_EQ(pos1.GetLaneId(), -3);
    EXPECT_EQ(pos1.GetCurrentLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);
    EXPECT_EQ(pos1.GetExplicitLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);

    while (se->getSimulationTime() < 6.0 - SMALL_NUMBER)
    {
        scenario_step(se, dt);
    }

    EXPECT_NEAR(pos0.GetX(), -6.6666, 1e-3);
    EXPECT_NEAR(pos0.GetY(), -9.5999, 1e-3);
    EXPECT_NEAR(pos0.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos0.GetTrackId(), 1);
    EXPECT_EQ(pos0.GetLaneId(), -2);
    EXPECT_EQ(pos0.GetCurrentLaneLayer(), roadmanager::Layer::LAYER_TEMPORARY);
    EXPECT_EQ(pos0.GetExplicitLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);

    EXPECT_NEAR(pos1.GetX(), 8.2862, 1e-3);
    EXPECT_NEAR(pos1.GetY(), -6.0999, 1e-3);
    EXPECT_NEAR(pos1.GetH(), 0.0, 1e-3);
    EXPECT_EQ(pos1.GetTrackId(), 1);
    EXPECT_EQ(pos1.GetLaneId(), -1);
    EXPECT_EQ(pos1.GetCurrentLaneLayer(), roadmanager::Layer::LAYER_TEMPORARY);
    EXPECT_EQ(pos1.GetExplicitLaneLayer(), roadmanager::Layer::LAYER_PERMANENT);

    delete se;
}

TEST(RoleTest, AcceptStandardRoleNames)
{
    Vehicle vehicle;

    vehicle.SetRole("publicTransport");
    EXPECT_EQ(vehicle.role_, Object::Role::PUBLIC_TRANSPORT);
    vehicle.SetRole("roadAssistance");
    EXPECT_EQ(vehicle.role_, Object::Role::ROAD_ASSISTANCE);

    // former esmini spelling still accepted
    vehicle.SetRole("public_transport");
    EXPECT_EQ(vehicle.role_, Object::Role::PUBLIC_TRANSPORT);
    vehicle.SetRole("road_assistance");
    EXPECT_EQ(vehicle.role_, Object::Role::ROAD_ASSISTANCE);
}

TEST(BooleanTest, AcceptNumericBooleans)
{
    // xsd:boolean allows "1" and "0" as well as "true" and "false"
    Entities       entities;
    Catalogs       catalogs;
    ScenarioReader reader(&entities, &catalogs, nullptr);

    for (const auto& [value, expected] : {std::pair{"true", true}, {"1", true}, {"false", false}, {"0", false}})
    {
        pugi::xml_document doc;
        ASSERT_TRUE(doc.load_string(R"(
            <Root>
                <Trajectory name="t"><Shape><Polyline>
                    <Vertex time="0"><Position><WorldPosition x="0" y="0"/></Position></Vertex>
                    <Vertex time="1"><Position><WorldPosition x="1" y="0"/></Position></Vertex>
                </Polyline></Shape></Trajectory>
                <ActivateControllerAction/>
            </Root>)"));

        pugi::xml_node trajectory_node             = doc.child("Root").child("Trajectory");
        trajectory_node.append_attribute("closed") = value;
        std::unique_ptr<roadmanager::RMTrajectory> trajectory(reader.parseTrajectory(trajectory_node));
        ASSERT_NE(trajectory, nullptr);
        EXPECT_EQ(trajectory->closed_, expected) << value;

        pugi::xml_node action_node                   = doc.child("Root").child("ActivateControllerAction");
        action_node.append_attribute("lateral")      = value;
        action_node.append_attribute("longitudinal") = value;
        std::unique_ptr<ActivateControllerAction> action(reader.parseActivateControllerAction(action_node, nullptr));
        const auto                                mode = expected ? ControlActivationMode::ON : ControlActivationMode::OFF;
        EXPECT_EQ(action->activation_mode_[static_cast<unsigned int>(ControlDomains::DOMAIN_LAT)], mode) << value;
        EXPECT_EQ(action->activation_mode_[static_cast<unsigned int>(ControlDomains::DOMAIN_LONG)], mode) << value;
    }

    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_string("<Root><ActivateControllerAction/></Root>"));
    pugi::xml_node                            action_node = doc.child("Root").child("ActivateControllerAction");
    std::unique_ptr<ActivateControllerAction> action(reader.parseActivateControllerAction(action_node, nullptr));
    EXPECT_EQ(action->activation_mode_[static_cast<unsigned int>(ControlDomains::DOMAIN_LAT)], ControlActivationMode::UNDEFINED);
}

TEST(BooleanTest, VisibilityActionUsesXsdBooleanValues)
{
    Entities           entities;
    Catalogs           catalogs;
    ScenarioReader     reader(&entities, &catalogs, nullptr);
    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_string(R"(<PrivateAction><VisibilityAction graphics="False" traffic="false" sensors="0"/></PrivateAction>)"));

    std::unique_ptr<OSCPrivateAction> action(reader.parseOSCPrivateAction(doc.child("PrivateAction"), nullptr, nullptr));
    auto*                             visibility_action = dynamic_cast<VisibilityAction*>(action.get());
    ASSERT_NE(visibility_action, nullptr);
    EXPECT_TRUE(visibility_action->graphics_);
    EXPECT_FALSE(visibility_action->traffic_);
    EXPECT_FALSE(visibility_action->sensors_);
}

namespace
{
    namespace skel = scenarioengine::pedestrian_skeleton;

    constexpr double kSkeletonHeight = 1.8;

    // OSI bone type indices used below
    constexpr size_t kRoot      = 0;
    constexpr size_t kHip       = 1;
    constexpr size_t kHead      = 5;
    constexpr size_t kShoulderL = 6;
    constexpr size_t kShoulderR = 7;
    constexpr size_t kHandL     = 12;
    constexpr size_t kHandR     = 13;
    constexpr size_t kUpperLegL = 14;
    constexpr size_t kLowerLegL = 16;
    constexpr size_t kFootL     = 18;
    constexpr size_t kFootR     = 19;

    double Distance(const double (&a)[3], const double (&b)[3])
    {
        return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
    }

    size_t Parent(size_t bone)
    {
        return static_cast<size_t>(pedestrian_walk_clip::kParent[bone]);
    }

    // Direction of the bone y-axis (the bone direction in OpenMATERIAL 3D) in the root frame
    void BoneYAxis(const double (&ypr)[3], double (&axis)[3])
    {
        const double cy = cos(ypr[0]), sy = sin(ypr[0]), cp = cos(ypr[1]), sp = sin(ypr[1]), cr = cos(ypr[2]), sr = sin(ypr[2]);
        // second column of Rz(yaw) * Ry(pitch) * Rx(roll)
        axis[0] = cy * sp * sr - sy * cr;
        axis[1] = sy * sp * sr + cy * cr;
        axis[2] = cp * sr;
    }

    // Direction of the bone x-axis in the root frame
    void BoneXAxis(const double (&ypr)[3], double (&axis)[3])
    {
        // first column of Rz(yaw) * Ry(pitch) * Rx(roll)
        axis[0] = cos(ypr[0]) * cos(ypr[1]);
        axis[1] = sin(ypr[0]) * cos(ypr[1]);
        axis[2] = -sin(ypr[1]);
    }

    // Largest angle in rad between the x- and y-axes of a left bone and those of the right bone mirrored at the x-z plane.
    // The z-axis follows from the other two.
    double MirrorError(const skel::BonePose& left, const skel::BonePose& right)
    {
        double axes_left[2][3];
        double axes_right[2][3];
        BoneXAxis(left.orientation, axes_left[0]);
        BoneYAxis(left.orientation, axes_left[1]);
        BoneXAxis(right.orientation, axes_right[0]);
        BoneYAxis(right.orientation, axes_right[1]);

        double error = 0.0;
        for (size_t i = 0; i < 2; i++)
        {
            const double dot = axes_left[i][0] * axes_right[i][0] - axes_left[i][1] * axes_right[i][1] + axes_left[i][2] * axes_right[i][2];
            error            = std::max(error, acos(std::clamp(dot, -1.0, 1.0)));
        }
        return error;
    }

    // Angular velocity from z-y'-x'' Euler angles and their rates
    void EulerRatesToAngularVelocity(const double (&ypr)[3], const double (&rate)[3], double (&w)[3])
    {
        const double cy = cos(ypr[0]), sy = sin(ypr[0]), cp = cos(ypr[1]), sp = sin(ypr[1]);
        w[0] = -sy * rate[1] + cy * cp * rate[2];
        w[1] = cy * rate[1] + sy * cp * rate[2];
        w[2] = rate[0] - sp * rate[2];
    }
}  // namespace

TEST(PedestrianSkeleton, PhaseRateMatchesBakedCycleAtReferenceSpeed)
{
    EXPECT_NEAR(skel::PhaseRate(skel::ReferenceSpeed(pedestrian_walk_clip::kReferenceHeight), pedestrian_walk_clip::kReferenceHeight),
                1.0 / pedestrian_walk_clip::kCycleDuration,
                1e-12);
    // a taller pedestrian makes longer strides, hence fewer cycles at the same speed
    EXPECT_NEAR(skel::StrideLength(2.0 * kSkeletonHeight), 2.0 * skel::StrideLength(kSkeletonHeight), 1e-12);
    EXPECT_NEAR(skel::PhaseRate(-1.0, kSkeletonHeight), -skel::PhaseRate(1.0, kSkeletonHeight), 1e-12);
    EXPECT_NEAR(skel::WrapPhase(1.25), 0.25, 1e-12);
    EXPECT_NEAR(skel::WrapPhase(-0.25), 0.75, 1e-12);
    EXPECT_DOUBLE_EQ(skel::WalkWeight(0.0), 0.0);
    EXPECT_DOUBLE_EQ(skel::WalkWeight(skel::kStandBlendSpeed), 1.0);
    EXPECT_DOUBLE_EQ(skel::WalkWeight(-2.0), 1.0);
}

TEST(PedestrianSkeleton, BoneLengthsAreKeptAndScaledWithHeight)
{
    const double scale = kSkeletonHeight / pedestrian_walk_clip::kReferenceHeight;
    for (double phase = 0.0; phase < 1.0; phase += 0.05)
    {
        skel::SkeletonPose pose;
        skel::SkeletonPose pose_double;
        skel::Evaluate(phase, 0.0, 1.0, kSkeletonHeight, pose);
        skel::Evaluate(phase, 0.0, 1.0, 2.0 * kSkeletonHeight, pose_double);
        for (size_t b = kHip + 1; b < pose.size(); b++)  // the hip translation is animated, all other joints are rigid
        {
            const double* t        = pedestrian_walk_clip::kRestTranslation[b];
            const double  expected = scale * std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
            EXPECT_NEAR(Distance(pose[b].position, pose[Parent(b)].position), expected, 1e-9) << "bone " << b << " phase " << phase;
            for (size_t i = 0; i < 3; i++)
            {
                EXPECT_NEAR(pose_double[b].position[i], 2.0 * pose[b].position[i], 1e-9);
                EXPECT_NEAR(pose_double[b].orientation[i], pose[b].orientation[i], 1e-9);
            }
            EXPECT_NEAR(pose_double[b].length, 2.0 * pose[b].length, 1e-9);
        }
    }
}

TEST(PedestrianSkeleton, BoneYAxisPointsToNextJoint)
{
    // OpenMATERIAL 3D: the y-axis of a bone follows the bone direction. Check it for bones whose next joint is an OSI bone.
    const std::vector<std::pair<size_t, size_t>> bone_and_next =
        {{2, 3}, {3, 4}, {4, 5}, {6, 8}, {7, 9}, {8, 10}, {9, 11}, {10, 12}, {11, 13}, {14, 16}, {15, 17}, {16, 18}, {17, 19}};
    for (double phase = 0.0; phase < 1.0; phase += 0.1)
    {
        skel::SkeletonPose pose;
        skel::Evaluate(phase, 0.0, 1.0, kSkeletonHeight, pose);
        for (const auto& [bone, next] : bone_and_next)
        {
            double axis[3];
            BoneYAxis(pose[bone].orientation, axis);
            const double length = Distance(pose[next].position, pose[bone].position);
            double       dot    = 0.0;
            for (size_t i = 0; i < 3; i++)
            {
                dot += axis[i] * (pose[next].position[i] - pose[bone].position[i]) / length;
            }
            EXPECT_GT(dot, 0.99) << "bone " << bone << " phase " << phase;
        }
    }

    // left side is +y, the knees are below the hip and the head above it
    skel::SkeletonPose pose;
    skel::Evaluate(0.0, 0.0, 0.0, kSkeletonHeight, pose);
    EXPECT_GT(pose[kShoulderL].position[1], 0.0);
    EXPECT_LT(pose[kShoulderR].position[1], 0.0);
    EXPECT_GT(pose[kUpperLegL].position[1], 0.0);
    EXPECT_LT(pose[kLowerLegL].position[2], pose[kHip].position[2]);
    EXPECT_GT(pose[kHead].position[2], pose[kHip].position[2]);
}

TEST(PedestrianSkeleton, FootXAxisPointsUp)
{
    // OpenMATERIAL 3D: the y-axis of the foot points forward to the toes and its x-axis up
    skel::SkeletonPose stand;
    skel::Evaluate(0.0, 0.0, 0.0, kSkeletonHeight, stand);
    for (size_t foot : {kFootL, kFootR})
    {
        double axis[3];
        BoneXAxis(stand[foot].orientation, axis);
        EXPECT_GT(axis[2], 0.8) << "bone " << foot;
    }
}

TEST(PedestrianSkeleton, LeftHandAndFootMirrorTheRightSide)
{
    struct Pair
    {
        size_t left;
        size_t right;
        double max_error;  // rad
    };
    // The clip itself is not perfectly symmetric: the hands deviate by less than 1 deg, the feet by up to 5 deg
    const std::vector<Pair> pairs = {{kHandL, kHandR, 2.0 * M_PI / 180.0}, {kFootL, kFootR, 6.0 * M_PI / 180.0}};

    skel::SkeletonPose stand;
    skel::Evaluate(0.0, 0.0, 0.0, kSkeletonHeight, stand);
    for (const auto& [left, right, max_error] : pairs)
    {
        EXPECT_LT(MirrorError(stand[left], stand[right]), max_error) << "standing, bone " << left;
    }

    // while walking, the left side does the same as the right side half a cycle later
    for (int key = 0; key < pedestrian_walk_clip::kNumKeys; key++)
    {
        const double       phase = static_cast<double>(key) / pedestrian_walk_clip::kNumKeys;
        skel::SkeletonPose now;
        skel::SkeletonPose half_cycle_later;
        skel::Evaluate(phase, 0.0, 1.0, kSkeletonHeight, now);
        skel::Evaluate(phase + 0.5, 0.0, 1.0, kSkeletonHeight, half_cycle_later);
        for (const auto& [left, right, max_error] : pairs)
        {
            EXPECT_LT(MirrorError(now[left], half_cycle_later[right]), max_error) << "bone " << left << " phase " << phase;
        }
    }
}

TEST(PedestrianSkeleton, RootDefinesTheReferenceFrame)
{
    skel::SkeletonPose pose;
    skel::Evaluate(0.3, 1.0, 1.0, kSkeletonHeight, pose);
    for (size_t i = 0; i < 3; i++)
    {
        EXPECT_DOUBLE_EQ(pose[kRoot].position[i], 0.0);
        EXPECT_DOUBLE_EQ(pose[kRoot].orientation[i], 0.0);
        EXPECT_DOUBLE_EQ(pose[kRoot].velocity[i], 0.0);
        EXPECT_DOUBLE_EQ(pose[kRoot].orientation_rate[i], 0.0);
    }
    // the hip is roughly at half height of the pedestrian
    EXPECT_NEAR(pose[kHip].position[2], 0.47 * kSkeletonHeight, 0.03 * kSkeletonHeight);
}

TEST(PedestrianSkeleton, WalkCycleWrapsWithoutJump)
{
    skel::SkeletonPose end;
    skel::SkeletonPose start;
    skel::Evaluate(1.0 - 1e-9, 0.0, 1.0, kSkeletonHeight, end);
    skel::Evaluate(0.0, 0.0, 1.0, kSkeletonHeight, start);
    for (size_t b = 0; b < start.size(); b++)
    {
        EXPECT_LT(Distance(end[b].position, start[b].position), 1e-6) << "bone " << b;
    }
}

TEST(PedestrianSkeleton, VelocitiesMatchMotionOverTime)
{
    // The keys are interpolated linearly, so velocities jump at the keys. Sample in the middle between two keys.
    const double speed = 1.2;
    const double rate  = skel::PhaseRate(speed, kSkeletonHeight);
    const double dt    = 1e-4;
    for (int key = 0; key < pedestrian_walk_clip::kNumKeys; key += 3)
    {
        const double       phase = (key + 0.5) / pedestrian_walk_clip::kNumKeys;
        skel::SkeletonPose now;
        skel::SkeletonPose next;
        skel::Evaluate(phase, rate, 1.0, kSkeletonHeight, now);
        skel::Evaluate(phase + rate * dt, rate, 1.0, kSkeletonHeight, next);
        for (size_t b = kHip; b < now.size(); b++)
        {
            for (size_t i = 0; i < 3; i++)
            {
                EXPECT_NEAR(now[b].velocity[i], (next[b].position[i] - now[b].position[i]) / dt, 0.01) << "bone " << b << " phase " << phase;
            }
            if (fabs(cos(now[b].orientation[1])) > 0.2)  // Euler rates are ill-conditioned close to gimbal lock
            {
                double w[3];
                EulerRatesToAngularVelocity(now[b].orientation, now[b].orientation_rate, w);
                for (size_t i = 0; i < 3; i++)
                {
                    EXPECT_NEAR(w[i], now[b].angular_velocity[i], 1e-6) << "bone " << b << " phase " << phase;
                }
            }
        }
    }
}

TEST(PedestrianSkeleton, EulerRatesReproduceAngularVelocity)
{
    const double angles[][3] = {{0.0, 0.0, 0.0}, {0.5, -0.3, 1.2}, {-2.0, 1.2, -0.7}, {3.0, -1.4, 2.5}};
    const double w[3]        = {0.3, -1.1, 0.7};
    for (const auto& ypr : angles)
    {
        double rate[3];
        double w_back[3];
        skel::AngularVelocityToEulerRates(ypr, w, rate);
        EulerRatesToAngularVelocity(ypr, rate, w_back);
        for (size_t i = 0; i < 3; i++)
        {
            EXPECT_NEAR(w_back[i], w[i], 1e-12);
        }
    }
}

TEST(PedestrianSkeleton, StanceFootDoesNotSlide)
{
    // In world coordinates the pedestrian moves forward with the speed, and the supporting foot should stand still.
    // The ankle supports the body while it is at its lowest (foot flat on the ground).
    for (double speed : {0.5, 1.2, 1.8})
    {
        const double        rate = skel::PhaseRate(speed, kSkeletonHeight);
        std::vector<double> ankle_z;
        std::vector<double> world_vx;
        for (double phase = 0.0; phase < 1.0; phase += 0.002)
        {
            skel::SkeletonPose pose;
            skel::Evaluate(phase, rate, 1.0, kSkeletonHeight, pose);
            ankle_z.push_back(pose[kFootL].position[2]);
            world_vx.push_back(speed + pose[kFootL].velocity[0]);
        }
        const double        lowest = *std::min_element(ankle_z.begin(), ankle_z.end());
        std::vector<double> slip;
        for (size_t i = 0; i < ankle_z.size(); i++)
        {
            if (ankle_z[i] < lowest + 0.005)
            {
                slip.push_back(fabs(world_vx[i]));
            }
        }
        ASSERT_GT(slip.size(), 20u);
        std::sort(slip.begin(), slip.end());
        EXPECT_LT(slip[slip.size() / 2], 0.1 * speed) << "speed " << speed;
    }
}

TEST(PedestrianSkeleton, StandingPoseIsStaticAndOnTheGround)
{
    skel::SkeletonPose stand_a;
    skel::SkeletonPose stand_b;
    skel::Evaluate(0.1, 0.0, skel::WalkWeight(0.0), kSkeletonHeight, stand_a);
    skel::Evaluate(0.6, 1.0, skel::WalkWeight(0.0), kSkeletonHeight, stand_b);
    for (size_t b = 0; b < stand_a.size(); b++)
    {
        // independent of the phase and without motion
        EXPECT_LT(Distance(stand_a[b].position, stand_b[b].position), 1e-9) << "bone " << b;
        for (size_t i = 0; i < 3; i++)
        {
            EXPECT_DOUBLE_EQ(stand_b[b].velocity[i], 0.0);
        }
    }

    // feet side by side, the lower ankle as high as the lowest ankle during the walk
    double lowest_walk_ankle = 1e10;
    for (double phase = 0.0; phase < 1.0; phase += 0.002)
    {
        skel::SkeletonPose walk;
        skel::Evaluate(phase, 0.0, 1.0, kSkeletonHeight, walk);
        lowest_walk_ankle = std::min({lowest_walk_ankle, walk[kFootL].position[2], walk[kFootR].position[2]});
    }
    EXPECT_NEAR(stand_a[kFootL].position[2], stand_a[kFootR].position[2], 0.02);
    EXPECT_NEAR(stand_a[kFootL].position[0], stand_a[kFootR].position[0], 0.1);
    EXPECT_NEAR(std::min(stand_a[kFootL].position[2], stand_a[kFootR].position[2]), lowest_walk_ankle, 0.005);
}

int main(int argc, char** argv)
{
#if 0  // set to 1 and modify filter to run one single test
    testing::GTEST_FLAG(filter) = "*ALKS_R157_TestR157RegulationMinDist*";
    // Or make use of launch argument, e.g. --gtest_filter=*ALKS_R157_TestR157RegulationMinDist*
#endif
    testing::InitGoogleTest(&argc, argv);

    // Set options needed by scenarioengine

    if (argc > 1)
    {
        if (!strcmp(argv[1], "--disable_stdout"))
        {
            // disable logging to stdout from the test cases
            SE_Env::Inst().GetOptions().SetOptionValue("disable_stdout", "", false, true);
        }
        else
        {
            printf("Usage: %s [--disable_stout] [google test options...]\n", argv[0]);
            return -1;
        }
    }

    return RUN_ALL_TESTS();
}
