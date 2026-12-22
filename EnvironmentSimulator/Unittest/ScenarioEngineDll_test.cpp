#include <iostream>
#include <gtest/gtest.h>
#include <gmock/gmock.h>
#if _RUN_OSI_TESTS
#include <osi_common.pb.h>
#include <osi_object.pb.h>
#include <osi_sensorview.pb.h>
#include <osi_version.pb.h>
#endif  // _RUN_OSI_TESTS
#ifdef _OSI_PEDESTRIAN_BONES
#include <osi_groundtruth.pb.h>
#include <osi_object.pb.h>
#endif  // _OSI_PEDESTRIAN_BONES
#include "Replay.hpp"
#include "CommonMini.hpp"
#include "esminiLib.hpp"
#include "RoadManager.hpp"
#include "Config.hpp"
#include "esminiLib.hpp"

#include <vector>
#include <stdexcept>
#include <fstream>
#include <sstream>
#include <stdio.h>
#include <tuple>
#include <set>
#include <regex>
#include "pugixml.hpp"

#if __has_include(<filesystem>)
#include <filesystem>
namespace fs = std::filesystem;
#elif __has_include(<experimental/filesystem>)
#include <experimental/filesystem>
namespace fs = std::experimental::filesystem;
#else
#error "Missing <filesystem> header"
#endif

#define _USE_MATH_DEFINES
#include <math.h>

class GetNumberOfObjectsTest : public ::testing::TestWithParam<std::tuple<std::string, int>>
{
};
// inp: scenario file
// expected: number of objects in the scenario

TEST_P(GetNumberOfObjectsTest, number_of_objects)
{
    std::string scenario_file = std::get<0>(GetParam());
    // std::string scenario_file = "../../esmini/resources/xosc/cut-in.xosc";

    SE_ClearPaths();

    const char* Scenario_file = scenario_file.c_str();
    SE_Init(Scenario_file, 0, 0, 0, 0);

    int n_Objects = SE_GetNumberOfObjects();
    SE_Close();

    EXPECT_EQ(n_Objects, std::get<1>(GetParam()));
    // EXPECT_EQ(n_Objects, 2);
}

INSTANTIATE_TEST_SUITE_P(EsminiAPITests,
                         GetNumberOfObjectsTest,
                         ::testing::Values(std::make_tuple("../../../resources/xosc/cut-in.xosc", 2),
                                           std::make_tuple("../../../resources/xosc/highway_merge.xosc", 6),
                                           std::make_tuple("../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc", 14)));

TEST(GetNumberOfObjectsTest, number_of_objects_no_init)
{
    int n_Objects = SE_GetNumberOfObjects();

    EXPECT_EQ(n_Objects, -1);
}

TEST(LoggerTests, check_verbosity_level_warn)
{
    const char* args[] = {"--osc", "../../../resources/xosc/cut-in_simple.xosc", "--headless", "--log_level", "warn"};

    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    SE_LogMessage("This message should not be logged");

    for (int i = 0; i < 6; i++)
    {
        if (i < 5)  // skip step of the last round
        {
            SE_StepDT(0.01);
        }
    }

    SE_Close();

    FILE* file = FileOpen("log.txt", "r");
    ASSERT_NE(file, nullptr);
    const int max_msg_size          = 10000;
    char      msg_buf[max_msg_size] = {};

    size_t size = fread(msg_buf, 1, max_msg_size, file);
    EXPECT_NE(size, 0);

    bool found = strstr(msg_buf, "This message should not be logged") != NULL;
    EXPECT_FALSE(found);

    fclose(file);
}

TEST(LoggerTests, check_verbosity_level_info)
{
    const char* args[] = {"--osc", "../../../resources/xosc/cut-in_simple.xosc", "--headless", "--log_level", "info"};

    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    SE_LogMessage("This message should be logged");

    for (int i = 0; i < 6; i++)
    {
        if (i < 5)  // skip step of the last round
        {
            SE_StepDT(0.01);
        }
    }

    SE_Close();

    FILE* file = FileOpen("log.txt", "r");
    ASSERT_NE(file, nullptr);
    const int max_msg_size          = 10000;
    char      msg_buf[max_msg_size] = {};
    size_t    size                  = fread(msg_buf, 1, max_msg_size, file);
    EXPECT_NE(size, 0);
    bool found = strstr(msg_buf, "This message should be logged") != NULL;
    EXPECT_TRUE(found);

    fclose(file);
}

TEST(LoggerTests, check_meta_data)
{
    const char* args[] = {"--osc", "../../../resources/xosc/cut-in_simple.xosc", "--headless", "--log_meta_data"};

    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);

    for (int i = 0; i < 6; i++)
    {
        if (i < 5)  // skip step of the last round
        {
            SE_StepDT(0.01);
        }
    }

    SE_Close();

    FILE* file = FileOpen("log.txt", "r");
    ASSERT_NE(file, nullptr);
    const int max_msg_size          = 10000;
    char      msg_buf[max_msg_size] = {};
    size_t    size                  = fread(msg_buf, 1, max_msg_size, file);
    EXPECT_NE(size, 0);
    bool found = strstr(msg_buf, ".cpp::") != NULL;
    EXPECT_TRUE(found);

    fclose(file);
}

TEST(LoggerTests, check_log_skip_modules)
{
    const char* args[] =
        {"--osc", "../../../resources/xosc/cut-in_simple.xosc", "--headless", "--log_meta_data", "--log_skip_modules", "StoryboardElement"};

    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    SE_LogMessage("This message should be logged");

    for (int i = 0; i < 6; i++)
    {
        if (i < 5)  // skip step of the last round
        {
            SE_StepDT(0.01);
        }
    }

    SE_Close();

    FILE* file = FileOpen("log.txt", "r");
    ASSERT_NE(file, nullptr);
    const int max_msg_size          = 10000;
    char      msg_buf[max_msg_size] = {};
    size_t    size                  = fread(msg_buf, 1, max_msg_size, file);
    EXPECT_NE(size, 0);
    bool found = strstr(msg_buf, "This message should be logged") != NULL;
    EXPECT_TRUE(found);

    found = strstr(msg_buf, "OverTaker New position:") != NULL;
    EXPECT_TRUE(found);

    found = strstr(msg_buf, "Loaded OpenDRIVE:") != NULL;
    EXPECT_TRUE(found);

    found = strstr(msg_buf, "Init Ego LongitudinalAction initState") != NULL;
    EXPECT_FALSE(found);

    fclose(file);
}

TEST(LoggerTests, check_log_only_modules)
{
    const char* args[] =
        {"--osc", "../../../resources/xosc/cut-in_simple.xosc", "--headless", "--log_meta_data", "--log_only_modules", "StoryboardElement"};

    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    SE_LogMessage("This message should be not logged");

    for (int i = 0; i < 6; i++)
    {
        if (i < 5)  // skip step of the last round
        {
            SE_StepDT(0.01);
        }
    }

    SE_Close();

    FILE* file = FileOpen("log.txt", "r");
    ASSERT_NE(file, nullptr);
    const int max_msg_size          = 10000;
    char      msg_buf[max_msg_size] = {};
    size_t    size                  = fread(msg_buf, 1, max_msg_size, file);
    EXPECT_NE(size, 0);
    bool found = strstr(msg_buf, "This message should be not logged") != NULL;
    EXPECT_FALSE(found);

    found = strstr(msg_buf, "OverTaker New position:") != NULL;
    EXPECT_FALSE(found);

    found = strstr(msg_buf, "Loaded OpenDRIVE:") != NULL;
    EXPECT_FALSE(found);

    found = strstr(msg_buf, "Init Ego LongitudinalAction initState") != NULL;
    EXPECT_TRUE(found);

    fclose(file);
}

TEST(LoggerTests, check_log_append)
{
    remove("log.txt");
    const char* args[] = {"--osc", "../../../resources/xosc/cut-in_simple.xosc", "--headless", "--log_meta_data", "--log_append"};

    for (int j = 0; j < 2; ++j)
    {
        ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
        SE_LogMessage("This message should be logged twice");

        for (int i = 0; i < 6; i++)
        {
            if (i < 5)  // skip step of the last round
            {
                SE_StepDT(0.01);
            }
        }
        SE_Close();
    }

    FILE* file = FileOpen("log.txt", "r");
    ASSERT_NE(file, nullptr);
    const int max_msg_size          = 10000;
    char      msg_buf[max_msg_size] = {};
    size_t    size                  = fread(msg_buf, 1, max_msg_size, file);
    EXPECT_NE(size, 0);
    char* pos   = strstr(msg_buf, "This message should be logged twice");
    bool  found = pos != NULL;
    EXPECT_TRUE(found);

    pos   = strstr(pos + 1, "This message should be logged twice");
    found = pos != NULL;
    EXPECT_TRUE(found);

    fclose(file);
}

TEST(ProgramOptions, TestNonPersistent)
{
    std::string paramName  = "trail_mode";  // operate on a defined/existing option
    std::string paramValue = "10";
    const char* args[]     = {"--osc", "../../../resources/xosc/cut-in_simple.xosc"};
    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    SE_SetOptionValue(paramName.c_str(), paramValue.c_str());
    const char* value = SE_GetOptionValue(paramName.c_str());
    ASSERT_NE(value, nullptr);
    std::string strValue(value);
    EXPECT_EQ(strValue, paramValue);
    SE_Close();

    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    value = SE_GetOptionValue(paramName.c_str());
    ASSERT_EQ(value, nullptr);
    SE_Close();
}

TEST(ProgramOptions, TestPersistent)
{
    std::string paramValue = "10";
    std::string paramName  = "trail_mode";  // operate on a defined/existing option
    const char* args[]     = {"--osc", "../../../resources/xosc/cut-in_simple.xosc"};
    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    SE_SetOptionValuePersistent(paramName.c_str(), paramValue.c_str());
    const char* value = SE_GetOptionValue(paramName.c_str());
    ASSERT_NE(value, nullptr);
    std::string optionValue(value);
    EXPECT_EQ(optionValue, paramValue);
    SE_Close();

    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    optionValue = SE_GetOptionValue(paramName.c_str());
    EXPECT_EQ(optionValue, paramValue);
    // make it non-persistent for cleanup
    SE_SetOptionValue(paramName.c_str(), paramValue.c_str());
    SE_Close();
}

TEST(ProgramOptions, TestAutoApply)
{
    std::string param  = "logfile_path";
    const char* args[] = {"--osc", "../../../resources/xosc/cut-in_simple.xosc"};
    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    const char* value = SE_GetOptionValue(param.c_str());
    ASSERT_NE(value, nullptr);
    std::string optionValue(value);
    EXPECT_EQ(optionValue, LOG_FILENAME);
    SE_Close();
}

TEST(ProgramOptions, TestAutoNotAppliedWhenSetEmpty)
{
    std::string paramName = "logfile_path";
    SE_SetOptionValue(paramName.c_str(), "");
    const char* args[] = {"--osc", "../../../resources/xosc/cut-in_simple.xosc"};
    EXPECT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    const char* value = SE_GetOptionValue(paramName.c_str());
    std::string optionValue(value);
    EXPECT_EQ(optionValue, "");
    SE_Close();
}

TEST(ProgramOptions, TestDefaultValueSetIfMentionedOnly)
{
    std::string paramName = "record";
    const char* args[]    = {"--osc", "../../../resources/xosc/cut-in_simple.xosc"};
    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    const char* value = SE_GetOptionValue(paramName.c_str());
    ASSERT_EQ(value, nullptr);
    SE_Close();

    SE_SetOption(paramName.c_str());
    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    value = SE_GetOptionValue(paramName.c_str());
    ASSERT_NE(value, nullptr);
    std::string optionValue(value);
    EXPECT_EQ(optionValue, DAT_FILENAME);
    SE_Close();
}

TEST(ProgramOptions, TestMixOfPersistedAndNonPersisted)
{
    double elapsed_time = 0;
    SE_SetLogFilePath("my_test.txt");
    SE_SetOptionPersistent("log_append");
    SE_SetOption("osi_file");
    SE_SetOptionValue("log_level", "info");
    SE_SetOptionValue("fixed_timestep", "0.01");
    SE_Init("../../../resources/xosc/cut-in.xosc", 0, 0, 0, 0);

    while (SE_GetQuitFlag() == 0)
    {
        if (elapsed_time > 3.0)
        {
            const char* value = SE_GetOptionValue("logfile_path");
            std::string optionValue(value);
            ASSERT_EQ(optionValue, "my_test.txt");
            SE_SetOptionPersistent("log_meta_data");
            break;
        }
        SE_Step();
        elapsed_time += 0.5;
    }
    SE_Close();

    const char* value = SE_GetOptionValue("logfile_path");
    std::string optionValue(value);
    ASSERT_EQ(optionValue, "my_test.txt");

    // check log_meta_data if its set
    bool isSet = SE_GetOptionSet("log_meta_data");
    EXPECT_TRUE(isSet);

    isSet = SE_GetOptionSet("log_append");
    EXPECT_TRUE(isSet);

    isSet = SE_GetOptionSet("log_level");
    EXPECT_FALSE(isSet);

    isSet = SE_GetOptionSet("osi_file");
    EXPECT_FALSE(isSet);

    isSet = SE_GetOptionSet("fixed_timestep");
    EXPECT_FALSE(isSet);

    value = SE_GetOptionValue("log_level");
    ASSERT_EQ(value, nullptr);

    SE_SetLogFilePath("my_test_error.txt");
    SE_SetOptionPersistent("osi_file");
    SE_Init("../../../resources/xosc/cut-in.xosc", 0, 0, 0, 0);

    value = SE_GetOptionValue("logfile_path");
    std::string val1(value);
    ASSERT_EQ(val1, "my_test_error.txt");
    elapsed_time = 0;
    while (SE_GetQuitFlag() == 0)
    {
        if (elapsed_time > 3.0)
        {
            break;
        }
        elapsed_time += 0.5;
        SE_Step();
    }
    // cleanup the persisted options
    SE_SetOption("log_append");
    SE_SetOption("log_meta_data");
    SE_SetOption("osi_file");
    SE_SetOption("logfile_path");
    SE_Close();

    isSet = SE_GetOptionSet("logfile_path");
    EXPECT_FALSE(isSet);

    isSet = SE_GetOptionSet("log_meta_data");
    EXPECT_FALSE(isSet);

    isSet = SE_GetOptionSet("log_append");
    EXPECT_FALSE(isSet);

    isSet = SE_GetOptionSet("log_level");
    EXPECT_FALSE(isSet);

    isSet = SE_GetOptionSet("osi_file");
    EXPECT_FALSE(isSet);
}

TEST(ProgramOptions, LastOptionOverrides)
{
    std::string optionName = "osc";
    std::string optionValue("../../../resources/xosc/cut-in_simple.xosc");
    const char* args[] = {"--osc", "../../../resources/xosc/acc-test.xosc", "--osc", optionValue.c_str()};
    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    const char* value = SE_GetOptionValue(optionName.c_str());
    ASSERT_NE(value, nullptr);
    EXPECT_EQ(value, optionValue);
    SE_Close();
}

TEST(ProgramOptions, CommandPromptOverridesApi)
{
    std::string optionName = "osc";
    std::string optionValue("../../../resources/xosc/cut-in.xosc");
    SE_SetOptionValue(optionName.c_str(), "../../../resources/xosc/cut-in_simple.xosc");
    SE_Init(optionValue.c_str(), 0, 0, 0, 0);
    const char* value = SE_GetOptionValue(optionName.c_str());
    ASSERT_NE(value, nullptr);
    EXPECT_EQ(value, optionValue);
    SE_Close();
}

TEST(ProgramOptions, LastFileOptionsOverride)
{
    std::string firstConfigFileName  = "config1.yml";
    std::string secondConfigFileName = "config2.yml";

    // create first config file
    std::ofstream file1(firstConfigFileName);
    EXPECT_TRUE(file1.is_open());
    file1 << "esmini: \n";
    file1 << "  logfile_path: log1.txt\n";
    file1 << "  osc: ../../../resources/xosc/cut-in.xosc\n";
    file1 << "replayer:\n";
    file1 << "  file: sim1.dat";
    file1.close();

    // create second config file
    std::ofstream file2(secondConfigFileName);
    EXPECT_TRUE(file2.is_open());
    file2 << "esmini: \n";
    file2 << "  logfile_path: log2.txt\n";
    file2 << "  osc: ../../../resources/xosc/cut-in_simple.xosc\n";
    file2 << "replayer:\n";
    file2 << "  file: sim2.dat";
    file2.close();

    {
        // firstly we will put config1.yml and then config2.yml - and check if the options from config2.yml are taken
        const char* args[] = {"--config_file_path", firstConfigFileName.c_str(), "--config_file_path", secondConfigFileName.c_str()};
        ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
        const char* value = SE_GetOptionValue("logfile_path");
        ASSERT_NE(value, nullptr);
        std::string expectedValue = "log2.txt";
        EXPECT_EQ(value, expectedValue);
        value = SE_GetOptionValue("osc");
        ASSERT_NE(value, nullptr);
        expectedValue = "../../../resources/xosc/cut-in_simple.xosc";
        EXPECT_EQ(value, expectedValue);
        SE_Close();
    }
    {
        // secondly we will put config2.yml and then config1.yml - and check if the options from config1.yml are taken
        const char* args[] = {"--config_file_path", secondConfigFileName.c_str(), "--config_file_path", firstConfigFileName.c_str()};
        ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
        const char* value = SE_GetOptionValue("logfile_path");
        ASSERT_NE(value, nullptr);
        std::string expectedValue = "log1.txt";
        EXPECT_EQ(value, expectedValue);
        value = SE_GetOptionValue("osc");
        ASSERT_NE(value, nullptr);
        expectedValue = "../../../resources/xosc/cut-in.xosc";
        EXPECT_EQ(value, expectedValue);
        SE_Close();
    }

    const char* value = SE_GetOptionValue("logfile_path");
    ASSERT_EQ(value, nullptr);

    // Delete the files
    int result = std::remove(firstConfigFileName.c_str());
    EXPECT_EQ(result, 0);

    result = std::remove(secondConfigFileName.c_str());
    EXPECT_EQ(result, 0);
}

TEST(ProgramOptions, MultipleOptionValuesHandled)
{
    std::string firstConfigFileName  = "config1.yml";
    std::string secondConfigFileName = "config2.yml";

    // create first config file
    std::ofstream file1(firstConfigFileName);
    EXPECT_TRUE(file1.is_open());
    file1 << "esmini: \n";
    file1 << "  logfile_path: log1.txt\n";
    file1 << "  path: a.txt\n";
    file1 << "  osc: ../../../resources/xosc/cut-in.xosc\n";
    file1 << "replayer:\n";
    file1 << "  file: sim1.dat";
    file1.close();

    // create second config file
    std::ofstream file2(secondConfigFileName);
    EXPECT_TRUE(file2.is_open());
    file2 << "esmini: \n";
    file2 << "  logfile_path: log2.txt\n";
    file2 << "  osc: ../../../resources/xosc/cut-in_simple.xosc\n";
    file2 << "  path: b.txt\n";
    file2 << "replayer:\n";
    file2 << "  file: sim2.dat";
    file2.close();

    // firstly we will put config1.yml and then config2.yml - and check if the options from config2.yml are taken
    const char* args[] = {"--config_file_path", firstConfigFileName.c_str(), "--config_file_path", secondConfigFileName.c_str()};
    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);

    const char* value = SE_GetOptionValue("logfile_path");
    ASSERT_NE(value, nullptr);
    std::string expectedValue = "log2.txt";
    EXPECT_EQ(value, expectedValue);
    EXPECT_EQ(SE_GetOptionValuesCount("logfile_path"), 1);

    value = SE_GetOptionValue("osc");
    ASSERT_NE(value, nullptr);
    expectedValue = "../../../resources/xosc/cut-in_simple.xosc";
    EXPECT_EQ(value, expectedValue);
    EXPECT_EQ(SE_GetOptionValuesCount("osc"), 1);

    ASSERT_EQ(SE_GetOptionValuesCount("path"), 2);
    value = SE_GetOptionValue("path");
    ASSERT_NE(value, nullptr);
    expectedValue = "b.txt";
    EXPECT_EQ(value, expectedValue);

    value = SE_GetOptionValueByIndex("path", 1);
    ASSERT_NE(value, nullptr);
    expectedValue = "a.txt";
    EXPECT_EQ(value, expectedValue);

    SE_Close();

    value = SE_GetOptionValue("logfile_path");
    ASSERT_EQ(value, nullptr);

    // Delete the file
    int result = std::remove(firstConfigFileName.c_str());
    EXPECT_EQ(result, 0);

    result = std::remove(secondConfigFileName.c_str());
    EXPECT_EQ(result, 0);
}

TEST(ProgramOptions, PicksValueFromAppendIndexAsWell)
{
    std::string firstConfigFileName  = "config1.yml";
    std::string secondConfigFileName = "config2.yml";

    // create first config file
    std::ofstream file1(firstConfigFileName);
    EXPECT_TRUE(file1.is_open());
    file1 << "esmini: \n";
    file1 << "  logfile_path: log1.txt\n";
    file1 << "  path: a.txt\n";
    file1 << "  osc: ../../../resources/xosc/cut-in.xosc\n";
    file1 << "replayer:\n";
    file1 << "  file: sim1.dat";
    file1.close();

    // create second config file
    std::ofstream file2(secondConfigFileName);
    EXPECT_TRUE(file2.is_open());
    file2 << "esmini: \n";
    file2 << "  osc: ../../../resources/xosc/cut-in_simple.xosc\n";
    file2 << "  path: b.txt\n";
    file2 << "replayer:\n";
    file2 << "  file: sim2.dat";
    file2.close();

    const char* args[] = {"--config_file_path", firstConfigFileName.c_str(), "--config_file_path", secondConfigFileName.c_str()};
    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);

    const char* value = SE_GetOptionValue("logfile_path");
    ASSERT_NE(value, nullptr);
    std::string expectedValue = "log1.txt";
    EXPECT_EQ(value, expectedValue);
    EXPECT_EQ(SE_GetOptionValuesCount("logfile_path"), 1);

    value = SE_GetOptionValue("osc");
    ASSERT_NE(value, nullptr);
    expectedValue = "../../../resources/xosc/cut-in_simple.xosc";
    EXPECT_EQ(value, expectedValue);
    EXPECT_EQ(SE_GetOptionValuesCount("osc"), 1);

    EXPECT_EQ(SE_GetOptionValuesCount("path"), 2);
    value = SE_GetOptionValue("path");
    ASSERT_NE(value, nullptr);
    expectedValue = "b.txt";
    EXPECT_EQ(value, expectedValue);

    value = SE_GetOptionValueByIndex("path", 1);
    ASSERT_NE(value, nullptr);
    expectedValue = "a.txt";
    EXPECT_EQ(value, expectedValue);

    SE_Close();

    value = SE_GetOptionValue("logfile_path");
    ASSERT_EQ(value, nullptr);

    // Delete the file
    int result = std::remove(firstConfigFileName.c_str());
    EXPECT_EQ(result, 0);

    result = std::remove(secondConfigFileName.c_str());
    EXPECT_EQ(result, 0);
}

TEST(ProgramOptions, ParsesBoolValues)
{
    std::string firstConfigFileName  = "config1.yml";
    std::string secondConfigFileName = "config2.yml";

    // create first config file
    std::ofstream file1(firstConfigFileName);
    EXPECT_TRUE(file1.is_open());
    file1 << "esmini: \n";
    file1 << "  log_append: false\n";
    file1 << "  osc: ../../../resources/xosc/cut-in.xosc\n";
    file1 << "replayer:\n";
    file1 << "  file: sim1.dat";
    file1.close();

    // create second config file
    std::ofstream file2(secondConfigFileName);
    EXPECT_TRUE(file2.is_open());
    file2 << "esmini: \n";
    file2 << "  osc: ../../../resources/xosc/cut-in_simple.xosc\n";
    file2 << "  disable_stdout: true\n";
    file2 << "replayer:\n";
    file2 << "  file: sim2.dat";
    file2.close();

    const char* args[] = {"--config_file_path", firstConfigFileName.c_str(), "--config_file_path", secondConfigFileName.c_str()};
    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);

    EXPECT_FALSE(SE_GetOptionSet("log_append"));
    EXPECT_TRUE(SE_GetOptionSet("disable_stdout"));

    SE_Close();

    // Delete the file
    int result = std::remove(firstConfigFileName.c_str());
    EXPECT_EQ(result, 0);

    result = std::remove(secondConfigFileName.c_str());
    EXPECT_EQ(result, 0);
}

// OSI tests

#if _RUN_OSI_TESTS

TEST(GetOSILaneBoundaryIdsTest, lane_boundary_ids)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc";

    SE_Init(scenario_file.c_str(), 0, 0, 0, 0);
    SE_SetOSIFrequency(1);

    int n_Objects = SE_GetNumberOfObjects();
    EXPECT_EQ(n_Objects, 14);

    SE_StepDT(0.001);

    std::vector<std::vector<id_t>> lane_bound = {{ID_UNDEFINED, 29, 30, 31},
                                                 {29, 30, 31, 4},
                                                 {30, 31, 4, 6},
                                                 {31, 4, 6, 8},
                                                 {4, 6, 8, 10},
                                                 {6, 8, 10, 32},
                                                 {8, 10, 32, 13},
                                                 {10, 32, 13, 15},  // right side start
                                                 {32, 13, 15, 17},
                                                 {13, 15, 17, 19},
                                                 {15, 17, 19, 33},
                                                 {17, 19, 33, 34},
                                                 {19, 33, 34, 35},
                                                 {33, 34, 35, ID_UNDEFINED}};

    std::vector<int> osc_veh_id = {13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0};
    for (size_t i = 0; i < lane_bound.size(); i++)
    {
        SE_LaneBoundaryId lanes_id;
        lanes_id.far_left_lb_id  = lane_bound[i][0];
        lanes_id.left_lb_id      = lane_bound[i][1];
        lanes_id.right_lb_id     = lane_bound[i][2];
        lanes_id.far_right_lb_id = lane_bound[i][3];
        SE_LaneBoundaryId ids;

        SE_GetOSILaneBoundaryIds(osc_veh_id[i], &ids);

        EXPECT_EQ(ids.far_left_lb_id, lanes_id.far_left_lb_id);
        EXPECT_EQ(ids.left_lb_id, lanes_id.left_lb_id);
        EXPECT_EQ(ids.right_lb_id, lanes_id.right_lb_id);
        EXPECT_EQ(ids.far_right_lb_id, lanes_id.far_right_lb_id);
    }

    SE_Close();
}

TEST(GetOSILaneBoundaryIdsTest, lane_boundary_ids_no_obj)
{
    std::string scenario_file = "../../../resources/xosc/cut-in.xosc";
    const char* Scenario_file = scenario_file.c_str();
    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_StepDT(0.001);

    SE_LaneBoundaryId ids;
    SE_LaneBoundaryId right_lanes_id = {ID_UNDEFINED, ID_UNDEFINED, ID_UNDEFINED, ID_UNDEFINED};

    SE_GetOSILaneBoundaryIds(10, &ids);
    EXPECT_EQ(ids.far_left_lb_id, right_lanes_id.far_left_lb_id);
    EXPECT_EQ(ids.far_right_lb_id, right_lanes_id.far_right_lb_id);
    EXPECT_EQ(ids.left_lb_id, right_lanes_id.left_lb_id);
    EXPECT_EQ(ids.right_lb_id, right_lanes_id.right_lb_id);

    SE_Close();
}

TEST(OSIintersections, threeway)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/simple_3_way_intersection_osi.xosc";
    const char* Scenario_file = scenario_file.c_str();
    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_StepDT(0.001);
    int               lanes_found        = 0;
    bool              intersection_found = false;
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->type() == osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_INTERSECTION)
        {
            intersection_found = true;
            // should not exist a centerline
            ASSERT_EQ(osi_gt.mutable_lane(i)->mutable_classification()->centerline_size(), 0);
            ASSERT_EQ(osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(), 6);
            ASSERT_EQ(osi_gt.mutable_lane(i)->mutable_classification()->free_lane_boundary_id_size(), 3);
        }
        else
        {
            lanes_found++;
        }
    }
    ASSERT_TRUE(intersection_found);
    ASSERT_EQ(lanes_found, 6);
    SE_Close();
}

TEST(OSIintersections, fourway)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/simple_4_way_intersection_osi.xosc";
    const char* Scenario_file = scenario_file.c_str();
    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_StepDT(0.001);
    int               lanes_found        = 0;
    bool              intersection_found = false;
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->type() == osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_INTERSECTION)
        {
            intersection_found = true;
            // should not exist a centerline
            ASSERT_EQ(osi_gt.mutable_lane(i)->mutable_classification()->centerline_size(), 0);
            ASSERT_EQ(osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(), 12);
            ASSERT_EQ(osi_gt.mutable_lane(i)->mutable_classification()->free_lane_boundary_id_size(), 4);
        }
        else
        {
            lanes_found++;
        }
    }
    ASSERT_TRUE(intersection_found);
    ASSERT_EQ(lanes_found, 8);
    SE_Close();
}

TEST(OSIintersections, motorway)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/simple_motorway_osi_intersection.xosc";
    const char* Scenario_file = scenario_file.c_str();
    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_StepDT(0.001);
    int               lanes_found        = 0;
    bool              intersection_found = false;
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->type() == osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_INTERSECTION)
        {
            intersection_found = true;
        }
        else
        {
            lanes_found++;
        }
    }
    ASSERT_FALSE(intersection_found);
    ASSERT_EQ(lanes_found, 12);
    SE_Close();
}

TEST(OSIStationaryObjects, square_building)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/Junction_with_building0.xosc";
    const char* Scenario_file = scenario_file.c_str();
    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_StepDT(0.001);
    // osi3::GroundTruth osi_gt;
    // int               sv_size = 0;
    // const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    // osi_gt.ParseFromArray(gt, sv_size);
    // ASSERT_EQ(osi_gt.stationary_object_size(), 1);
    // for (int i = 0; i < osi_gt.stationary_object_size(); i++)
    // {
    //     EXPECT_EQ(osi_gt.stationary_object(i).base().base_polygon_size(), 0);
    //     EXPECT_EQ(osi_gt.stationary_object(i).base().position().x(), 80);
    //     EXPECT_EQ(osi_gt.stationary_object(i).base().position().y(), 20);
    //     EXPECT_EQ(osi_gt.stationary_object(i).base().dimension().length(), 30);
    //     EXPECT_EQ(osi_gt.stationary_object(i).base().dimension().width(), 20);
    //     EXPECT_EQ(osi_gt.stationary_object(i).base().dimension().height(), 4);
    //     EXPECT_EQ(osi_gt.stationary_object(i).classification().type(), osi3::StationaryObject_Classification_Type_TYPE_BUILDING);
    // }

    SE_Close();
}

class OSIStationaryObjectsOutline : public ::testing::TestWithParam<std::tuple<std::string>>
{
};

TEST_P(OSIStationaryObjectsOutline, object_with_outline)
{
    std::string scenario_file = std::get<0>(GetParam());
    const char* Scenario_file = scenario_file.c_str();
    ASSERT_EQ(SE_Init(Scenario_file, 0, 0, 0, 0), 0);
    SE_StepDT(0.001);

    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    ASSERT_EQ(osi_gt.stationary_object_size(), 1);
    for (int i = 0; i < osi_gt.stationary_object_size(); i++)
    {
        EXPECT_EQ(osi_gt.stationary_object(i).base().base_polygon_size(), 8);
        EXPECT_EQ(osi_gt.stationary_object(i).base().base_polygon(0).x(), 20);
        EXPECT_EQ(osi_gt.stationary_object(i).base().base_polygon(0).y(), 0);
        EXPECT_EQ(osi_gt.stationary_object(i).base().dimension().height(), 4);
        EXPECT_NEAR(osi_gt.stationary_object(i).base().position().x(), 10.0, 0.1);
        EXPECT_NEAR(osi_gt.stationary_object(i).base().position().y(), -25.0, 0.1);
    }

    SE_Close();
}

INSTANTIATE_TEST_SUITE_P(OSIStationaryObjects,
                         OSIStationaryObjectsOutline,
                         ::testing::Values(std::make_tuple("../../../EnvironmentSimulator/Unittest/xosc/Weird_looking_building_road_coord.xosc"),
                                           std::make_tuple("../../../EnvironmentSimulator/Unittest/xosc/Weird_looking_building_local_coord.xosc")));

TEST(OSIintersections, multilane)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/multilane_3way_intersection_osi.xosc";
    const char* Scenario_file = scenario_file.c_str();
    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_StepDT(0.001);
    int               lanes_found        = 0;
    bool              intersection_found = false;
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->type() == osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_INTERSECTION)
        {
            intersection_found = true;
            // should not exist a centerline
            ASSERT_EQ(osi_gt.mutable_lane(i)->mutable_classification()->centerline_size(), 0);
            ASSERT_EQ(osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(), 18);
            ASSERT_EQ(osi_gt.mutable_lane(i)->mutable_classification()->free_lane_boundary_id_size(), 3);
        }
        else
        {
            lanes_found++;
        }
    }
    ASSERT_TRUE(intersection_found);
    ASSERT_EQ(lanes_found, 18);

    SE_Close();
}

TEST(GetOSIRoadLaneTest, lane_no_obj)
{
    struct stat fileStatus;
    std::string scenario_file = "../../../resources/xosc/cut-in.xosc";
    const char* Scenario_file = scenario_file.c_str();

    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);
    SE_EnableOSIFile("gt.osi");  // OSI data updated and written to file

    SE_FlushOSIFile();
    ASSERT_EQ(stat("gt.osi", &fileStatus), 0);
    EXPECT_EQ(fileStatus.st_size, 245279);  // initial OSI size, including static content

    SE_StepDT(0.001);
    SE_FlushOSIFile();
    ASSERT_EQ(stat("gt.osi", &fileStatus), 0);
    EXPECT_EQ(fileStatus.st_size, 246609);  // slight growth due to only dynamic updates

    int road_lane_size;

    const char* road_lane = SE_GetOSIRoadLane(&road_lane_size, 15);

    EXPECT_EQ(road_lane_size, 0);
    EXPECT_EQ(road_lane, nullptr);

    SE_StepDT(0.001);  // Step for write another frame to osi file
    SE_FlushOSIFile();
    ASSERT_EQ(stat("gt.osi", &fileStatus), 0);
    EXPECT_EQ(fileStatus.st_size, 248066);  // slight growth due to only dynamic updates

    SE_StepDT(0.001);  // Step for write another frame to osi file
    SE_FlushOSIFile();
    ASSERT_EQ(stat("gt.osi", &fileStatus), 0);
    EXPECT_EQ(fileStatus.st_size, 249524);  // slight growth due to only dynamic updates

    SE_DisableOSIFile();
    SE_Close();
}

TEST(GetOSIRoadLaneTest, lane_id)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc";
    const char* Scenario_file = scenario_file.c_str();

    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);
    SE_StepDT(0.001);

    std::vector<int> lanes  = {0, 1, 2, 3, 5, 7, 9, 12, 14, 16, 18, 20, 21, 22};
    std::vector<int> veh_id = {13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0};

    int        road_lane_size;
    osi3::Lane osi_lane;

    for (size_t i = 0; i < lanes.size(); i++)
    {
        int lane_id = lanes[i];

        const char* road_lane = SE_GetOSIRoadLane(&road_lane_size, veh_id[i]);
        osi_lane.ParseFromArray(road_lane, road_lane_size);

        EXPECT_EQ(osi_lane.id().value(), lane_id);
    }
    SE_Close();
}

TEST(GetOSIRoadLaneTest, left_lane_id)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc";
    const char* Scenario_file = scenario_file.c_str();
    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);

    int n_Objects = SE_GetNumberOfObjects();
    EXPECT_EQ(n_Objects, 14);

    SE_StepDT(0.001);
    int        road_lane_size;
    osi3::Lane osi_lane;

    // explicitly writing lanes ID so that it will be easy to adapt the test for more complex roads in the future
    std::vector<int> lanes  = {0, 1, 2, 3, 5, 7, 9, 12, 14, 16, 18, 20, 21, 22};
    std::vector<int> veh_id = {13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0};

    for (size_t i = 0; i < lanes.size(); i++)
    {
        const char* road_lane = SE_GetOSIRoadLane(&road_lane_size, veh_id[i]);
        osi_lane.ParseFromArray(road_lane, road_lane_size);
        if (lanes[i] == 0)
        {
            EXPECT_EQ(osi_lane.classification().left_adjacent_lane_id_size(), 0);
        }
        else if (lanes[i] <= 6)
        {
            EXPECT_EQ(osi_lane.classification().left_adjacent_lane_id(0).value(), lanes[i - 1]);
        }
        else if (lanes[i] == 12)
        {
            EXPECT_EQ(osi_lane.classification().left_adjacent_lane_id(0).value(), 9);
        }
        else
        {
            EXPECT_EQ(osi_lane.classification().left_adjacent_lane_id(0).value(), lanes[i - 1]);
        }
    }

    SE_Close();
}

TEST(GetOSIRoadLaneTest, right_lane_id)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc";
    const char* Scenario_file = scenario_file.c_str();

    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);
    SE_StepDT(0.001);
    int        road_lane_size;
    osi3::Lane osi_lane;

    // explicitly writing lanes ID so that it will be easy to adapt the test for more complex roads in the future
    std::vector<int> lanes  = {0, 1, 2, 3, 5, 7, 9, 12, 14, 16, 18, 20, 21, 22};
    std::vector<int> veh_id = {13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0};

    for (size_t i = 0; i < lanes.size(); i++)
    {
        const char* road_lane = SE_GetOSIRoadLane(&road_lane_size, veh_id[i]);
        osi_lane.ParseFromArray(road_lane, road_lane_size);

        if (lanes[i] == 22)
        {
            EXPECT_EQ(osi_lane.classification().right_adjacent_lane_id_size(), 0);
        }
        else if (lanes[i] < 6)
        {
            EXPECT_EQ(osi_lane.classification().right_adjacent_lane_id(0).value(), lanes[i + 1]);
        }
        else if (lanes[i] == 9)
        {
            EXPECT_EQ(osi_lane.classification().right_adjacent_lane_id(0).value(), 12);
        }
        else
        {
            EXPECT_EQ(osi_lane.classification().right_adjacent_lane_id(0).value(), lanes[i + 1]);
        }
    }

    SE_Close();
}

TEST(GetOSIRoadLaneTest, right_lane_boundary_id)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc";
    const char* Scenario_file = scenario_file.c_str();

    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);
    SE_StepDT(0.001);
    int        road_lane_size;
    osi3::Lane osi_lane;

    // explicitly writing lanes ID so that it will be easy to adapt the test for more complex roads in the future
    std::vector<int> lane_bound = {29, 30, 31, 4, 6, 8, 10, 32, 13, 15, 17, 19, 33, 34, 35};
    std::vector<int> veh_id     = {13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0};

    for (size_t i = 0; i < lane_bound.size() - 1; i++)
    {
        const char* road_lane = SE_GetOSIRoadLane(&road_lane_size, veh_id[i]);
        osi_lane.ParseFromArray(road_lane, road_lane_size);

        EXPECT_EQ(osi_lane.classification().right_lane_boundary_id(0).value(), lane_bound[i + 1]);
    }

    SE_Close();
}

TEST(GetOSIRoadLaneTest, left_lane_boundary_id)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc";
    const char* Scenario_file = scenario_file.c_str();

    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);
    SE_StepDT(0.001);
    int        road_lane_size;
    osi3::Lane osi_lane;

    // explicitly writing lanes ID so that it will be easy to adapt the test for more complex roads in the future
    std::vector<int> lane_bound = {29, 30, 31, 4, 6, 8, 10, 32, 13, 15, 17, 19, 33, 34, 35};
    std::vector<int> veh_id     = {13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0};

    for (size_t i = 0; i < veh_id.size(); i++)
    {
        const char* road_lane = SE_GetOSIRoadLane(&road_lane_size, veh_id[i]);
        osi_lane.ParseFromArray(road_lane, road_lane_size);

        EXPECT_EQ(osi_lane.classification().left_lane_boundary_id(0).value(), lane_bound[i]);
    }

    SE_Close();
}

class GetOSIRoadLaneTest : public ::testing::TestWithParam<std::tuple<std::string, bool, bool>>
{
};
// inp: scenario file
// expected: bool defining if driving direction is the same of road definition

TEST_P(GetOSIRoadLaneTest, centerline_is_driving_direction)
{
    std::string scenario_file = std::get<0>(GetParam());
    const char* Scenario_file = scenario_file.c_str();

    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);
    SE_StepDT(0.001);

    int        road_lane_size;
    osi3::Lane osi_lane;

    // explicitly writing lanes ID so that it will be easy to adapt the test for more complex roads in the future
    std::vector<int> veh_id = {13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0};

    for (size_t i = 0; i < veh_id.size(); i++)
    {
        const char* road_lane = SE_GetOSIRoadLane(&road_lane_size, veh_id[i]);
        osi_lane.ParseFromArray(road_lane, road_lane_size);
        if (veh_id[i] < 7)
        {
            EXPECT_EQ(osi_lane.classification().centerline_is_driving_direction(), std::get<1>(GetParam()));
        }
        else
        {
            EXPECT_EQ(osi_lane.classification().centerline_is_driving_direction(), std::get<2>(GetParam()));
        }
    }

    SE_Close();
}

INSTANTIATE_TEST_SUITE_P(EsminiAPITests,
                         GetOSIRoadLaneTest,
                         ::testing::Values(std::make_tuple("../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc", true, false),
                                           std::make_tuple("../../../EnvironmentSimulator/Unittest/xosc/full_e6mini_reverse.xosc", true, false)));

TEST(GetOSIRoadLaneTest, is_host_vehicle_lane)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc";
    const char* Scenario_file = scenario_file.c_str();

    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);
    SE_StepDT(0.001);
    int        road_lane_size;
    osi3::Lane osi_lane;

    // explicitly writing lanes ID so that it will be easy to adapt the test for more complex roads in the future
    std::vector<int> veh_id = {13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0};

    for (size_t i = 0; i < veh_id.size(); i++)
    {
        const char* road_lane = SE_GetOSIRoadLane(&road_lane_size, veh_id[i]);
        osi_lane.ParseFromArray(road_lane, road_lane_size);

        EXPECT_EQ(osi_lane.classification().is_host_vehicle_lane(), false);
    }

    SE_Close();
}

TEST(GetOSIRoadLaneTest, lane_classification)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc";
    const char* Scenario_file = scenario_file.c_str();

    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);
    SE_StepDT(0.001);
    int        road_lane_size;
    osi3::Lane osi_lane;

    auto NONDRIVING = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
    auto DRIVING    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_DRIVING;

    std::vector<std::pair<int, osi3::Lane_Classification_Type>> veh_lane = {
        {13, NONDRIVING},
        {12, NONDRIVING},
        {11, NONDRIVING},
        {10, DRIVING},
        {9, DRIVING},
        {8, DRIVING},
        {7, NONDRIVING},
        {6, NONDRIVING},
        {5, DRIVING},
        {4, DRIVING},
        {3, DRIVING},
        {2, NONDRIVING},
        {1, NONDRIVING},
        {0, NONDRIVING},
    };

    for (const auto& [id, lane_type] : veh_lane)
    {
        const char* road_lane = SE_GetOSIRoadLane(&road_lane_size, id);
        osi_lane.ParseFromArray(road_lane, road_lane_size);

        EXPECT_EQ(osi_lane.classification().type(), lane_type);
    }

    SE_Close();
}

TEST(GetOSIRoadLaneTest, lane_source_reference)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc";
    const char* Scenario_file = scenario_file.c_str();

    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);
    SE_StepDT(0.001);
    int        road_lane_size;
    osi3::Lane osi_lane;

    std::string id_1 = "road_id:";
    std::string id_2 = "road_s:";
    std::string id_3 = "lane_id:";

    std::vector<std::pair<int, std::vector<std::string>>> veh_lane = {
        {13, {id_1 + "0", id_2 + "0", id_3 + "7"}},
        {12, {id_1 + "0", id_2 + "0", id_3 + "6"}},
        {11, {id_1 + "0", id_2 + "0", id_3 + "5"}},
        {10, {id_1 + "0", id_2 + "0", id_3 + "4"}},
        {9, {id_1 + "0", id_2 + "0", id_3 + "3"}},
        {8, {id_1 + "0", id_2 + "0", id_3 + "2"}},
        {7, {id_1 + "0", id_2 + "0", id_3 + "1"}},
        {6, {id_1 + "0", id_2 + "0", id_3 + "-1"}},
        {5, {id_1 + "0", id_2 + "0", id_3 + "-2"}},
        {4, {id_1 + "0", id_2 + "0", id_3 + "-3"}},
        {3, {id_1 + "0", id_2 + "0", id_3 + "-4"}},
        {2, {id_1 + "0", id_2 + "0", id_3 + "-5"}},
        {1, {id_1 + "0", id_2 + "0", id_3 + "-6"}},
        {0, {id_1 + "0", id_2 + "0", id_3 + "-7"}},
    };

    for (const auto& [id, src_identifier] : veh_lane)
    {
        const char* road_lane = SE_GetOSIRoadLane(&road_lane_size, id);
        osi_lane.ParseFromArray(road_lane, road_lane_size);

        ASSERT_EQ(osi_lane.source_reference_size(), 1);
        ASSERT_EQ(osi_lane.source_reference(0).identifier_size(), static_cast<int>(src_identifier.size()));

        EXPECT_EQ(osi_lane.source_reference(0).type(), "net.asam.opendrive");
        for (size_t i = 0; i < src_identifier.size(); i++)
        {
            EXPECT_EQ(osi_lane.source_reference(0).identifier(static_cast<int>(i)), src_identifier[i]);
        }
    }

    SE_Close();
}

TEST(GetOSILaneBoundaryTests, lane_boundary_id_existing)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc";
    const char* Scenario_file = scenario_file.c_str();

    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);
    SE_StepDT(0.001);
    int                lb_size;
    osi3::LaneBoundary osi_lb;

    std::vector<int> lane_bound = {-1, 29, 30, 31, 4, 6, 8, 10, 32, 13, 15, 17, 19, 33, 34, 35, -1};

    for (size_t i = 0; i < lane_bound.size(); i++)
    {
        int lb_global_id = lane_bound[i];
        if (lb_global_id == -1)
        {
            continue;
        }
        const char* lb = SE_GetOSILaneBoundary(&lb_size, lb_global_id);
        osi_lb.ParseFromArray(lb, lb_size);

        EXPECT_EQ(osi_lb.id().value(), lb_global_id);
    }

    SE_Close();
}

class GetOSILaneBoundaryTests : public ::testing::TestWithParam<std::tuple<int, int>>
{
};
// inp:  excisting lane boundary global id
// expected: size of osi lane boundary message = 0

TEST_P(GetOSILaneBoundaryTests, lane_boundary_id_not_existing)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/full_e6mini.xosc";
    const char* Scenario_file = scenario_file.c_str();

    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);
    SE_StepDT(0.001);
    int lb_size = 0;

    const char* lb = SE_GetOSILaneBoundary(&lb_size, std::get<0>(GetParam()));

    EXPECT_EQ(lb_size, std::get<1>(GetParam()));
    EXPECT_EQ(lb, nullptr);

    SE_Close();
}

INSTANTIATE_TEST_SUITE_P(EsminiAPITests, GetOSILaneBoundaryTests, ::testing::Values(std::make_tuple(36, 0), std::make_tuple(-36, 0)));

class OSIFileAPITest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        directory_ = fs::current_path();
        scenario_  = "../../../resources/xosc/cut-in_simple.xosc";
        for (const auto* filename : {"gt.osi", "tc.osi", "gt_ignored.osi", "tc_ignored.osi", "gt_my_file.osi", "unused.osi", "invalid.osi"})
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
        ASSERT_FALSE(fs::exists("missing"));
    }

    void TearDown() override
    {
        SE_Close();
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

    void WaitForTrafficCommand(const fs::path& path)
    {
        SE_FlushOSIFile();
        for (int step = 0; step < 1000 && fs::file_size(path) == 0; ++step)
        {
            SE_StepDT(0.01);
            SE_FlushOSIFile();
        }
        EXPECT_GT(fs::file_size(path), 0u);
    }

    std::set<fs::path> existing_traces_;
    fs::path           directory_;
    std::string        scenario_;
};

class OSIFileOptionsAPITest : public OSIFileAPITest, public ::testing::WithParamInterface<std::tuple<int, int>>
{
};

TEST_F(OSIFileAPITest, ExplicitNamesCombineWithSuffixAndDisableBothMessages)
{
    ASSERT_EQ(SE_SetOption("disable_log"), 0);
    ASSERT_EQ(SE_Init(scenario_.c_str(), 0, 0, 0, 0), 0);
    SE_SetOSIFrequency(1);
    ASSERT_EQ(SE_SetOptionValue("osi_file_suffix", "ignored"), 0);
    ASSERT_EQ(SE_EnableOSIFileEx("gt.osi", "my_file", SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), 0);
    ASSERT_EQ(SE_EnableOSIFileEx("tc.osi", nullptr, SE_OSI_TRAFFIC_COMMAND, SE_TRACE_SINGLE_CHANNEL), 0);
    SE_StepDT(0.01);
    SE_FlushOSIFile();
    // Empty TrafficCommand messages are skipped; wait for a scenario action.
    WaitForTrafficCommand("tc.osi");

    // Explicit arguments replace previously configured options.
    ASSERT_TRUE(fs::exists("gt_my_file.osi"));
    ASSERT_TRUE(fs::exists("tc.osi"));
    const auto gt_size = fs::file_size("gt_my_file.osi");
    const auto tc_size = fs::file_size("tc.osi");
    EXPECT_GT(gt_size, 0u);
    EXPECT_GT(tc_size, 0u);
    EXPECT_FALSE(fs::exists("gt.osi"));
    EXPECT_FALSE(fs::exists("gt_ignored.osi"));
    EXPECT_FALSE(fs::exists("tc_ignored.osi"));

    // Disabling must close TC as well as GT, not merely stop one message type.
    SE_DisableOSIFiles();
    SE_StepDT(0.01);
    SE_FlushOSIFile();
    EXPECT_EQ(fs::file_size("gt_my_file.osi"), gt_size);
    EXPECT_EQ(fs::file_size("tc.osi"), tc_size);
}

TEST_F(OSIFileAPITest, SelectiveDisableLeavesOtherMessageWritable)
{
    // Exercise both directions: closing GT leaves TC writable, and closing TC leaves GT writable.
    for (const auto selected : {SE_OSI_GROUND_TRUTH, SE_OSI_TRAFFIC_COMMAND})
    {
        ASSERT_EQ(SE_SetOption("disable_log"), 0);
        ASSERT_EQ(SE_Init(scenario_.c_str(), 0, 0, 0, 0), 0);
        SE_SetOSIFrequency(1);
        const auto  other         = selected == SE_OSI_GROUND_TRUTH ? SE_OSI_TRAFFIC_COMMAND : SE_OSI_GROUND_TRUTH;
        const char* selected_file = selected == SE_OSI_GROUND_TRUTH ? "gt.osi" : "tc.osi";
        const char* other_file    = other == SE_OSI_GROUND_TRUTH ? "gt.osi" : "tc.osi";
        ASSERT_EQ(SE_EnableOSIFileEx(selected_file, nullptr, selected, SE_TRACE_SINGLE_CHANNEL), 0);
        ASSERT_EQ(SE_EnableOSIFileEx(other_file, nullptr, other, SE_TRACE_SINGLE_CHANNEL), 0);
        SE_StepDT(0.01);
        ASSERT_EQ(SE_FlushOSIFileEx(selected, SE_TRACE_SINGLE_CHANNEL), 0);
        ASSERT_EQ(SE_FlushOSIFileEx(other, SE_TRACE_SINGLE_CHANNEL), 0);
        ASSERT_GT(fs::file_size("gt.osi"), 0u);
        const auto other_size = fs::file_size(other_file);

        ASSERT_EQ(SE_DisableOSIFileEx(selected, SE_TRACE_SINGLE_CHANNEL), 0);
        const auto selected_size = fs::file_size(selected_file);
        EXPECT_EQ(SE_DisableOSIFileEx(selected, SE_TRACE_SINGLE_CHANNEL), 0);
        EXPECT_EQ(SE_FlushOSIFileEx(selected, SE_TRACE_SINGLE_CHANNEL), -1);
        // TC grows only when an action starts, not on every simulation step.
        for (int step = 0; step < 1000 && fs::file_size(other_file) == other_size; ++step)
        {
            SE_StepDT(0.01);
            ASSERT_EQ(SE_FlushOSIFileEx(other, SE_TRACE_SINGLE_CHANNEL), 0);
        }
        EXPECT_EQ(fs::file_size(selected_file), selected_size);
        EXPECT_GT(fs::file_size(other_file), other_size);
        ASSERT_EQ(SE_DisableOSIFileEx(other, SE_TRACE_SINGLE_CHANNEL), 0);
        SE_Close();
    }
}

TEST_F(OSIFileAPITest, NullAndEmptySuffixClearPreviousSuffix)
{
    for (const bool initialize_first : {false, true})
    {
        for (const char* suffix : {static_cast<const char*>(nullptr), ""})
        {
            ASSERT_EQ(SE_SetOption("disable_log"), 0);
            if (initialize_first)
            {
                ASSERT_EQ(SE_Init(scenario_.c_str(), 0, 0, 0, 0), 0);
            }
            ASSERT_EQ(SE_SetOptionValue("osi_file_suffix", "ignored"), 0);
            ASSERT_EQ(SE_SetOptionValue("osi_tc_file_suffix", "ignored"), 0);
            ASSERT_EQ(SE_EnableOSIFileEx("gt.osi", suffix, SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), 0);
            ASSERT_EQ(SE_EnableOSIFileEx("tc.osi", suffix, SE_OSI_TRAFFIC_COMMAND, SE_TRACE_SINGLE_CHANNEL), 0);
            if (!initialize_first)
            {
                ASSERT_EQ(SE_Init(scenario_.c_str(), 0, 0, 0, 0), 0);
            }
            SE_SetOSIFrequency(1);
            SE_StepDT(0.01);
            WaitForTrafficCommand("tc.osi");
            SE_DisableOSIFiles();
            EXPECT_GT(fs::file_size("gt.osi"), 0u);
            EXPECT_GT(fs::file_size("tc.osi"), 0u);
            EXPECT_FALSE(fs::exists("gt_ignored.osi"));
            EXPECT_FALSE(fs::exists("tc_ignored.osi"));
            SE_Close();
        }
    }
}

TEST_F(OSIFileAPITest, InvalidSelectiveRequestsLeaveFilesOpen)
{
    EXPECT_EQ(SE_DisableOSIFileEx(SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), 0);
    EXPECT_EQ(SE_FlushOSIFileEx(SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), -1);
    ASSERT_EQ(SE_SetOption("disable_log"), 0);
    ASSERT_EQ(SE_Init(scenario_.c_str(), 0, 0, 0, 0), 0);
    SE_SetOSIFrequency(1);
    ASSERT_EQ(SE_EnableOSIFileEx("gt.osi", nullptr, SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), 0);
    ASSERT_EQ(SE_EnableOSIFileEx("tc.osi", nullptr, SE_OSI_TRAFFIC_COMMAND, SE_TRACE_SINGLE_CHANNEL), 0);
    EXPECT_EQ(SE_DisableOSIFileEx(static_cast<SE_OSITraceMessage>(-1), SE_TRACE_SINGLE_CHANNEL), -1);
    EXPECT_EQ(SE_FlushOSIFileEx(static_cast<SE_OSITraceMessage>(-1), SE_TRACE_SINGLE_CHANNEL), -1);

    // Rejected requests must not close either of the valid single-channel files.
    SE_StepDT(0.01);
    EXPECT_EQ(SE_FlushOSIFileEx(SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), 0);
    EXPECT_EQ(SE_FlushOSIFileEx(SE_OSI_TRAFFIC_COMMAND, SE_TRACE_SINGLE_CHANNEL), 0);
}

TEST_F(OSIFileAPITest, SuffixAndDefaultNamesUseSelectedMessage)
{
    ASSERT_EQ(SE_SetOption("disable_log"), 0);
    ASSERT_EQ(SE_Init(scenario_.c_str(), 0, 0, 0, 0), 0);
    SE_SetOSIFrequency(1);
    ASSERT_EQ(SE_SetOptionValue("osi_file", "unused.osi"), 0);
    ASSERT_EQ(SE_EnableOSIFileEx(nullptr, "custom", SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), 0);
    ASSERT_EQ(SE_EnableOSIFileEx("", "", SE_OSI_TRAFFIC_COMMAND, SE_TRACE_SINGLE_CHANNEL), 0);
    SE_StepDT(0.01);
    for (const auto& path : GetTraces())
    {
        if (path.filename().string().find("_tc_") != std::string::npos)
        {
            WaitForTrafficCommand(path);
        }
    }
    SE_DisableOSIFiles();

    // Closing replaces the frame-count placeholder while retaining the message tag and suffix.
    const auto traces = GetTraces();
    ASSERT_EQ(traces.size(), 2u);
    for (const auto& path : traces)
    {
        const bool        gt = path.filename().string().find("_gt_") != std::string::npos;
        const std::string pattern =
            gt ? "[0-9]{8}T[0-9]{6}Z_gt_[0-9]+_[0-9]+_[1-9][0-9]*_custom\\.osi" : "[0-9]{8}T[0-9]{6}Z_tc_[0-9]+_[0-9]+_[1-9][0-9]*\\.osi";
        EXPECT_TRUE(std::regex_match(path.filename().string(), std::regex(pattern)));
        EXPECT_GT(fs::file_size(path), 0u);
    }
}

TEST_F(OSIFileAPITest, InvalidRequestsDoNotCreateFiles)
{
    ASSERT_EQ(SE_SetOption("disable_log"), 0);
    ASSERT_EQ(SE_Init(scenario_.c_str(), 0, 0, 0, 0), 0);
    EXPECT_EQ(SE_EnableOSIFileEx("invalid.osi", nullptr, static_cast<SE_OSITraceMessage>(-1), SE_TRACE_SINGLE_CHANNEL), -1);
    EXPECT_THROW(SE_EnableOSIFileEx("missing/trace.osi", nullptr, SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), std::runtime_error);
    EXPECT_FALSE(fs::exists("invalid.osi"));
    EXPECT_FALSE(fs::exists("missing/trace.osi"));
}

TEST_F(OSIFileAPITest, ConfigureBothMessagesBeforeInitialization)
{
    ASSERT_EQ(SE_SetOption("disable_log"), 0);
    ASSERT_EQ(SE_EnableOSIFileEx("unused.osi", "ignored", SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), 0);
    // Updating the arguments replaces both earlier options.
    ASSERT_EQ(SE_EnableOSIFileEx("./", "custom", SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), 0);
    ASSERT_EQ(SE_EnableOSIFileEx("tc.osi", nullptr, SE_OSI_TRAFFIC_COMMAND, SE_TRACE_SINGLE_CHANNEL), 0);
    EXPECT_FALSE(fs::exists("tc.osi"));
    ASSERT_EQ(SE_Init(scenario_.c_str(), 0, 0, 0, 0), 0);
    SE_StepDT(0.01);
    WaitForTrafficCommand("tc.osi");
    SE_DisableOSIFiles();
    ASSERT_TRUE(fs::exists("tc.osi"));
    EXPECT_GT(fs::file_size("tc.osi"), 0u);
    EXPECT_FALSE(fs::exists("unused.osi"));
    auto traces = GetTraces();
    for (auto it = traces.begin(); it != traces.end();)
    {
        if (it->filename() == "tc.osi")
        {
            it = traces.erase(it);
        }
        else
        {
            ++it;
        }
    }
    ASSERT_EQ(traces.size(), 1u);
    EXPECT_TRUE(std::regex_match(traces[0].filename().string(), std::regex("[0-9]{8}T[0-9]{6}Z_gt_[0-9]+_[0-9]+_[1-9][0-9]*_custom\\.osi")));
    EXPECT_GT(fs::file_size(traces[0]), 0u);
}

TEST_F(OSIFileAPITest, CancelPendingMessageBeforeInitialization)
{
    ASSERT_EQ(SE_SetOption("disable_log"), 0);
    ASSERT_EQ(SE_EnableOSIFileEx("gt.osi", nullptr, SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), 0);
    ASSERT_EQ(SE_EnableOSIFileEx("tc.osi", nullptr, SE_OSI_TRAFFIC_COMMAND, SE_TRACE_SINGLE_CHANNEL), 0);
    ASSERT_EQ(SE_DisableOSIFileEx(SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), 0);
    ASSERT_EQ(SE_Init(scenario_.c_str(), 0, 0, 0, 0), 0);
    SE_StepDT(0.01);
    WaitForTrafficCommand("tc.osi");
    SE_DisableOSIFiles();
    EXPECT_FALSE(fs::exists("gt.osi"));
    ASSERT_TRUE(fs::exists("tc.osi"));
    EXPECT_GT(fs::file_size("tc.osi"), 0u);
}

TEST_F(OSIFileAPITest, DeferredOpenFailureFailsInitialization)
{
    ASSERT_EQ(SE_SetOption("disable_log"), 0);
    ASSERT_EQ(SE_EnableOSIFileEx("missing/trace.osi", nullptr, SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL), 0);
    EXPECT_EQ(SE_Init(scenario_.c_str(), 0, 0, 0, 0), -1);
}

TEST_P(OSIFileOptionsAPITest, FilenameCombinations)
{
    // File: absent, bare, explicit.
    // Suffix: absent, bare, empty, named.
    const int file_mode   = std::get<0>(GetParam());
    const int suffix_mode = std::get<1>(GetParam());
    ASSERT_EQ(SE_SetOption("disable_log"), 0);
    if (file_mode != 0)
    {
        SE_EnableOSIFile(file_mode == 2 ? "gt.osi" : nullptr);
    }
    if (suffix_mode == 1)
    {
        ASSERT_EQ(SE_SetOption("osi_file_suffix"), 0);
    }
    else if (suffix_mode >= 2)
    {
        ASSERT_EQ(SE_SetOptionValue("osi_file_suffix", suffix_mode == 2 ? "" : "my_file"), 0);
    }
    ASSERT_EQ(SE_Init(scenario_.c_str(), 0, 0, 0, 0), 0);
    SE_StepDT(0.01);
    SE_StepDT(0.01);
    SE_Close();

    const auto traces = GetTraces();
    // No OSI file
    if (file_mode == 0 && suffix_mode == 0)
    {
        EXPECT_TRUE(traces.empty());
        return;
    }

    ASSERT_EQ(traces.size(), 1u);
    EXPECT_GT(fs::file_size(traces[0]), 0u);
    const std::string suffix = suffix_mode == 3 ? "_my_file" : "";
    if (file_mode == 2)
    {
        EXPECT_EQ(traces[0].filename().string(), "gt" + suffix + ".osi");
    }
    else
    {
        // Ensure filename follows <timestamp>_<type>_<osi-version>_<protobuf-version>_<number-of-frames>_<custom-trace-name>.osi
        EXPECT_TRUE(std::regex_match(traces[0].filename().string(), std::regex("[0-9]{8}T[0-9]{6}Z_gt_[0-9]+_[0-9]+_3" + suffix + "\\.osi")));
    }
}

// Note: run specific permutation with e.g: ./ScenarioEngineDll_test --gtest_filter="OSIFileOptionsAPI/OSIFileOptionsAPITest.FilenameCombinations/0"
// File: 0=absent, 1=bare, 2=explicit; suffix: 0=absent, 1=bare, 2=empty, 3=named with all 12 permutations (0,0) -> (0,1) ... (3,4)
INSTANTIATE_TEST_SUITE_P(OSIFileOptionsAPI, OSIFileOptionsAPITest, ::testing::Combine(::testing::Range(0, 3), ::testing::Range(0, 4)));

TEST(OSIFile, writeosifile_two_step)
{
    std::string    scenario_file = "../../../resources/xosc/cut-in.xosc";
    const char*    Scenario_file = scenario_file.c_str();
    std::streamoff file_size1, file_size2;

    SE_EnableOSIFile("ground_truth.osi");
    SE_Init(Scenario_file, 0, 0, 0, 0);
    SE_SetOSIFrequency(1);

    SE_StepDT(0.001);
    SE_FlushOSIFile();

    std::ifstream in_file("ground_truth.osi", std::ios::binary);
    in_file.seekg(0, std::ios::end);
    file_size1 = in_file.tellg();
    // std::cout <<"Size of the file at first step "<< file_size1 << " bytes" << std::endl;

    SE_StepDT(0.001);
    SE_FlushOSIFile();

    in_file.seekg(0, std::ios::end);
    file_size2 = in_file.tellg();
    // std::cout <<"Size of the file at second step "<< file_size2 << " bytes" << std::endl;

    SE_Close();
    SE_DisableOSIFile();

    EXPECT_LT(file_size1, file_size2);
    EXPECT_GT(file_size1, file_size2 - file_size1);  // first package larger since including static stuff
}

typedef struct
{
    double length;
    double width;
    double height;
    double centerOffsetX;
    double centerOffsetY;
    double centerOffsetZ;
} bounding_box;

class GetGroundTruthTests : public ::testing::TestWithParam<std::tuple<std::string, int, int, bounding_box, std::string>>
{
};
// inp: nto excisting lane boundary global id
// expected: size of osi lane boundary message = 0

TEST_P(GetGroundTruthTests, receive_GroundTruth)
{
    std::string       scenario_file = std::get<0>(GetParam());
    const char*       Scenario_file = scenario_file.c_str();
    int               sv_size       = 0;
    osi3::GroundTruth osi_gt;

    SE_ClearPaths();
    SE_Init(Scenario_file, 0, 0, 0, 0);

    // SE_OSIFileOpen(0);

    SE_StepDT(0.001);

    const char* sv = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(sv, sv_size);

    int n_lanes = osi_gt.lane_size();

    int n_objects = osi_gt.mutable_moving_object()->size();

    int ego_index = 0;  // ego vehicle are always first in tested scenarios

    double      ego_length    = osi_gt.mutable_moving_object(ego_index)->mutable_base()->mutable_dimension()->length();
    double      ego_width     = osi_gt.mutable_moving_object(ego_index)->mutable_base()->mutable_dimension()->width();
    double      ego_height    = osi_gt.mutable_moving_object(ego_index)->mutable_base()->mutable_dimension()->height();
    double      ego_xoffset   = osi_gt.mutable_moving_object(ego_index)->mutable_vehicle_attributes()->mutable_bbcenter_to_rear()->x();
    double      ego_yoffset   = osi_gt.mutable_moving_object(ego_index)->mutable_vehicle_attributes()->mutable_bbcenter_to_rear()->y();
    double      ego_zoffset   = osi_gt.mutable_moving_object(ego_index)->mutable_vehicle_attributes()->mutable_bbcenter_to_rear()->z();
    std::string map_reference = osi_gt.map_reference();

    EXPECT_EQ(n_lanes, std::get<1>(GetParam()));
    EXPECT_EQ(n_objects, std::get<2>(GetParam()));
    EXPECT_NEAR(ego_length, std::get<3>(GetParam()).length, 1e-5);
    EXPECT_NEAR(ego_width, std::get<3>(GetParam()).width, 1e-5);
    EXPECT_NEAR(ego_height, std::get<3>(GetParam()).height, 1e-5);
    EXPECT_NEAR(ego_xoffset, std::get<3>(GetParam()).centerOffsetX, 1e-5);
    EXPECT_NEAR(ego_yoffset, std::get<3>(GetParam()).centerOffsetY, 1e-5);
    EXPECT_NEAR(ego_zoffset, std::get<3>(GetParam()).centerOffsetZ, 1e-5);
    EXPECT_EQ(map_reference, std::get<4>(GetParam()));

    SE_Close();
}

INSTANTIATE_TEST_SUITE_P(EsminiAPITests,
                         GetGroundTruthTests,
                         ::testing::Values(std::make_tuple("../../../resources/xosc/cut-in.xosc",
                                                           14,
                                                           2,
                                                           bounding_box{5.04, 2.0, 1.5, -1.4, 0.0, -0.35},
                                                           "+proj=tmerc +lat_0=50.1109000000000 +lon_0=8.6821000000000"),
                                           std::make_tuple("../../../resources/xosc/straight_500m.xosc",
                                                           6,
                                                           2,
                                                           bounding_box{5.0, 2.0, 1.8, -1.4, 0.0, -0.5},
                                                           "+proj=tmerc +lat_0=50.1109000000000 +lon_0=8.6821000000000"),
                                           std::make_tuple("../../../resources/xosc/highway_merge.xosc",
                                                           33,
                                                           6,
                                                           bounding_box{5.04, 2.0, 1.5, -1.4, 0.0, -0.35},
                                                           "+proj=tmerc +lat_0=50.1109000000000 +lon_0=8.6821000000000")));
// scenario_file_name, number_of_lanes, number_of_objects, ego_bounding_box

TEST(GetGroundTruthTests, receive_GroundTruth_no_init)
{
    int               sv_size = 0;
    osi3::GroundTruth osi_gt;

    const char* sv = SE_GetOSIGroundTruth(&sv_size);

    EXPECT_EQ(sv_size, 0);
    EXPECT_EQ(sv, nullptr);
}

TEST(GroundTruthTests, check_GroundTruth_including_init_state)
{
    const osi3::GroundTruth* osi_gt_ptr;
    osi3::GroundTruth        osi_gt;
    struct stat              fileStatus;
    double                   seconds       = 0.0, obj_x, obj_y, obj_z;
    double                   x_vals[]      = {51.400, 51.600, 51.800};
    double                   time_stamps[] = {0.00, 0.01, 0.02};

    SE_EnableOSIFile("gt.osi");
    ASSERT_EQ(SE_Init("../../../resources/xosc/cut-in_simple.xosc", 0, 0, 0, 0), 0);

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    ASSERT_EQ(osi_gt_ptr->moving_object().size(), 2);

    // Verify that osi host_vehicle_id is the global id of the ego car in the scenario
    EXPECT_EQ(osi_gt_ptr->moving_object(0).source_reference(0).identifier(0), "entity_id:0");
    EXPECT_EQ(osi_gt_ptr->moving_object(0).source_reference(0).identifier(2), "entity_name:Ego");
    EXPECT_EQ(osi_gt_ptr->moving_object(0).id().value(), osi_gt_ptr->host_vehicle_id().value());

    // verify model_reference and source_reference are populated from the ,xosc file
    ASSERT_EQ(osi_gt_ptr->moving_object(1).model_reference(), "../../../resources/models/car_red.osgb");
    ASSERT_EQ(osi_gt_ptr->moving_object(1).source_reference_size(), 1);
    ASSERT_NE(osi_gt_ptr->moving_object(1).source_reference(0).type().size(), 0);
    EXPECT_EQ(osi_gt_ptr->moving_object(1).source_reference(0).type(), "net.asam.openscenario");
#ifdef _USE_PROJ
    ASSERT_EQ(osi_gt_ptr->moving_object(1).source_reference(0).identifier_size(), 6);
    EXPECT_EQ(osi_gt_ptr->moving_object(1).source_reference(0).identifier(5), "geo_pos:50.110914,8.682519");
#else
    ASSERT_EQ(osi_gt_ptr->moving_object(1).source_reference(0).identifier_size(), 5);
#endif  //  _USE_PROJ
    EXPECT_EQ(osi_gt_ptr->moving_object(1).source_reference(0).identifier(0), "model_year:2019");
    EXPECT_EQ(osi_gt_ptr->moving_object(1).source_reference(0).identifier(1), "make:esmini_car");
    EXPECT_EQ(osi_gt_ptr->moving_object(1).source_reference(0).identifier(2), "entity_id:1");
    EXPECT_EQ(osi_gt_ptr->moving_object(1).source_reference(0).identifier(3), "entity_type:Vehicle");
    EXPECT_EQ(osi_gt_ptr->moving_object(1).source_reference(0).identifier(4), "entity_name:OverTaker");

    // verify color populated from the color property
    ASSERT_EQ(osi_gt_ptr->moving_object(0).has_color_description(), true);
    ASSERT_EQ(osi_gt_ptr->moving_object(0).color_description().has_rgb(), true);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).color_description().rgb().red(), 0.9490, 1E-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).color_description().rgb().green(), 0.9490, 1E-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).color_description().rgb().blue(), 0.9490, 1E-3);

    ASSERT_EQ(osi_gt_ptr->moving_object(1).has_color_description(), true);
    ASSERT_EQ(osi_gt_ptr->moving_object(1).color_description().has_rgb(), true);
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).color_description().rgb().red(), 0.6667, 1E-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).color_description().rgb().green(), 0.0196, 1E-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).color_description().rgb().blue(), 0.0313, 1E-3);

    for (int i = 0; i < 3; i++)
    {
        EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);
        seconds = static_cast<double>(osi_gt_ptr->timestamp().seconds()) + 1E-9 * static_cast<double>(osi_gt_ptr->timestamp().nanos());
        EXPECT_NEAR(seconds, time_stamps[i], 1E-5);
        obj_x = osi_gt_ptr->moving_object(0).base().position().x();
        obj_y = osi_gt_ptr->moving_object(0).base().position().y();
        obj_z = osi_gt_ptr->moving_object(0).base().position().z();
        EXPECT_NEAR(obj_x, x_vals[i], 1E-5);
        EXPECT_NEAR(obj_y, -1.535, 1E-5);
        EXPECT_NEAR(obj_z, 0.75, 1E-5);
        EXPECT_NEAR(osi_gt_ptr->moving_object(0).vehicle_attributes().bbcenter_to_rear().z(), -0.35, 1E-5);

        if (i < 2)  // skip step of the last round
        {
            SE_StepDT(0.01);
        }
    }

    SE_Close();
    SE_DisableOSIFile();

    ASSERT_EQ(stat("gt.osi", &fileStatus), 0);
    EXPECT_EQ(fileStatus.st_size, 10201);

    // Read OSI file
    FILE* file = FileOpen("gt.osi", "rb");
    ASSERT_NE(file, nullptr);

    const int max_msg_size = 10000;
    int       msg_size;
    char      msg_buf[max_msg_size] = {};

    for (int i = 0; i < 3; i++)
    {
        ASSERT_EQ(fread(reinterpret_cast<char*>(&msg_size), 1, sizeof(msg_size), file), sizeof(msg_size));

        ASSERT_LE(msg_size, max_msg_size);
        EXPECT_EQ(fread(msg_buf, 1, static_cast<size_t>(msg_size), file), msg_size);
        osi_gt.ParseFromArray(msg_buf, msg_size);

        EXPECT_EQ(osi_gt.mutable_moving_object()->size(), 2);
        seconds = static_cast<double>(osi_gt.mutable_timestamp()->seconds()) + 1E-9 * static_cast<double>(osi_gt.mutable_timestamp()->nanos());
        EXPECT_NEAR(seconds, time_stamps[i], 1E-5);
        if (i == 0)
        {
            EXPECT_EQ(osi_gt.version().version_major(), 3);
            EXPECT_EQ(osi_gt.version().version_minor(), 5);
            EXPECT_EQ(osi_gt.version().version_patch(), 0);
            EXPECT_EQ(osi_gt.host_vehicle_id().value(), osi_gt.mutable_moving_object(0)->id().value());
        }
        obj_x = osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->x();
        obj_y = osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->y();
        obj_z = osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->z();
        EXPECT_NEAR(obj_x, x_vals[i], 1E-5);
        EXPECT_NEAR(obj_y, -1.535, 1E-5);
        EXPECT_NEAR(obj_z, 0.75, 1E-5);
    }

    fclose(file);
}

TEST(GroundTruthTests, check_frequency_implicit)
{
    const osi3::GroundTruth* osi_gt_ptr;
    osi3::GroundTruth        osi_gt;
    struct stat              fileStatus;
    double                   seconds       = 0.0, obj_x, obj_y, obj_z;
    double                   x_vals[]      = {51.400, 51.800, 52.200};
    double                   time_stamps[] = {0.00, 0.02, 0.04};

    SE_EnableOSIFile("gt_implicit.osi");
    SE_SetOSIFrequency(2);
    ASSERT_EQ(SE_Init("../../../resources/xosc/cut-in_simple.xosc", 0, 0, 0, 0), 0);

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    for (int i = 0; i < 6; i++)
    {
        // Read OSI message, should be identical every two pair of frames - i/2 will result in 0, 0, 1, 1, 2, 2 and so on
        EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);
        seconds = static_cast<double>(osi_gt_ptr->timestamp().seconds()) + 1E-9 * static_cast<double>(osi_gt_ptr->timestamp().nanos());
        EXPECT_NEAR(seconds, time_stamps[i / 2], 1E-5);
        obj_x = osi_gt_ptr->moving_object(0).base().position().x();
        obj_y = osi_gt_ptr->moving_object(0).base().position().y();
        obj_z = osi_gt_ptr->moving_object(0).base().position().z();
        EXPECT_NEAR(obj_x, x_vals[i / 2], 1E-5);
        EXPECT_NEAR(obj_y, -1.535, 1E-5);
        EXPECT_NEAR(obj_z, 0.75, 1E-5);
        EXPECT_NEAR(osi_gt_ptr->moving_object(0).vehicle_attributes().bbcenter_to_rear().z(), -0.35, 1E-5);

        if (i < 5)  // skip step of the last round
        {
            SE_StepDT(0.01);
        }
    }

    SE_DisableOSIFile();
    SE_Close();

    ASSERT_EQ(stat("gt_implicit.osi", &fileStatus), 0);
    EXPECT_EQ(fileStatus.st_size, 10192);

    // Read OSI file
    FILE* file = FileOpen("gt_implicit.osi", "rb");
    ASSERT_NE(file, nullptr);

    const int max_msg_size = 10000;
    int       msg_size;
    char      msg_buf[max_msg_size] = {};

    for (int i = 0; i < 3; i++)
    {
        ASSERT_EQ(fread(reinterpret_cast<char*>(&msg_size), 1, sizeof(msg_size), file), sizeof(msg_size));

        ASSERT_LE(msg_size, max_msg_size);
        EXPECT_EQ(fread(msg_buf, 1, static_cast<size_t>(msg_size), file), msg_size);
        osi_gt.ParseFromArray(msg_buf, msg_size);

        EXPECT_EQ(osi_gt.mutable_moving_object()->size(), 2);
        seconds = static_cast<double>(osi_gt.mutable_timestamp()->seconds()) + 1E-9 * static_cast<double>(osi_gt.mutable_timestamp()->nanos());
        EXPECT_NEAR(seconds, time_stamps[i], 1E-5);
        obj_x = osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->x();
        obj_y = osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->y();
        obj_z = osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->z();
        EXPECT_NEAR(obj_x, x_vals[i], 1E-5);
        EXPECT_NEAR(obj_y, -1.535, 1E-5);
        EXPECT_NEAR(obj_z, 0.75, 1E-5);
    }

    fclose(file);
}

TEST(GroundTruthTests, check_frequency_explicit)
{
    const osi3::GroundTruth* osi_gt_ptr;
    osi3::GroundTruth        osi_gt;
    struct stat              fileStatus;
    double                   seconds       = 0.0, obj_x, obj_y, obj_z;
    double                   x_vals[]      = {51.400, 51.800, 52.200};
    double                   time_stamps[] = {0.00, 0.02, 0.04};

    const char* args[] = {"--osc", "../../../resources/xosc/cut-in_simple.xosc", "--headless", "--osi_file", "gt_explicit.osi", "--osi_freq", "2"};

    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    for (int i = 0; i < 6; i++)
    {
        // Read OSI message, should be identical every two pair of frames - i/2 will result in 0, 0, 1, 1, 2, 2 and so on
        EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);
        seconds = static_cast<double>(osi_gt_ptr->timestamp().seconds()) + 1E-9 * static_cast<double>(osi_gt_ptr->timestamp().nanos());
        EXPECT_NEAR(seconds, time_stamps[i / 2], 1E-5);
        obj_x = osi_gt_ptr->moving_object(0).base().position().x();
        obj_y = osi_gt_ptr->moving_object(0).base().position().y();
        obj_z = osi_gt_ptr->moving_object(0).base().position().z();
        EXPECT_NEAR(obj_x, x_vals[i / 2], 1E-5);
        EXPECT_NEAR(obj_y, -1.535, 1E-5);
        EXPECT_NEAR(obj_z, 0.75, 1E-5);
        EXPECT_NEAR(osi_gt_ptr->moving_object(0).vehicle_attributes().bbcenter_to_rear().z(), -0.35, 1E-5);

        if (i < 5)  // skip step of the last round
        {
            SE_StepDT(0.01);
        }
    }

    SE_Close();

    ASSERT_EQ(stat("gt_explicit.osi", &fileStatus), 0);
    EXPECT_EQ(fileStatus.st_size, 10192);

    // Read OSI file
    FILE* file = FileOpen("gt_explicit.osi", "rb");
    ASSERT_NE(file, nullptr);

    const int max_msg_size = 10000;
    int       msg_size;
    char      msg_buf[max_msg_size] = {};

    for (int i = 0; i < 3; i++)
    {
        ASSERT_EQ(fread(reinterpret_cast<char*>(&msg_size), 1, sizeof(msg_size), file), sizeof(msg_size));

        // Read OSI message
        ASSERT_LE(msg_size, max_msg_size);
        EXPECT_EQ(fread(msg_buf, 1, static_cast<size_t>(msg_size), file), msg_size);
        osi_gt.ParseFromArray(msg_buf, msg_size);

        EXPECT_EQ(osi_gt.mutable_moving_object()->size(), 2);
        seconds = static_cast<double>(osi_gt.mutable_timestamp()->seconds()) + 1E-9 * static_cast<double>(osi_gt.mutable_timestamp()->nanos());
        EXPECT_NEAR(seconds, time_stamps[i], 1E-5);
        obj_x = osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->x();
        obj_y = osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->y();
        obj_z = osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->z();
        EXPECT_NEAR(obj_x, x_vals[i], 1E-5);
        EXPECT_NEAR(obj_y, -1.535, 1E-5);
        EXPECT_NEAR(obj_z, 0.75, 1E-5);
    }

    fclose(file);
}

TEST(GroundTruthTests, check_frequency_change)
{
    const osi3::GroundTruth* osi_gt_ptr;
    osi3::GroundTruth        osi_gt;
    double                   seconds       = 0.0, obj_x, obj_y, obj_z;
    double                   x_vals[]      = {51.400, 51.400, 51.800, 51.800, 52.200};
    double                   time_stamps[] = {0.00, 0.00, 0.02, 0.02, 0.04};

    SE_SetOSIFrequency(3);
    ASSERT_EQ(SE_Init("../../../resources/xosc/cut-in_simple.xosc", 0, 0, 0, 0), 0);

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    for (int i = 0; i < 5; i++)
    {
        if (i == 1)
        {
            SE_SetOSIFrequency(2);
        }
        // Read OSI message, should be identical every two pair of frames - i/2 will result in 0, 0, 1, 1, 2, 2 and so on
        EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);
        seconds = static_cast<double>(osi_gt_ptr->timestamp().seconds()) + 1E-9 * static_cast<double>(osi_gt_ptr->timestamp().nanos());
        EXPECT_NEAR(seconds, time_stamps[i], 1E-5);
        obj_x = osi_gt_ptr->moving_object(0).base().position().x();
        obj_y = osi_gt_ptr->moving_object(0).base().position().y();
        obj_z = osi_gt_ptr->moving_object(0).base().position().z();
        EXPECT_NEAR(obj_x, x_vals[i], 1E-5);
        EXPECT_NEAR(obj_y, -1.535, 1E-5);
        EXPECT_NEAR(obj_z, 0.75, 1E-5);
        EXPECT_NEAR(osi_gt_ptr->moving_object(0).vehicle_attributes().bbcenter_to_rear().z(), -0.35, 1E-5);

        if (i < 5)  // skip step of the last round
        {
            SE_StepDT(0.01);
        }
    }

    SE_DisableOSIFile();
    SE_Close();
}

TEST(GroundTruthTests, check_teleport_not_affecting_vel_and_acc)
{
    const osi3::GroundTruth* osi_gt_ptr;
    osi3::GroundTruth        osi_gt;
    double                   seconds = 0.0;

    const char* args[] = {"--osc",
                          "../../../EnvironmentSimulator/Unittest/xosc/sudden_teleport.xosc",
                          "--headless",
                          "--osi_file",
                          "gt_sudden_teleport.osi"};

    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    // Read OSI message, should be identical every two pair of frames - i/2 will result in 0, 0, 1, 1, 2, 2 and so on
    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 1);
    seconds = static_cast<double>(osi_gt_ptr->timestamp().seconds()) + 1E-9 * static_cast<double>(osi_gt_ptr->timestamp().nanos());
    EXPECT_NEAR(seconds, 0.0, 1e-5);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().position().x(), 21.4, 1e-5);  // OSI center is center of entity bounding box
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().velocity().x(), 10.0, 1e-5);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().acceleration().x(), 0.0, 1e-5);

    while (SE_GetSimulationTime() < 1.5 - SMALL_NUMBER)
    {
        SE_StepDT(0.1);
        EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().velocity().x(), 10.0, 1e-5);
        EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().acceleration().x(), 0.0, 1e-5);
    }

    SE_Close();
}

TEST(GroundTruthTests, check_update_osi_ground_truth_api)
{
    const osi3::GroundTruth* osi_gt_ptr;
    struct stat              fileStatus;

    SE_EnableOSIFile("gt_static_dynamic.osi");
    ASSERT_EQ(SE_Init("../../../resources/xosc/cut-in_simple.xosc", 0, 0, 0, 0), 0);

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    EXPECT_EQ(osi_gt_ptr->lane_boundary_size(), 7);
    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_StepDT(0.01);

    EXPECT_EQ(osi_gt_ptr->lane_boundary_size(), 0);
    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_SetOSIStaticReportMode(SE_OSIStaticReportMode::API);
    SE_StepDT(0.01);

    EXPECT_EQ(osi_gt_ptr->lane_boundary_size(), 7);
    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_SetOSIStaticReportMode(SE_OSIStaticReportMode::DEFAULT);
    SE_StepDT(0.01);

    EXPECT_EQ(osi_gt_ptr->lane_boundary_size(), 0);
    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_Close();
    ASSERT_EQ(stat("gt_static_dynamic.osi", &fileStatus), 0);
    EXPECT_EQ(fileStatus.st_size, 11459);
}

TEST(GroundTruthTests, check_update_osi_ground_truth_api_and_log)
{
    const osi3::GroundTruth* osi_gt_ptr;
    struct stat              fileStatus;

    SE_EnableOSIFile("gt_static_dynamic.osi");
    ASSERT_EQ(SE_Init("../../../resources/xosc/cut-in_simple.xosc", 0, 0, 0, 0), 0);

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    EXPECT_EQ(osi_gt_ptr->lane_boundary_size(), 7);
    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_StepDT(0.01);

    EXPECT_EQ(osi_gt_ptr->lane_boundary_size(), 0);
    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_SetOSIStaticReportMode(SE_OSIStaticReportMode::API_AND_LOG);
    SE_StepDT(0.01);

    EXPECT_EQ(osi_gt_ptr->lane_boundary_size(), 7);
    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_SetOSIStaticReportMode(SE_OSIStaticReportMode::DEFAULT);
    SE_StepDT(0.01);

    EXPECT_EQ(osi_gt_ptr->lane_boundary_size(), 0);
    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_Close();
    ASSERT_EQ(stat("gt_static_dynamic.osi", &fileStatus), 0);
    EXPECT_EQ(fileStatus.st_size, 17954);
}

TEST(GroundTruthTests, check_update_gt_twice_same_frame)
{
    struct stat              fileStatus;
    const osi3::GroundTruth* osi_gt_ptr;

    SE_EnableOSIFile("gt_static_dynamic.osi");
    SE_SetOptionValue("osi_freq", "1");

    ASSERT_EQ(SE_Init("../../../resources/xosc/cut-in_simple.xosc", 0, 0, 0, 0), 0);  // Will update gt due to osi_freq > 0

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());  // Calls update to gt
    (void)osi_gt_ptr;

    SE_Close();
    ASSERT_EQ(stat("gt_static_dynamic.osi", &fileStatus), 0);
    EXPECT_EQ(fileStatus.st_size, 7676);
}

TEST(GroundTruthTests, check_update_osi_ground_truth_no_osi_file)
{
    const osi3::GroundTruth* osi_gt_ptr;

    ASSERT_EQ(SE_Init("../../../resources/xosc/cut-in_simple.xosc", 0, 0, 0, 0), 0);

    SE_SetOSIStaticReportMode(SE_OSIStaticReportMode::API);

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    EXPECT_EQ(osi_gt_ptr->lane_boundary_size(), 7);
    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_StepDT(0.01);

    EXPECT_EQ(osi_gt_ptr->lane_boundary_size(), 7);
    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_Close();
}

TEST(GroundTruthTests, osi_ground_truth_crop_bad_id)
{
    const osi3::GroundTruth* osi_gt_ptr;

    ASSERT_EQ(SE_Init("../../../resources/xosc/cut-in_simple.xosc", 0, 0, 0, 0), 0);
    SE_CropOSIDynamicGroundTruth(3, 100.0);  // Id doesn't exist in scenario

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 0);

    SE_Close();
}

TEST(GroundTruthTests, osi_ground_truth_crop)
{
    const osi3::GroundTruth* osi_gt_ptr;

    ASSERT_EQ(SE_Init("../../../resources/xosc/cut-in_simple.xosc", 0, 0, 0, 0), 0);
    SE_CropOSIDynamicGroundTruth(0, 30.0);

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_CropOSIDynamicGroundTruth(0, 5.0);
    SE_StepDT(0.01);

    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 1);

    SE_CropOSIDynamicGroundTruth(0, 0.0);
    SE_StepDT(0.01);

    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_Close();
}

TEST(GroundTruthTests, osi_ground_truth_crop_multiple_objects)
{
    const osi3::GroundTruth* osi_gt_ptr;

    ASSERT_EQ(SE_Init("../../../resources/xosc/lane_change_crest.xosc", 0, 0, 0, 0), 0);
    SE_CropOSIDynamicGroundTruth(0, 30.0);
    SE_CropOSIDynamicGroundTruth(1, 30.0);

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 3);

    SE_CropOSIDynamicGroundTruth(0, 0.0);
    SE_StepDT(0.01);

    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 2);

    SE_CropOSIDynamicGroundTruth(1, 0.0);
    SE_StepDT(0.01);

    EXPECT_EQ(osi_gt_ptr->moving_object().size(), 3);

    SE_Close();
}

TEST(GroundTruthTests, StationaryObjectSubtypeMapping)
{
    const osi3::GroundTruth* osi_gt_ptr;

    ASSERT_EQ(SE_Init("../../../resources/xosc/lane_change_crest.xosc", 0, 0, 0, 0), 0);

    osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    ASSERT_EQ(osi_gt_ptr->stationary_object_size(), 33);

    EXPECT_EQ(osi_gt_ptr->stationary_object(32).source_reference(0).identifier(1), "object_id:9");
    EXPECT_EQ(osi_gt_ptr->stationary_object(32).classification().type(),
              osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_DELINEATOR);

    SE_Close();
}

TEST(GetMiscObjFromGroundTruth, receive_miscobj)
{
    int               sv_size = 0;
    osi3::GroundTruth osi_gt;

    SE_Init("../../../EnvironmentSimulator/Unittest/xosc/miscobj_basic.xosc", 0, 0, 0, 0);

    SE_StepDT(0.001);

    const char* gt = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);

    int n_miscobjects = osi_gt.mutable_stationary_object()->size();

    ASSERT_EQ(n_miscobjects, 1);

    uint64_t                                   miscobj_id   = osi_gt.mutable_stationary_object(0)->mutable_id()->value();
    osi3::StationaryObject_Classification_Type miscobj_type = osi_gt.mutable_stationary_object(0)->mutable_classification()->type();

    double miscobj_length = osi_gt.mutable_stationary_object(0)->mutable_base()->mutable_dimension()->length();
    double miscobj_width  = osi_gt.mutable_stationary_object(0)->mutable_base()->mutable_dimension()->width();
    double miscobj_height = osi_gt.mutable_stationary_object(0)->mutable_base()->mutable_dimension()->height();

    double miscobj_x = osi_gt.mutable_stationary_object(0)->mutable_base()->mutable_position()->x();
    double miscobj_y = osi_gt.mutable_stationary_object(0)->mutable_base()->mutable_position()->y();
    double miscobj_z = osi_gt.mutable_stationary_object(0)->mutable_base()->mutable_position()->z();

    double miscobj_roll  = osi_gt.mutable_stationary_object(0)->mutable_base()->mutable_orientation()->roll();
    double miscobj_pitch = osi_gt.mutable_stationary_object(0)->mutable_base()->mutable_orientation()->pitch();
    double miscobj_yaw   = osi_gt.mutable_stationary_object(0)->mutable_base()->mutable_orientation()->yaw();

    EXPECT_EQ(miscobj_id, 15);

    EXPECT_EQ(miscobj_type, osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_BARRIER);

    EXPECT_EQ(miscobj_length, 200);
    EXPECT_EQ(miscobj_width, 1);
    EXPECT_EQ(miscobj_height, 4);

    EXPECT_EQ(miscobj_x, 110);
    EXPECT_EQ(miscobj_y, -10);
    EXPECT_EQ(miscobj_z, 2.0);  // adjusted to the road z

    // Angles in OSI should be in range [-PI, PI]
    EXPECT_NEAR(miscobj_roll, 0.2, 1e-3);   // Aligned to the road (so if road roll is 1.0 total roll will be 6.0)
    EXPECT_NEAR(miscobj_pitch, 0.0, 1e-3);  // Aligned to the road (so if road pitch is 1.0 total pitch will be 6.0)
    EXPECT_NEAR(miscobj_yaw, -0.05, 1e-3);

    SE_Close();
}

TEST(GetMiscObjsAndStationaryObjsFromGroundTruth, receive_objs_ids)
{
    int               sv_size = 0;
    osi3::GroundTruth osi_gt;

    SE_Init("../../../EnvironmentSimulator/Unittest/xosc/miscobj_mix.xosc", 0, 0, 0, 0);

    SE_StepDT(0.001);

    const char* gt = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);

    ASSERT_EQ(osi_gt.mutable_stationary_object()->size(), 9);

    uint64_t miscobj_0_id = osi_gt.mutable_stationary_object(0)->mutable_id()->value();
    uint64_t miscobj_1_id = osi_gt.mutable_stationary_object(1)->mutable_id()->value();
    uint64_t miscobj_2_id = osi_gt.mutable_stationary_object(2)->mutable_id()->value();
    uint64_t miscobj_3_id = osi_gt.mutable_stationary_object(3)->mutable_id()->value();
    uint64_t miscobj_4_id = osi_gt.mutable_stationary_object(4)->mutable_id()->value();
    uint64_t miscobj_5_id = osi_gt.mutable_stationary_object(5)->mutable_id()->value();
    uint64_t miscobj_6_id = osi_gt.mutable_stationary_object(6)->mutable_id()->value();
    uint64_t miscobj_7_id = osi_gt.mutable_stationary_object(7)->mutable_id()->value();
    uint64_t miscobj_8_id = osi_gt.mutable_stationary_object(8)->mutable_id()->value();

    osi3::StationaryObject_Classification_Type miscobj_0_type = osi_gt.mutable_stationary_object(0)->mutable_classification()->type();
    osi3::StationaryObject_Classification_Type miscobj_1_type = osi_gt.mutable_stationary_object(1)->mutable_classification()->type();
    osi3::StationaryObject_Classification_Type miscobj_2_type = osi_gt.mutable_stationary_object(2)->mutable_classification()->type();
    osi3::StationaryObject_Classification_Type miscobj_3_type = osi_gt.mutable_stationary_object(3)->mutable_classification()->type();
    osi3::StationaryObject_Classification_Type miscobj_4_type = osi_gt.mutable_stationary_object(4)->mutable_classification()->type();
    osi3::StationaryObject_Classification_Type miscobj_5_type = osi_gt.mutable_stationary_object(5)->mutable_classification()->type();
    osi3::StationaryObject_Classification_Type miscobj_6_type = osi_gt.mutable_stationary_object(6)->mutable_classification()->type();
    osi3::StationaryObject_Classification_Type miscobj_7_type = osi_gt.mutable_stationary_object(7)->mutable_classification()->type();
    osi3::StationaryObject_Classification_Type miscobj_8_type = osi_gt.mutable_stationary_object(8)->mutable_classification()->type();

    EXPECT_EQ(miscobj_0_id, 16);
    EXPECT_EQ(miscobj_1_id, 17);
    EXPECT_EQ(miscobj_2_id, 18);
    EXPECT_EQ(miscobj_3_id, 24);
    EXPECT_EQ(miscobj_4_id, 25);
    EXPECT_EQ(miscobj_5_id, 26);
    EXPECT_EQ(miscobj_6_id, 27);
    EXPECT_EQ(miscobj_7_id, 28);
    EXPECT_EQ(miscobj_8_id, 29);

    EXPECT_EQ(miscobj_0_type, osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_POLE);
    EXPECT_EQ(miscobj_1_type, osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_POLE);
    EXPECT_EQ(miscobj_2_type, osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_POLE);
    EXPECT_EQ(miscobj_3_type, osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_OTHER);
    EXPECT_EQ(miscobj_4_type, osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_BARRIER);
    EXPECT_EQ(miscobj_5_type, osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_OTHER);
    EXPECT_EQ(miscobj_6_type, osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_OTHER);
    EXPECT_EQ(miscobj_7_type, osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_OTHER);
    EXPECT_EQ(miscobj_8_type, osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_OTHER);

    // for remaning tests, use raw pointer to avoid re-parsing
    const osi3::GroundTruth* osi_gt_raw = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());
    ASSERT_EQ(osi_gt_raw->stationary_object().size(), 9);  // should be same as above

    // add another misc object and make sure it appears in OSI, and only once
    SE_AddObject("MiscObject_cone_100_A", 3, 1, 0, -1, "cone-100");
    SE_StepDT(0.1);
    ASSERT_EQ(osi_gt_raw->stationary_object().size(), 1);
    EXPECT_EQ(osi_gt_raw->stationary_object(0).id().value(), 30);

    // change report mode to include all stationary objects, also add another misc object
    SE_SetOSIStaticReportMode(SE_OSIStaticReportMode::API);
    SE_AddObject("MiscObject_cone_100_B", 3, 1, 0, -1, "cone-100");
    SE_StepDT(0.1);
    ASSERT_EQ(osi_gt_raw->stationary_object().size(), 11);
    EXPECT_EQ(osi_gt_raw->stationary_object(9).id().value(), 30);  // this is MiscObject_cone_100_A (so id is same as above)
    EXPECT_EQ(osi_gt_raw->stationary_object(10).id().value(), 31);

    SE_Close();
}

TEST(GetMiscObjsAndStationaryObjsFromGroundTruth, receive_objs_source_reference)
{
    int               sv_size = 0;
    osi3::GroundTruth osi_gt;

    SE_Init("../../../EnvironmentSimulator/Unittest/xosc/miscobj_mix.xosc", 0, 0, 0, 0);

    SE_StepDT(0.001);

    const char* gt = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);

    int n_miscobjects = osi_gt.mutable_stationary_object()->size();

    ASSERT_EQ(n_miscobjects, 9);
    ASSERT_EQ(osi_gt.stationary_object(0).source_reference_size(), 1);
    ASSERT_EQ(osi_gt.stationary_object(0).source_reference(0).identifier_size(), 2);

    std::vector<std::vector<std::string>> src_data = {
        {"net.asam.opendrive", "object_type:object", "object_id:1"},
        {"net.asam.opendrive", "object_type:object", "object_id:2"},
        {"net.asam.opendrive", "object_type:object", "object_id:3"},
        {"net.asam.openscenario", "object_type:MiscObject", "object_name:Box"},
        {"net.asam.openscenario", "object_type:MiscObject", "object_name:Wall"},
        {"net.asam.openscenario", "object_type:MiscObject", "object_name:Cone-45"},
        {"net.asam.openscenario", "object_type:MiscObject", "object_name:Cone-100"},
        {"net.asam.openscenario", "object_type:MiscObject", "object_name:Box2"},
        {"net.asam.openscenario", "object_type:MiscObject", "object_name:Box3"},
    };

    for (int i = 0; i < n_miscobjects; i++)
    {
        std::string src_ref_type = osi_gt.mutable_stationary_object(i)->source_reference(0).type();
        std::string src_ref_id1  = osi_gt.mutable_stationary_object(i)->source_reference(0).identifier(0);
        std::string src_ref_id2  = osi_gt.mutable_stationary_object(i)->source_reference(0).identifier(1);

        EXPECT_EQ(src_ref_type, src_data[static_cast<size_t>(i)][0]);
        EXPECT_EQ(src_ref_id1, src_data[static_cast<size_t>(i)][1]);
        EXPECT_EQ(src_ref_id2, src_data[static_cast<size_t>(i)][2]);
    }

    SE_Close();
}

TEST(TestGetAndSet, SetOSITimestampTest)
{
    const osi3::GroundTruth* osi_gt;

    std::string scenario_file = "../../../resources/xosc/cut-in.xosc";

    // No OSI related calls prior to Init
    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    // Timestamp is set after SE_Init() and before first OSI related function call (which will trig populating OSI data)
    SE_OSISetTimeStamp(1234567890);

    osi_gt = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    // We expect the timestamp to be as set above
    EXPECT_EQ(osi_gt->timestamp().seconds(), 1);
    EXPECT_EQ(osi_gt->timestamp().nanos(), static_cast<unsigned int>(234567890));

    SE_OSISetTimeStamp(1234543210);
    SE_StepDT(0.001);
    EXPECT_EQ(osi_gt->timestamp().seconds(), 1);
    EXPECT_EQ(osi_gt->timestamp().nanos(), static_cast<unsigned int>(234543210));

    SE_StepDT(0.001);
    // Expect no change as timestamp has been set explicitly only once
    EXPECT_EQ(osi_gt->timestamp().seconds(), 1);
    EXPECT_EQ(osi_gt->timestamp().nanos(), static_cast<unsigned int>(234543210));

    SE_OSISetTimeStamp(5234543229);
    SE_StepDT(0.001);
    // Expect updated timestamp
    EXPECT_EQ(osi_gt->timestamp().seconds(), 5);
    EXPECT_EQ(osi_gt->timestamp().nanos(), static_cast<unsigned int>(234543229));

    SE_Close();
}

TEST(TestGetAndSet, SetOSITimestampFirstIsZero)
{
    const osi3::GroundTruth* osi_gt;

    std::string scenario_file = "../../../resources/xosc/cut-in.xosc";

    // We set frequency prior to init, thus OSI content is updated during SE_Init
    SE_SetOSIFrequency(1);

    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    int n_Objects = SE_GetNumberOfObjects();
    EXPECT_EQ(n_Objects, 2);

    osi_gt = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    SE_OSISetTimeStamp(1234567890);

    // We expect the first timestamp to be 0.
    EXPECT_EQ(osi_gt->timestamp().seconds(), 0);
    EXPECT_EQ(osi_gt->timestamp().nanos(), static_cast<unsigned int>(0));

    SE_StepDT(0.001);

    EXPECT_EQ(osi_gt->moving_object().size(), 2);
    EXPECT_EQ(osi_gt->timestamp().seconds(), 1);
    EXPECT_EQ(osi_gt->timestamp().nanos(), static_cast<unsigned int>(234567890));

    SE_OSISetTimeStamp(1234543210);
    SE_StepDT(0.001);
    EXPECT_EQ(osi_gt->timestamp().seconds(), 1);
    EXPECT_EQ(osi_gt->timestamp().nanos(), static_cast<unsigned int>(234543210));

    SE_StepDT(0.001);
    // Expect no change as timestamp has been set explicitly only once
    EXPECT_EQ(osi_gt->timestamp().seconds(), 1);
    EXPECT_EQ(osi_gt->timestamp().nanos(), static_cast<unsigned int>(234543210));

    SE_OSISetTimeStamp(5234543229);
    SE_StepDT(0.001);
    // Expect updated timestamp
    EXPECT_EQ(osi_gt->timestamp().seconds(), 5);
    EXPECT_EQ(osi_gt->timestamp().nanos(), static_cast<unsigned int>(234543229));

    SE_Close();
}

TEST(TestGetAndSet, ReportObjectAcc)
{
    const osi3::GroundTruth* osi_gt;

    std::string scenario_file = "../../../resources/xosc/cut-in_simple.xosc";

    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    int n_Objects = SE_GetNumberOfObjects();
    EXPECT_EQ(n_Objects, 2);

    SE_StepDT(0.001);

    osi_gt = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    EXPECT_EQ(osi_gt->moving_object().size(), 2);

    double seconds = static_cast<double>(osi_gt->timestamp().seconds()) + 1E-9 * static_cast<double>(osi_gt->timestamp().nanos());
    EXPECT_DOUBLE_EQ(seconds, 0.001);

    SE_ReportObjectAcc(0, 1, 2, 3);
    SE_StepDT(0.001);
    EXPECT_EQ(osi_gt->moving_object(0).base().acceleration().x(), 1.0);

    SE_ReportObjectAcc(0, 4, 1, 8);
    SE_StepDT(0.001);
    EXPECT_EQ(osi_gt->moving_object(0).base().acceleration().x(), 4.0);
    EXPECT_EQ(osi_gt->moving_object(0).base().acceleration().y(), 1.0);
    EXPECT_EQ(osi_gt->moving_object(0).base().acceleration().z(), 8.0);

    SE_ReportObjectAngularAcc(1, 5, 4, 3);
    SE_StepDT(0.001);
    EXPECT_EQ(osi_gt->moving_object(1).base().orientation_acceleration().yaw(), 5.0);
    EXPECT_EQ(osi_gt->moving_object(1).base().orientation_acceleration().pitch(), 4.0);
    EXPECT_EQ(osi_gt->moving_object(1).base().orientation_acceleration().roll(), 3.0);

    SE_Close();
}

TEST(TestGetAndSet, ReportObjectVel)
{
    const osi3::GroundTruth* osi_gt;

    std::string scenario_file = "../../../resources/xosc/cut-in_simple.xosc";

    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    int n_Objects = SE_GetNumberOfObjects();
    EXPECT_EQ(n_Objects, 2);

    SE_StepDT(0.001);

    osi_gt = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    EXPECT_EQ(osi_gt->moving_object().size(), 2);

    double seconds = static_cast<double>(osi_gt->timestamp().seconds()) + 1E-9 * static_cast<double>(osi_gt->timestamp().nanos());
    EXPECT_DOUBLE_EQ(seconds, 0.001);

    SE_ReportObjectVel(0, 11, 12, 13);
    SE_StepDT(0.001);
    EXPECT_EQ(osi_gt->moving_object(0).base().velocity().x(), 11.0);

    SE_ReportObjectVel(0, 21, 22, 23);
    SE_StepDT(0.001);
    EXPECT_EQ(osi_gt->moving_object(0).base().velocity().x(), 21.0);
    EXPECT_EQ(osi_gt->moving_object(0).base().velocity().y(), 22.0);
    EXPECT_EQ(osi_gt->moving_object(0).base().velocity().z(), 23.0);

    SE_ReportObjectAngularVel(1, 25, 24, 23);
    SE_StepDT(0.001);
    EXPECT_EQ(osi_gt->moving_object(1).base().orientation_rate().yaw(), 25.0);
    EXPECT_EQ(osi_gt->moving_object(1).base().orientation_rate().pitch(), 24.0);
    EXPECT_EQ(osi_gt->moving_object(1).base().orientation_rate().roll(), 23.0);

    SE_Close();
}

TEST(OSILaneParing, multi_roads)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/consecutive_roads.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);
    SE_StepDT(0.001);

    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);

    // order: lane, predecessor, successor
    std::vector<std::vector<int>> lane_pairs =
        {{0, -1, 6}, {4, -1, 10}, {6, 0, 12}, {10, 4, 16}, {12, 6, 18}, {16, 10, 22}, {18, 12, -1}, {22, 16, -1}};
    int successor;
    int predecessor;
    int gt_successor   = -1;
    int gt_predecessor = -1;
    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
        {
            ASSERT_TRUE(false);
        }
        // std::cout << i << std::endl;
        // ASSERT_EQ(osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(),1);
        for (int j = 0; j < osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(); j++)
        {
            predecessor = -1;
            successor   = -1;
            for (size_t k = 0; k < lane_pairs.size(); k++)
            {
                if (osi_gt.mutable_lane(i)->id().value() == static_cast<unsigned int>(lane_pairs[k][0]))
                {
                    predecessor = lane_pairs[k][1];
                    successor   = lane_pairs[k][2];
                }
            }

            if (successor == -1 && predecessor == -1)
            {
                ASSERT_EQ(true, false);
            }
            if (successor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_successor_lane_id())
            {
                gt_successor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).successor_lane_id().value());
            }
            else
            {
                gt_successor = -1;
            }
            if (predecessor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_antecessor_lane_id())
            {
                gt_predecessor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).antecessor_lane_id().value());
            }
            else
            {
                gt_predecessor = -1;
            }
            ASSERT_EQ(gt_successor, successor);
            ASSERT_EQ(gt_predecessor, predecessor);
        }
    }

    SE_Close();
}

TEST(OSILaneParing, multi_lanesections)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/multi_lanesections.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);
    SE_StepDT(0.001);

    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    // order: lane, predecessor, successor
    std::vector<std::vector<int>> lane_pairs = {{0, -1, 6},
                                                {4, -1, 12},
                                                {8, -1, 16},
                                                {6, 0, 14},
                                                {12, 4, 20},
                                                {16, 8, 24},
                                                {14, 6, 22},
                                                {20, 12, 28},
                                                {24, 16, 34},
                                                {22, 14, 32},
                                                {28, 20, 38},
                                                {30, -1, 40},
                                                {34, 24, -1},
                                                {32, 22, -1},
                                                {38, 28, -1},
                                                {40, 30, -1}};
    int                           successor;
    int                           predecessor;
    int                           gt_successor;
    int                           gt_predecessor;
    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
        {
            ASSERT_TRUE(false);
        }
        for (int j = 0; j < osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(); j++)
        {
            predecessor = -1;
            successor   = -1;
            for (size_t k = 0; k < lane_pairs.size(); k++)
            {
                if (osi_gt.mutable_lane(i)->id().value() == static_cast<unsigned int>(lane_pairs[k][0]))
                {
                    predecessor = lane_pairs[k][1];
                    successor   = lane_pairs[k][2];
                }
            }

            if (successor == -1 && predecessor == -1)
            {
                ASSERT_EQ(true, false);
            }
            if (successor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_successor_lane_id())
            {
                gt_successor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).successor_lane_id().value());
            }
            else
            {
                gt_successor = -1;
            }
            if (predecessor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_antecessor_lane_id())
            {
                gt_predecessor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).antecessor_lane_id().value());
            }
            else
            {
                gt_predecessor = -1;
            }
            ASSERT_EQ(gt_successor, successor);
            ASSERT_EQ(gt_predecessor, predecessor);
        }
    }
    SE_Close();
}

TEST(OSILaneParing, highway_split)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/highway_split.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);

    SE_StepDT(0.001);
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    // order: lane, predecessor, successor
    std::vector<std::vector<int>> lane_pairs = {{2, -1, 16}, {4, -1, 20}, {16, 2, 8}, {20, 4, 12}, {8, 16, -1}, {12, 20, -1}};

    int successor;
    int predecessor;
    int gt_successor;
    int gt_predecessor;

    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
        {
            ASSERT_TRUE(false);
        }
        for (int j = 0; j < osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(); j++)
        {
            predecessor = -1;
            successor   = -1;
            for (size_t k = 0; k < lane_pairs.size(); k++)
            {
                if (osi_gt.mutable_lane(i)->id().value() == static_cast<unsigned int>(lane_pairs[k][0]))
                {
                    predecessor = lane_pairs[k][1];
                    successor   = lane_pairs[k][2];
                }
            }

            if (successor == -1 && predecessor == -1)
            {
                ASSERT_EQ(true, false);
            }
            if (successor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_successor_lane_id())
            {
                gt_successor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).successor_lane_id().value());
            }
            else
            {
                gt_successor = -1;
            }
            if (predecessor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_antecessor_lane_id())
            {
                gt_predecessor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).antecessor_lane_id().value());
            }
            else
            {
                gt_predecessor = -1;
            }
            EXPECT_EQ(gt_successor, successor);
            EXPECT_EQ(gt_predecessor, predecessor);
        }
    }
    SE_Close();
}

// rht split is a merge with lht
TEST(OSILaneParing, highway_merge_lht)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/highway_split_lht.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);

    SE_StepDT(0.001);
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    // order: lane, predecessor, successor
    std::vector<std::vector<int>> lane_pairs = {{2, -1, 16}, {4, -1, 20}, {16, 2, 8}, {20, 4, 12}, {8, 16, -1}, {12, 20, -1}};

    int successor;
    int predecessor;
    int gt_successor;
    int gt_predecessor;

    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
        {
            ASSERT_TRUE(false);
        }
        for (int j = 0; j < osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(); j++)
        {
            predecessor = -1;
            successor   = -1;
            for (size_t k = 0; k < lane_pairs.size(); k++)
            {
                if (osi_gt.mutable_lane(i)->id().value() == static_cast<unsigned int>(lane_pairs[k][0]))
                {
                    predecessor = lane_pairs[k][1];
                    successor   = lane_pairs[k][2];
                }
            }

            if (successor == -1 && predecessor == -1)
            {
                ASSERT_EQ(true, false);
            }
            if (successor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_successor_lane_id())
            {
                gt_successor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).successor_lane_id().value());
            }
            else
            {
                gt_successor = -1;
            }
            if (predecessor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_antecessor_lane_id())
            {
                gt_predecessor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).antecessor_lane_id().value());
            }
            else
            {
                gt_predecessor = -1;
            }
            EXPECT_EQ(gt_successor, successor);
            EXPECT_EQ(gt_predecessor, predecessor);
        }
    }
    SE_Close();
}

TEST(OSILaneParing, highway_merge)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/highway_merge.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);

    SE_StepDT(0.001);
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    // order: lane, predecessor, successor
    std::vector<std::vector<int>> lane_pairs = {{0, -1, 22},
                                                {4, -1, 26},
                                                {6, -1, 28},
                                                {10, -1, 32},
                                                {12, 22, -1},
                                                {16, 26, -1},
                                                {18, 28, -1},
                                                {20, 32, -1},
                                                {22, 0, 12},
                                                {26, 4, 16},
                                                {28, 6, 18},
                                                {32, 10, 20}};
    int                           successor;
    int                           predecessor;
    int                           gt_successor;
    int                           gt_predecessor;
    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
        {
            ASSERT_TRUE(false);
        }
        for (int j = 0; j < osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(); j++)
        {
            predecessor = -1;
            successor   = -1;
            for (size_t k = 0; k < lane_pairs.size(); k++)
            {
                if (osi_gt.mutable_lane(i)->id().value() == static_cast<unsigned int>(lane_pairs[k][0]))
                {
                    predecessor = lane_pairs[k][1];
                    successor   = lane_pairs[k][2];
                }
            }

            if (successor == -1 && predecessor == -1)
            {
                ASSERT_EQ(true, false);
            }
            if (successor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_successor_lane_id())
            {
                gt_successor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).successor_lane_id().value());
            }
            else
            {
                gt_successor = -1;
            }
            if (predecessor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_antecessor_lane_id())
            {
                gt_predecessor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).antecessor_lane_id().value());
            }
            else
            {
                gt_predecessor = -1;
            }
            ASSERT_EQ(gt_successor, successor);
            ASSERT_EQ(gt_predecessor, predecessor);
        }
    }
    SE_Close();
}

TEST(OSILaneParing, highway_merge_w_split)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/highway_intersection_test0.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);

    SE_StepDT(0.001);
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    // order: lane, predecessor, successor
    std::vector<std::vector<int>> lane_pairs = {{0, -1, 10},  {2, -1, 12},  {6, -1, 16},  {8, -1, 18},  {10, 0, 22},  {12, 2, 24},
                                                {16, 6, 28},  {18, 8, 30},  {20, -1, 32}, {22, 10, 48}, {24, 12, 50}, {28, 16, 54},
                                                {30, 18, 56}, {32, 20, 60}, {48, 22, 34}, {50, 24, 36}, {54, 28, 40}, {56, 30, 42},
                                                {60, 32, 46}, {34, 48, -1}, {36, 50, -1}, {40, 54, -1}, {42, 56, -1}, {46, 60, -1}};
    int                           successor;
    int                           predecessor;
    int                           gt_successor;
    int                           gt_predecessor;
    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
        {
            ASSERT_TRUE(false);
        }
        for (int j = 0; j < osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(); j++)
        {
            predecessor = -1;
            successor   = -1;
            for (size_t k = 0; k < lane_pairs.size(); k++)
            {
                if (osi_gt.mutable_lane(i)->id().value() == static_cast<unsigned int>(lane_pairs[k][0]))
                {
                    predecessor = lane_pairs[k][1];
                    successor   = lane_pairs[k][2];
                }
            }

            if (successor == -1 && predecessor == -1)
            {
                ASSERT_EQ(true, false);
            }
            if (successor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_successor_lane_id())
            {
                gt_successor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).successor_lane_id().value());
            }
            else
            {
                gt_successor = -1;
            }
            if (predecessor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_antecessor_lane_id())
            {
                gt_predecessor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).antecessor_lane_id().value());
            }
            else
            {
                gt_predecessor = -1;
            }
            EXPECT_EQ(gt_successor, successor);
            EXPECT_EQ(gt_predecessor, predecessor);
        }
    }
    SE_Close();
}

TEST(OSILaneParing, circular_road)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/circular_road.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);

    SE_StepDT(0.001);
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    // order: lane, predecessor, successor
    std::vector<std::vector<int>> lane_pairs =
        {{0, 10, 22}, {4, 6, 18}, {6, 4, 12}, {10, 0, 16}, {12, 6, 18}, {16, 10, 22}, {18, 12, 4}, {22, 16, 0}};
    int successor;
    int predecessor;
    int gt_successor;
    int gt_predecessor;
    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
        {
            ASSERT_TRUE(false);
        }
        for (int j = 0; j < osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(); j++)
        {
            predecessor = -1;
            successor   = -1;
            for (size_t k = 0; k < lane_pairs.size(); k++)
            {
                if (osi_gt.mutable_lane(i)->id().value() == static_cast<unsigned int>(lane_pairs[k][0]))
                {
                    predecessor = lane_pairs[k][1];
                    successor   = lane_pairs[k][2];
                }
            }

            if (successor == -1 && predecessor == -1)
            {
                ASSERT_EQ(true, false);
            }
            if (successor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_successor_lane_id())
            {
                gt_successor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).successor_lane_id().value());
            }
            else
            {
                gt_successor = -1;
            }
            if (predecessor >= 0 && osi_gt.lane(i).classification().lane_pairing(j).has_antecessor_lane_id())
            {
                gt_predecessor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).antecessor_lane_id().value());
            }
            else
            {
                gt_predecessor = -1;
            }
            ASSERT_EQ(gt_successor, successor);
            ASSERT_EQ(gt_predecessor, predecessor);
        }
    }
    SE_Close();
}

TEST(OSILaneParing, simple_3way_intersection)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/simple_3_way_intersection_osi.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);

    SE_StepDT(0.001);
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    // order: lane, predecessor, successor
    std::vector<std::vector<int>> lane_pairs = {{0, -1, 36},
                                                {4, -1, 36},
                                                {6, 36, -1},
                                                {10, 36, -1},
                                                {12, 36, -1},
                                                {16, 36, -1},
                                                {36, 6, 0},
                                                {36, 6, 16},
                                                {36, 4, 10},
                                                {36, 4, 16},
                                                {36, 12, 10},
                                                {36, 12, 0}};

    std::sort(lane_pairs.begin(), lane_pairs.end());

    int gt_successor;
    int gt_predecessor;

    std::vector<std::vector<int>> gt_lane_pairs;

    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
        {
            ASSERT_TRUE(false);
        }
        for (int j = 0; j < osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(); j++)
        {
            if (osi_gt.lane(i).classification().lane_pairing(j).has_successor_lane_id())
            {
                gt_successor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).successor_lane_id().value());
            }
            else
            {
                gt_successor = -1;
            }
            if (osi_gt.lane(i).classification().lane_pairing(j).has_antecessor_lane_id())
            {
                gt_predecessor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).antecessor_lane_id().value());
            }
            else
            {
                gt_predecessor = -1;
            }

            gt_lane_pairs.push_back({static_cast<int>(osi_gt.lane(i).id().value()), gt_predecessor, gt_successor});
        }
    }
    std::sort(gt_lane_pairs.begin(), gt_lane_pairs.end());

    ASSERT_EQ(gt_lane_pairs.size(), lane_pairs.size());
    for (size_t i = 0; i < lane_pairs.size(); i++)
    {
        ASSERT_EQ(gt_lane_pairs[i][0], lane_pairs[i][0]);
        ASSERT_EQ(gt_lane_pairs[i][1], lane_pairs[i][1]);
        ASSERT_EQ(gt_lane_pairs[i][2], lane_pairs[i][2]);
    }

    SE_Close();
}

TEST(OSILaneParing, simple_3way_intersection_lht)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/simple_3_way_intersection_osi_lht.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);

    SE_StepDT(0.001);
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    // order: lane, predecessor, successor
    std::vector<std::vector<int>> lane_pairs = {{0, -1, 36},
                                                {4, -1, 36},
                                                {6, 36, -1},
                                                {10, 36, -1},
                                                {12, 36, -1},
                                                {16, 36, -1},
                                                {36, 0, 6},
                                                {36, 0, 12},
                                                {36, 10, 4},
                                                {36, 10, 12},
                                                {36, 16, 4},
                                                {36, 16, 6}};

    std::sort(lane_pairs.begin(), lane_pairs.end());

    int gt_successor;
    int gt_predecessor;

    std::vector<std::vector<int>> gt_lane_pairs;

    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
        {
            ASSERT_TRUE(false);
        }
        for (int j = 0; j < osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(); j++)
        {
            if (osi_gt.lane(i).classification().lane_pairing(j).has_successor_lane_id())
            {
                gt_successor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).successor_lane_id().value());
            }
            else
            {
                gt_successor = -1;
            }
            if (osi_gt.lane(i).classification().lane_pairing(j).has_antecessor_lane_id())
            {
                gt_predecessor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).antecessor_lane_id().value());
            }
            else
            {
                gt_predecessor = -1;
            }

            gt_lane_pairs.push_back({static_cast<int>(osi_gt.lane(i).id().value()), gt_predecessor, gt_successor});
        }
    }
    std::sort(gt_lane_pairs.begin(), gt_lane_pairs.end());

    ASSERT_EQ(gt_lane_pairs.size(), lane_pairs.size());
    for (size_t i = 0; i < lane_pairs.size(); i++)
    {
        ASSERT_EQ(gt_lane_pairs[i][0], lane_pairs[i][0]);
        ASSERT_EQ(gt_lane_pairs[i][1], lane_pairs[i][1]);
        ASSERT_EQ(gt_lane_pairs[i][2], lane_pairs[i][2]);
    }

    SE_Close();
}

TEST(OSILaneParing, simple_4way_intersection)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/simple_4_way_intersection_osi.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);

    SE_StepDT(0.001);
    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    // order: lane, predecessor, successor
    std::vector<std::vector<int>> lane_pairs = {{0, -1, 60},  {4, -1, 60},  {6, 60, -1},  {10, 60, -1}, {12, 60, -1}, {16, 60, -1}, {18, 60, -1},
                                                {22, 60, -1}, {60, 4, 10},  {60, 4, 16},  {60, 4, 22},  {60, 6, 0},   {60, 6, 16},  {60, 6, 22},
                                                {60, 12, 0},  {60, 12, 10}, {60, 12, 22}, {60, 18, 0},  {60, 18, 10}, {60, 18, 16}};
    std::sort(lane_pairs.begin(), lane_pairs.end());

    int gt_successor;
    int gt_predecessor;

    std::vector<std::vector<int>> gt_lane_pairs;

    for (int i = 0; i < osi_gt.lane_size(); i++)
    {
        if (osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
        {
            ASSERT_TRUE(false);
        }
        for (int j = 0; j < osi_gt.mutable_lane(i)->mutable_classification()->lane_pairing_size(); j++)
        {
            if (osi_gt.lane(i).classification().lane_pairing(j).has_successor_lane_id())
            {
                gt_successor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).successor_lane_id().value());
            }
            else
            {
                gt_successor = -1;
            }
            if (osi_gt.lane(i).classification().lane_pairing(j).has_antecessor_lane_id())
            {
                gt_predecessor = static_cast<int>(osi_gt.lane(i).classification().lane_pairing(j).antecessor_lane_id().value());
            }
            else
            {
                gt_predecessor = -1;
            }

            gt_lane_pairs.push_back({static_cast<int>(osi_gt.lane(i).id().value()), gt_predecessor, gt_successor});
        }
    }
    std::sort(gt_lane_pairs.begin(), gt_lane_pairs.end());

    ASSERT_EQ(gt_lane_pairs.size(), lane_pairs.size());
    for (size_t i = 0; i < lane_pairs.size(); i++)
    {
        ASSERT_EQ(gt_lane_pairs[i][0], lane_pairs[i][0]);
        ASSERT_EQ(gt_lane_pairs[i][1], lane_pairs[i][1]);
        ASSERT_EQ(gt_lane_pairs[i][2], lane_pairs[i][2]);
    }

    SE_Close();
}

TEST(OSILaneParing, Signs)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/sign_test.xosc";
    const char* Scenario_file = scenario_file.c_str();

    SE_AddPath("../../../resources");

    int i_init = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);
    SE_StepDT(0.001);

    osi3::GroundTruth osi_gt;
    int               sv_size = 0;
    const char*       gt      = SE_GetOSIGroundTruth(&sv_size);
    osi_gt.ParseFromArray(gt, sv_size);
    // order: id, type, country, subtypevalue, text, pitch, roll, height, s, t, zOffset
    std::vector<std::tuple<unsigned int,
                           osi3::TrafficSign_MainSign_Classification_Type,
                           double,
                           std::string,
                           double,
                           double,
                           double,
                           double,
                           double,
                           double,
                           unsigned int>>
        signs = {std::make_tuple(0,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_DANGER_SPOT,
                                 0,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 0.0,
                                 3.57,
                                 1.7,
                                 10),
                 std::make_tuple(1,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_DANGER_SPOT,
                                 0,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 0.0,
                                 3.57,
                                 1.7,
                                 11),
                 std::make_tuple(2,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_ZEBRA_CROSSING,
                                 11,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 100.0,
                                 3.57,
                                 1.7,
                                 12),
                 std::make_tuple(3,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_UNKNOWN,
                                 0,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 100.0,
                                 3.57,
                                 1.7,
                                 13),
                 std::make_tuple(4,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_HILL_UPWARDS,
                                 0,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 100.0,
                                 3.57,
                                 1.7,
                                 14),
                 std::make_tuple(5,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_DOUBLE_TURN_LEFT,
                                 10,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 100.0,
                                 3.57,
                                 1.7,
                                 15),
                 std::make_tuple(6,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_DOUBLE_TURN_RIGHT,
                                 20,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 200.0,
                                 3.57,
                                 1.7,
                                 16),
                 std::make_tuple(7,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_UNKNOWN,
                                 0,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 200.0,
                                 3.57,
                                 1.7,
                                 17),
                 std::make_tuple(8,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_UNKNOWN,
                                 0,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 200.0,
                                 3.57,
                                 1.7,
                                 18),
                 std::make_tuple(9,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_UNKNOWN,
                                 0,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 200.0,
                                 3.57,
                                 1.7,
                                 19),
                 std::make_tuple(10,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_UNKNOWN,
                                 0,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 500.0,
                                 3.57,
                                 1.7,
                                 20),
                 std::make_tuple(11,
                                 osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_UNKNOWN,
                                 0,
                                 "",
                                 0.0,
                                 0.0,
                                 0.61,
                                 500.0,
                                 3.57,
                                 1.7,
                                 21)};

    unsigned int                                   global_sign_id = 0;
    osi3::TrafficSign_MainSign_Classification_Type type           = osi3::TrafficSign_MainSign_Classification_Type_TYPE_UNKNOWN;
    double                                         value          = 0;
    std::string                                    text           = "";
    double                                         pitch          = 0;
    double                                         roll           = 0;
    double                                         height         = 0;

    for (auto traffic_sign : osi_gt.traffic_sign())
    {
        for (auto sign : signs)
        {
            ASSERT_NE(traffic_sign.source_reference_size(), 0);
            ASSERT_NE(traffic_sign.source_reference(0).identifier_size(), 0);

            std::string src_ref_id = traffic_sign.source_reference(0).identifier(0);
            auto        pos        = src_ref_id.find(":");
            std::string id         = (pos == std::string::npos) ? "" : src_ref_id.substr(pos + 1);

            if (std::stoul(id) == std::get<0>(sign))
            {
                type           = std::get<1>(sign);
                value          = std::get<2>(sign);
                text           = std::get<3>(sign);
                pitch          = std::get<4>(sign);
                roll           = std::get<5>(sign);
                height         = std::get<6>(sign);
                global_sign_id = std::get<10>(sign);
            }
        }
        ASSERT_EQ(traffic_sign.id().value(), global_sign_id);
        ASSERT_EQ(static_cast<int>(traffic_sign.main_sign().classification().type()), static_cast<int>(type));
        ASSERT_DOUBLE_EQ(traffic_sign.main_sign().classification().value().value(), value);
        ASSERT_STREQ(traffic_sign.main_sign().classification().value().text().c_str(), text.c_str());
        ASSERT_DOUBLE_EQ(traffic_sign.main_sign().base().orientation().pitch(), pitch);
        ASSERT_DOUBLE_EQ(traffic_sign.main_sign().base().orientation().roll(), roll);
        ASSERT_DOUBLE_EQ(traffic_sign.main_sign().base().dimension().height(), height);
    }
    SE_Close();
}

TEST(VehicleLightStateTest, GetVehicleLightState)
{
    const char* scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/light_test.xosc";
    int         init          = SE_Init(scenario_file, 0, 0, 0, 0);

    ASSERT_EQ(init, 0);

    SE_LightState light_state;

    SE_GetObjectLightState(0, SE_VehicleLightType::DAYTIME_RUNNING_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 3);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::LOW_BEAM, &light_state);
    EXPECT_EQ(light_state.light_mode, 3);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::HIGH_BEAM, &light_state);
    EXPECT_EQ(light_state.light_mode, 3);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::FOG_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 3);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::FOG_LIGHTS_FRONT, &light_state);
    EXPECT_EQ(light_state.light_mode, 3);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::FOG_LIGHTS_REAR, &light_state);
    EXPECT_EQ(light_state.light_mode, 0);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::BRAKE_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 1);
    EXPECT_EQ(light_state.emitting, true);
    SE_GetObjectLightState(0, SE_VehicleLightType::WARNING_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 3);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::INDICATOR_LEFT, &light_state);
    EXPECT_EQ(light_state.light_mode, 2);
    EXPECT_EQ(light_state.emitting, true);
    SE_GetObjectLightState(0, SE_VehicleLightType::INDICATOR_RIGHT, &light_state);
    EXPECT_EQ(light_state.light_mode, 0);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::REVERSING_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 1);
    EXPECT_EQ(light_state.emitting, true);
    SE_GetObjectLightState(0, SE_VehicleLightType::TAIL_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 3);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::LICENSE_PLATE_ILLUMINATION, &light_state);
    EXPECT_EQ(light_state.light_mode, 1);
    EXPECT_EQ(light_state.emitting, true);
    SE_GetObjectLightState(0, SE_VehicleLightType::SPECIAL_PURPOSE_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 2);
    EXPECT_EQ(light_state.emitting, true);

    while (SE_GetSimulationTime() < 0.100 + SMALL_NUMBER)
    {
        SE_StepDT(0.025);
    }

    SE_GetObjectLightState(0, SE_VehicleLightType::FOG_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 1);
    EXPECT_EQ(light_state.emitting, true);
    SE_GetObjectLightState(0, SE_VehicleLightType::FOG_LIGHTS_FRONT, &light_state);
    EXPECT_EQ(light_state.light_mode, 1);
    EXPECT_EQ(light_state.emitting, true);
    SE_GetObjectLightState(0, SE_VehicleLightType::FOG_LIGHTS_REAR, &light_state);
    EXPECT_EQ(light_state.light_mode, 1);
    EXPECT_EQ(light_state.emitting, true);
    SE_GetObjectLightState(0, SE_VehicleLightType::BRAKE_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 1);
    EXPECT_EQ(light_state.emitting, true);
    SE_GetObjectLightState(0, SE_VehicleLightType::WARNING_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 3);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::HIGH_BEAM, &light_state);
    EXPECT_EQ(light_state.light_mode, 3);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::LOW_BEAM, &light_state);
    EXPECT_EQ(light_state.light_mode, 3);
    EXPECT_EQ(light_state.emitting, false);

    while (SE_GetSimulationTime() < 0.600 + SMALL_NUMBER)
    {
        SE_StepDT(0.025);
    }

    SE_GetObjectLightState(0, SE_VehicleLightType::WARNING_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 2);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::BRAKE_LIGHTS, &light_state);
    EXPECT_EQ(light_state.light_mode, 0);
    EXPECT_EQ(light_state.emitting, false);
    SE_GetObjectLightState(0, SE_VehicleLightType::HIGH_BEAM, &light_state);
    EXPECT_EQ(light_state.light_mode, 1);
    EXPECT_EQ(light_state.emitting, true);
    SE_GetObjectLightState(0, SE_VehicleLightType::LOW_BEAM, &light_state);
    EXPECT_EQ(light_state.light_mode, 1);
    EXPECT_EQ(light_state.emitting, true);

    SE_Close();
}

TEST(ExternalControlTest, TestTimings)
{
    // This test case imitates a custom application controlling the Ego vehicle
    // It makes use of the esmini ghost feature to provide input to a driver model
    // Ego vehicle state is reported for each time step.

    SE_ScenarioObjectState ego_state;
    SE_RoadInfo            road_info;
    double                 duration = 10.0;
    double                 dt       = 0.1;
    double                 ghost_speed;

    const char* args[2][10] = {{"--osc",
                                "../../../EnvironmentSimulator/Unittest/xosc/timing_scenario0.xosc",
                                "--record",
                                "sim.dat",
                                "--fixed_timestep",
                                "0.1",
                                //"--window",
                                //"60",
                                //"60",
                                //"800",
                                //"400",
                                "--csv_logger",
                                "csv_log.csv",
                                "--osi_file",
                                "gt.osi"},
                               {"--osc",
                                "../../../EnvironmentSimulator/Unittest/xosc/timing_scenario_with_restarts.xosc",
                                "--record",
                                "sim.dat",
                                "--fixed_timestep",
                                "0.1",
                                //"--window",
                                //"60",
                                //"60",
                                //"800",
                                //"400",
                                "--csv_logger",
                                "csv_log.csv",
                                "--osi_file",
                                "gt.osi"}};

    for (int j = 0; j < 2; j++)
    {
        SE_AddPath("../../../resources/xodr");

        ASSERT_EQ(SE_InitWithArgs(sizeof(args[j]) / sizeof(char*), args[j]), 0);
        ASSERT_EQ(SE_GetNumberOfObjects(), 3);

        // show some road features, including road sensor
        SE_ViewerShowFeature(4 + 8, true);  // NODE_MASK_TRAIL_DOTS (1 << 2) & NODE_MASK_ODR_FEATURES (1 << 3),

        // Initialize the vehicle model, fetch initial state from the scenario
        SE_GetObjectState(0, &ego_state);

        while (SE_GetSimulationTime() < duration - SMALL_NUMBER && SE_GetQuitFlag() != 1)
        {
            // After ghost restart, check polyline returnvalues
            if (j == 1 && NEAR_NUMBERS(SE_GetSimulationTime(), 2.19))
            {
                // try too small timestamp not preset in ghost trail which is now defined between 2.25 and 5.1
                EXPECT_EQ(SE_GetRoadInfoGhostTrailTime(0, 2.24, &road_info, &ghost_speed), SE_GhostTrailReturnCode::SE_GHOST_TRAIL_TIME_PRIOR);

                // try too large timestamp
                EXPECT_EQ(SE_GetRoadInfoGhostTrailTime(0, 5.11, &road_info, &ghost_speed), SE_GhostTrailReturnCode::SE_GHOST_TRAIL_TIME_PAST);

                // try non existing ghost
                EXPECT_EQ(SE_GetRoadInfoGhostTrailTime(1, 5.0, &road_info, &ghost_speed), SE_GhostTrailReturnCode::SE_GHOST_TRAIL_ERROR);
            }

            // Copy position and heading from ghost at next timestamp
            EXPECT_EQ(SE_GetRoadInfoGhostTrailTime(0, SE_GetSimulationTime() + dt, &road_info, &ghost_speed),
                      SE_GhostTrailReturnCode::SE_GHOST_TRAIL_OK);

            ego_state.x = road_info.global_pos_x + 100;
            ego_state.y = road_info.global_pos_y;
            ego_state.h = road_info.trail_heading;

            SE_ReportObjectPosXYH(0, ego_state.x, ego_state.y, ego_state.h);
            SE_ReportObjectSpeed(0, ghost_speed);

            // Finally, update scenario using same time step as for vehicle model
            SE_StepDT(dt);
        }

        SE_Close();

        // Check .dat file
        scenarioengine::Replay replay("sim.dat");
        std::vector<int>       ids = replay.GetAllObjectIDs();

        double                      time  = -3.0;
        scenarioengine::ReplayEntry entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
        EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
        EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
        EXPECT_NEAR(entry.state.pos.x, 10.0, 1E-3);
        EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

        entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
        EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
        EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
        EXPECT_NEAR(entry.state.pos.x, 10.0, 1E-3);
        EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

        entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
        EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
        EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
        EXPECT_NEAR(entry.state.pos.x, 10.0, 1E-3);
        EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

        if (j == 0)
        {
            time  = -0.05;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 10.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 10.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 39.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            // Check timestep 0.0
            time  = 0.0;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, 0.0, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 10.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, 0.0, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 10.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, 0.0, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 40.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            // Check timestep after 0.0
            time  = dt;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 111.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 12.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 41.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);
        }

        if (j == 2)  // additional restart tests
        {
            // Check timestep before 0.0
            time  = -0.1;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 10.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 10.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 138.29, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            // Check timestep 0.0
            time  = 0.0;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, 0.0, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 10.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, 0.0, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 10.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, 0.0, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 139.398, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[3], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost_-1");
            EXPECT_NEAR(entry.state.pos.x, 40.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            // Check timestep after 0.0
            time  = dt;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 111.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 12.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 140.528, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[3], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost_-1");
            EXPECT_NEAR(entry.state.pos.x, 41.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            // Check first restart
            time  = 2.1;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 131.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 52.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost_-1");
            EXPECT_NEAR(entry.state.pos.x, 167.248, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[3], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost_-1");
            EXPECT_NEAR(entry.state.pos.x, 61.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            time  = 2.2;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 132.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 54.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 169.248, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            time  = 2.3;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 232.008, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 56.0, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 170.748, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            time  = 5.3;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 270.748, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 116.000, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 314.255, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[3], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost_-2");
            EXPECT_NEAR(entry.state.pos.x, 215.748, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            time  = 8.1;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 312.748, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 172.000, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 363.997, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[3], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost_-2");
            EXPECT_NEAR(entry.state.pos.x, 257.748, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            time  = 8.2;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 314.124, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 174.000, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 365.997, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            time  = 8.3;
            entry = replay.GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
            EXPECT_NEAR(entry.state.pos.x, 414.255, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Target");
            EXPECT_NEAR(entry.state.pos.x, 176.000, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -4.5, 1E-3);

            entry = replay.GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.info.timeStamp, time, 1E-3);
            EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");
            EXPECT_NEAR(entry.state.pos.x, 367.977, 1E-3);
            EXPECT_NEAR(entry.state.pos.y, -1.5, 1E-3);

            // Also check a few entries in the csv log file, focus on scenario controlled entity "Target"
            std::vector<std::vector<std::string>> csv;
            ASSERT_EQ(SE_ReadCSVFile("csv_log.csv", csv, 6), 0);
            EXPECT_NEAR(std::stod(csv[1][1]), -3.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[61][44]), 10.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[61][47]), 20.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[61][50]), 0.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[82][1]), 2.1, 1E-3);
            EXPECT_NEAR(std::stod(csv[82][44]), 52.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[82][47]), 20.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[82][50]), 0.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[83][1]), -0.75, 1E-3);
            EXPECT_NEAR(std::stod(csv[83][44]), 54.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[83][47]), 20.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[83][50]), 0.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[142][1]), 2.2, 1E-3);
            EXPECT_NEAR(std::stod(csv[142][44]), 54.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[142][47]), 20.0, 1E-3);
            EXPECT_NEAR(std::stod(csv[142][50]), 0.0, 1E-3);
            // Read OSI file
            FILE* file = FileOpen("gt.osi", "rb");
            ASSERT_NE(file, nullptr);

            const int         max_msg_size          = 10000;
            char              msg_buf[max_msg_size] = {};
            int               msg_size;
            osi3::GroundTruth osi_gt;
            double            seconds = -1.0;

            double time_stamps[] = {0.0, 2.1, 2.2};

            // Focus on position and acceleration
            double pos_x[3][3] = {// for three timestamps and three entities
                                  {11.4, 11.3, 41.4},
                                  {132.4, 53.3, 62.4},
                                  {133.4, 55.3, 170.524}};

            double acc_x[3][3] = {// for three timestamps and three entities
                                  {0.0, 0.0, 0.0},
                                  {0.0, 0.0, 0.0},
                                  {0.0, 0.0, 0.0}};

            // Read OSI message size
            ASSERT_EQ(fread(reinterpret_cast<char*>(&msg_size), 1, sizeof(msg_size), file), sizeof(msg_size));
            ASSERT_LE(msg_size, max_msg_size);

            // Read first OSI message
            EXPECT_EQ(fread(msg_buf, 1, static_cast<size_t>(msg_size), file), static_cast<size_t>(msg_size));
            osi_gt.ParseFromArray(msg_buf, msg_size);

            seconds = osi_gt.mutable_timestamp()->seconds() + 1E-9 * osi_gt.mutable_timestamp()->nanos();

            EXPECT_NEAR(seconds, time_stamps[0], 1E-3);

            EXPECT_EQ(osi_gt.mutable_moving_object()->size(), 3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->x(), pos_x[0][0], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(1)->mutable_base()->mutable_position()->x(), pos_x[0][1], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(2)->mutable_base()->mutable_position()->x(), pos_x[0][2], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(0)->mutable_base()->mutable_acceleration()->x(), acc_x[0][0], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(1)->mutable_base()->mutable_acceleration()->x(), acc_x[0][1], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(2)->mutable_base()->mutable_acceleration()->x(), acc_x[0][2], 1E-3);

            // fast forward until 2.0 seconds
            while (seconds < 2.0 - SMALL_NUMBER)
            {
                // Read OSI message size
                ASSERT_EQ(fread(reinterpret_cast<char*>(&msg_size), 1, sizeof(msg_size), file), sizeof(msg_size));
                ASSERT_LE(msg_size, max_msg_size);

                // Read OSI message
                EXPECT_EQ(fread(msg_buf, 1, static_cast<size_t>(msg_size), file), static_cast<size_t>(msg_size));
                osi_gt.ParseFromArray(msg_buf, msg_size);

                seconds = osi_gt.mutable_timestamp()->seconds() + 1E-9 * osi_gt.mutable_timestamp()->nanos();
            }

            // Read second OSI message (should be at 2.1s)
            ASSERT_EQ(fread(reinterpret_cast<char*>(&msg_size), 1, sizeof(msg_size), file), sizeof(msg_size));
            ASSERT_LE(msg_size, max_msg_size);
            EXPECT_EQ(fread(msg_buf, 1, static_cast<size_t>(msg_size), file), static_cast<size_t>(msg_size));
            osi_gt.ParseFromArray(msg_buf, msg_size);

            seconds = osi_gt.mutable_timestamp()->seconds() + 1E-9 * osi_gt.mutable_timestamp()->nanos();

            EXPECT_NEAR(seconds, time_stamps[1], 1E-3);

            EXPECT_EQ(osi_gt.mutable_moving_object()->size(), 3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->x(), pos_x[1][0], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(1)->mutable_base()->mutable_position()->x(), pos_x[1][1], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(2)->mutable_base()->mutable_position()->x(), pos_x[1][2], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(0)->mutable_base()->mutable_acceleration()->x(), acc_x[1][0], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(1)->mutable_base()->mutable_acceleration()->x(), acc_x[1][1], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(2)->mutable_base()->mutable_acceleration()->x(), acc_x[1][2], 1E-3);

            // Read third OSI message (should be at 2.2s)
            ASSERT_EQ(fread(reinterpret_cast<char*>(&msg_size), 1, sizeof(msg_size), file), sizeof(msg_size));
            ASSERT_LE(msg_size, max_msg_size);
            EXPECT_EQ(fread(msg_buf, 1, static_cast<size_t>(msg_size), file), static_cast<size_t>(msg_size));
            osi_gt.ParseFromArray(msg_buf, msg_size);

            seconds = osi_gt.mutable_timestamp()->seconds() + 1E-9 * osi_gt.mutable_timestamp()->nanos();

            EXPECT_NEAR(seconds, time_stamps[2], 1E-3);

            EXPECT_EQ(osi_gt.mutable_moving_object()->size(), 3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(0)->mutable_base()->mutable_position()->x(), pos_x[2][0], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(1)->mutable_base()->mutable_position()->x(), pos_x[2][1], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(2)->mutable_base()->mutable_position()->x(), pos_x[2][2], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(0)->mutable_base()->mutable_acceleration()->x(), acc_x[2][0], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(1)->mutable_base()->mutable_acceleration()->x(), acc_x[2][1], 1E-3);
            EXPECT_NEAR(osi_gt.mutable_moving_object(2)->mutable_base()->mutable_acceleration()->x(), acc_x[2][2], 1E-3);

            fclose(file);
        }
    }
}

TEST(TestOsiReporter, AssignRoleTest)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/emergency_vehicle.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);

    const osi3::GroundTruth* osi_gt;
    osi_gt = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    SE_StepDT(0.001);

    EXPECT_EQ(osi_gt->moving_object(1).vehicle_classification().role(), osi3::MovingObject_VehicleClassification_Role_ROLE_POLICE);

    EXPECT_EQ(strcmp(SE_GetObjectModelFileName(1), "car_police.osgb"), 0);

    SE_Close();
}

TEST(EnvironmentTest, OSIForEnvironment)
{
    std::string              scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/environment_test.xosc";
    const osi3::GroundTruth* osi_gt;

    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    osi_gt = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    SE_StepDT(1.0);

    EXPECT_EQ(osi_gt->environmental_conditions().atmospheric_pressure(), 80000);
    EXPECT_EQ(osi_gt->environmental_conditions().fog(), osi3::EnvironmentalConditions_Fog_FOG_MODERATE_VISIBILITY);
    EXPECT_EQ(osi_gt->environmental_conditions().temperature(), 300);
    EXPECT_EQ(osi_gt->environmental_conditions().sun().azimuth(), 0.4);
    EXPECT_EQ(osi_gt->environmental_conditions().sun().elevation(), 0.3);
    EXPECT_EQ(osi_gt->environmental_conditions().sun().intensity(), 10000);
    EXPECT_EQ(osi_gt->environmental_conditions().ambient_illumination(),
              osi3::EnvironmentalConditions_AmbientIllumination_AMBIENT_ILLUMINATION_LEVEL8);
    EXPECT_EQ(osi_gt->environmental_conditions().precipitation(), osi3::EnvironmentalConditions_Precipitation_PRECIPITATION_HEAVY);
    EXPECT_EQ(osi_gt->environmental_conditions().clouds().fractional_cloud_cover(),
              osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_ZERO_OKTAS);
    EXPECT_EQ(osi_gt->environmental_conditions().wind().origin_direction(), 3.1415);
    EXPECT_EQ(osi_gt->environmental_conditions().wind().speed(), 10);
    EXPECT_EQ(osi_gt->environmental_conditions().time_of_day().seconds_since_midnight(), 37800);
    EXPECT_EQ(osi_gt->environmental_conditions().unix_timestamp(), 1700024400);

    SE_StepDT(1.0);

    EXPECT_EQ(osi_gt->environmental_conditions().time_of_day().seconds_since_midnight(), 37801);
    EXPECT_EQ(osi_gt->environmental_conditions().unix_timestamp(),
              1700024401);  // TimeOfDay animation is true, simulation time is 1.0s which is added to epoch time
    EXPECT_EQ(osi_gt->environmental_conditions().clouds().fractional_cloud_cover(),
              osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_ONE_OKTAS);

    SE_StepDT(1.0);

    EXPECT_EQ(osi_gt->environmental_conditions().time_of_day().seconds_since_midnight(), 37802);
    EXPECT_EQ(osi_gt->environmental_conditions().unix_timestamp(),
              1700024402);  // TimeOfDay animation is true, simulation time is 1.0s which is added to epoch time

    SE_Close();
}

TEST(EnvironmentTest, OSIFrictionScaleFactor)
{
    std::string              scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/environment_test.xosc";
    const osi3::GroundTruth* osi_gt;

    ASSERT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    osi_gt = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    // All wheels on road where we should have default friction, no scale factor
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(0).friction_coefficient(), 1.0000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(1).friction_coefficient(), 1.0000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(2).friction_coefficient(), 1.0000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(3).friction_coefficient(), 1.0000, 1E-3);

    SE_StepDT(0.95);
    // Front wheels on road with lower friction, rear wheels on road with default friction, no scale factor
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(0).friction_coefficient(), 0.8000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(1).friction_coefficient(), 0.8000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(2).friction_coefficient(), 1.0000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(3).friction_coefficient(), 1.0000, 1E-3);

    SE_StepDT(0.05);
    // Front wheels on road with lower friction, rear wheels on road with default friction, scale factor applied
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(0).friction_coefficient(), 0.7200, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(1).friction_coefficient(), 0.7200, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(2).friction_coefficient(), 0.9000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(3).friction_coefficient(), 0.9000, 1E-3);

    SE_StepDT(1.0);
    // All wheels on road with lower friction, scale factor applied
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(0).friction_coefficient(), 0.7200, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(1).friction_coefficient(), 0.7200, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(2).friction_coefficient(), 0.7200, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(3).friction_coefficient(), 0.7200, 1E-3);

    SE_StepDT(1.0);
    // Front wheels on road with default friction, rear wheels on road with lower friction, scale factor applied
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(0).friction_coefficient(), 0.9000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(1).friction_coefficient(), 0.9000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(2).friction_coefficient(), 0.7200, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(3).friction_coefficient(), 0.7200, 1E-3);

    SE_StepDT(1.0);
    // All wheels on road with default friction, scale factor applied
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(0).friction_coefficient(), 0.9000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(1).friction_coefficient(), 0.9000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(2).friction_coefficient(), 0.9000, 1E-3);
    EXPECT_NEAR(osi_gt->moving_object(0).vehicle_attributes().wheel_data(3).friction_coefficient(), 0.9000, 1E-3);

    SE_Close();
}

// Check that the OpenSCENARIO RoadCondition wetness is reported as water film height of all OSI lanes
TEST(EnvironmentTest, OSISurfaceWaterFilm)
{
    std::string              scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/environment_test.xosc";
    const osi3::GroundTruth* osi_gt;

    ASSERT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    // report the static ground truth, including the lanes, at every frame
    SE_SetOSIStaticReportMode(SE_OSIStaticReportMode::API);

    osi_gt = reinterpret_cast<const osi3::GroundTruth*>(SE_GetOSIGroundTruthRaw());

    auto expect_water_film_of_all_lanes = [&](double water_film)
    {
        ASSERT_GT(osi_gt->lane_size(), 0);
        for (const auto& lane : osi_gt->lane())
        {
            EXPECT_TRUE(lane.classification().has_road_condition());
            EXPECT_NEAR(lane.classification().road_condition().surface_water_film(), water_film, 1E-3);
        }
    };

    // no wetness set yet, dry road
    expect_water_film_of_all_lanes(0.0);

    SE_StepDT(1.0);  // environment action with wetness "wetWithPuddles" triggered
    expect_water_film_of_all_lanes(1.0);

    SE_StepDT(1.0);  // environment action with wetness "highFlooded" triggered
    expect_water_film_of_all_lanes(50.0);

    SE_Close();
}

#else
TEST(OSI, Tests)
{
    GTEST_SKIP();
}
#endif  // _RUN_OSI_TESTS

TEST(ParameterTest, GetTypedParameterValues)
{
    std::string scenario_file = "../../../resources/xosc/lane_change.xosc";
    SE_Init(scenario_file.c_str(), 0, 0, 0, 0);

    bool boolVar;
    int  retVal;
    retVal = SE_GetParameterBool("DummyParameter2", &boolVar);
    EXPECT_EQ(retVal, 0);
    EXPECT_EQ(boolVar, true);

    // Use common SE_Parameter class
    SE_Parameter param;
    param.name  = "DummyParameter2";
    bool value  = false;
    param.value = reinterpret_cast<void*>(&value);
    retVal      = SE_GetParameter(&param);
    EXPECT_EQ(retVal, 0);
    value = *reinterpret_cast<bool*>(param.value);
    EXPECT_EQ(value, true);

    value  = false;
    retVal = SE_SetParameter(param);
    EXPECT_EQ(retVal, 0);

    value  = true;
    retVal = SE_GetParameter(&param);
    EXPECT_EQ(retVal, 0);
    value = *reinterpret_cast<bool*>(param.value);
    EXPECT_EQ(value, false);

    // Unavailable
    retVal = SE_GetParameterBool("DoesNotExist", &boolVar);
    EXPECT_EQ(retVal, -1);

    // Set value
    SE_SetParameterBool("DummyParameter2", false);
    retVal = SE_GetParameterBool("DummyParameter2", &boolVar);
    EXPECT_EQ(retVal, 0);
    EXPECT_EQ(boolVar, false);

    // Wrong name
    retVal = SE_SetParameterBool("DummyParameter3", false);
    EXPECT_EQ(retVal, -1);

    // Wrong type
    retVal = SE_SetParameterInt("DummyParameter2", false);
    EXPECT_EQ(retVal, -1);

    // String
    const char* strVar;
    retVal = SE_GetParameterString("DummyParameter3", &strVar);
    EXPECT_EQ(retVal, 0);
    EXPECT_STREQ(strVar, "lane_change_param");

    retVal = SE_SetParameterString("DummyParameter3", "Kalle");
    EXPECT_EQ(retVal, 0);
    retVal = SE_GetParameterString("DummyParameter3", &strVar);
    EXPECT_EQ(retVal, 0);
    EXPECT_STREQ(strVar, "Kalle");

    retVal = SE_GetParameterString("DoesNotExist", &strVar);
    EXPECT_EQ(retVal, -1);

    double doubleValue = 0.0;
    param.name         = "DummyParameter";
    param.value        = &doubleValue;
    ASSERT_EQ(SE_GetParameter(&param), 0);
    EXPECT_DOUBLE_EQ(doubleValue, 2.0);
    doubleValue = 4.5;
    ASSERT_EQ(SE_SetParameter(param), 0);
    ASSERT_EQ(SE_GetParameterDouble("DummyParameter", &doubleValue), 0);
    EXPECT_DOUBLE_EQ(doubleValue, 4.5);

    std::string stringValue = "generic";
    const char* val         = stringValue.c_str();
    param.name              = "DummyParameter3";
    param.value             = &val;
    ASSERT_EQ(SE_SetParameter(param), 0);
    val = nullptr;
    ASSERT_EQ(SE_GetParameter(&param), 0);
    EXPECT_EQ(stringValue, std::string(val));

    SE_Close();
}

TEST(VariableTest, GetTypedVariableValues)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/lane_change_trig_by_variable.xosc";
    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    bool boolVar;
    int  retVal;
    retVal = SE_GetVariableBool("DummyVariable2", &boolVar);
    EXPECT_EQ(retVal, 0);
    EXPECT_EQ(boolVar, true);

    // Use common SE_Variable class
    SE_Variable var;
    var.name   = "DummyVariable2";
    bool value = false;
    var.value  = reinterpret_cast<void*>(&value);
    retVal     = SE_GetVariable(&var);
    EXPECT_EQ(retVal, 0);
    value = *reinterpret_cast<bool*>(var.value);
    EXPECT_EQ(value, true);

    value  = false;
    retVal = SE_SetVariable(var);
    EXPECT_EQ(retVal, 0);

    value  = true;
    retVal = SE_GetVariable(&var);
    EXPECT_EQ(retVal, 0);
    value = *reinterpret_cast<bool*>(var.value);
    EXPECT_EQ(value, false);

    // Unavailable
    retVal = SE_GetVariableBool("DoesNotExist", &boolVar);
    EXPECT_EQ(retVal, -1);

    // Set value
    SE_SetVariableBool("DummyVariable2", false);
    retVal = SE_GetVariableBool("DummyVariable2", &boolVar);
    EXPECT_EQ(retVal, 0);
    EXPECT_EQ(boolVar, false);

    // Wrong name
    retVal = SE_SetVariableBool("DummyVariable3", false);
    EXPECT_EQ(retVal, -1);

    // Wrong type
    retVal = SE_SetVariableInt("DummyVariable2", false);
    EXPECT_EQ(retVal, -1);

    // String
    const char* strVar;
    retVal = SE_GetVariableString("DummyVariable3", &strVar);
    EXPECT_EQ(retVal, 0);
    EXPECT_STREQ(strVar, "lane_change_var3");

    retVal = SE_SetVariableString("DummyVariable3", "Kalle");
    EXPECT_EQ(retVal, 0);
    retVal = SE_GetVariableString("DummyVariable3", &strVar);
    EXPECT_EQ(retVal, 0);
    EXPECT_STREQ(strVar, "Kalle");

    retVal = SE_GetParameterString("DoesNotExist", &strVar);
    EXPECT_EQ(retVal, -1);

    // verify no mixup between variable and parameter
    EXPECT_EQ(SE_GetParameterString("DummyParameter4", &strVar), 0);
    EXPECT_STREQ(strVar, "lane_change_param4");

    EXPECT_EQ(SE_GetVariableString("DummyParameter4", &strVar), 0);
    EXPECT_STREQ(strVar, "lane_change_var5");

    SE_Close();
}

TEST(ParameterTest, GenericAdditionalParameterAndVariableTypes)
{
    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_file("../../../EnvironmentSimulator/Unittest/xosc/lane_change_trig_by_variable.xosc"));
    pugi::xml_node root                   = doc.child("OpenSCENARIO");
    const char*    parameter_declarations = R"(
        <ParameterDeclaration name="generic_integer" parameterType="integer" value="-42"/>
        <ParameterDeclaration name="generic_uint" parameterType="unsignedInt" value="4000000000"/>
        <ParameterDeclaration name="generic_ushort" parameterType="unsignedShort" value="65535"/>
        <ParameterDeclaration name="generic_datetime" parameterType="dateTime" value="2025-01-01T10:00:00Z"/>)";
    const char*    variable_declarations  = R"(
        <VariableDeclaration name="generic_integer" variableType="integer" value="-42"/>
        <VariableDeclaration name="generic_uint" variableType="unsignedInt" value="4000000000"/>
        <VariableDeclaration name="generic_ushort" variableType="unsignedShort" value="65535"/>
        <VariableDeclaration name="generic_datetime" variableType="dateTime" value="2025-01-01T10:00:00Z"/>)";
    ASSERT_TRUE(root.child("ParameterDeclarations").append_buffer(parameter_declarations, strlen(parameter_declarations)));
    ASSERT_TRUE(root.child("VariableDeclarations").append_buffer(variable_declarations, strlen(variable_declarations)));

    std::ostringstream xml;
    doc.save(xml);
    ASSERT_EQ(SE_InitWithString(xml.str().c_str(), 0, 0, 0, 0), 0);

    int            int_value    = 0;
    unsigned int   uint_value   = 0;
    unsigned short ushort_value = 0;
    const char*    date_time    = nullptr;
    SE_Parameter   param{"generic_integer", &int_value};

    ASSERT_EQ(SE_GetParameter(&param), 0);
    EXPECT_EQ(int_value, -42);
    int_value = 17;
    ASSERT_EQ(SE_SetParameter(param), 0);
    int_value = 0;
    ASSERT_EQ(SE_GetParameter(&param), 0);
    EXPECT_EQ(int_value, 17);

    param = {"generic_uint", &uint_value};
    ASSERT_EQ(SE_GetParameter(&param), 0);
    EXPECT_EQ(uint_value, 4000000000u);
    uint_value = 42;
    ASSERT_EQ(SE_SetParameter(param), 0);
    uint_value = 0;
    ASSERT_EQ(SE_GetParameter(&param), 0);
    EXPECT_EQ(uint_value, 42u);

    param = {"generic_ushort", &ushort_value};
    ASSERT_EQ(SE_GetParameter(&param), 0);
    EXPECT_EQ(ushort_value, 65535u);
    ushort_value = 123;
    ASSERT_EQ(SE_SetParameter(param), 0);
    ushort_value = 0;
    ASSERT_EQ(SE_GetParameter(&param), 0);
    EXPECT_EQ(ushort_value, 123u);

    param = {"generic_datetime", &date_time};
    ASSERT_EQ(SE_GetParameter(&param), 0);
    ASSERT_STREQ(date_time, "2025-01-01T10:00:00Z");
    date_time = "2026-02-03T11:12:13.456+01:00";
    ASSERT_EQ(SE_SetParameter(param), 0);
    date_time = nullptr;
    ASSERT_EQ(SE_GetParameter(&param), 0);
    ASSERT_STREQ(date_time, "2026-02-03T11:12:13.456+01:00");

    SE_Variable var{"generic_integer", &int_value};
    int_value = 0;
    ASSERT_EQ(SE_GetVariable(&var), 0);
    EXPECT_EQ(int_value, -42);
    int_value = 17;
    ASSERT_EQ(SE_SetVariable(var), 0);
    int_value = 0;
    ASSERT_EQ(SE_GetVariable(&var), 0);
    EXPECT_EQ(int_value, 17);

    var        = {"generic_uint", &uint_value};
    uint_value = 0;
    ASSERT_EQ(SE_GetVariable(&var), 0);
    EXPECT_EQ(uint_value, 4000000000u);
    uint_value = 42;
    ASSERT_EQ(SE_SetVariable(var), 0);
    uint_value = 0;
    ASSERT_EQ(SE_GetVariable(&var), 0);
    EXPECT_EQ(uint_value, 42u);

    var          = {"generic_ushort", &ushort_value};
    ushort_value = 0;
    ASSERT_EQ(SE_GetVariable(&var), 0);
    EXPECT_EQ(ushort_value, 65535u);
    ushort_value = 123;
    ASSERT_EQ(SE_SetVariable(var), 0);
    ushort_value = 0;
    ASSERT_EQ(SE_GetVariable(&var), 0);
    EXPECT_EQ(ushort_value, 123u);

    var       = {"generic_datetime", &date_time};
    date_time = nullptr;
    ASSERT_EQ(SE_GetVariable(&var), 0);
    ASSERT_STREQ(date_time, "2025-01-01T10:00:00Z");
    date_time = "2026-02-03T11:12:13.456+01:00";
    ASSERT_EQ(SE_SetVariable(var), 0);
    date_time = nullptr;
    ASSERT_EQ(SE_GetVariable(&var), 0);
    ASSERT_STREQ(date_time, "2026-02-03T11:12:13.456+01:00");

    SE_Close();
}

static void paramDeclCallback(void*)
{
    static int counter  = 0;
    double     value[2] = {1.1, 1.5};

    if (counter < 2)
    {
        SE_SetParameterDouble("TargetSpeedFactor", value[counter]);
    }

    counter++;
}

TEST(ParameterTest, SetParameterValuesBeforeInit)
{
    double positions[3][2] = {
        {5.34382, 186.68215},  // TargetSpeedFactor = 1.1
        {8.83781, 240.59825},  // TargetSpeedFactor = 1.5
        {5.46730, 201.38161}   // TargetSpeedFactor = Default = 1.2
    };
    SE_ScenarioObjectState state;

    std::string scenario_file = "../../../resources/xosc/cut-in.xosc";

    for (int i = 0; i < 3 && SE_GetQuitFlag() != 1; i++)
    {
        SE_RegisterParameterDeclarationCallback(paramDeclCallback, 0);
        ASSERT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);
        ASSERT_EQ(SE_GetNumberOfObjects(), 2);

        while (SE_GetSimulationTime() < 5.0 - SMALL_NUMBER && SE_GetQuitFlag() != 1)
        {
            SE_StepDT(0.1);
        }

        // Check position of second vehicle
        SE_GetObjectState(1, &state);
        EXPECT_NEAR(state.x, positions[i][0], 1e-5);
        EXPECT_NEAR(state.y, positions[i][1], 1e-5);

        SE_Close();
    }
    SE_RegisterParameterDeclarationCallback(0, 0);
}

static void callbackParamVar(void*)
{
    SE_SetParameterDouble("DummyParameter", 3.0);
    SE_SetVariableBool("DummyVariable2", false);
}

TEST(ParameterTest, ReEvaluateExpressionsAfterCallback)
{
    double dummy_parameter;
    double dummy_parameter5;
    double dummy_variable;
    bool   dummy_variable2;

    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/lane_change_trig_by_variable.xosc";

    SE_RegisterParameterDeclarationCallback(callbackParamVar, 0);

    ASSERT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    SE_GetParameterDouble("DummyParameter", &dummy_parameter);
    SE_GetParameterDouble("DummyParameter5", &dummy_parameter5);
    SE_GetVariableDouble("DummyVariable", &dummy_variable);
    SE_GetVariableBool("DummyVariable2", &dummy_variable2);

    EXPECT_EQ(dummy_parameter, 3.0);
    EXPECT_EQ(dummy_parameter5, 7.0);
    EXPECT_EQ(dummy_variable, -1.0);
    EXPECT_EQ(dummy_variable2, false);

    SE_Close();

    SE_RegisterParameterDeclarationCallback(0, 0);
}

TEST(TestGetAndSet, OverrideActionTest)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/override_action.xosc";
    const char* Scenario_file = scenario_file.c_str();
    double      dt            = 0.1;
    double      t             = 0.0;

    SE_OverrideActionList list;

    ASSERT_EQ(SE_Init(Scenario_file, 0, 0, 0, 0), 0);

    EXPECT_EQ(SE_GetOverrideActionStatus(0, &list), 0);
    EXPECT_EQ(list.throttle.active, false);
    EXPECT_DOUBLE_EQ(list.throttle.value, 0.0);
    EXPECT_DOUBLE_EQ(list.throttle.maxRate, -1.0);

    for (; t < 2.5 + SMALL_NUMBER; t += dt)
    {
        SE_StepDT(dt);
    }
    // Should still be no changes
    EXPECT_EQ(SE_GetOverrideActionStatus(0, &list), 0);
    EXPECT_EQ(list.throttle.active, false);
    EXPECT_DOUBLE_EQ(list.throttle.value, 0.0);
    EXPECT_DOUBLE_EQ(list.throttle.maxRate, -1.0);

    for (; t < 3.1 + SMALL_NUMBER; t += dt)
    {
        SE_StepDT(dt);
    }
    // Now there should be some settings done
    EXPECT_EQ(SE_GetOverrideActionStatus(0, &list), 0);
    EXPECT_EQ(list.throttle.active, true);
    EXPECT_DOUBLE_EQ(list.throttle.value, 0.5);
    EXPECT_DOUBLE_EQ(list.throttle.maxRate, 0.4);
    EXPECT_EQ(list.clutch.active, false);
    EXPECT_DOUBLE_EQ(list.clutch.value, 1.0);
    EXPECT_DOUBLE_EQ(list.clutch.maxRate, -1.0);
    EXPECT_EQ(list.steeringWheel.active, false);
    EXPECT_DOUBLE_EQ(list.steeringWheel.value, 0.0);
    EXPECT_DOUBLE_EQ(list.steeringWheel.maxRate, -1.0);

    for (; t < 5.1 + SMALL_NUMBER; t += dt)
    {
        SE_StepDT(dt);
    }
    EXPECT_EQ(SE_GetOverrideActionStatus(0, &list), 0);
    EXPECT_EQ(list.throttle.active, true);
    EXPECT_DOUBLE_EQ(list.throttle.value, 0.5);
    EXPECT_DOUBLE_EQ(list.throttle.maxRate, 0.4);
    EXPECT_EQ(list.clutch.active, true);
    EXPECT_DOUBLE_EQ(list.clutch.value, 0.7);
    EXPECT_DOUBLE_EQ(list.clutch.maxRate, 0.8);
    EXPECT_EQ(list.steeringWheel.active, false);
    EXPECT_NEAR(list.steeringWheel.value, 2 * M_PI, 0.01);

    for (; t < 7.1 + SMALL_NUMBER; t += dt)
    {
        SE_StepDT(dt);
    }
    EXPECT_EQ(SE_GetOverrideActionStatus(0, &list), 0);
    EXPECT_EQ(list.throttle.active, false);
    EXPECT_DOUBLE_EQ(list.throttle.value, 0.1);

    SE_Close();
}

TEST(TestGetAndSet, OverrideGearTest)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/override_action_with_group_type.xosc";
    const char* Scenario_file = scenario_file.c_str();
    double      dt            = 0.1;
    double      t             = 0.0;

    SE_OverrideActionList list;

    ASSERT_EQ(SE_Init(Scenario_file, 0, 0, 0, 0), 0);

    for (; t < 5.1 + SMALL_NUMBER; t += dt)
    {
        SE_StepDT(dt);
    }

    // Manual gear
    EXPECT_EQ(SE_GetOverrideActionStatus(0, &list), 0);
    EXPECT_EQ(list.gear.value_type, 0);
    EXPECT_EQ(list.gear.number, -2);

    for (; t < 7.0 + SMALL_NUMBER; t += dt)
    {
        SE_StepDT(dt);
    }

    // Automatic gea Automatic gearr
    EXPECT_EQ(SE_GetOverrideActionStatus(0, &list), 0);
    EXPECT_EQ(list.gear.value_type, 1);
    EXPECT_EQ(list.gear.active, true);
    EXPECT_EQ(list.gear.number, -1);

    SE_StepDT(dt);

    EXPECT_EQ(SE_GetOverrideActionStatus(0, &list), 0);
    EXPECT_EQ(list.gear.value_type, 1);
    EXPECT_EQ(list.gear.active, true);
    EXPECT_EQ(list.gear.number, 1);

    SE_StepDT(dt);

    EXPECT_EQ(SE_GetOverrideActionStatus(0, &list), 0);
    EXPECT_EQ(list.gear.value_type, 1);
    EXPECT_EQ(list.gear.active, false);
    EXPECT_EQ(list.gear.number, 0);

    SE_StepDT(dt);

    EXPECT_EQ(SE_GetOverrideActionStatus(0, &list), 0);
    EXPECT_EQ(list.gear.value_type, 1);
    EXPECT_EQ(list.gear.active, true);
    EXPECT_EQ(list.gear.number, 2);

    SE_Close();
}

TEST(TestGetAndSet, PropertyTest)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/VehiclePropertyTest.xosc";
    const char* Scenario_file = scenario_file.c_str();
    SE_Init(Scenario_file, 0, 0, 0, 0);

    // object 0, 3 properties
    EXPECT_EQ(SE_GetNumberOfProperties(0), 3);
    //    <Property name="model_id" value="1"/>
    //    <Property name="dummy0_1" value="2"/>
    //    <Property name="dummy0_2" value="3"/>
    EXPECT_STREQ(SE_GetObjectPropertyName(0, 0), "model_id");
    EXPECT_STREQ(SE_GetObjectPropertyName(0, 1), "dummy0_1");
    EXPECT_STREQ(SE_GetObjectPropertyName(0, 2), "dummy0_2");
    EXPECT_STREQ(SE_GetObjectPropertyValue(0, "model_id"), "1");
    EXPECT_STREQ(SE_GetObjectPropertyValue(0, "dummy0_1"), "2");
    EXPECT_STREQ(SE_GetObjectPropertyValue(0, "dummy0_2"), "3");
    // object 1, 4 properties
    //     <Property name="model_id" value="1"/>
    //     <Property name="dummy1_1" value="2"/>
    //     <Property name="dummy1_2" value="3"/>
    //     <Property name="dummy1_3" value="4"/>
    EXPECT_EQ(SE_GetNumberOfProperties(1), 4);
    EXPECT_STREQ(SE_GetObjectPropertyName(1, 0), "model_id");
    EXPECT_STREQ(SE_GetObjectPropertyName(1, 1), "dummy1_1");
    EXPECT_STREQ(SE_GetObjectPropertyName(1, 2), "dummy1_2");
    EXPECT_STREQ(SE_GetObjectPropertyName(1, 3), "dummy1_3");
    // propertyIndex exceeds both limits
    EXPECT_STREQ(SE_GetObjectPropertyName(1, -1), "");
    EXPECT_STREQ(SE_GetObjectPropertyName(1, 4), "");
    // propertyName does not exist
    EXPECT_STREQ(SE_GetObjectPropertyValue(1, "superdummy"), "");

    // object 2, 0 properties
    EXPECT_EQ(SE_GetNumberOfProperties(2), 0);
    EXPECT_STREQ(SE_GetObjectPropertyName(2, 0), "");
    EXPECT_STREQ(SE_GetObjectPropertyValue(2, "model_id"), "");

    // object -1 and 3, does not exist
    EXPECT_EQ(SE_GetNumberOfProperties(3), -1);
    EXPECT_EQ(SE_GetNumberOfProperties(-1), -1);

    SE_Close();
}

TEST(RoadSign, TestValidityRecord)
{
    std::string scenario_file = "../../../resources/xosc/distance_test.xosc";
    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    int n_Objects = SE_GetNumberOfObjects();
    EXPECT_EQ(n_Objects, 2);

    EXPECT_EQ(SE_GetNumberOfRoadSigns(1), 19);
    EXPECT_EQ(SE_GetNumberOfRoadSignValidityRecords(1, 0), 2);

    SE_RoadObjValidity validityRec;

    EXPECT_EQ(SE_GetRoadSignValidityRecord(1, 0, 0, &validityRec), 0);
    EXPECT_EQ(validityRec.fromLane, -3);
    EXPECT_EQ(validityRec.toLane, -1);

    EXPECT_EQ(SE_GetRoadSignValidityRecord(1, 0, 1, &validityRec), 0);
    EXPECT_EQ(validityRec.fromLane, 1);
    EXPECT_EQ(validityRec.toLane, 3);

    EXPECT_EQ(SE_GetNumberOfRoadSignValidityRecords(1, 11), 3);

    EXPECT_EQ(SE_GetRoadSignValidityRecord(1, 11, 0, &validityRec), 0);
    EXPECT_EQ(validityRec.fromLane, -3);
    EXPECT_EQ(validityRec.toLane, -2);

    EXPECT_EQ(SE_GetRoadSignValidityRecord(1, 11, 1, &validityRec), 0);
    EXPECT_EQ(validityRec.fromLane, 1);
    EXPECT_EQ(validityRec.toLane, 2);

    EXPECT_EQ(SE_GetRoadSignValidityRecord(1, 11, 2, &validityRec), 0);
    EXPECT_EQ(validityRec.fromLane, 3);
    EXPECT_EQ(validityRec.toLane, 3);

    SE_Close();
}

TEST(ObjectIds, check_ids)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/init_test_objects_strange_order.xosc";
    const char* Scenario_file = scenario_file.c_str();
    int         i_init        = SE_Init(Scenario_file, 0, 0, 0, 0);
    ASSERT_EQ(i_init, 0);
    SE_StepDT(0.001);
    ASSERT_EQ(SE_GetId(0), 0);
    ASSERT_EQ(SE_GetId(1), 2);
    ASSERT_EQ(SE_GetId(2), 1);

    SE_Close();
}

void objectCallback(SE_ScenarioObjectState* state, void*)
{
    SE_ReportObjectRoadPos(state->id, state->roadId, 5, -2.3, state->s);
}

TEST(GatewayTest, TestReportToGatewayInCallback)
{
    std::string scenario_file = "../../../resources/xosc/cut-in.xosc";

    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    int n_Objects = SE_GetNumberOfObjects();
    EXPECT_EQ(n_Objects, 2);

    SE_RegisterObjectCallback(0, objectCallback, 0);

    SE_ScenarioObjectState state;
    SE_GetObjectState(0, &state);
    ASSERT_EQ(state.laneId, -3);

    SE_StepDT(0.01);
    SE_GetObjectState(0, &state);
    ASSERT_EQ(state.laneId, 5);
    ASSERT_DOUBLE_EQ(state.laneOffset, -2.3);

    SE_Close();
}

static void ghostParamDeclCB(void* user_arg)
{
    bool ghostMode = *reinterpret_cast<bool*>(user_arg);

    SE_SetParameterBool("GhostMode", ghostMode);
}

TEST(ExternalController, TestExternalDriver)
{
    const double defaultTargetSpeed = 50.0;
    const double curveWeight        = 30.0;
    const double throttleWeight     = 0.1;
    const double dt                 = 0.05;
    const double duration           = 35.0;
    bool         ghostMode[3]       = {false, true, true};

    void*                  vehicleHandle = 0;
    SE_SimpleVehicleState  vehicleState  = {0, 0, 0, 0, 0, 0, 0, 0};
    SE_ScenarioObjectState objectState;
    SE_RoadInfo            roadInfo;

    for (int i = 0; i < 3; i++)
    {
        SE_AddPath("../../../resources/xodr");
        SE_AddPath("../../../resources/xosc/Catalogs/Vehicles");

        SE_RegisterParameterDeclarationCallback(ghostParamDeclCB, &ghostMode[i]);

        ASSERT_EQ(SE_Init("../../../EnvironmentSimulator/code-examples/test-driver/test-driver.xosc", 0, 0, 0, 0), 0);

        // Lock object to the original lane
        // If setting to false, the object road position will snap to closest lane
        SE_SetLockOnLane(0, true);

        // Initialize the vehicle model, fetch initial state from the scenario
        SE_GetObjectState(0, &objectState);
        vehicleHandle = SE_SimpleVehicleCreate(objectState.x, objectState.y, objectState.h, 4.0, 0.0);
        SE_SimpleVehicleSteeringRate(vehicleHandle, 8.0);

        // show some road features, including road sensor
        SE_ViewerShowFeature(4 + 8, true);  // NODE_MASK_TRAIL_DOTS (1 << 2) & NODE_MASK_ODR_FEATURES (1 << 3),

        // Run for 40 seconds or until 'Esc' button is pressed
        while (SE_GetSimulationTime() < duration && SE_GetQuitFlag() != 1)
        {
            // Get road information at a point some speed dependent distance ahead
            double targetSpeed;
            if (ghostMode[i] == true)
            {
                // ghost version
                double ghost_speed = 0.0;
                double timestamp   = 0.0;
                if (i < 2)
                {
                    SE_GetRoadInfoAlongGhostTrail(0, 5 + 0.75 * vehicleState.speed, &roadInfo, &ghost_speed, &timestamp);
                }
                else
                {
                    SE_GetRoadInfoGhostTrailTime(0, SE_GetSimulationTime() + 0.25, &roadInfo, &ghost_speed);
                }
                targetSpeed = ghost_speed;
            }
            else
            {
                // Look ahead along the road, to establish target info for the driver model
                SE_GetRoadInfoAtDistance(0, 5 + 0.75 * vehicleState.speed, &roadInfo, 0, true);

                // Slow down when curve ahead - CURVE_WEIGHT is the tuning parameter
                targetSpeed = defaultTargetSpeed / (1 + curveWeight * fabs(roadInfo.angle));
            }

            // Steer towards where the point
            double steerAngle = roadInfo.angle;

            // Accelerate or decelerate towards target speed - THROTTLE_WEIGHT tunes magnitude
            double throttle = throttleWeight * (targetSpeed - vehicleState.speed);

            // Step vehicle model with driver input, but wait until time > 0
            if (SE_GetSimulationTime() > SMALL_NUMBER && !SE_GetPauseFlag())
            {
                SE_SimpleVehicleControlAnalog(vehicleHandle, dt, throttle, steerAngle);
            }

            // Fetch updated state and report to scenario engine
            SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);

            if (i == 0)
            {
                if (abs(SE_GetSimulationTime() - 11.0) < SMALL_NUMBER)
                {
                    SE_GetObjectState(0, &objectState);
                    EXPECT_NEAR(objectState.x, 215.890, 1e-3);
                    EXPECT_NEAR(objectState.y, 113.7833, 1e-3);
                    EXPECT_NEAR(objectState.h, 1.362, 1e-3);
                    EXPECT_NEAR(objectState.p, 6.246, 1e-3);
                }
                else if (abs(SE_GetSimulationTime() - 30.0) < SMALL_NUMBER)
                {
                    SE_GetObjectState(0, &objectState);
                    EXPECT_NEAR(objectState.x, 356.1844, 1e-3);
                    EXPECT_NEAR(objectState.y, 330.0822, 1e-3);
                    EXPECT_NEAR(objectState.h, 5.641, 1e-3);
                    EXPECT_NEAR(objectState.p, 0.046, 1e-3);
                }
            }
            else if (i == 1)
            {
                double speed2 = 0;
                if (abs(SE_GetSimulationTime() - 11.0) < SMALL_NUMBER)
                {
                    SE_GetObjectState(0, &objectState);
                    EXPECT_NEAR(objectState.x, 202.7794, 1e-3);
                    EXPECT_NEAR(objectState.y, 83.6756, 1e-3);
                    EXPECT_NEAR(objectState.h, 1.1387, 1e-3);
                    EXPECT_NEAR(objectState.p, 6.262, 1e-3);
                    if (ghostMode[i] == true)
                    {
                        SE_RoadInfo road_info2;
                        SE_GetRoadInfoGhostTrailTime(0, SE_GetSimulationTime(), &road_info2, &speed2);
                        EXPECT_NEAR(road_info2.global_pos_x, 206.9841, 1e-3);
                        EXPECT_NEAR(road_info2.global_pos_y, 93.1336, 1e-3);
                        EXPECT_NEAR(roadInfo.trail_heading, 1.2209, 1e-3);
                    }
                }
                else if (abs(SE_GetSimulationTime() - 30.0) < SMALL_NUMBER)
                {
                    SE_GetObjectState(0, &objectState);
                    EXPECT_NEAR(objectState.x, 382.4967, 1e-3);
                    EXPECT_NEAR(objectState.y, 301.0150, 1e-3);
                    EXPECT_NEAR(objectState.h, 5.2658, 1e-3);
                    EXPECT_NEAR(objectState.p, 0.025, 1e-3);
                    if (ghostMode[i] == true)
                    {
                        SE_RoadInfo road_info3;
                        SE_GetRoadInfoGhostTrailTime(0, SE_GetSimulationTime(), &road_info3, &speed2);
                        EXPECT_NEAR(road_info3.global_pos_x, 388.5732, 1e-3);
                        EXPECT_NEAR(road_info3.global_pos_y, 290.6021, 1e-3);
                        EXPECT_NEAR(roadInfo.trail_heading, 5.1251, 1e-3);
                    }
                }
            }
            else if (i == 2)
            {
                SE_RoadInfo road_info2;
                double      speed3 = 0;
                if (abs(SE_GetSimulationTime() - 11.0) < SMALL_NUMBER)
                {
                    SE_GetObjectState(0, &objectState);
                    EXPECT_NEAR(objectState.x, 203.5033, 1e-3);
                    EXPECT_NEAR(objectState.y, 85.1421, 1e-3);
                    EXPECT_NEAR(objectState.h, 1.1469, 1e-3);
                    EXPECT_NEAR(objectState.p, 6.262, 1e-3);
                    if (ghostMode[i] == true)
                    {
                        SE_GetRoadInfoGhostTrailTime(0, SE_GetSimulationTime(), &road_info2, &speed3);
                        EXPECT_NEAR(road_info2.global_pos_x, 206.9841, 1e-3);
                        EXPECT_NEAR(road_info2.global_pos_y, 93.1336, 1e-3);
                        EXPECT_NEAR(roadInfo.trail_heading, 1.2234, 1e-3);
                    }
                }
                else if (abs(SE_GetSimulationTime() - 30.0) < SMALL_NUMBER)
                {
                    SE_GetObjectState(0, &objectState);
                    EXPECT_NEAR(objectState.x, 382.4663, 1e-3);
                    EXPECT_NEAR(objectState.y, 301.9093, 1e-3);
                    EXPECT_NEAR(objectState.h, 5.2655, 1e-3);
                    EXPECT_NEAR(objectState.p, 0.026, 1e-3);
                    if (ghostMode[i] == true)
                    {
                        SE_GetRoadInfoGhostTrailTime(0, SE_GetSimulationTime(), &road_info2, &speed3);
                        EXPECT_NEAR(road_info2.global_pos_x, 388.5732, 1e-3);
                        EXPECT_NEAR(road_info2.global_pos_y, 290.6021, 1e-3);
                        EXPECT_NEAR(roadInfo.trail_heading, 5.1483, 1e-3);
                    }
                }
            }

            // Report updated vehicle position and heading. z, pitch and roll will be aligned to the road
            SE_ReportObjectPosXYH(0, vehicleState.x, vehicleState.y, vehicleState.h);
            SE_ReportObjectWheelStatus(0, vehicleState.wheel_rotation, vehicleState.wheel_angle);
            SE_ReportObjectSpeed(0, vehicleState.speed);

            // Finally, update scenario using same time step as for vehicle model
            SE_StepDT(dt);
        }
        SE_SimpleVehicleDelete(vehicleHandle);
        SE_Close();
    }
    SE_RegisterParameterDeclarationCallback(0, 0);
}

TEST(ExternalController, TestGhostStandstillPhase)
{
    SE_SimpleVehicleState  vehicleState = {};
    SE_RoadInfo            roadInfo_dist;
    SE_ScenarioObjectState egoState, ghostState;
    SE_SetOption("bounding_boxes");              // see through bounding box view mode
    SE_SetOptionValue("ghost_trail_dt", "0.1");  // control ghost trail trajectory sampling
    const double dt = 0.1;

    ASSERT_EQ(SE_Init("../../../EnvironmentSimulator/Unittest/xosc/restart_ghost_from_zero_scenario.xosc", 0, 0, 0, 0), 0);

    // Fetch initial state from the scenario and initialize the simple vehicle model
    SE_GetObjectState(0, &egoState);
    void* vehicleHandle = SE_SimpleVehicleCreate(egoState.x, egoState.y, egoState.h, 4.0, egoState.speed);
    SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);

    // show some road features, including road sensor in case viewer is enabled
    SE_ViewerShowFeature(4 + 8, true);  // NODE_MASK_TRAIL_DOTS (1 << 2) & NODE_MASK_ODR_FEATURES (1 << 3),

    double ghost_speed_dist = 0.0;
    double timestamp        = 0.0;
    int    test_step        = 0;
    double time             = 0.0;

    while (SE_GetQuitFlag() == 0)  // Run until end of scenario
    {
        // Fetch two positions along ghost trail, first closest then 0.1m ahead
        int returnval_0 = SE_GetRoadInfoAlongGhostTrail(0, 0.0, &roadInfo_dist, &ghost_speed_dist, &timestamp);
        int returnval_1 = SE_GetRoadInfoAlongGhostTrail(0, 0.1, &roadInfo_dist, &ghost_speed_dist, &timestamp);

        ASSERT_EQ(returnval_0, 0);  // first call should always succeed, as we are exactly on the ghost trail

        if (time > 5.5 - SMALL_NUMBER && time < 8.6 - SMALL_NUMBER)
        {
            // when reaching the standstill ghost, we can't look ahead
            ASSERT_EQ(returnval_1, -5);
        }
        else
        {
            ASSERT_EQ(returnval_1, 0);
        }

        // Accelerate or decelerate towards target speed
        SE_SimpleVehicleControlAnalog(vehicleHandle, dt, 0.2 * (ghost_speed_dist - vehicleState.speed), 0.0);

        // Fetch updated state and report to scenario engine
        SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);

        // Report updated vehicle position and heading. z, pitch and roll will be aligned to the road
        SE_ReportObjectPosXYH(0, vehicleState.x, vehicleState.y, vehicleState.h);

        // Finally, update scenario using same time step as for vehicle model
        SE_StepDT(dt);
        time = SE_GetSimulationTime();

        SE_GetObjectState(0, &egoState);
        SE_GetObjectState(1, &ghostState);  // Ego ghost

        switch (test_step)
        {
            case 0:
                if (time > 6.0 - SMALL_NUMBER)
                {
                    EXPECT_NEAR(egoState.x, 75.9186, 1e-3);
                    EXPECT_NEAR(ghostState.x, 75.5, 1e-3);
                    test_step++;
                }
                break;
            case 1:
                if (time > 7.5 - SMALL_NUMBER)
                {
                    EXPECT_NEAR(egoState.x, 75.9488, 1e-3);
                    EXPECT_NEAR(ghostState.x, 75.5, 1e-3);
                    test_step++;
                }
                break;
            case 2:
                if (time > 9 - SMALL_NUMBER)
                {
                    EXPECT_NEAR(egoState.x, 77.5748, 1e-3);
                    EXPECT_NEAR(ghostState.x, 78.25, 1e-3);
                    test_step++;
                }
                break;
        }
    }

    SE_SimpleVehicleDelete(vehicleHandle);
    SE_Close();
}

TEST(ExternalController, TestPositionAlignment)
{
    void* vehicleHandle = 0;

    SE_SimpleVehicleState  vehicleState = {0, 0, 0, 0, 0, 0, 0, 0};
    SE_ScenarioObjectState objectState;
    SE_RoadInfo            roadInfo;
    const double           throttleWeight = 0.1;
    const int              n_tests        = 5;
    int                    test_index     = 0;
    double                 dt             = 0.05;
    double                 z_rel          = 0.0;
    double                 p_rel          = 0.0;
    struct
    {
        double time;
        double x;
        double y;
        double z;
        double h;
        double p;
        double r;
    } test[n_tests] = {{6.0000, 101.7060, 98.9441, -0.8233, 1.5596, 6.2802, 0.4947},
                       {13.5000, 15.1105, 200.7293, 9.7807, 2.9916, 5.9917, 0.0002},
                       {18.9500, -79.2266, 163.9872, 9.0113, 4.0320, 0.2902, 6.2829},
                       {19.0000, -79.8336, 163.2279, 8.7266, 4.0415, 0.2894, 6.2829},
                       {20.0000, -90.3798, 146.9278, 3.5047, 4.2324, 0.5000, 0.2000}};

    SE_AddPath("../../../resources/models");

    ASSERT_EQ(SE_Init("../../../EnvironmentSimulator/Unittest/xosc/follow_ghost_align_position.xosc", 0, 0, 0, 0), 0);

    // Lock object to the original lane
    // If setting to false, the object road position will snap to closest lane
    SE_SetLockOnLane(0, true);

    // Initialize the vehicle model, fetch initial state from the scenario
    SE_GetObjectState(0, &objectState);
    vehicleHandle = SE_SimpleVehicleCreate(objectState.x, objectState.y, objectState.h, 4.0, 0.0);
    SE_SimpleVehicleSteeringRate(vehicleHandle, 6.0);

    // show some road features, including road sensor
    SE_ViewerShowFeature(4 + 8, true);  // NODE_MASK_TRAIL_DOTS (1 << 2) & NODE_MASK_ODR_FEATURES (1 << 3),

    int counter = 0;

    // Run for specified duration or until 'Esc' button is pressed
    while (SE_GetQuitFlag() != 1)
    {
        // Get road information at a point some speed dependent distance ahead
        double targetSpeed;
        double ghost_speed = 0.0;
        SE_GetRoadInfoGhostTrailTime(0, SE_GetSimulationTime() + 0.25, &roadInfo, &ghost_speed);

        targetSpeed = ghost_speed;

        // Steer towards where the point
        double steerAngle = roadInfo.angle;

        // Accelerate or decelerate towards target speed - THROTTLE_WEIGHT tunes magnitude
        double throttle = throttleWeight * (targetSpeed - vehicleState.speed);

        // Step vehicle model with driver input, but wait until time > 0
        if (SE_GetSimulationTime() > 0 && !SE_GetPauseFlag())
        {
            SE_SimpleVehicleControlAnalog(vehicleHandle, dt, throttle, steerAngle);
        }

        // Fetch updated state and report to scenario engine
        SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);

        // Report updated vehicle position and heading. z, pitch and roll will be aligned to the road

        if (test_index < 4)
        {
            SE_SetObjectPositionMode(0,
                                     SE_PositionModeType::SE_SET,
                                     SE_PositionMode::SE_H_ABS | SE_PositionMode::SE_Z_REL | SE_PositionMode::SE_P_REL | SE_PositionMode::SE_R_REL);
            SE_ReportObjectPos(0, vehicleState.x, vehicleState.y, z_rel, vehicleState.h, p_rel, 0.0);
        }
        else
        {
            SE_SetObjectPositionMode(0,
                                     SE_PositionModeType::SE_SET,
                                     SE_PositionMode::SE_H_ABS | SE_PositionMode::SE_Z_REL | SE_PositionMode::SE_P_ABS | SE_PositionMode::SE_R_REL);
            SE_ReportObjectPos(0, vehicleState.x, vehicleState.y, 0.0, vehicleState.h, 0.5, 0.2);
        }

        // wheel status (revolution and steering angles)
        SE_ReportObjectWheelStatus(0, vehicleState.wheel_rotation, vehicleState.wheel_angle);

        // speed (along vehicle longitudinal (x) axis)
        SE_ReportObjectSpeed(0, vehicleState.speed);

        // Finally, update scenario using same time step as for vehicle model
        SE_StepDT(dt);

        if (test_index < n_tests && SE_GetSimulationTime() > test[test_index].time - SMALL_NUMBER)
        {
            SE_GetObjectState(0, &objectState);
            EXPECT_NEAR(objectState.x, test[test_index].x, 1e-4);
            EXPECT_NEAR(objectState.y, test[test_index].y, 1e-4);
            EXPECT_NEAR(objectState.z, test[test_index].z + z_rel, 1e-4);
            EXPECT_NEAR(objectState.h, test[test_index].h, 1e-4);
            EXPECT_NEAR(objectState.p, test[test_index].p + p_rel, 1e-4);
            EXPECT_NEAR(objectState.r, test[test_index].r, 1e-4);
            if (test_index == 1)
            {
                z_rel = 2.0;
                p_rel = 0.1;
            }
            else if (test_index == 3)
            {
                z_rel = 0.0;
                p_rel = 0.0;
            }

            test_index++;
        }
        counter++;
    }
    SE_SimpleVehicleDelete(vehicleHandle);
    SE_Close();
}

TEST(PositionMode, TestRoadAlignmentModes)
{
    struct
    {
        double time;
        double x;
        double y;
        double z;
        double h;
        double p;
        double r;
    } result[2][4] = {{{10.0, 100.7837, 89.3162, -0.7335, 3.0351, 0.000, 0.000},
                       {10.0, 75.249, 87.375, 33.144, 2.677, 0.067, 0.000},
                       {10.0, 70.115, 87.356, 7.888, 2.245, 0.070, 5.629},
                       {10.0, 60.000, 70.000, 2.000, 2.356, 0.152, 6.083}},
                      {{17.0, 13.1768, 200.6763, 11.3434, 3.0114, 0.000, 0.000},
                       {17.0, -35.413, 98.073, 16.592, 3.265, 0.154, 0.000},
                       {17.0, -31.555, 100.000, 28.494, 3.142, 6.050, 5.971},
                       {17.0, -24.000, 70.000, 28.600, 3.142, 5.977, 6.083}}};

    SE_AddPath("../../../EnvironmentSimulator/Unittest/xodr");
    SE_AddPath("../../../resources/xosc/Catalogs/Pedestrians");
    SE_AddPath("../../../resources/models");

    double dt = 0.1;

    ASSERT_EQ(SE_Init("../../../EnvironmentSimulator/code-examples/position-mode/skater.xosc", 0, 0, 0, 0), 0);

    int state        = 0;
    int result_state = 0;
    while (SE_GetQuitFlag() == 0)
    {
        if (state == 0 && SE_GetSimulationTime() > 5.0 - SMALL_NUMBER)
        {
            SE_ReportObjectPosMode(
                0,
                std::nanf(""),
                std::nanf(""),
                0.0,
                1.57,
                0.0,
                0.0,
                SE_PositionMode::SE_H_REL | SE_PositionMode::SE_P_ABS | SE_PositionMode::SE_R_ABS);  // report only (relative) heading
            SE_SetObjectPositionMode(0,
                                     SE_PositionModeType::SE_UPDATE,
                                     SE_PositionMode::SE_H_REL | SE_PositionMode::SE_P_ABS | SE_PositionMode::SE_R_ABS);
            SE_ReportObjectSpeed(0, 20.0);

            state++;
        }
        else if (state == 1 && SE_GetSimulationTime() > 15.0 - SMALL_NUMBER)
        {
            SE_ReportObjectPosMode(0,
                                   std::nanf(""),
                                   std::nanf(""),
                                   1.0,
                                   0.0,
                                   0.0,
                                   0.0,
                                   SE_PositionMode::SE_Z_REL | SE_PositionMode::SE_H_REL | SE_PositionMode::SE_P_ABS |
                                       SE_PositionMode::SE_R_ABS);  // report only (relative) heading

            SE_SetObjectPositionMode(0,
                                     SE_PositionModeType::SE_UPDATE,
                                     SE_PositionMode::SE_Z_REL | SE_PositionMode::SE_H_REL | SE_PositionMode::SE_P_ABS | SE_PositionMode::SE_R_ABS);

            SE_ReportObjectSpeed(0, 30.0);

            state++;
        }

        if (result_state < 2 && SE_GetSimulationTime() > result[result_state][0].time - SMALL_NUMBER)
        {
            SE_ScenarioObjectState obj_state;
            for (int i = 0; i < 4; i++)
            {
                SE_GetObjectState(i, &obj_state);
                EXPECT_NEAR(obj_state.x, result[result_state][i].x, 1e-3);
                EXPECT_NEAR(obj_state.y, result[result_state][i].y, 1e-3);
                EXPECT_NEAR(obj_state.z, result[result_state][i].z, 1e-3);
                EXPECT_NEAR(obj_state.h, result[result_state][i].h, 1e-3);
                EXPECT_NEAR(obj_state.p, result[result_state][i].p, 1e-3);
                EXPECT_NEAR(obj_state.r, result[result_state][i].r, 1e-3);
            }
            result_state++;
        }

        SE_StepDT(dt);
    }

    SE_Close();
    SE_ClearPaths();
}

TEST(TestGetAndSet, SeedTest)
{
    std::string scenario_file = "../../../resources/xosc/cut-in.xosc";

    SE_SetSeed(12345);
    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);
    ASSERT_EQ(SE_GetNumberOfObjects(), 2);
    ASSERT_EQ(SE_GetSeed(), static_cast<unsigned int>(12345));

    SE_Close();
}

TEST(SimpleVehicleTest, TestControl)
{
    double dt = 0.01;

    std::string            scenario_file = "../../../resources/xosc/parking_lot.xosc";
    SE_SimpleVehicleState  vehicleState  = {0, 0, 0, 0, 0, 0, 0, 0};
    SE_ScenarioObjectState objectState;
    void*                  vehicleHandle = 0;

    EXPECT_EQ(SE_Init(scenario_file.c_str(), 1, 0, 0, 0), 0);
    ASSERT_EQ(SE_GetNumberOfObjects(), 3);

    ASSERT_EQ(SE_GetObjectState(0, &objectState), 0);
    EXPECT_NEAR(objectState.x, 1.800, 1e-3);
    EXPECT_NEAR(objectState.y, -358.000, 1e-3);
    EXPECT_NEAR(objectState.h, 1.570, 1e-3);

    vehicleHandle = SE_SimpleVehicleCreate(objectState.x, objectState.y, objectState.h, 4.0, 0.0);

    for (int i = 0; i < 200; i++)
    {
        SE_SimpleVehicleControlTarget(vehicleHandle, dt, 30.0, 0.2);
        SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);
        SE_ReportObjectPosXYH(0, vehicleState.x, vehicleState.y, vehicleState.h);

        SE_StepDT(dt);
    }

    SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);
    EXPECT_NEAR(vehicleState.x, -18.639, 1e-3);
    EXPECT_NEAR(vehicleState.y, -327.593, 1e-3);
    EXPECT_NEAR(vehicleState.h, 2.471, 1e-3);

    for (int i = 0; i < 200; i++)
    {
        SE_SimpleVehicleControlTarget(vehicleHandle, dt, 60.0, -0.2);
        SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);
        SE_ReportObjectPosXYH(0, vehicleState.x, vehicleState.y, vehicleState.h);

        SE_StepDT(dt);
    }

    SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);
    EXPECT_NEAR(vehicleState.x, -70.041, 1e-3);
    EXPECT_NEAR(vehicleState.y, -245.796, 1e-3);
    EXPECT_NEAR(vehicleState.h, 1.924, 1e-3);
    EXPECT_NEAR(vehicleState.speed, 60.000, 1e-3);

    SE_SimpleVehicleSetEngineBrakeFactor(vehicleHandle, 0.001);
    for (int i = 0; i < 200; i++)
    {
        SE_SimpleVehicleControlTarget(vehicleHandle, dt, 80.0, 0.0);
        SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);
        SE_ReportObjectPosXYH(0, vehicleState.x, vehicleState.y, vehicleState.h);
        SE_ReportObjectSpeed(0, vehicleState.speed);

        SE_StepDT(dt);
    }

    SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);
    EXPECT_NEAR(vehicleState.x, -117.600342, 1e-3);
    EXPECT_NEAR(vehicleState.y, -116.729, 1e-3);
    EXPECT_NEAR(vehicleState.h, 1.924, 1e-3);
    EXPECT_NEAR(vehicleState.speed, 70.0, 1e-3);  // Limited by the default speed 70 km/h

    // no drag factor
    SE_SimpleVehicleSetEngineBrakeFactor(vehicleHandle, 0.0);  // no engine brake
    for (int i = 0; i < 200; i++)
    {
        SE_SimpleVehicleControlBinary(vehicleHandle, dt, 0, 0);
        SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);
        SE_ReportObjectPosXYH(0, vehicleState.x, vehicleState.y, vehicleState.h);
        SE_ReportObjectSpeed(0, vehicleState.speed);

        SE_StepDT(dt);
    }

    SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);
    EXPECT_NEAR(vehicleState.x, -166.007, 1e-3);
    EXPECT_NEAR(vehicleState.y, 14.636, 1e-3);
    EXPECT_NEAR(vehicleState.h, 1.924, 1e-3);
    EXPECT_NEAR(vehicleState.speed, 70.0, 1e-3);

    // Strong drag factor
    SE_SimpleVehicleSetEngineBrakeFactor(vehicleHandle, 0.005);
    for (int i = 0; i < 600; i++)
    {
        SE_SimpleVehicleControlAnalog(vehicleHandle, dt, 0, 0);  // no throttle -> engine brake applied
        SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);
        SE_ReportObjectPosXYH(0, vehicleState.x, vehicleState.y, vehicleState.h);
        SE_ReportObjectSpeed(0, vehicleState.speed);

        SE_StepDT(dt);
    }

    SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);
    EXPECT_NEAR(vehicleState.x, -211.792, 1e-3);
    EXPECT_NEAR(vehicleState.y, 138.885, 1e-3);
    EXPECT_NEAR(vehicleState.h, 1.924, 1e-3);
    EXPECT_NEAR(vehicleState.speed, 3.459, 1e-3);

    SE_SimpleVehicleDelete(vehicleHandle);
    SE_Close();
}

class APITestCutIn : public testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        EXPECT_EQ(SE_Init("../../../resources/xosc/cut-in.xosc", 0, 0, 0, 0), 0);
    }

    static void TearDownTestSuite()
    {
        SE_Close();
    }
};

TEST_F(APITestCutIn, TestGetName)
{
    ASSERT_EQ(SE_GetNumberOfObjects(), 2);

    EXPECT_STREQ(SE_GetObjectName(0), "Ego");
    EXPECT_STREQ(SE_GetObjectTypeName(0), "car_white");
    EXPECT_STREQ(SE_GetObjectModelFileName(0), "car_white.osgb");

    EXPECT_STREQ(SE_GetObjectName(1), "OverTaker");
    EXPECT_STREQ(SE_GetObjectTypeName(1), "car_red");
    EXPECT_STREQ(SE_GetObjectModelFileName(1), "car_red.osgb");
}

TEST_F(APITestCutIn, TestGetIdByName)
{
    EXPECT_EQ(SE_GetIdByName("OverTaker"), 1);
    EXPECT_EQ(SE_GetIdByName("Ego"), 0);
    EXPECT_EQ(SE_GetIdByName("NotExisting"), -1);
}

TEST(APITest, TestGetRoute)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/highway_exit_with_route.xosc";

    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    EXPECT_EQ(SE_GetNumberOfRoutePoints(0), 4);

    SE_RouteInfo route_info;
    SE_GetRoutePoint(0, 0, &route_info);
    EXPECT_EQ(route_info.t, -1.5);
    EXPECT_EQ(route_info.s, 15);
    EXPECT_EQ(route_info.x, 15);
    EXPECT_EQ(route_info.y, -1.5);
    EXPECT_EQ(route_info.osiLaneId, 6);
    SE_GetRoutePoint(0, 1, &route_info);
    EXPECT_EQ(route_info.t, -4.5);
    EXPECT_EQ(route_info.s, 150);
    EXPECT_EQ(route_info.x, 150);
    EXPECT_EQ(route_info.y, -4.5);
    EXPECT_EQ(route_info.osiLaneId, 30);

    SE_Close();
}

#ifdef _USE_OSG

static bool CheckFileExists(std::string filename, long long timestamp)
{
    struct stat fileStatus;

    if (stat(filename.c_str(), &fileStatus) == 0)
    {
        if (fileStatus.st_mtime > timestamp)
        {
            return true;
        }
    }

    return false;
}

TEST(APITest, TestFetchImage)
{
    struct stat fileStatus;
    long long   oldModTime          = 0;
    int         max_pixel_deviation = 4;
    std::string screenshotFilename0 = "screen_shot_00000.tga";
    std::string screenshotFilename1 = "screen_shot_00001.tga";
    std::string screenshotFilename2 = "screen_shot_00002.tga";
    std::string screenshotFilename3 = "screen_shot_00003.tga";
    std::string screenshotFilename4 = "screen_shot_00004.tga";
    std::string screenshotFilename5 = "screen_shot_00005.tga";

    // Fetch timestamp of any old screenshot0
    if (stat(screenshotFilename0.c_str(), &fileStatus) == 0)
    {
        oldModTime = fileStatus.st_mtime;
    }

    const char* args[] =
        {"--osc", "../../../resources/xosc/cut-in_simple.xosc", "--headless", "--window", "60", "60", "800", "400", "--aa_mode", "4"};

    SE_SaveImagesToRAM(true);
    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);

    ASSERT_EQ(SE_GetNumberOfObjects(), 2);

    SE_Image image = {0, 0, 0, 0, 0};
    SE_FetchImage(&image);
    ASSERT_NE(image.data, nullptr);

    EXPECT_EQ(image.width, 800);
    EXPECT_EQ(image.height, 400);
    EXPECT_EQ(image.pixelSize, 3);

    // Check RGB color values of a random pixel x=222, y=250
    int pixelNr = ((400 - 1) - 250) * 800 + 222;                                      // image stored upside down
    EXPECT_NEAR(image.data[pixelNr * image.pixelSize + 2], 78, max_pixel_deviation);  // R
    EXPECT_NEAR(image.data[pixelNr * image.pixelSize + 1], 96, max_pixel_deviation);  // G
    EXPECT_NEAR(image.data[pixelNr * image.pixelSize + 0], 47, max_pixel_deviation);  // B

    // Save file for possible post processing or inspection
    SE_WriteTGA("offscreen0.tga", image.width, image.height, image.data, image.pixelSize, image.pixelFormat, true);

    // Verify that any screenshot file is old, since that feature has not been enabled yet
    EXPECT_EQ(CheckFileExists(screenshotFilename0, oldModTime), false);

    // SE_sleep(500);
    SE_StepDT(0.1);  // Step once to create another image
    SE_FetchImage(&image);
    SE_WritePPM("offscreen1.ppm", image.width, image.height, image.data, image.pixelSize, image.pixelFormat, true);

    EXPECT_EQ(image.width, 800);
    EXPECT_EQ(image.height, 400);
    EXPECT_EQ(image.pixelSize, 3);

    // Check pixel
    EXPECT_NEAR(image.data[pixelNr * image.pixelSize + 2], 70, max_pixel_deviation);  // R
    EXPECT_NEAR(image.data[pixelNr * image.pixelSize + 1], 83, max_pixel_deviation);  // G
    EXPECT_NEAR(image.data[pixelNr * image.pixelSize + 0], 45, max_pixel_deviation);  // B

    SE_StepDT(0.1);  // And another one

    SE_FetchImage(&image);
    SE_WritePPM("offscreen2.ppm", image.width, image.height, image.data, image.pixelSize, image.pixelFormat, true);
    EXPECT_EQ(image.width, 800);
    EXPECT_EQ(image.height, 400);
    EXPECT_EQ(image.pixelSize, 3);

    // Check pixel
    EXPECT_NEAR(image.data[pixelNr * image.pixelSize + 2], 75, max_pixel_deviation);  // R
    EXPECT_NEAR(image.data[pixelNr * image.pixelSize + 1], 90, max_pixel_deviation);  // G
    EXPECT_NEAR(image.data[pixelNr * image.pixelSize + 0], 45, max_pixel_deviation);  // B

    // Verify that we can't fetch images when feature disabled
    EXPECT_EQ(SE_SaveImagesToRAM(false), 0);
    SE_StepDT(0.1);
    EXPECT_EQ(SE_FetchImage(&image), -1);

    // Now test screenshot functionality, starting with creating just two images
    EXPECT_EQ(SE_SaveImagesToFile(2), 0);

    // Check timestamp again of any old screenshot0
    EXPECT_EQ(CheckFileExists(screenshotFilename0, oldModTime), false);

    // Run a few steps to create the screenshot images
    for (int i = 0; i < 3; i++)
        SE_StepDT(0.1);
    SE_sleepMilliseconds(100);  // Allow for last image to be created (running in a separate thread)

    EXPECT_EQ(CheckFileExists(screenshotFilename0, oldModTime), true);
    ASSERT_EQ(stat(screenshotFilename0.c_str(), &fileStatus), 0);
    oldModTime = fileStatus.st_mtime;                                       // use timestamp of first image as base for following comparisons
    EXPECT_EQ(CheckFileExists(screenshotFilename1, oldModTime - 1), true);  // -1 since timestamps could be equal
    // Make sure no screenshot2 has been created
    EXPECT_EQ(CheckFileExists(screenshotFilename2, oldModTime - 1), false);

    // Now test continuous snapshot functionality
    EXPECT_EQ(SE_SaveImagesToFile(-1), 0);

    for (int i = 0; i < 3; i++)
        SE_StepDT(0.1);         // step to create three additional screenshots
    SE_sleepMilliseconds(100);  // Allow for last image to be created (running in a separate thread)
    EXPECT_EQ(CheckFileExists(screenshotFilename2, oldModTime - 1), true);
    EXPECT_EQ(CheckFileExists(screenshotFilename3, oldModTime - 1), true);
    EXPECT_EQ(CheckFileExists(screenshotFilename4, oldModTime - 1), true);
    // Make sure no screenshot5 has been created
    EXPECT_EQ(CheckFileExists(screenshotFilename5, oldModTime - 1), false);

    SE_Close();
    SE_SaveImagesToRAM(false);
}

// Briefly show how to save generated model
// check the various modes, by simply comparing expected file size relations
#include "roadgeom.hpp"
TEST(SaveGeneratedModelTest, TestVariantsOfSaveGeneratedModel)
{
    const char* scenario_file = "../../../resources/xosc/parking_demo.xosc";
    const char* args[] =
        {"--osc", scenario_file, "--headless", "--window", "60", "60", "800", "400", "--path", "../../../resources/models", "--save_generated_model"};

    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(char*), args), 0);
    EXPECT_EQ(SE_GetNumberOfObjects(), 15);

    SE_SaveGeneratedModelToFileAll("parking_demo_generated_model_all.osgb");
    SE_SaveGeneratedModelToFileVisible("parking_demo_generated_model_visible.osgb");
    SE_SaveGeneratedModelToFileFiltered("parking_demo_generated_model_filtered1.osgb", ~0u);
    SE_SaveGeneratedModelToFileFiltered("parking_demo_generated_model_filtered2.osgb",
                                        roadgeom::NodeMask::NODE_MASK_ENV_MODEL | roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL);

    struct stat fileStatusAll;
    EXPECT_EQ(stat("parking_demo_generated_model_all.osgb", &fileStatusAll), 0);
    EXPECT_GT(fileStatusAll.st_size, 0);

    struct stat fileStatusVisible;
    EXPECT_EQ(stat("parking_demo_generated_model_visible.osgb", &fileStatusVisible), 0);
    EXPECT_LT(fileStatusVisible.st_size, fileStatusAll.st_size);

    struct stat fileStatusFiltered1;
    EXPECT_EQ(stat("parking_demo_generated_model_filtered1.osgb", &fileStatusFiltered1), 0);
    EXPECT_EQ(fileStatusFiltered1.st_size, fileStatusVisible.st_size);

    struct stat fileStatusFiltered2;
    EXPECT_EQ(stat("parking_demo_generated_model_filtered2.osgb", &fileStatusFiltered2), 0);
    EXPECT_LT(fileStatusFiltered2.st_size, fileStatusFiltered1.st_size);

    SE_Close();
}

#endif  // _USE_OSG

static void paramDeclCallbackSetRoute(void* args)
{
    double(*positions)[8] = reinterpret_cast<double(*)[8]>(args);
    static int counter    = 0;

    SE_SetParameterInt("StartRoadId", static_cast<int>(positions[counter][0]));
    SE_SetParameterInt("StartLaneId", static_cast<int>(positions[counter][1]));
    SE_SetParameterDouble("StartS", positions[counter][2]);
    SE_SetParameterDouble("StartH", positions[counter][3]);
    SE_SetParameterInt("EndRoadId", static_cast<int>(positions[counter][4]));
    SE_SetParameterInt("EndLaneId", static_cast<int>(positions[counter][5]));
    SE_SetParameterDouble("EndS", positions[counter][6]);
    SE_SetParameterDouble("EndH", positions[counter][7]);

    counter++;
}

TEST(DirectJunctionTest, TestVariousRoutes)
{
    // This test case will run the same scenario multiple times
    // each with a new route involving the direct junction
    // if the route can't be resolved esmini and test will fail
    // Additionally expected end positions are verified

    static double positions[][8] = {
        {1, -2, 50, 0.0, 5, -2, 50, 0.0},    // Start at road 1 lane -2, end at road 5 lane -2
        {1, -3, 50, 0.0, 3, -1, 50, 0.0},    // Start at road 1 lane -3, end at road 3 lane -1
        {5, -1, 40, M_PI, 1, -1, 10, M_PI},  // Start at road 1 lane -2, end at road 5 lane -2
        {3, -1, 50, M_PI, 1, -3, 10, M_PI},  // Start at road 1 lane -3, end at road 3 lane -1
    };

    double end_pos[][2] = {{250.000, -4.605}, {196.793, -23.858}, {0.000, -1.535}, {0.000, -7.675}};

    SE_ScenarioObjectState state;

    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/direct_junction.xosc";

    SE_AddPath("../../../resources/models");

    for (int i = 0; i < static_cast<int>(sizeof(positions) / sizeof(double[8])); i++)
    {
        SE_RegisterParameterDeclarationCallback(paramDeclCallbackSetRoute, &positions);
        ASSERT_EQ(SE_Init(scenario_file.c_str(), 1, 0, 0, 0), 0);
        ASSERT_EQ(SE_GetNumberOfObjects(), 1);

        while (SE_GetQuitFlag() != 1)
        {
            SE_StepDT(0.1);
        }

        // Check position of second vehicle
        SE_GetObjectState(0, &state);
        EXPECT_NEAR(state.x, end_pos[i][0], 1e-3);
        EXPECT_NEAR(state.y, end_pos[i][1], 1e-3);

        SE_Close();
    }
    SE_RegisterParameterDeclarationCallback(0, 0);
}

TEST(ReplayTest, TestMultiReplayDifferentTimeSteps)
{
    const char* args[2][2][7] = {
        // First run with smaller timsteps in first scenario
        {{"--osc", "../../../resources/xosc/follow_ghost.xosc", "--headless", "--record", "multirep_test1.dat", "--fixed_timestep", "0.01"},
         {"--osc",
          "../../../resources/xosc/left-hand-traffic_using_road_rule.xosc",
          "--headless",
          "--record",
          "multirep_test2.dat",
          "--fixed_timestep",
          "0.1"}},
        // Then run with smaller timsteps in second scenario
        {{"--osc", "../../../resources/xosc/follow_ghost.xosc", "--headless", "--record", "multirep_test1.dat", "--fixed_timestep", "0.1"},
         {"--osc",
          "../../../resources/xosc/left-hand-traffic_using_road_rule.xosc",
          "--headless",
          "--record",
          "multirep_test2.dat",
          "--fixed_timestep",
          "0.01"}}};

    SE_AddPath("../../../resources/models");

    for (int k = 0; k < 1; k++)
    {
        // Run the two scenarios, create dat files
        for (int i = 0; i < 2; i++)
        {
            ASSERT_EQ(SE_InitWithArgs(sizeof(args[k][i]) / sizeof(char*), args[k][i]), 0);

            while (SE_GetQuitFlag() != 1)
            {
                if (k == 0 && i == 0)
                    SE_StepDT(0.01);
                else if (k == 0 && i == 1)
                    SE_StepDT(0.1);
                else if (k == 1 && i == 0)
                    SE_StepDT(0.1);
                else if (k == 1 && i == 1)
                    SE_StepDT(0.01);
            }

            SE_Close();
        }

        // Check multi replay
        scenarioengine::Replay* replay = new scenarioengine::Replay(".", "multirep_test", "");
        std::vector<int>        ids    = replay->GetAllObjectIDs();
        EXPECT_EQ(ids.size(), 4);
        EXPECT_EQ(replay->GetNumberOfScenarios(), 2);

        double                      time  = -2.5;
        scenarioengine::ReplayEntry entry = replay->GetReplayEntryAtTimeBinary(ids[0], time);
        EXPECT_NEAR(entry.state.info.timeStamp, -2.5, 1E-3);
        EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");

        entry = replay->GetReplayEntryAtTimeBinary(ids[1], time);
        EXPECT_STREQ(entry.state.info.name.c_str(), "Ego_ghost");

        time  = -2.45;
        entry = replay->GetReplayEntryAtTimeBinary(ids[2], time);
        EXPECT_STREQ(entry.state.info.name.c_str(), "Ego");
        EXPECT_NEAR(entry.state.info.timeStamp, -2.45, 1E-3);

        time  = -2.40;
        entry = replay->GetReplayEntryAtTimeBinary(ids[3], time);
        EXPECT_NEAR(entry.state.info.timeStamp, -2.40, 1E-3);

        time  = 0.0;
        entry = replay->GetReplayEntryAtTimeBinary(ids[0], time);
        EXPECT_NEAR(entry.state.info.timeStamp, 0.0, 1E-3);
        EXPECT_NEAR(entry.state.info.id, 0, 1E-3);
        entry = replay->GetReplayEntryAtTimeBinary(ids[1], time);
        EXPECT_NEAR(entry.state.info.timeStamp, 0.0, 1E-3);
        EXPECT_NEAR(entry.state.info.id, 1, 1E-3);
        entry = replay->GetReplayEntryAtTimeBinary(ids[2], time);
        EXPECT_NEAR(entry.state.info.timeStamp, 0.0, 1E-3);
        EXPECT_NEAR(entry.state.info.id, 100, 1E-3);
        entry = replay->GetReplayEntryAtTimeBinary(ids[3], time);
        EXPECT_NEAR(entry.state.info.timeStamp, 0.0, 1E-3);
        EXPECT_NEAR(entry.state.info.id, 101, 1E-3);

        if (k == 0)
        {
            time  = 10.0;
            entry = replay->GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.pos.y, 276.1375, 1E-3);
            entry = replay->GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.pos.y, 318.7708, 1E-3);
            entry = replay->GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.pos.y, 334.0156, 1E-3);
            entry = replay->GetReplayEntryAtTimeBinary(ids[3], time);
            EXPECT_NEAR(entry.state.pos.y, 421.5150, 1E-3);
        }
        else
        {
            time  = 19.5;
            entry = replay->GetReplayEntryAtTimeBinary(ids[0], time);
            EXPECT_NEAR(entry.state.pos.y, 352.4716, 1E-3);
            entry = replay->GetReplayEntryAtTimeBinary(ids[1], time);
            EXPECT_NEAR(entry.state.pos.y, 358.5953, 1E-3);
            entry = replay->GetReplayEntryAtTimeBinary(ids[2], time);
            EXPECT_NEAR(entry.state.pos.y, 332.5147, 1E-3);
            entry = replay->GetReplayEntryAtTimeBinary(ids[3], time);
            EXPECT_NEAR(entry.state.pos.y, 419.4133, 1E-3);
        }

        delete replay;
    }
}

void ConditionCallbackInstance1(const char* element_name, double timestamp)
{
    EXPECT_STREQ(element_name, "act_start_condition");
    EXPECT_NEAR(timestamp, 0.1, 1E-4);
    EXPECT_NEAR(timestamp, SE_GetSimulationTime(), 1E-4);
}

TEST(EventCallbackTest, TestConditionCallback)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/highway_exit.xosc";

    SE_Init(scenario_file.c_str(), 0, 0, 0, 0);

    int n_Objects = SE_GetNumberOfObjects();
    EXPECT_EQ(n_Objects, 2);

    SE_RegisterConditionCallback(ConditionCallbackInstance1);

    // Just run for two steps such that the act gets started
    for (int i = 0; i < 2; i++)
    {
        SE_StepDT(0.1);
    }

    SE_Close();
}

void StoryBoardElementStateCallbackInstance1(const char* element_name, int type, int state, const char* full_path)
{
    static int counter = 0;
    const int  n_runs  = 18;
    struct
    {
        const char* name;
        double      time;
        int         type;
        int         state;
        const char* full_path;
    } state_target[n_runs] = {
        {"hwe_act", 0.1, 3, 2, "hwe_story::hwe_act"},                                                                      // Act, Running
        {"hwe_maneuvergroup", 0.1, 4, 2, "hwe_story::hwe_act::hwe_maneuvergroup"},                                         // ManeuverGroup, Running
        {"hwe_maneuver", 0.1, 5, 2, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver"},                                // Maneuver, Running
        {"slowdown event", 0.1, 6, 1, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver::slowdown event"},              // Event, Standby
        {"lanechange event", 0.1, 6, 1, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver::lanechange event"},          // Event, Standby
        {"slowdown event", 3.4, 6, 2, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver::slowdown event"},              // Event, Running
        {"slowdown", 3.4, 7, 2, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver::slowdown event::slowdown"},          // Action, Running
        {"slowdown", 4.4, 7, 3, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver::slowdown event::slowdown"},          // Action, Complete
        {"slowdown event", 4.4, 6, 3, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver::slowdown event"},              // Event, Complete
        {"lanechange event", 4.4, 6, 2, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver::lanechange event"},          // Event, Running
        {"lane change", 4.4, 7, 2, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver::lanechange event::lane change"},  // Action, Running
        {"lane change", 8.4, 7, 3, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver::lanechange event::lane change"},  // Action, Complete
        {"lanechange event", 8.4, 6, 3, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver::lanechange event"},          // Event, Complete
        {"hwe_maneuver", 8.4, 5, 3, "hwe_story::hwe_act::hwe_maneuvergroup::hwe_maneuver"},                                // Maneuver, Complete
        {"hwe_maneuvergroup", 8.4, 4, 3, "hwe_story::hwe_act::hwe_maneuvergroup"},                                         // ManeuverGroup, Complete
        {"hwe_act", 8.4, 3, 3, "hwe_story::hwe_act"},                                                                      // Act, Complete
        {"hwe_story", 8.4, 2, 3, "hwe_story"},                                                                             // Story, Complete
        {"storyBoard", 12.1, 1, 3, ""},                                                                                    // StoryBoard, Complete
    };

    if (counter < n_runs)
    {
        EXPECT_STREQ(element_name, state_target[counter].name);
        EXPECT_NEAR(SE_GetSimulationTime(), state_target[counter].time, 1E-4);
        EXPECT_EQ(type, state_target[counter].type);
        EXPECT_EQ(state, state_target[counter].state);
        EXPECT_STREQ(full_path, state_target[counter].full_path);
    }

    counter++;
}

TEST(EventCallbackTest, TestStoryboardElementStateCallback)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/highway_exit.xosc";

    SE_Init(scenario_file.c_str(), 0, 0, 0, 0);

    int n_Objects = SE_GetNumberOfObjects();
    EXPECT_EQ(n_Objects, 2);

    SE_RegisterStoryBoardElementStateChangeCallback(StoryBoardElementStateCallbackInstance1);

    // Just run until passed 12 seconds to cover the complete scenario
    for (int i = 0; i < 125; i++)
    {
        SE_StepDT(0.1);
    }

    SE_Close();
}

TEST(RoadmanagerTest, TestGetInfoAtDistance)
{
    std::string scenario_file = "../../../resources/xosc/slow-lead-vehicle.xosc";

    SE_Init(scenario_file.c_str(), 0, 0, 0, 0);

    int n_Objects = SE_GetNumberOfObjects();
    EXPECT_EQ(n_Objects, 2);

    SE_RoadInfo roadinfo;
    ASSERT_EQ(SE_GetRoadInfoAtDistance(0, -49, &roadinfo, 0, true), 0);
    EXPECT_NEAR(roadinfo.global_pos_x, 1.0, 1e-5);
    EXPECT_NEAR(roadinfo.global_pos_y, -1.535, 1e-5);
    EXPECT_NEAR(roadinfo.local_pos_x, -49.0, 1e-5);
    EXPECT_NEAR(roadinfo.local_pos_y, 0.0, 1e-5);

    ASSERT_EQ(SE_GetRoadInfoAtDistance(0, -51, &roadinfo, 0, true), -2);
    EXPECT_NEAR(roadinfo.global_pos_x, 0.0, 1e-5);
    EXPECT_NEAR(roadinfo.global_pos_y, -1.535, 1e-5);
    EXPECT_NEAR(roadinfo.local_pos_x, -50.0, 1e-5);
    EXPECT_NEAR(roadinfo.local_pos_y, 0.0, 1e-5);

    ASSERT_EQ(SE_GetRoadInfoAtDistance(0, 449, &roadinfo, 0, true), 0);
    EXPECT_NEAR(roadinfo.global_pos_x, 499.0, 1e-5);
    EXPECT_NEAR(roadinfo.global_pos_y, -1.535, 1e-3);
    EXPECT_NEAR(roadinfo.local_pos_x, 449.0, 1e-5);
    EXPECT_NEAR(roadinfo.local_pos_y, 0.0, 1e-5);

    ASSERT_EQ(SE_GetRoadInfoAtDistance(0, 451, &roadinfo, 0, true), -2);
    EXPECT_NEAR(roadinfo.global_pos_x, 500.0, 1e-5);
    EXPECT_NEAR(roadinfo.global_pos_y, -1.535, 1e-3);
    EXPECT_NEAR(roadinfo.local_pos_x, 450.0, 1e-5);
    EXPECT_NEAR(roadinfo.local_pos_y, 0.0, 1e-5);

    SE_Close();
}

TEST(RoadmanagerTest, TestGetPositionDiff)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/loomingAdvancedTest.xosc";
    double      dt            = 0.1;

    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    int n_Objects = SE_GetNumberOfObjects();
    EXPECT_EQ(n_Objects, 2);

    SE_PositionDiff diff;
    ASSERT_EQ(SE_GetDistanceToObject(0, 1, false, &diff), 0);
    EXPECT_EQ(diff.dLaneId, 0);
    EXPECT_NEAR(diff.ds, 245.1000, 1e-3);
    EXPECT_NEAR(diff.dt, 0.0, 1e-3);
    EXPECT_NEAR(diff.dx, 231.4086, 1e-3);
    EXPECT_NEAR(diff.dy, 53.693, 1e-3);
    EXPECT_EQ(diff.oppositeLanes, false);

    while (SE_GetSimulationTime() < 30.9)
    {
        SE_StepDT(dt);
    }

    ASSERT_EQ(SE_GetDistanceToObject(0, 1, true, &diff), 0);
    EXPECT_EQ(diff.dLaneId, 0);
    EXPECT_NEAR(diff.ds, 31.7639, 1e-3);
    EXPECT_NEAR(diff.dt, 0.0, 1e-3);
    EXPECT_NEAR(diff.dx, 19.2839, 1e-3);
    EXPECT_NEAR(diff.dy, -19.1543, 1e-3);
    EXPECT_EQ(diff.oppositeLanes, false);

    while (SE_GetSimulationTime() < 35.0)
    {
        SE_StepDT(dt);
    }

    ASSERT_EQ(SE_GetDistanceToObject(0, 1, false, &diff), 0);
    EXPECT_EQ(diff.dLaneId, -1);
    EXPECT_NEAR(diff.ds, -94.9739, 1e-3);
    EXPECT_NEAR(diff.dt, -3.0613, 1e-3);
    EXPECT_NEAR(diff.dx, -33.8099, 1e-3);
    EXPECT_NEAR(diff.dy, -68.1728, 1e-3);
    EXPECT_EQ(diff.oppositeLanes, true);

    SE_Close();
}

TEST(RoadmanagerTest, TestSimpleGetDistance)
{
    std::string  scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/object_teleport_delete.xosc";
    const double error         = 1e-3;

    ASSERT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);

    int n_Objects = SE_GetNumberOfObjects();
    ASSERT_EQ(n_Objects, 4);

    double distance, timestamp;
    int    ret = SE_SimpleGetDistanceToObject(0, 1, SE_RelativeDistanceType::REL_DIST_EUCLIDIAN, 200.0, &distance, &timestamp);
    EXPECT_EQ(ret, 0);
    EXPECT_NEAR(distance, 185.043, error);
    EXPECT_NEAR(timestamp, 0.0, error);

    ret = SE_SimpleGetDistanceToObject(0, 2, SE_RelativeDistanceType::REL_DIST_LATERAL, 200.0, &distance, &timestamp);
    EXPECT_EQ(ret, -2);

    ret = SE_SimpleGetDistanceToObject(0, 3, SE_RelativeDistanceType::REL_DIST_LONGITUDINAL, 200.0, &distance, &timestamp);
    EXPECT_EQ(ret, -2);

    SE_StepDT(0.1);

    // Object 1 is deleted
    ret = SE_SimpleGetDistanceToObject(0, 1, SE_RelativeDistanceType::REL_DIST_EUCLIDIAN, 200.0, &distance, &timestamp);
    EXPECT_EQ(ret, -1);

    SE_StepDT(0.1);

    // Object 3 is teleported close to ego
    ret = SE_SimpleGetDistanceToObject(0, 3, SE_RelativeDistanceType::REL_DIST_LONGITUDINAL, 200.0, &distance, &timestamp);
    EXPECT_EQ(ret, 0);
    EXPECT_NEAR(distance, 82.0, error);
    EXPECT_NEAR(timestamp, 0.2, error);

    while (SE_GetSimulationTime() < 2.5 - SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }
    // Object 2 cooldown from being out of range initially has not passed
    ret = SE_SimpleGetDistanceToObject(0, 2, SE_RelativeDistanceType::REL_DIST_LATERAL, 200.0, &distance, &timestamp);
    EXPECT_EQ(ret, -2);
    EXPECT_NEAR(timestamp, 0.0, error);

    while (SE_GetSimulationTime() < 3.2 - SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }

    // Object 2 is within 500m range and 3s cooldown has passed
    ret = SE_SimpleGetDistanceToObject(0, 2, SE_RelativeDistanceType::REL_DIST_LATERAL, 200.0, &distance, &timestamp);
    EXPECT_EQ(ret, 0);
    EXPECT_NEAR(distance, 0.0, error);
    EXPECT_NEAR(timestamp, 3.2, error);

    SE_Close();
}

TEST(RoadmanagerTest, CheckPreviousRoadIsCleared)
{
    std::string scenario_file = "../../../resources/xosc/slow-lead-vehicle.xosc";

    SE_Init(scenario_file.c_str(), 0, 0, 0, 0);

    EXPECT_EQ(SE_GetNumberOfObjects(), 2);

    SE_RoadInfo roadinfo;
    ASSERT_EQ(SE_GetRoadInfoAtDistance(0, 0, &roadinfo, 0, true), 0);
    EXPECT_EQ(roadinfo.roadId, 1);
    EXPECT_EQ(roadinfo.laneId, -1);

    SE_Close();

    SE_Init("../../../resources/xosc/parking_lot.xosc", 0, 0, 0, 0);

    EXPECT_EQ(SE_GetNumberOfObjects(), 3);

    ASSERT_EQ(SE_GetRoadInfoAtDistance(0, 0, &roadinfo, 0, true), -1);

    SE_Close();
}

TEST(ParamDistTest, TestRunAll)
{
#if _RUN_OSI_TESTS
    std::vector<std::string> gt = {
        "gt_1_of_12.osi",
        "gt_2_of_12.osi",
        "gt_3_of_12.osi",
        "gt_4_of_12.osi",
        "gt_5_of_12.osi",
        "gt_6_of_12.osi",
        "gt_7_of_12.osi",
        "gt_8_of_12.osi",
        "gt_9_of_12.osi",
        "gt_10_of_12.osi",
        "gt_11_of_12.osi",
        "gt_12_of_12.osi",
    };
#endif  // _RUN_OSI_TESTS

    std::vector<std::string> dat = {
        "cut-in_1_of_12.dat",
        "cut-in_2_of_12.dat",
        "cut-in_3_of_12.dat",
        "cut-in_4_of_12.dat",
        "cut-in_5_of_12.dat",
        "cut-in_6_of_12.dat",
        "cut-in_7_of_12.dat",
        "cut-in_8_of_12.dat",
        "cut-in_9_of_12.dat",
        "cut-in_10_of_12.dat",
        "cut-in_11_of_12.dat",
        "cut-in_12_of_12.dat",
    };

    std::vector<std::string> log = {
        "log_1_of_12.txt",
        "log_2_of_12.txt",
        "log_3_of_12.txt",
        "log_4_of_12.txt",
        "log_5_of_12.txt",
        "log_6_of_12.txt",
        "log_7_of_12.txt",
        "log_8_of_12.txt",
        "log_9_of_12.txt",
        "log_10_of_12.txt",
        "log_11_of_12.txt",
        "log_12_of_12.txt",
    };

    const char* value = SE_GetOptionValue("logfile_path");
    ASSERT_EQ(value, nullptr);

    // Fetch timestamp of any old run
    struct stat fileStatus;
    long long   oldModTime = 0;

    long long time_sample1 = 0;
    long long time_sample2 = 0;
    if (stat(log[0].c_str(), &fileStatus) == 0)
    {
        oldModTime = fileStatus.st_mtime;
    }

    if (stat(dat[0].c_str(), &fileStatus) == 0)
    {
        if (fileStatus.st_mtime > oldModTime)
        {
            oldModTime = fileStatus.st_mtime;
        }
    }

    if (stat(log[0].c_str(), &fileStatus) == 0)
    {
        if (fileStatus.st_mtime > oldModTime)
        {
            oldModTime = fileStatus.st_mtime;
        }
    }

    std::string scenario_file = "../../../resources/xosc/cut-in.xosc";
    EXPECT_EQ(SE_SetParameterDistribution("../../../resources/xosc/cut-in_parameter_set.xosc"), 0);

    EXPECT_EQ(SE_GetNumberOfPermutations(), 12);

    for (unsigned int i = 0; i < SE_GetNumberOfPermutations(); i++)
    {
        SE_Init(scenario_file.c_str(), 0, 0, 0, 1);

#if _RUN_OSI_TESTS
        SE_EnableOSIFile("gt.osi");
#endif  // _RUN_OSI_TESTS

        for (int j = 0; j < 50 && SE_GetQuitFlag() == 0; j++)
        {
            SE_StepDT(0.1);
        }

#if _RUN_OSI_TESTS
        SE_DisableOSIFile();
#endif  // _RUN_OSI_TESTS

        SE_Close();
    }

    EXPECT_EQ(SE_GetNumberOfPermutations(), 12);

    // Check that files have been created as expected
    for (unsigned int i = 0; i < SE_GetNumberOfPermutations(); i++)
    {
#if _RUN_OSI_TESTS
        EXPECT_EQ(stat(gt[i].c_str(), &fileStatus), 0);
        EXPECT_GE(fileStatus.st_mtime, oldModTime);
        EXPECT_GE(fileStatus.st_size, 0);
#endif  // _RUN_OSI_TESTS
        EXPECT_EQ(stat(dat[i].c_str(), &fileStatus), 0);
        EXPECT_GE(fileStatus.st_mtime, oldModTime);

        EXPECT_EQ(stat(log[i].c_str(), &fileStatus), 0);
        EXPECT_GE(fileStatus.st_mtime, oldModTime);

        if (i == 0)
        {
            time_sample1 = fileStatus.st_mtime;
        }
        if (i == 5)
        {
            time_sample2 = fileStatus.st_mtime;
        }
    }

    SE_sleepMilliseconds(20);

    // specify start at 4:th permutation, then expect automatic increment from there
    SE_SelectPermutation(3);
    do
    {
        SE_Init(scenario_file.c_str(), 0, 0, 0, 1);
        SE_EnableOSIFile("gt.osi");

        for (int j = 0; j < 50 && SE_GetQuitFlag() == 0; j++)
        {
            SE_StepDT(0.1);
        }

        SE_DisableOSIFile();
        SE_Close();

    } while (SE_GetPermutationIndex() >= 0 && static_cast<unsigned int>(SE_GetPermutationIndex()) + 1 < SE_GetNumberOfPermutations());

    // The first 3 files should be untouched, while the last 3 should be updated
    // check two samples, one from each category
    EXPECT_EQ(stat(log[0].c_str(), &fileStatus), 0);
    EXPECT_EQ(fileStatus.st_mtime, time_sample1);
    EXPECT_EQ(stat(log[5].c_str(), &fileStatus), 0);
    EXPECT_GE(fileStatus.st_mtime, time_sample2);

    SE_ResetParameterDistribution();
}

TEST(ParamDistTest, TestRunAllWithSE_Init)
{
#if _RUN_OSI_TESTS
    std::vector<std::string> gt = {
        "gt_1_of_12.osi",
        "gt_2_of_12.osi",
        "gt_3_of_12.osi",
        "gt_4_of_12.osi",
        "gt_5_of_12.osi",
        "gt_6_of_12.osi",
        "gt_7_of_12.osi",
        "gt_8_of_12.osi",
        "gt_9_of_12.osi",
        "gt_10_of_12.osi",
        "gt_11_of_12.osi",
        "gt_12_of_12.osi",
    };
#endif  // _RUN_OSI_TESTS

    std::vector<std::string> dat = {
        "cut-in_parameter_set_1_of_12.dat",
        "cut-in_parameter_set_2_of_12.dat",
        "cut-in_parameter_set_3_of_12.dat",
        "cut-in_parameter_set_4_of_12.dat",
        "cut-in_parameter_set_5_of_12.dat",
        "cut-in_parameter_set_6_of_12.dat",
        "cut-in_parameter_set_7_of_12.dat",
        "cut-in_parameter_set_8_of_12.dat",
        "cut-in_parameter_set_9_of_12.dat",
        "cut-in_parameter_set_10_of_12.dat",
        "cut-in_parameter_set_11_of_12.dat",
        "cut-in_parameter_set_12_of_12.dat",
    };

    std::vector<std::string> log = {
        "log_1_of_12.txt",
        "log_2_of_12.txt",
        "log_3_of_12.txt",
        "log_4_of_12.txt",
        "log_5_of_12.txt",
        "log_6_of_12.txt",
        "log_7_of_12.txt",
        "log_8_of_12.txt",
        "log_9_of_12.txt",
        "log_10_of_12.txt",
        "log_11_of_12.txt",
        "log_12_of_12.txt",
    };

    const char* value = SE_GetOptionValue("logfile_path");
    ASSERT_EQ(value, nullptr);

    // Fetch timestamp of any old run
    struct stat fileStatus;
    long long   oldModTime = 0;

    if (stat(log[0].c_str(), &fileStatus) == 0)
    {
        oldModTime = fileStatus.st_mtime;
    }

    if (stat(dat[0].c_str(), &fileStatus) == 0)
    {
        if (fileStatus.st_mtime > oldModTime)
        {
            oldModTime = fileStatus.st_mtime;
        }
    }

    if (stat(log[0].c_str(), &fileStatus) == 0)
    {
        if (fileStatus.st_mtime > oldModTime)
        {
            oldModTime = fileStatus.st_mtime;
        }
    }

    std::string  scenario_file = "../../../resources/xosc/cut-in_parameter_set.xosc";
    unsigned int i             = 0;
    for (;; i++)
    {
        EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 1), 0);

#if _RUN_OSI_TESTS
        SE_EnableOSIFile("gt.osi");
#endif  // _RUN_OSI_TESTS

        for (int j = 0; j < 50 && SE_GetQuitFlag() == 0; j++)
        {
            SE_StepDT(0.1);
        }

#if _RUN_OSI_TESTS
        SE_DisableOSIFile();
#endif  // _RUN_OSI_TESTS

        SE_Close();

        if (i == SE_GetNumberOfPermutations() - 1)
        {
            break;
        }
    }

    for (i = 0; i < SE_GetNumberOfPermutations(); i++)
    {
#if _RUN_OSI_TESTS
        EXPECT_EQ(stat(gt[i].c_str(), &fileStatus), 0);
        EXPECT_GE(fileStatus.st_mtime, oldModTime);
        EXPECT_GE(fileStatus.st_size, 0);
#endif  // _RUN_OSI_TESTS
        EXPECT_EQ(stat(dat[i].c_str(), &fileStatus), 0);
        EXPECT_GE(fileStatus.st_mtime, oldModTime);

        EXPECT_EQ(stat(log[i].c_str(), &fileStatus), 0);
        EXPECT_GE(fileStatus.st_mtime, oldModTime);
    }

    SE_ResetParameterDistribution();
}

TEST(GetFunctionsTest, TestGetAccelerations)
{
    std::string scenario_file = "../../../resources/xosc/cut-in_simple.xosc";

    EXPECT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);
    EXPECT_EQ(SE_GetNumberOfObjects(), 2);

    int    state    = 0;
    double acc_x    = 0.0;
    double acc_y    = 0.0;
    double acc_z    = 0.0;
    double acc_lat  = 0.0;
    double acc_long = 0.0;

    while (SE_GetSimulationTime() < 8.0 - SMALL_NUMBER && state < 4)
    {
        SE_StepDT(0.1);
        if (state == 0 && SE_GetSimulationTime() > 6.5 + SMALL_NUMBER)
        {
            EXPECT_EQ(SE_GetObjectAccelerationGlobalXYZ(1, &acc_x, &acc_y, &acc_z), 0);
            EXPECT_NEAR(acc_x, 0.0, 1e-3);
            EXPECT_NEAR(acc_y, 0.0, 1e-3);
            EXPECT_NEAR(acc_z, 0.0, 1e-3);

            EXPECT_EQ(SE_GetObjectAccelerationLocalLatLong(1, &acc_lat, &acc_long), 0);
            EXPECT_NEAR(acc_lat, 0.0, 1e-3);
            EXPECT_NEAR(acc_long, 0.0, 1e-3);

            state++;
        }
        else if (state == 1 && SE_GetSimulationTime() > 7.5 + SMALL_NUMBER)
        {
            EXPECT_EQ(SE_GetObjectAccelerationGlobalXYZ(1, &acc_x, &acc_y, &acc_z), 0);
            EXPECT_NEAR(acc_x, -0.054, 1e-3);
            EXPECT_NEAR(acc_y, -0.998, 1e-3);
            EXPECT_NEAR(acc_z, 0.0, 1e-3);

            EXPECT_EQ(SE_GetObjectAccelerationLocalLatLong(1, &acc_lat, &acc_long), 0);
            EXPECT_NEAR(acc_lat, -1.000, 1e-3);
            EXPECT_NEAR(acc_long, -0.001, 1e-3);

            state++;
        }
        else if (state == 2)
        {
            // Set explicit acceleration
            SE_ReportObjectAcc(1, 1.0, 2.0, 3.0);

            state++;
        }
        else if (state == 3)
        {
            EXPECT_EQ(SE_GetObjectAccelerationGlobalXYZ(1, &acc_x, &acc_y, &acc_z), 0);
            EXPECT_NEAR(acc_x, 1.0, 1e-3);
            EXPECT_NEAR(acc_y, 2.0, 1e-3);
            EXPECT_NEAR(acc_z, 3.0, 1e-3);

            EXPECT_EQ(SE_GetObjectAccelerationLocalLatLong(1, &acc_lat, &acc_long), 0);
            EXPECT_NEAR(acc_lat, 2.056, 1e-3);
            EXPECT_NEAR(acc_long, 0.880, 1e-3);

            state++;
        }
    }

    SE_Close();
}

TEST(StringIds, TestRoadStringIds)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/test_string_ids.xosc";

    ASSERT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);
    EXPECT_EQ(SE_GetNumberOfObjects(), 1);

    int                    test_state = 0;
    SE_ScenarioObjectState obj_state;
    while (SE_GetQuitFlag() == 0)
    {
        if (test_state == 0 && SE_GetSimulationTime() > 0.1 + SMALL_NUMBER)
        {
            SE_GetObjectState(SE_GetId(0), &obj_state);
            EXPECT_EQ(obj_state.roadId, 0);
            EXPECT_STREQ(SE_GetRoadIdString(obj_state.roadId), "0");
            test_state++;
        }
        else if (test_state == 1 && SE_GetSimulationTime() > 1.25 + SMALL_NUMBER)
        {
            SE_GetObjectState(SE_GetId(0), &obj_state);
            EXPECT_EQ(obj_state.roadId, 127);
            EXPECT_STREQ(SE_GetRoadIdString(obj_state.roadId), "ConnectingRoad9");
            test_state++;
        }
        else if (test_state == 2 && SE_GetSimulationTime() > 2.0 + SMALL_NUMBER)
        {
            SE_GetObjectState(SE_GetId(0), &obj_state);
            EXPECT_EQ(obj_state.roadId, 3);
            EXPECT_STREQ(SE_GetRoadIdString(obj_state.roadId), "Kalle");
            test_state++;
        }
        else if (test_state == 3)
        {
            SE_ReportObjectRoadPos(SE_GetId(0), SE_GetRoadIdFromString("2Kalle3"), -1, 0.0, 1.0);
            test_state++;
        }
        else if (test_state == 4)
        {
            SE_GetObjectState(SE_GetId(0), &obj_state);
            EXPECT_EQ(obj_state.roadId, 128);
            EXPECT_STREQ(SE_GetRoadIdString(obj_state.roadId), "2Kalle3");
            EXPECT_NEAR(obj_state.x, 19.183, 1e-3);
            EXPECT_NEAR(obj_state.y, -5.431, 1e-3);
            test_state++;
        }

        SE_StepDT(0.1);
    }

    // check function getting internal ID from string ID
    EXPECT_EQ(SE_GetRoadIdFromString("Kalle"), 3);
    EXPECT_EQ(SE_GetRoadIdFromString("16"), 16);
    EXPECT_EQ(SE_GetRoadIdFromString("4294967295"), 126);
    EXPECT_EQ(SE_GetRoadIdFromString("ConnectingRoad9"), 127);
    EXPECT_EQ(SE_GetRoadIdFromString("2Kalle3"), 128);
    EXPECT_EQ(SE_GetRoadIdFromString("4294967296"), 129);
    EXPECT_STREQ(SE_GetRoadIdString(3), "Kalle");
    EXPECT_STREQ(SE_GetRoadIdString(16), "16");
    EXPECT_STREQ(SE_GetRoadIdString(127), "ConnectingRoad9");
    EXPECT_STREQ(SE_GetRoadIdString(128), "2Kalle3");
    EXPECT_STREQ(SE_GetRoadIdString(129), "4294967296");

    EXPECT_EQ(SE_GetJunctionIdFromString("Junction4"), 0);
    EXPECT_STREQ(SE_GetJunctionIdString(0), "Junction4");

    SE_Close();
}

TEST(APITest, TestWheelData)
{
    std::string scenario_file = "../../../resources/xosc/lane_change_crest.xosc";

    ASSERT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);
    EXPECT_EQ(SE_GetNumberOfObjects(), 3);

    EXPECT_EQ(SE_GetObjectNumberOfWheels(SE_GetId(0)), 4);
    EXPECT_EQ(SE_GetObjectNumberOfWheels(SE_GetId(1)), 4);
    EXPECT_EQ(SE_GetObjectNumberOfWheels(SE_GetId(2)), 4);
    EXPECT_EQ(SE_GetObjectNumberOfWheels(-1), -1);
    EXPECT_EQ(SE_GetObjectNumberOfWheels(3), -1);

    SE_WheelData wheel_data;

    SE_GetObjectWheelData(SE_GetId(0), 0, &wheel_data);
    EXPECT_EQ(wheel_data.axle, 0);
    EXPECT_NEAR(wheel_data.h, 0.0, 1E-3);
    EXPECT_EQ(wheel_data.index, 0);
    EXPECT_NEAR(wheel_data.p, 0.0, 1E-3);
    EXPECT_NEAR(wheel_data.x, 2.98, 1E-3);
    EXPECT_NEAR(wheel_data.y, -0.840, 1E-3);
    EXPECT_NEAR(wheel_data.z, 0.4, 1E-3);

    SE_GetObjectWheelData(SE_GetId(0), 1, &wheel_data);
    EXPECT_EQ(wheel_data.axle, 0);
    EXPECT_NEAR(wheel_data.h, 0.0, 1E-3);
    EXPECT_EQ(wheel_data.index, 1);
    EXPECT_NEAR(wheel_data.p, 0.0, 1E-3);
    EXPECT_NEAR(wheel_data.x, 2.98, 1E-3);
    EXPECT_NEAR(wheel_data.y, 0.840, 1E-3);
    EXPECT_NEAR(wheel_data.z, 0.4, 1E-3);

    SE_GetObjectWheelData(SE_GetId(0), 2, &wheel_data);
    EXPECT_EQ(wheel_data.axle, 1);
    EXPECT_NEAR(wheel_data.h, 0.0, 1E-3);
    EXPECT_EQ(wheel_data.index, 0);
    EXPECT_NEAR(wheel_data.p, 0.0, 1E-3);
    EXPECT_NEAR(wheel_data.x, 0.0, 1E-3);
    EXPECT_NEAR(wheel_data.y, -0.840, 1E-3);
    EXPECT_NEAR(wheel_data.z, 0.4, 1E-3);

    SE_GetObjectWheelData(SE_GetId(0), 3, &wheel_data);
    EXPECT_EQ(wheel_data.axle, 1);
    EXPECT_NEAR(wheel_data.h, 0.0, 1E-3);
    EXPECT_EQ(wheel_data.index, 1);
    EXPECT_NEAR(wheel_data.p, 0.0, 1E-3);
    EXPECT_NEAR(wheel_data.x, 0.0, 1E-3);
    EXPECT_NEAR(wheel_data.y, 0.840, 1E-3);
    EXPECT_NEAR(wheel_data.z, 0.4, 1E-3);

    while (SE_GetSimulationTime() < 5.81 - SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }

    SE_GetObjectWheelData(SE_GetId(2), 0, &wheel_data);
    EXPECT_EQ(wheel_data.axle, 0);
    EXPECT_NEAR(wheel_data.h, 0.0507, 1E-3);
    EXPECT_EQ(wheel_data.index, 0);
    EXPECT_NEAR(wheel_data.p, 1.989, 1E-3);
    EXPECT_NEAR(wheel_data.x, 2.98, 1E-3);
    EXPECT_NEAR(wheel_data.y, -0.840, 1E-3);
    EXPECT_NEAR(wheel_data.z, 0.4, 1E-3);

    SE_GetObjectWheelData(SE_GetId(2), 1, &wheel_data);
    EXPECT_EQ(wheel_data.axle, 0);
    EXPECT_NEAR(wheel_data.h, 0.0507, 1E-3);
    EXPECT_EQ(wheel_data.index, 1);
    EXPECT_NEAR(wheel_data.p, 1.989, 1E-3);
    EXPECT_NEAR(wheel_data.x, 2.98, 1E-3);
    EXPECT_NEAR(wheel_data.y, 0.840, 1E-3);
    EXPECT_NEAR(wheel_data.z, 0.4, 1E-3);

    SE_GetObjectWheelData(SE_GetId(2), 2, &wheel_data);
    EXPECT_EQ(wheel_data.axle, 1);
    EXPECT_NEAR(wheel_data.h, 0.0, 1E-3);
    EXPECT_EQ(wheel_data.index, 0);
    EXPECT_NEAR(wheel_data.p, 1.989, 1E-3);
    EXPECT_NEAR(wheel_data.x, 0.0, 1E-3);
    EXPECT_NEAR(wheel_data.y, -0.840, 1E-3);
    EXPECT_NEAR(wheel_data.z, 0.4, 1E-3);

    SE_GetObjectWheelData(SE_GetId(2), 3, &wheel_data);
    EXPECT_EQ(wheel_data.axle, 1);
    EXPECT_NEAR(wheel_data.h, 0.0, 1E-3);
    EXPECT_EQ(wheel_data.index, 1);
    EXPECT_NEAR(wheel_data.p, 1.989, 1E-3);
    EXPECT_NEAR(wheel_data.x, 0.0, 1E-3);
    EXPECT_NEAR(wheel_data.y, 0.840, 1E-3);
    EXPECT_NEAR(wheel_data.z, 0.4, 1E-3);

    SE_Close();
}

TEST(RoutingTest, TestRouteStatus)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/route_detour.xosc";

    ASSERT_EQ(SE_Init(scenario_file.c_str(), 1, 0, 0, 0), 0);
    EXPECT_EQ(SE_GetNumberOfObjects(), 1);
    EXPECT_EQ(SE_GetObjectRouteStatus(SE_GetId(0)), 2);

    while (SE_GetSimulationTime() < 0.7 - SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }
    EXPECT_EQ(SE_GetObjectRouteStatus(SE_GetId(0)), 1);

    while (SE_GetSimulationTime() < 8.9 - SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }
    EXPECT_EQ(SE_GetObjectRouteStatus(SE_GetId(0)), 2);

    SE_Close();
}

TEST(RoutingTest, TestRoutePointsWithGhost)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/ghost_route.xosc";

    ASSERT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);
    EXPECT_EQ(SE_GetNumberOfObjects(), 2);
    EXPECT_EQ(SE_GetObjectRouteStatus(SE_GetId(0)), 2);

    int ghost_id = SE_GetObjectGhostId(SE_GetId(0));
    ASSERT_EQ(ghost_id, 1);

    EXPECT_EQ(SE_GetObjectRouteStatus(ghost_id), 2);

    int n_wp = SE_GetNumberOfRoutePoints(SE_GetId(0));
    EXPECT_EQ(n_wp, 9);

    SE_RouteInfo ri[2];
    for (unsigned int i = 0; i < static_cast<unsigned int>(n_wp); i++)
    {
        SE_GetRoutePoint(SE_GetId(0), i, &ri[0]);
        SE_GetRoutePoint(ghost_id, i, &ri[1]);
        EXPECT_EQ(ri[0].junctionId, ri[1].junctionId);
        EXPECT_EQ(ri[0].laneId, ri[1].laneId);
        EXPECT_EQ(ri[0].osiLaneId, ri[1].osiLaneId);
        EXPECT_EQ(ri[0].roadId, ri[1].roadId);
        EXPECT_EQ(ri[0].s, ri[1].s);
        EXPECT_EQ(ri[0].t, ri[1].t);
        EXPECT_EQ(ri[0].x, ri[1].x);
        EXPECT_EQ(ri[0].y, ri[1].y);
    }

    SE_GetRoutePoint(SE_GetId(0), 0, &ri[0]);
    EXPECT_EQ(ri[0].junctionId, -1);
    EXPECT_EQ(ri[0].roadId, 5);
    EXPECT_EQ(ri[0].laneId, -1);
    EXPECT_NEAR(ri[0].s, 490.0, 1e-3);
    EXPECT_NEAR(ri[0].x, 221.5, 1e-3);
    EXPECT_NEAR(ri[0].y, -32.8318, 1e-3);

    SE_GetRoutePoint(SE_GetId(0), 5, &ri[0]);
    EXPECT_EQ(ri[0].junctionId, 300);
    EXPECT_EQ(ri[0].roadId, 302);
    EXPECT_EQ(ri[0].laneId, -1);
    EXPECT_NEAR(ri[0].s, 13.2, 1e-3);
    EXPECT_NEAR(ri[0].x, -61.5, 1e-3);
    EXPECT_NEAR(ri[0].y, 96.8, 1e-3);

    SE_Close();
}

// Multiple tests of lookahead route feature, involving different junction and road configurations, e.g. wrt road vs route direction
// Reuse basic test logic, but parameterize scenario and tuning parameters, as well as expected values at specific simulation times

// Structure to hold expected values at specific simulation times
struct LookaheadRouteExpectedData
{
    double time;
    int    expected_retval;
    double x, y, h, speed;
    int    route_status;
};

// Main parameter structure
struct LookaheadRouteTestData
{
    std::string                             test_name;
    std::string                             scenario_file;
    double                                  curveWeight;
    double                                  steeringRate;
    double                                  lookahead_min;
    double                                  totalLength;
    bool                                    snap_to_route;
    bool                                    set_route_snap_mode_sticky;
    std::vector<LookaheadRouteExpectedData> steps;
};

class LookaheadRouteParamTest : public testing::TestWithParam<LookaheadRouteTestData>
{
};

TEST_P(LookaheadRouteParamTest, ExecSimulation)
{
    const auto& params = GetParam();

    // Local constants
    const double defaultTargetSpeed = 5.0;
    const double throttleWeight     = 0.1;
    const bool   viewer_enabled     = false;
    const double dt                 = 0.1;

    SE_SimpleVehicleState  vehicleState = {0, 0, 0, 0, 0, 0, 0, 0};
    SE_ScenarioObjectState objectState;
    SE_RoadInfo            roadInfo;
    SE_ScenarioObjectState obj_state;

    // Setup
    SE_SetOptionValue("path", "../../../resources/xosc/Catalogs/Vehicles");
    SE_SetOptionValue("path", "../../../resources/xodr");
    SE_SetOptionValue("path", "../../../resources/models");
    SE_SetOption("bounding_boxes");

    ASSERT_EQ(SE_Init(params.scenario_file.c_str(), 0, viewer_enabled, 0, 0), 0);
    int ego_id = SE_GetId(0);

    EXPECT_EQ(SE_GetNumberOfObjects(), 1);
    EXPECT_EQ(SE_GetObjectRouteStatus(ego_id), 2);
    EXPECT_NEAR(SE_GetRouteTotalLength(ego_id), params.totalLength, 1e-3);

    // Initialize Vehicle
    SE_GetObjectState(0, &objectState);
    void* vehicleHandle = SE_SimpleVehicleCreate(objectState.x, objectState.y, objectState.h, 4.0, 0.0);
    SE_SimpleVehicleSteeringRate(vehicleHandle, params.steeringRate);

    if (params.snap_to_route && params.set_route_snap_mode_sticky)
    {
        // Enable snap to route (default is OFF), for succeeding ReportObjectPos calls
        SE_SetObjectPositionMode(0, SE_PositionModeType::SE_SET, SE_SNAP_TO_ROUTE_ON);
    }

    SE_ViewerShowFeature(4 + 8, true);

    size_t test_step = 0;

    while (SE_GetQuitFlag() == 0)
    {
        if (!SE_GetPauseFlag())
        {
            int retval = 0;

            retval = SE_GetRoadInfoAlongRoute(0, params.lookahead_min + 0.75 * vehicleState.speed, &roadInfo, 0, true);

            double targetSpeed = defaultTargetSpeed / (1 + params.curveWeight * std::abs(roadInfo.angle));
            double throttle    = throttleWeight * (targetSpeed - vehicleState.speed);
            double steerAngle  = roadInfo.angle;

            SE_SimpleVehicleControlAnalog(vehicleHandle, dt, throttle, steerAngle);
            SE_SimpleVehicleGetState(vehicleHandle, &vehicleState);

            if (params.snap_to_route && !params.set_route_snap_mode_sticky)
            {
                SE_ReportObjectPosMode(ego_id,
                                       vehicleState.x,
                                       vehicleState.y,
                                       0.0,
                                       vehicleState.h,
                                       0.0,
                                       0.0,
                                       SE_PositionMode::SE_Z_REL | SE_PositionMode::SE_H_ABS | SE_PositionMode::SE_P_REL | SE_PositionMode::SE_R_REL |
                                           SE_PositionMode::SE_SNAP_TO_ROUTE_ON);
            }
            else
            {
                SE_ReportObjectPosXYH(ego_id, vehicleState.x, vehicleState.y, vehicleState.h);
            }
            SE_ReportObjectWheelStatus(ego_id, vehicleState.wheel_rotation, vehicleState.wheel_angle);
            SE_ReportObjectSpeed(ego_id, vehicleState.speed);

            SE_StepDT(dt);

            // Parameterized check logic
            if (test_step < params.steps.size() && SE_GetSimulationTime() > params.steps[test_step].time - SMALL_NUMBER)
            {
                const auto& expected = params.steps[test_step];

                EXPECT_EQ(retval, expected.expected_retval) << "Retval mismatch at step " << test_step;
                SE_GetObjectState(ego_id, &obj_state);
                EXPECT_NEAR(obj_state.x, expected.x, 1e-3);
                EXPECT_NEAR(obj_state.y, expected.y, 1e-3);
                EXPECT_NEAR(obj_state.h, expected.h, 1e-3);
                EXPECT_NEAR(obj_state.speed, expected.speed, 1e-3);
                EXPECT_EQ(SE_GetObjectRouteStatus(ego_id), expected.route_status);

                test_step++;
            }
        }
        else
        {
            SE_StepDT(0.0);
        }
    }
    SE_SimpleVehicleDelete(vehicleHandle);
    SE_Close();
}

// Helper to generate the steps with toggled values
std::vector<LookaheadRouteExpectedData> GetMixedSteps(bool snapToRoute)
{
    return {{2.0, 0, 31.5677, -21.5324, 1.7957, 4.8992, 2},                   // probe and vehicle not reached junction yet
            {4.0, 2, 29.3926, -12.1448, 1.8296, 4.3025, 2},                   // probe in junction
            {6.0, 0, 26.5700, -5.9655, 2.1915, 2.8544, snapToRoute ? 2 : 1},  // both in junction
            {9.0, 1, 20.0901, -2.1483, 2.9482, 2.5956, 2},                    // probe out of junction
            {11.0, 0, 13.8790, -2.3326, 3.2770, 3.7928, 2},                   // both out of junction
            {13.0, 0, 4.9289, -3.8957, 3.3125, 4.8122, 2},                    // probe out of route
            {15.0, 0, -4.5542, -5.3017, 3.1458, 3.9366, 1}};                  // vehicle out of route
}

std::vector<LookaheadRouteExpectedData> GetOppositeDirectionSteps(bool snapToRoute)
{
    return {{1.0, 0, 113.3337, 13.1156, 4.1887, 4.4631, 2},                   // probe and vehicle not reached junction yet
            {2.0, 2, 110.9461, 8.9977, 4.1816, 4.7537, 2},                    // probe in junction
            {4.0, 0, 106.5013, 3.2080, 3.8470, 2.6822, snapToRoute ? 2 : 1},  // both in junction
            {6.0, 1, 101.8618, 1.3311, 3.3340, 2.7386, snapToRoute ? 2 : 1},  // probe out of junction
            {7.0, 0, 98.8001, 1.0985, 3.1683, 3.4050, 2},                     // both out of junction
            {8.0, 0, 94.8442, 1.2030, 3.0968, 4.4420, 2},                     // probe out of route
            {10.0, 0, 85.4210, 1.5082, 3.1289, 4.7620, 1}};                   // vehicle out of route
}

INSTANTIATE_TEST_SUITE_P(
    LookaheadRouteScenarios,
    LookaheadRouteParamTest,
    testing::Values(
        // Case 1: Mixed direction through intersection of fabriksgatan, snap to route requested for each set position call (non-sticky)
        LookaheadRouteTestData{"MixedLookaheadSnapToRoutePerCall",
                               "../../../EnvironmentSimulator/Unittest/xosc/lookahead_along_route.xosc",
                               3.0,
                               8.0,
                               4.0,
                               59.3177,
                               true,
                               false,
                               GetMixedSteps(true)},
        // Case 2: Same scenario but with set snap to route as default mode for set position calls (sticky)
        LookaheadRouteTestData{"MixedLookaheadSnapToRouteSticky",
                               "../../../EnvironmentSimulator/Unittest/xosc/lookahead_along_route.xosc",
                               3.0,
                               8.0,
                               4.0,
                               59.3177,
                               true,
                               true,
                               GetMixedSteps(true)},
        // Case 3: Same scenario but snap to closest road which is the default behavior
        LookaheadRouteTestData{"MixedLookaheadSnapToClosestLane",
                               "../../../EnvironmentSimulator/Unittest/xosc/lookahead_along_route.xosc",
                               3.0,
                               8.0,
                               4.0,
                               59.3177,
                               false,
                               false,
                               GetMixedSteps(false)},
        // Case 4: All roads in opposite direction through three way intersection, snap to route
        LookaheadRouteTestData{"OppositeDirectionSnapToRoute",
                               "../../../EnvironmentSimulator/Unittest/xosc/lookahead_along_route_all_opposite.xosc",
                               3.0,
                               8.0,
                               3.0,
                               43.9626,
                               true,
                               false,
                               GetOppositeDirectionSteps(true)},
        // Case 5: Same scenario but snap to closest lane, which is the default behavior
        LookaheadRouteTestData{"OppositeDirectionSnapToClosestLane",
                               "../../../EnvironmentSimulator/Unittest/xosc/lookahead_along_route_all_opposite.xosc",
                               3.0,
                               8.0,
                               3.0,
                               43.9626,
                               false,
                               false,
                               GetOppositeDirectionSteps(false)}),
    [](const testing::TestParamInfo<LookaheadRouteTestData>& test_info) { return test_info.param.test_name; });

// Verify correct ID when initial set of vehicles is not complete (to be added later)
TEST(IdTest, TestIdOutOfSync)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/add_delete_entity.xosc";

    ASSERT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);
    EXPECT_EQ(SE_GetNumberOfObjects(), 1);

    while (SE_GetSimulationTime() < 4 - SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }
    EXPECT_EQ(SE_GetNumberOfObjects(), 2);

    while (SE_GetSimulationTime() < 5 - SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }
    EXPECT_EQ(SE_GetNumberOfObjects(), 3);

    while (SE_GetSimulationTime() < 8 - SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }
    // At this point, only initial Ego and the box (third object) remains. Second object is deleted.
    EXPECT_EQ(SE_GetNumberOfObjects(), 2);
    EXPECT_EQ(SE_GetId(0), 0);
    EXPECT_EQ(SE_GetId(1), 2);

    SE_Close();
}

class TrailTest
    : public testing::TestWithParam<std::tuple<std::string, double, double, int, double, double, double, int, double, double, double, int, double>>
{
protected:
    TrailTest()
    {
        SE_RegisterParameterDeclarationCallback(paramDeclCallback, nullptr);
    }
    static void paramDeclCallback(void*)
    {
        SE_SetParameterString("ghost_follow_mode", std::get<0>(GetParam()).c_str());
    }
    ~TrailTest()
    {
        SE_RegisterParameterDeclarationCallback(nullptr, nullptr);
    }
};

// Verify that trail lookahead function identifies various lane types and wheel angle
TEST_P(TrailTest, TrailTestPositionMode)
{
    SE_SetOption("disable_stdout");
    EXPECT_EQ(SE_Init("../../../EnvironmentSimulator/Unittest/xosc/trail_test.xosc", 0, 0, 0, 0), 0);

    int ego_id = SE_GetId(0);
    EXPECT_EQ(ego_id, 0);

    SE_SetSnapLaneTypes(ego_id, -1);

    SE_RoadInfo road_info;
    double      speed, timestamp;

    // in border lane
    while (SE_GetSimulationTime() < (std::get<0>(GetParam()) == "position" ? 2.0 : 1.0) + SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }

    SE_ScenarioObjectState obj_state;
    SE_GetObjectState(ego_id, &obj_state);
    EXPECT_NEAR(obj_state.x, std::get<1>(GetParam()), 1e-3);
    EXPECT_NEAR(obj_state.y, std::get<2>(GetParam()), 1e-3);

    SE_GetRoadInfoAlongGhostTrail(ego_id, 10.0, &road_info, &speed, &timestamp);
    EXPECT_EQ(road_info.lane_type, std::get<3>(GetParam()));
    EXPECT_NEAR(road_info.trail_wheel_angle, std::get<4>(GetParam()), 1e-3);

    // in shoulder lane
    while (SE_GetSimulationTime() < (std::get<0>(GetParam()) == "position" ? 2.9 : 1.5) + SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }

    SE_GetObjectState(ego_id, &obj_state);
    EXPECT_NEAR(obj_state.x, std::get<5>(GetParam()), 1e-3);
    EXPECT_NEAR(obj_state.y, std::get<6>(GetParam()), 1e-3);

    SE_GetRoadInfoAlongGhostTrail(ego_id, 10.0, &road_info, &speed, &timestamp);
    EXPECT_EQ(road_info.lane_type, std::get<7>(GetParam()));
    EXPECT_NEAR(road_info.trail_wheel_angle, std::get<8>(GetParam()), 1e-3);

    // in driving lane
    while (SE_GetSimulationTime() < (std::get<0>(GetParam()) == "position" ? 3.4 : 2.0) + SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }

    SE_GetObjectState(ego_id, &obj_state);
    EXPECT_NEAR(obj_state.x, std::get<9>(GetParam()), 1e-3);
    EXPECT_NEAR(obj_state.y, std::get<10>(GetParam()), 1e-3);

    SE_GetRoadInfoAlongGhostTrail(ego_id, 10.0, &road_info, &speed, &timestamp);
    EXPECT_EQ(road_info.lane_type, std::get<11>(GetParam()));
    EXPECT_NEAR(road_info.trail_wheel_angle, std::get<12>(GetParam()), 1e-3);

    SE_Close();
}

INSTANTIATE_TEST_SUITE_P(
    TrailTestPositionModePosition,
    TrailTest,
    testing::Values(std::make_tuple("position", 71.0, -6.0, 64, 0.0445, 79.9937, -5.7766, 8, 0.1624, 84.8936, -4.8236, 2, 0.0118),
                    std::make_tuple("time", 60.9999, -5.994, 64, 0.2758, 65.9984, -5.8872, 8, 0.1624, 70.9764, -5.4374, 2, -0.0157)));

TEST(APITest, TestGetTimeToCollision)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/ttc_condition.xosc";

    ASSERT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);
    ASSERT_GE(SE_GetNumberOfObjects(), 2);

    double ttc = 42.0;

    // Invalid object id -> error
    EXPECT_EQ(SE_GetTimeToCollision(999, 0, 1, SE_RelativeDistanceType::REL_DIST_LONGITUDINAL, false, &ttc), -1);

    // Null pointer -> error
    EXPECT_EQ(SE_GetTimeToCollision(0, 1, 1, SE_RelativeDistanceType::REL_DIST_LONGITUDINAL, false, nullptr), -1);

    // Valid call -> success (ttc may be -1 if undefined in this frame)
    EXPECT_EQ(SE_GetTimeToCollision(0, 1, 1, SE_RelativeDistanceType::REL_DIST_LONGITUDINAL, false, &ttc), 0);

    SE_Close();
}

#ifdef _USE_PROJ
TEST(APITest, TestGetGeoPos)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/geo_position_test.xosc";

    ASSERT_EQ(SE_Init(scenario_file.c_str(), 0, 0, 0, 0), 0);
    ASSERT_EQ(SE_GetNumberOfObjects(), 1);

    int ego_id = SE_GetId(0);

    SE_ScenarioObjectState state;
    ASSERT_EQ(SE_GetObjectState(ego_id, &state), 0);
    EXPECT_NEAR(state.x, 1.004651, 1e-3);
    EXPECT_NEAR(state.y, -3.750383, 1e-3);
    EXPECT_NEAR(state.h, 1.404990, 1e-3);

    double lat = 0.0;
    double lon = 0.0;
    ASSERT_EQ(SE_GetGeoPos(ego_id, &lat, &lon), 0);
    EXPECT_NEAR(lat, 57.5653023250059, 1e-6);
    EXPECT_NEAR(lon, 11.964246786779992, 1e-6);

    // Invalid object id -> error
    EXPECT_EQ(SE_GetGeoPos(999, &lat, &lon), -1);

    // Null pointer -> error
    EXPECT_EQ(SE_GetGeoPos(ego_id, nullptr, &lon), -1);

    while (SE_GetSimulationTime() < 3.0 - SMALL_NUMBER)
    {
        SE_StepDT(0.1);
    }

    ASSERT_EQ(SE_GetObjectState(ego_id, &state), 0);
    EXPECT_NEAR(state.x, 5.956167, 1e-3);
    EXPECT_NEAR(state.y, 25.838704, 1e-3);
    EXPECT_NEAR(state.h, 1.404990, 1e-3);

    ASSERT_EQ(SE_GetGeoPos(ego_id, &lat, &lon), 0);
    EXPECT_NEAR(lat, 57.565568, 1e-4);
    EXPECT_NEAR(lon, 11.964330, 1e-4);

    SE_Close();
}
#endif

static const char* parameter_and_expression_save_test_xml = R"(
<?xml version="1.0"?>
<OpenSCENARIO xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" xsi:noNamespaceSchemaLocation="OpenScenario.xsd">
   <FileHeader description="parameter overwrite test" author="esmini team" revMajor="1" revMinor="3" date="2026-09-22T08:00:00" />
   <ParameterDeclarations>
      <ParameterDeclaration name="my_double_param" parameterType="double" value="7.5" />
      <ParameterDeclaration name="my_int_param" parameterType="int" value="5" />
      <ParameterDeclaration name="my_bool_param" parameterType="boolean" value="true" />
      <ParameterDeclaration name="my_string_param" parameterType="double" value="AnyString" />
   </ParameterDeclarations>
   <CatalogLocations>
      <VehicleCatalog>
         <Directory path="../../../resources/xosc/Catalogs/Vehicles" />
      </VehicleCatalog>
   </CatalogLocations>
   <RoadNetwork />
   <Entities>
      <ScenarioObject name="car_AnyString-5">
         <CatalogReference catalogName="VehicleCatalog" entryName="car_white" />
      </ScenarioObject>
   </Entities>
   <Storyboard>
      <Init>
         <Actions>
            <Private entityRef="car_AnyString-5">
               <PrivateAction>
                  <TeleportAction>
                     <Position>
                        <WorldPosition x="7.5" y="3.7999999999999998" h="0.0" />
                     </Position>
                  </TeleportAction>
               </PrivateAction>
               <PrivateAction>
                  <VisibilityAction sensors="false" graphics="true" traffic="true" />
               </PrivateAction>
            </Private>
         </Actions>
      </Init>
   </Storyboard>
</OpenSCENARIO>
)";

static std::string NormalizeXMLString(const std::string& xml)
{
    pugi::xml_document doc;
    const auto         result = doc.load_string(xml.c_str());
    if (!result)
    {
        return {};
    }

    std::stringstream ss;
    doc.save(ss, "  ");
    return ss.str();
}

static bool CompareNormalizedXML(const std::string& xml_a, const std::string& xml_b)
{
    return NormalizeXMLString(xml_a) == NormalizeXMLString(xml_b);
}

static std::string ReadFileToString(const std::string& path)
{
    std::ifstream file(path, std::ios::binary);
    if (!file.is_open())
    {
        return {};
    }

    std::stringstream ss;
    ss << file.rdbuf();
    return ss.str();
}

TEST(APITest, TestGetXMLString)
{
    std::string scenario_file = "../../../EnvironmentSimulator/Unittest/xosc/parameters_and_expressions_for_save.xosc";
    const char* args[]        = {"--osc", scenario_file.c_str(), "--save_xosc_resolved", "--headless"};

    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(args[0]), args), 0);
    ASSERT_EQ(SE_GetNumberOfObjects(), 1);

    const char* xml_string = SE_GetXMLString();
    ASSERT_NE(xml_string, nullptr);

    EXPECT_TRUE(CompareNormalizedXML(xml_string, parameter_and_expression_save_test_xml));

    SE_Close();
}

TEST(APITest, TestResolvedSaveMatchesReferenceFile)
{
    const std::string scenario_file  = "../../../EnvironmentSimulator/Unittest/xosc/parameters_and_expressions_for_save.xosc";
    const std::string generated_file = "parameters_and_expressions_for_save_0_of_0.xosc";
    const std::string reference_file = "../../../EnvironmentSimulator/Unittest/xosc/parameters_and_expressions_for_save_resolved.xosc";

    std::remove(generated_file.c_str());

    const char* args[] = {"--osc", scenario_file.c_str(), "--save_xosc_resolved", "--headless"};
    ASSERT_EQ(SE_InitWithArgs(sizeof(args) / sizeof(args[0]), args), 0);
    ASSERT_EQ(SE_GetNumberOfObjects(), 1);
    SE_Close();

    ASSERT_TRUE(fs::exists(generated_file));
    EXPECT_TRUE(CompareNormalizedXML(ReadFileToString(generated_file), ReadFileToString(reference_file)));

    std::remove(generated_file.c_str());
}

#ifdef _OSI_PEDESTRIAN_BONES

namespace
{
    const char* kPedestrianBonesScenario = "../../../EnvironmentSimulator/Unittest/xosc/pedestrian_skeleton_bones.xosc";

    // The scenario has one car, one walking and one standing pedestrian. OSI ids are global ids, so identify them by type and speed.
    enum class TestObject
    {
        WALKER,
        STANDER,
        CAR
    };

    const osi3::MovingObject* FindMovingObject(const osi3::GroundTruth& gt, TestObject which)
    {
        for (const auto& obj : gt.moving_object())
        {
            const bool   pedestrian = obj.type() == osi3::MovingObject_Type_TYPE_PEDESTRIAN;
            const double speed      = std::hypot(obj.base().velocity().x(), obj.base().velocity().y());
            if ((which == TestObject::CAR && !pedestrian) || (which == TestObject::WALKER && pedestrian && speed > 0.5) ||
                (which == TestObject::STANDER && pedestrian && speed < 0.01))
            {
                return &obj;
            }
        }
        return nullptr;
    }

    osi3::GroundTruth StepAndGetGroundTruth(int steps, double dt)
    {
        for (int i = 0; i < steps; i++)
        {
            SE_StepDT(dt);
        }
        osi3::GroundTruth gt;
        int               size = 0;
        const char*       data = SE_GetOSIGroundTruth(&size);
        gt.ParseFromArray(data, size);
        return gt;
    }
}  // namespace

TEST(OSIPedestrianBones, NotReportedByDefault)
{
    ASSERT_EQ(SE_Init(kPedestrianBonesScenario, 0, 0, 0, 0), 0);
    osi3::GroundTruth gt = StepAndGetGroundTruth(5, 0.05);
    ASSERT_EQ(gt.moving_object_size(), 3);
    for (const auto& obj : gt.moving_object())
    {
        EXPECT_FALSE(obj.has_pedestrian_attributes());
    }
    SE_Close();
}

TEST(OSIPedestrianBones, ReportedForPedestriansWhenEnabled)
{
    ASSERT_EQ(SE_SetOption("osi_pedestrian_bones"), 0);
    ASSERT_EQ(SE_Init(kPedestrianBonesScenario, 0, 0, 0, 0), 0);
    osi3::GroundTruth gt = StepAndGetGroundTruth(10, 0.05);

    const osi3::MovingObject* walker  = FindMovingObject(gt, TestObject::WALKER);
    const osi3::MovingObject* stander = FindMovingObject(gt, TestObject::STANDER);
    const osi3::MovingObject* car     = FindMovingObject(gt, TestObject::CAR);
    ASSERT_NE(walker, nullptr);
    ASSERT_NE(stander, nullptr);
    ASSERT_NE(car, nullptr);

    EXPECT_FALSE(car->has_pedestrian_attributes());

    for (const osi3::MovingObject* ped : {walker, stander})
    {
        ASSERT_TRUE(ped->has_pedestrian_attributes());
        const auto& attributes = ped->pedestrian_attributes();
        EXPECT_DOUBLE_EQ(attributes.bbcenter_to_root().x(), 0.0);
        EXPECT_DOUBLE_EQ(attributes.bbcenter_to_root().y(), 0.0);
        EXPECT_NEAR(attributes.bbcenter_to_root().z(), -0.9, 1e-6);  // bounding box dimensions are stored as float
        ASSERT_EQ(attributes.skeleton_bone_size(), 20);
        for (int i = 0; i < attributes.skeleton_bone_size(); i++)
        {
            const auto& bone = attributes.skeleton_bone(i);
            EXPECT_EQ(static_cast<int>(bone.type()), i);
            EXPECT_GT(bone.length(), 0.0F);
            // every joint lies above the ground and below the top of the bounding box
            EXPECT_GE(bone.position().z(), 0.0) << "bone " << i;
            EXPECT_LE(bone.position().z(), 1.8) << "bone " << i;
        }
        // the ankles are close to the ground, the head joint high up
        EXPECT_LT(attributes.skeleton_bone(18).position().z(), 0.2);
        EXPECT_GT(attributes.skeleton_bone(5).position().z(), 1.4);
    }

    // the walking pedestrian moves its limbs, the standing one does not
    const auto& walker_foot  = walker->pedestrian_attributes().skeleton_bone(18);
    const auto& stander_foot = stander->pedestrian_attributes().skeleton_bone(18);
    EXPECT_GT(std::fabs(walker_foot.velocity().x()), 0.01);
    EXPECT_DOUBLE_EQ(stander_foot.velocity().x(), 0.0);

    // the walk advances between frames
    const double              foot_x_before = walker_foot.position().x();
    osi3::GroundTruth         gt_later      = StepAndGetGroundTruth(4, 0.05);
    const osi3::MovingObject* walker_later  = FindMovingObject(gt_later, TestObject::WALKER);
    ASSERT_NE(walker_later, nullptr);
    EXPECT_GT(std::fabs(walker_later->pedestrian_attributes().skeleton_bone(18).position().x() - foot_x_before), 0.01);

    SE_Close();
}

#endif  // _OSI_PEDESTRIAN_BONES

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);

#if 0  // set to 1 and modify filter to run one single test
	testing::GTEST_FLAG(filter) = "*AssignRoleTest*";
	// Or make use of launch argument, e.g. --gtest_filter=TestFetchImage*
#else
    // TxtLogger::Inst().SetLogFilePath("log-test.txt");

    if (argc > 1)
    {
        if (!strcmp(argv[1], "--disable_stdout"))
        {
            //  disable logging to stdout from the esminiLib
            SE_SetOptionPersistent("disable_stdout");

            // disable logging to stdout from the test cases
            SE_Env::Inst().GetOptions().SetOptionValue("disable_stdout", "", false, true);
        }
        else
        {
            printf("Usage: %s [--disable_stout] [google test options...]\n", argv[0]);
            return -1;
        }
    }

#endif

    return RUN_ALL_TESTS();
}
