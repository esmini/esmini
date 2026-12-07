/*
 * esmini - Environment Simulator Minimalistic
 * https://github.com/esmini/esmini
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this
 * file, You can obtain one at https://mozilla.org/MPL/2.0/.
 *
 * Copyright (c) partners of Simulation Scenarios
 * https://sites.google.com/view/simulationscenarios
 */

#include <string>
#include <clocale>
#include <optional>

#include "CommonMini.hpp"
#include "playerbase.hpp"
#include "esminiLib.hpp"
#include "IdealSensor.hpp"
#include "Entities.hpp"
#ifdef _USE_OSI
#include "osi_sensordata.pb.h"
#endif
#include "vehicle.hpp"
#include "pugixml.hpp"
#include "ControllerExternal.hpp"
#include "OSCCondition.hpp"
#include "Storyboard.hpp"
#include "OSCParameterDistribution.hpp"

using namespace scenarioengine;

#define EGO_ID 0  // need to match appearing order in the OpenSCENARIO file

static ScenarioPlayer *player = 0;

static char                   **argv_ = 0;
static int                      argc_ = 0;
static std::vector<std::string> args_v;
static __int64                  time_stamp = 0;

static struct
{
    int x;
    int y;
    int w;
    int h;
} winDim = {60, 60, 800, 400};

typedef struct
{
    int id;
    void (*func)(SE_ScenarioObjectState *, void *);
    void *data;
} SE_ObjCallback;

static std::vector<SE_ObjCallback> objCallback;

// List of 3D models populated from any found found model_ids.txt file
static std::map<int, std::string> entity_model_map_;

static void resetScenario(void)
{
    if (player != nullptr)
    {
        delete player;
        player = nullptr;
        SE_Env::Inst().ClearModelFilenames();
    }
    if (argv_)
    {
        for (int i = 0; i < static_cast<int>(args_v.size()); i++)
        {
            free(argv_[i]);
        }
        free(argv_);
        argv_ = 0;
        argc_ = 0;
    }
    args_v.clear();

    // Reset (global) callbacks
    OSCCondition::conditionCallback        = nullptr;
    StoryBoardElement::stateChangeCallback = nullptr;

    time_stamp = 0;
}

static void AddArgument(const char *str, bool split = true)
{
    std::vector<std::string> args;
    if (split)
    {
        // split separate argument strings
        args = SplitString(std::string(str), ' ');
    }
    else
    {
        args.push_back(std::string(str));
    }

    for (size_t i = 0; i < args.size(); i++)
    {
        args_v.push_back(args[i]);
    }
}

static void ConvertArguments()
{
    argc_ = static_cast<int>(args_v.size());
    argv_ = reinterpret_cast<char **>(malloc(args_v.size() * sizeof(char *)));

    for (unsigned int i = 0; i < static_cast<unsigned int>(argc_); i++)
    {
        argv_[i] = reinterpret_cast<char *>(malloc((args_v[i].size() + 1) * sizeof(char)));
        StrCopy(argv_[i], args_v[i].c_str(), static_cast<unsigned int>(args_v[i].size()) + 1);
    }
}

static void copyStateFromScenarioObject(SE_ScenarioObjectState *state, const scenarioengine::Object &obj)
{
    state->id             = obj.id_;
    state->model_id       = obj.model_id_;
    state->ctrl_type      = static_cast<int>(obj.GetControllerTypeActiveOnDomain(ControlDomains::DOMAIN_LONG));
    state->timestamp      = player->scenarioEngine->getSimulationTime();
    state->x              = obj.pos_.GetX();
    state->y              = obj.pos_.GetY();
    state->z              = obj.pos_.GetZ();
    state->h              = obj.pos_.GetH();
    state->p              = obj.pos_.GetP();
    state->r              = obj.pos_.GetR();
    state->speed          = obj.GetSpeed();
    state->roadId         = obj.pos_.GetTrackId();
    state->junctionId     = obj.pos_.GetJunctionId();
    state->t              = obj.pos_.GetT();
    state->laneId         = obj.pos_.GetLaneId();
    state->s              = obj.pos_.GetS();
    state->laneOffset     = obj.pos_.GetOffset();
    state->centerOffsetX  = obj.boundingbox_.center_.x_;
    state->centerOffsetY  = obj.boundingbox_.center_.y_;
    state->centerOffsetZ  = obj.boundingbox_.center_.z_;
    state->width          = obj.boundingbox_.dimensions_.width_;
    state->length         = obj.boundingbox_.dimensions_.length_;
    state->height         = obj.boundingbox_.dimensions_.height_;
    state->objectType     = static_cast<int>(obj.GetType());
    state->objectCategory = static_cast<int>(obj.category_);
    // assume first wheel is on front axle and steering
    state->wheel_angle    = obj.GetWheelAngle();
    state->wheel_rot      = obj.GetWheelRotation();
    state->visibilityMask = obj.visibilityMask_;
}

static void copyWheelDataFromScenarioObject(SE_WheelData *wheeldata, const scenarioengine::Vehicle &veh, unsigned int wheel_index)
{
    if (veh.GetType() == Object::Type::VEHICLE && wheel_index < veh.GetWheelData().size())
    {
        const WheelData &wd = veh.GetWheelData()[wheel_index];

        wheeldata->x                    = wd.x;
        wheeldata->y                    = wd.y;
        wheeldata->z                    = wd.z;
        wheeldata->h                    = wd.h;
        wheeldata->p                    = wd.p;
        wheeldata->friction_coefficient = wd.friction_coefficient;
        wheeldata->axle                 = wd.axle;
        wheeldata->index                = wd.index;
    }
}

static int getObjectById(int object_id, Object *&obj)
{
    if (player == nullptr)
    {
        return -1;
    }
    else
    {
        obj = player->scenarioEngine->entities_.GetObjectById(object_id);
        if (obj == nullptr)
        {
            LOG_ERROR("Invalid object_id ({})", object_id);
            return -1;
        }
    }
    return 0;
}

static int copyOverrideActionListfromScenarioEngine(SE_OverrideActionList *list, Object *obj)
{
    if (obj == 0)
    {
        return -1;
    }

    list->brake.active     = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_BRAKE].active;
    list->brake.maxRate    = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_BRAKE].maxRate;
    list->brake.type       = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_BRAKE].type;
    list->brake.value      = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_BRAKE].value;
    list->brake.value_type = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_BRAKE].value_type;

    list->parkingBrake.active     = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_PARKING_BRAKE].active;
    list->parkingBrake.maxRate    = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_PARKING_BRAKE].maxRate;
    list->parkingBrake.type       = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_PARKING_BRAKE].type;
    list->parkingBrake.value      = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_PARKING_BRAKE].value;
    list->parkingBrake.value_type = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_PARKING_BRAKE].value_type;

    list->gear.active     = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_GEAR].active;
    list->gear.number     = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_GEAR].number;
    list->gear.type       = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_GEAR].type;
    list->gear.value_type = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_GEAR].value_type;

    list->clutch.active  = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_CLUTCH].active;
    list->clutch.value   = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_CLUTCH].value;
    list->clutch.maxRate = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_CLUTCH].maxRate;

    list->throttle.active  = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_THROTTLE].active;
    list->throttle.value   = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_THROTTLE].value;
    list->throttle.maxRate = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_THROTTLE].maxRate;

    list->steeringWheel.active    = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_STEERING_WHEEL].active;
    list->steeringWheel.maxRate   = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_STEERING_WHEEL].maxRate;
    list->steeringWheel.maxTorque = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_STEERING_WHEEL].maxTorque;
    list->steeringWheel.value     = obj->overrideActionList[scenarioengine::Object::OverrideType::OVERRIDE_STEERING_WHEEL].value;

    return 0;
}

static void CopyRoadInfo(SE_RoadInfo *r_data, roadmanager::RoadProbeInfo *s_data)
{
    if (r_data && s_data)
    {
        r_data->local_pos_x  = s_data->relative_pos[0];
        r_data->local_pos_y  = s_data->relative_pos[1];
        r_data->local_pos_z  = s_data->relative_pos[2];
        r_data->global_pos_x = s_data->road_lane_info.pos[0];
        r_data->global_pos_y = s_data->road_lane_info.pos[1];
        r_data->global_pos_z = s_data->road_lane_info.pos[2];
        r_data->angle        = s_data->relative_h;
        r_data->curvature    = s_data->road_lane_info.curvature;
        r_data->road_heading = s_data->road_lane_info.heading;
        r_data->road_pitch   = s_data->road_lane_info.pitch;
        r_data->road_roll    = s_data->road_lane_info.roll;
        r_data->speed_limit  = s_data->road_lane_info.speed_limit;
        r_data->junctionId   = s_data->road_lane_info.junctionId;
        r_data->roadId       = s_data->road_lane_info.roadId;
        r_data->laneId       = s_data->road_lane_info.laneId;
        r_data->laneOffset   = s_data->road_lane_info.laneOffset;
        r_data->s            = s_data->road_lane_info.s;
        r_data->t            = s_data->road_lane_info.t;
        r_data->road_type    = static_cast<int>(s_data->road_lane_info.road_type);
        r_data->road_rule    = static_cast<int>(s_data->road_lane_info.road_rule);
        r_data->lane_type    = static_cast<int>(s_data->road_lane_info.lane_type);
    }
}

static int GetRoadInfoAtDistance(int          object_id,
                                 double       lookahead_distance,
                                 bool         inRoadDrivingDirection,
                                 SE_RoadInfo *r_data,
                                 int          lookAheadMode,
                                 bool         along_route)
{
    roadmanager::RoadProbeInfo s_data;
    Object                    *main_object = nullptr;
    if (getObjectById(object_id, main_object) == -1)
    {
        return -1;
    }

    double signedLookaheadDistance = lookahead_distance;

    // movement will happen relative the road direction mostly aligned with entity heading
    if (inRoadDrivingDirection)
    {
        // Adjust sign of distance wrt the driving direction of current lane
        if (main_object->pos_.GetHRelativeDrivingDirection() > M_PI_2 && main_object->pos_.GetHRelativeDrivingDirection() < 3 * M_PI_2)
        {
            signedLookaheadDistance = -lookahead_distance;
        }
    }

    // look ahead, either by default routing or along any defined route
    roadmanager::Position::ReturnCode retval = main_object->pos_.GetProbeInfo(signedLookaheadDistance,
                                                                              &s_data,
                                                                              static_cast<roadmanager::Position::LookAheadMode>(lookAheadMode),
                                                                              along_route);

    if (retval != roadmanager::Position::ReturnCode::ERROR_GENERIC)
    {
        CopyRoadInfo(r_data, &s_data);

        // Visualize forward looking road sensor probe
        main_object->SetLookaheadSensorPosition(s_data.road_lane_info.pos[0], s_data.road_lane_info.pos[1], s_data.road_lane_info.pos[2]);
        player->LookaheadSensorSetVisible(object_id, true);
    }

    return static_cast<int>(retval);
}

static int GetRoadInfoAlongGhostTrail(int object_id, double lookahead_distance, SE_RoadInfo *r_data, double *speed_ghost, double *timestamp)
{
    roadmanager::RoadProbeInfo s_data;

    Object *obj = nullptr;
    if (getObjectById(object_id, obj) == -1)
    {
        return SE_GHOST_TRAIL_ERROR;
    }

    Object *ghost = obj->GetGhost();
    if (ghost == 0)
    {
        LOG_ERROR("Ghost object not available for object id {}", object_id);
        return SE_GHOST_TRAIL_ERROR;
    }

    ghost->trail_.FindClosestPoint(obj->pos_.GetX(), obj->pos_.GetY(), obj->trail_closest_pos_, obj->trail_follow_index_, obj->trail_follow_index_);

    roadmanager::TrajVertex trailPos;
    idx_t                   index_out = IDX_UNDEFINED;
    trailPos.h     = obj->pos_.GetH();  // Set default trail heading aligned with road - in case trail is less than two points (no heading)
    int returncode = ghost->trail_.FindPointAhead(obj->trail_closest_pos_.s, lookahead_distance, trailPos, index_out, obj->trail_follow_index_);
    if (returncode == SE_GHOST_TRAIL_ERROR)
    {
        return returncode;
    }

    roadmanager::Position pos(obj->pos_);
    if (trailPos.road_id != SE_ID_UNDEFINED)
    {
        pos.XYZ2TrackPos(trailPos.x, trailPos.y, 0.0, roadmanager::Position::PosMode::UNDEFINED, false, trailPos.road_id, false);
    }
    else
    {
        pos.XYZ2TrackPos(trailPos.x, trailPos.y, 0.0);
    }

    obj->pos_.CalcProbeInfo(&pos, &s_data);

    CopyRoadInfo(r_data, &s_data);
    r_data->trail_heading     = trailPos.h;
    r_data->trail_wheel_angle = trailPos.wheel_angle;

    *speed_ghost = trailPos.speed;
    *timestamp   = trailPos.time;

    // Update object sensor position for visualization
    obj->SetLookaheadSensorPosition(trailPos.x, trailPos.y, trailPos.z);

    return returncode;
}

static int GetRoadInfoAtGhostTrailTime(int object_id, double time, SE_RoadInfo *r_data, double *speed_ghost)
{
    roadmanager::RoadProbeInfo s_data;

    Object *obj = nullptr;
    if (getObjectById(object_id, obj) == -1)
    {
        return SE_GHOST_TRAIL_ERROR;
    }

    Object *ghost = obj->GetGhost();
    if (ghost == nullptr)
    {
        LOG_ERROR("Ghost object not available for object id {}", object_id);

        return SE_GHOST_TRAIL_ERROR;
    }

    roadmanager::TrajVertex trailPos;
    trailPos.h = obj->pos_.GetH();  // Set default trail heading aligned with road - in case trail is less than two points (no heading)

    int returncode = ghost->trail_.FindPointAtTime(time - ghost->GetHeadstartTime(), trailPos, obj->trail_follow_index_);

    if (returncode == SE_GHOST_TRAIL_NO_VERTICES || returncode == SE_GHOST_TRAIL_ERROR)
    {
        LOG_ERROR("Failed to lookup point at time {:.2f} (time arg = {:.2f}) along ghost ({}) trail",
                  player->scenarioEngine->getSimulationTime() - ghost->GetHeadstartTime() + time,
                  time,
                  ghost->GetId());
        return returncode;
    }

    roadmanager::Position pos;
    if (trailPos.road_id != SE_ID_UNDEFINED)
    {
        pos.XYZ2TrackPos(trailPos.x, trailPos.y, 0.0, roadmanager::Position::PosMode::UNDEFINED, false, trailPos.road_id, false);
    }
    else
    {
        pos.XYZ2TrackPos(trailPos.x, trailPos.y, 0.0);
    }

    obj->pos_.CalcProbeInfo(&pos, &s_data);

    CopyRoadInfo(r_data, &s_data);
    r_data->trail_heading     = trailPos.h;
    r_data->trail_wheel_angle = trailPos.wheel_angle;

    *speed_ghost = trailPos.speed;

    // Update object sensor position for visualization
    obj->SetLookaheadSensorPosition(trailPos.x, trailPos.y, trailPos.z);

    return returncode;
}

static int InitScenario()
{
    // Harmonize parsing and printing of floating point numbers. I.e. 1.57e+4 == 15700.0 not 15,700.0 or 1 or 1.57
    std::setlocale(LC_ALL, "C.UTF-8");
    ConvertArguments();

    // Create scenario engine
    try
    {
        // Initialize the scenario engine and viewer
        player     = new ScenarioPlayer(argc_, argv_);
        int retval = player->Init();
        if (retval == -1)
        {
            LOG_ERROR("Failed to initialize scenario player");
        }
        else if (retval == -2)
        {
            LOG_ERROR("Skipped initialize scenario player");
        }

        if (retval != 0)
        {
            resetScenario();
            return -1;
        }
    }
    catch (const std::exception &e)
    {
        LOG_ERROR(e.what());
        resetScenario();
        return -1;
    }

    return 0;
}

#ifdef _USE_OSI
// Get map the API osi trace type to internal osi trace type and associated option values
static std::optional<std::pair<OSIReporter::OSITraceMessage, std::string>> ToOSITraceMessage(SE_OSITraceMessage message)
{
    switch (message)
    {
        case SE_OSI_GROUND_TRUTH:
            return std::make_pair(OSIReporter::OSITraceMessage::GROUND_TRUTH, "osi_file");
        case SE_OSI_TRAFFIC_COMMAND:
            return std::make_pair(OSIReporter::OSITraceMessage::TRAFFIC_COMMAND, "osi_tc_file");
        default:
            LOG_ERROR("Invalid OSI message type {}", static_cast<int>(message));
            return std::nullopt;
    }
}
#endif

extern "C"
{
    SE_DLL_API int SE_AddPath(const char *path)
    {
        SE_Env::Inst().AddPath(path);
        return 0;
    }

    SE_DLL_API void SE_ClearPaths()
    {
        SE_Env::Inst().ClearPaths();
    }

    SE_DLL_API void SE_SetLogFilePath(const char *logFilePath)
    {
        SE_SetOptionValuePersistent("logfile_path", logFilePath);
    }

    SE_DLL_API void SE_SetDatFilePath(const char *datFilePath)
    {
        SE_Env::Inst().SetDatFilePath(datFilePath);
    }

    SE_DLL_API unsigned int SE_GetSeed()
    {
        return SE_Env::Inst().GetRand().GetSeed();
    }

    SE_DLL_API void SE_SetSeed(unsigned int seed)
    {
        SE_Env::Inst().GetRand().SetSeed(seed);
    }

    SE_DLL_API int SE_SetOption(const char *name)
    {
        return SE_Env::Inst().GetOptions().SetOptionValue(name, "");
    }

    SE_DLL_API int SE_UnsetOption(const char *name)
    {
        return SE_Env::Inst().GetOptions().UnsetOption(name);
    }

    SE_DLL_API int SE_SetOptionValue(const char *name, const char *value)
    {
        return SE_Env::Inst().GetOptions().SetOptionValue(name, value, true);
    }

    SE_DLL_API int SE_SetOptionPersistent(const char *name)
    {
        return SE_Env::Inst().GetOptions().SetOptionValue(name, "", false, true);
    }

    SE_DLL_API int SE_SetOptionValuePersistent(const char *name, const char *value)
    {
        return SE_Env::Inst().GetOptions().SetOptionValue(name, value, true, true);
    }

    SE_DLL_API const char *SE_GetOptionValue(const char *name)
    {
        if (!SE_Env::Inst().GetOptions().IsOptionArgumentSet(name))
        {
            return 0;
        }
        static std::string val;
        val = SE_Env::Inst().GetOptions().GetOptionValue(name);
        return val.c_str();
    }

    SE_DLL_API const char *SE_GetOptionValueByEnum(unsigned int enum_value)
    {
        SE_Option *option = SE_Env::Inst().GetOptions().GetOptionByEnum(static_cast<esmini_options::CONFIG_ENUM>(enum_value));

        if (option == nullptr)
        {
            return 0;
        }
        static std::string val;
        val = option->GetValue();
        return val.c_str();
    }

    SE_DLL_API const char *SE_GetOptionValueByIndex(const char *name, unsigned int index)
    {
        if (!SE_Env::Inst().GetOptions().IsOptionArgumentSet(name) || index >= SE_Env::Inst().GetOptions().GetOptionValues(name).size())
        {
            return 0;
        }
        std::vector<std::string> &vals = SE_Env::Inst().GetOptions().GetOptionValues(name);
        return vals[index].c_str();
    }

    SE_DLL_API int SE_GetOptionValuesCount(const char *name)
    {
        if (!SE_Env::Inst().GetOptions().IsOptionArgumentSet(name))
        {
            return 0;
        }
        return static_cast<int>(SE_Env::Inst().GetOptions().GetOptionValues(name).size());
    }

    SE_DLL_API bool SE_GetOptionSet(const char *name)
    {
        return SE_Env::Inst().GetOptions().IsOptionArgumentSet(name);
    }

    SE_DLL_API int SE_SetParameterDistribution(const char *filename)
    {
        return OSCParameterDistribution::Inst().Load(filename);
    }

    SE_DLL_API void SE_ResetParameterDistribution()
    {
        OSCParameterDistribution::Inst().Reset();
    }

    SE_DLL_API unsigned int SE_GetNumberOfPermutations()
    {
        return OSCParameterDistribution::Inst().GetNumPermutations();
    }

    SE_DLL_API int SE_SelectPermutation(unsigned int index)
    {
        return OSCParameterDistribution::Inst().SetRequestedIndex(index);
    }

    SE_DLL_API int SE_GetPermutationIndex()
    {
        return OSCParameterDistribution::Inst().GetIndex();
    }

    SE_DLL_API void SE_SetWindowPosAndSize(int x, int y, int w, int h)
    {
        winDim = {x, y, w, h};
    }

    SE_DLL_API int SE_SetOSITolerances(double maxLongitudinalDistance, double maxLateralDeviation)
    {
        SE_Env::Inst().SetOSIMaxLongitudinalDistance(maxLongitudinalDistance);
        SE_Env::Inst().SetOSIMaxLateralDeviation(maxLateralDeviation);
        return 0;
    }

    SE_DLL_API int SE_InitWithArgs(int argc, const char *argv[])
    {
        resetScenario();

        if (argv && !strncmp(argv[0], "--", 2))
        {
            // Application name argument missing. Add something.
            AddArgument("esmini");
        }

        for (int i = 0; i < argc; i++)
        {
            AddArgument(argv[i], false);
        }

        return InitScenario();
    }

    SE_DLL_API const char *SE_GetXMLString()
    {
        if (player == nullptr)
        {
            return nullptr;
        }
        return player->scenarioEngine->scenarioReader->GetOSCString();
    }

    static int AddCommonArguments(int disable_ctrls, int use_viewer, int threads, int record)
    {
        (void)record;
        if ((use_viewer & 1) == 0)
        {
            AddArgument("--headless");
        }
        else  // Viewer bit set, create a window for on and/or off-screen rendering
        {
            // headless option needs to be set before the window specification
            if (use_viewer & 2)  // off_screen
            {
                AddArgument("--headless");
            }

            static char winArg[64];
            snprintf(winArg, sizeof(winArg), "--window %d %d %d %d", winDim.x, winDim.y, winDim.w, winDim.h);
            AddArgument(winArg, true);

            if (use_viewer & 4)  // capture-to-file
            {
                AddArgument("--capture_screen");
            }

            if (use_viewer & 8)  // disable info-text
            {
                AddArgument("--info_text disable");
            }

            if (use_viewer & ~(0xf))  // check for invalid bits 0xf == 1+2+4+8
            {
                LOG_ERROR("Unexpected use_viewer value: {}. Valid range: (0, {}) / (0x0, 0x{}) ({}, {})", use_viewer, 0, 0xf, 0xf);
            }
        }

        if (threads)
        {
            AddArgument("--threads");
        }

        if (disable_ctrls)
        {
            AddArgument("--disable_controllers");
        }

        return 0;
    }

    SE_DLL_API int SE_InitWithString(const char *oscAsXMLString, int disable_ctrls, int use_viewer, int threads, int record)
    {
        resetScenario();

#ifndef _USE_OSG
        if (use_viewer)
        {
            LOG_ERROR("use_viewer flag set, but no viewer available (compiled without -D _USE_OSG");
        }
#endif
        AddArgument("esmini(lib)");  // name of application
        AddArgument("--osc_str");
        AddArgument(oscAsXMLString, false);

        if (record)
        {
            AddArgument("--record");
            AddArgument(SE_Env::Inst().GetDatFilePath().c_str(), false);
        }

        AddCommonArguments(disable_ctrls, use_viewer, threads, record);

        return InitScenario();
    }

    SE_DLL_API void SE_RegisterParameterDeclarationCallback(void (*fnPtr)(void *), void *user_data)
    {
        RegisterParameterDeclarationCallback(fnPtr, user_data);
    }

    SE_DLL_API int SE_Init(const char *oscFilename, int disable_ctrls, int use_viewer, int threads, int record)
    {
#ifndef _USE_OSG
        if (use_viewer)
        {
            LOG_ERROR("use_viewer flag set, but no viewer available (compiled without -D _USE_OSG");
        }
#endif
        AddArgument("esmini(lib)");  // name of application
        AddArgument("--osc");
        AddArgument(oscFilename, false);

        if (record)
        {
            AddArgument("--record");
            std::string datFilename;
            if (SE_Env::Inst().GetDatFilePath().empty())
            {
                datFilename = FileNameWithoutExtOf(oscFilename) + ".dat";
            }
            else
            {
                datFilename = SE_Env::Inst().GetDatFilePath();
            }
            AddArgument(datFilename.c_str(), false);
        }

        AddCommonArguments(disable_ctrls, use_viewer, threads, record);

        return InitScenario();
    }

    SE_DLL_API int SE_GetQuitFlag()
    {
        int quit_flag = -1;

        if (player != nullptr)
        {
            if (player->IsQuitRequested())
            {
                quit_flag = 1;
            }
            else
            {
                quit_flag = 0;
            }
        }

        return quit_flag;
    }

    SE_DLL_API int SE_GetPauseFlag()
    {
        int pause_flag = -1;

        if (player != nullptr)
        {
            if (player->IsPaused())
            {
                pause_flag = 1;
            }
            else
            {
                pause_flag = 0;
            }
        }

        return pause_flag;
    }

    SE_DLL_API const char *SE_GetODRFilename()
    {
        static std::string returnString;
        if (player == nullptr)
        {
            return 0;
        }
        returnString = player->scenarioEngine->getOdrFilename().c_str();
        return returnString.c_str();
    }

    SE_DLL_API const char *SE_GetSceneGraphFilename()
    {
        static std::string returnString;

        if (player == nullptr)
        {
            return 0;
        }

        returnString = player->scenarioEngine->getSceneGraphFilename().c_str();
        return returnString.c_str();
    }

    SE_DLL_API int SE_GetNumberOfParameters()
    {
        if (player == nullptr)
        {
            return -1;
        }

        return player->GetNumberOfParameters();
    }

    SE_DLL_API const char *SE_GetParameterName(int index, int *type)
    {
        static std::string returnString;

        if (player == nullptr)
        {
            return 0;
        }

        returnString = player->GetParameterName(index, (OSCParameterDeclarations::ParameterType *)type);

        return returnString.c_str();
    }

    SE_DLL_API int SE_GetNumberOfVariables()
    {
        if (player == nullptr)
        {
            return -1;
        }

        return player->GetNumberOfVariables();
    }

    SE_DLL_API const char *SE_GetVariableName(int index, int *type)
    {
        static std::string returnString;

        if (player == nullptr)
        {
            return 0;
        }

        returnString = player->GetVariableName(index, (OSCParameterDeclarations::ParameterType *)type);

        return returnString.c_str();
    }

    SE_DLL_API int SE_GetNumberOfProperties(int index)
    {
        if (player != nullptr)
        {
            return player->GetNumberOfProperties(index);
        }

        return -1;
    }

    SE_DLL_API const char *SE_GetObjectPropertyName(int index, int propertyIndex)
    {
        if (player != nullptr)
        {
            return player->GetPropertyName(index, propertyIndex);
        }

        return "";
    }

    SE_DLL_API const char *SE_GetObjectPropertyValue(int index, const char *objectPropertyName)
    {
        if (player != nullptr)
        {
            for (int i = 0; i < player->GetNumberOfProperties(index); i++)
            {
                if (strcmp(player->GetPropertyName(index, i), objectPropertyName) == 0)
                {
                    return player->GetPropertyValue(index, i);
                }
            }
        }

        return "";
    }

    SE_DLL_API int SE_SetParameter(SE_Parameter parameter)
    {
        return ScenarioPlayer::SetParameterValueFromPointer(ScenarioReader::parameters, parameter.name, parameter.value);
    }

    SE_DLL_API int SE_GetParameter(SE_Parameter *parameter_ref)
    {
        if (parameter_ref == nullptr)
        {
            return -1;
        }
        return ScenarioPlayer::GetParameterValueToPointer(ScenarioReader::parameters, parameter_ref->name, parameter_ref->value);
    }

    SE_DLL_API int SE_GetParameterInt(const char *parameterName, int *value)
    {
        return ScenarioReader::parameters.getParameterValue(parameterName, *value);
    }

    SE_DLL_API int SE_GetParameterDouble(const char *parameterName, double *value)
    {
        return ScenarioReader::parameters.getParameterValue(parameterName, *value);
    }

    SE_DLL_API int SE_GetParameterString(const char *parameterName, const char **value)
    {
        return ScenarioReader::parameters.getParameterValue(parameterName, *value);
    }

    SE_DLL_API int SE_GetParameterBool(const char *parameterName, bool *value)
    {
        return ScenarioReader::parameters.getParameterValue(parameterName, *value);
    }

    SE_DLL_API int SE_GetParameterUInt(const char *parameterName, unsigned int *value)
    {
        return ScenarioReader::parameters.getParameterValue(parameterName, *value);
    }

    SE_DLL_API int SE_GetParameterUShort(const char *parameterName, unsigned short *value)
    {
        return ScenarioReader::parameters.getParameterValue(parameterName, *value);
    }

    SE_DLL_API int SE_SetParameterInt(const char *parameterName, int value)
    {
        return ScenarioReader::parameters.setParameterValue(parameterName, value);
    }

    SE_DLL_API int SE_SetParameterDouble(const char *parameterName, double value)
    {
        return ScenarioReader::parameters.setParameterValue(parameterName, value);
    }

    SE_DLL_API int SE_SetParameterString(const char *parameterName, const char *value)
    {
        return ScenarioReader::parameters.setParameterValue(parameterName, value);
    }

    SE_DLL_API int SE_SetParameterBool(const char *parameterName, bool value)
    {
        return ScenarioReader::parameters.setParameterValue(parameterName, value);
    }

    SE_DLL_API int SE_SetParameterUInt(const char *parameterName, unsigned int value)
    {
        return ScenarioReader::parameters.setParameterValue(parameterName, value);
    }

    SE_DLL_API int SE_SetParameterUShort(const char *parameterName, unsigned short value)
    {
        return ScenarioReader::parameters.setParameterValue(parameterName, value);
    }

    SE_DLL_API int SE_SetVariable(SE_Variable variable)
    {
        return ScenarioPlayer::SetParameterValueFromPointer(ScenarioReader::variables, variable.name, variable.value);
    }

    SE_DLL_API int SE_GetVariable(SE_Variable *variable)
    {
        return variable ? ScenarioPlayer::GetParameterValueToPointer(ScenarioReader::variables, variable->name, variable->value) : -1;
    }

    SE_DLL_API int SE_GetVariableInt(const char *variableName, int *value)
    {
        return ScenarioReader::variables.getParameterValue(variableName, *value);
    }

    SE_DLL_API int SE_GetVariableDouble(const char *variableName, double *value)
    {
        return ScenarioReader::variables.getParameterValue(variableName, *value);
    }

    SE_DLL_API int SE_GetVariableString(const char *variableName, const char **value)
    {
        return ScenarioReader::variables.getParameterValue(variableName, *value);
    }

    SE_DLL_API int SE_GetVariableBool(const char *variableName, bool *value)
    {
        return ScenarioReader::variables.getParameterValue(variableName, *value);
    }

    SE_DLL_API int SE_GetVariableUInt(const char *variableName, unsigned int *value)
    {
        return ScenarioReader::variables.getParameterValue(variableName, *value);
    }
    SE_DLL_API int SE_GetVariableUShort(const char *variableName, unsigned short *value)
    {
        return ScenarioReader::variables.getParameterValue(variableName, *value);
    }

    SE_DLL_API int SE_SetVariableInt(const char *variableName, int value)
    {
        return ScenarioReader::variables.setParameterValue(variableName, value);
    }

    SE_DLL_API int SE_SetVariableDouble(const char *variableName, double value)
    {
        return ScenarioReader::variables.setParameterValue(variableName, value);
    }

    SE_DLL_API int SE_SetVariableString(const char *variableName, const char *value)
    {
        return ScenarioReader::variables.setParameterValue(variableName, value);
    }

    SE_DLL_API int SE_SetVariableBool(const char *variableName, bool value)
    {
        return ScenarioReader::variables.setParameterValue(variableName, value);
    }

    SE_DLL_API int SE_SetVariableUInt(const char *variableName, unsigned int value)
    {
        return ScenarioReader::variables.setParameterValue(variableName, value);
    }

    SE_DLL_API int SE_SetVariableUShort(const char *variableName, unsigned short value)
    {
        return ScenarioReader::variables.setParameterValue(variableName, value);
    }

    SE_DLL_API void *SE_GetODRManager()
    {
        if (player != nullptr)
        {
            return (void *)player->GetODRManager();
        }

        return NULL;
    }

    SE_DLL_API void SE_Close()
    {
        resetScenario();
        RegisterParameterDeclarationCallback(nullptr, nullptr);
        txtLogger.Stop();
    }

    SE_DLL_API void SE_LogToConsole(bool mode)
    {
        if (mode)
        {
            SE_Env::Inst().GetOptions().UnsetOption("disable_stdout");
        }
        else
        {
            SE_Env::Inst().GetOptions().SetOptionValue("disable_stdout", "");
        }
    }

    SE_DLL_API void SE_CollisionDetection(bool mode)
    {
        SE_Env::Inst().SetCollisionDetection(mode);
    }

    SE_DLL_API int SE_Step()
    {
        if (player != nullptr)
        {
            player->SetFixedTimestep(-1.0);
            player->Frame();
            return 0;
        }
        else
        {
            return -1;
        }
    }

    SE_DLL_API int SE_StepDT(double dt)
    {
        if (player != nullptr)
        {
            player->SetFixedTimestep(dt);
            player->Frame(dt);
            return 0;
        }
        else
        {
            return -1;
        }
    }

    SE_DLL_API double SE_GetSimulationTime()
    {
        if (player == nullptr)
        {
            return 0.0;
        }

        return player->scenarioEngine->getSimulationTime();
    }

    SE_DLL_API double SE_GetSimTimeStep()
    {
        if (player == nullptr)
        {
            return 0.0;
        }

        return SE_getSimTimeStep(time_stamp, 0.001, 0.1);
    }

    SE_DLL_API void SE_SetObjectPositionMode(int object_id, SE_PositionModeType type, int mode)
    {
        if (player != nullptr)
        {
            Object *obj = nullptr;
            if (getObjectById(object_id, obj) == 0)
            {
                obj->pos_.SetMode(static_cast<roadmanager::Position::PosModeType>(type), static_cast<roadmanager::Position::PosMode>(mode));
            }
        }
    }

    SE_DLL_API void SE_SetObjectPositionModeDefault(int object_id, SE_PositionModeType type)
    {
        if (player != nullptr)
        {
            Object *obj = nullptr;
            if (getObjectById(object_id, obj) == 0)
            {
                obj->pos_.SetModeDefault(static_cast<roadmanager::Position::PosModeType>(type));
            }
        }
    }

    SE_DLL_API int SE_AddObject(const char *object_name, int object_type, int object_category, int object_role, int model_id, const char *model_3d)
    {
        SE_OSCBoundingBox bb = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
        return SE_AddObjectWithBoundingBox(object_name,
                                           object_type,
                                           object_category,
                                           object_role,
                                           model_id,
                                           model_3d,
                                           bb,
                                           static_cast<int>(EntityScaleMode::BB_TO_MODEL));
    }

    SE_DLL_API int SE_AddObjectWithBoundingBox(const char       *object_name,
                                               int               object_type,
                                               int               object_category,
                                               int               object_role,
                                               int               model_id,
                                               const char       *model_3d,
                                               SE_OSCBoundingBox bounding_box,
                                               int               scale_mode)
    {
        // Add missing object
        if (player != nullptr)
        {
            if (object_type < 1 || object_type >= scenarioengine::Object::Type::N_OBJECT_TYPES)
            {
                object_type = scenarioengine::Object::Type::VEHICLE;
            }

            scenarioengine::OSCBoundingBox bb;
            bb.center_.x_          = bounding_box.center_.x_;
            bb.center_.y_          = bounding_box.center_.y_;
            bb.center_.z_          = bounding_box.center_.z_;
            bb.dimensions_.height_ = bounding_box.dimensions_.height_;
            bb.dimensions_.length_ = bounding_box.dimensions_.length_;
            bb.dimensions_.width_  = bounding_box.dimensions_.width_;

            Object *object = nullptr;

            if (object_type == scenarioengine::Object::Type::VEHICLE || object_type == scenarioengine::Object::Type::PEDESTRIAN ||
                object_type == scenarioengine::Object::Type::MISC_OBJECT)
            {
                if (object_type == scenarioengine::Object::Type::VEHICLE)
                {
                    object = new Vehicle();
                }
                else if (object_type == scenarioengine::Object::Type::PEDESTRIAN)
                {
                    object = new Pedestrian();
                }
                else
                {
                    object = new MiscObject();
                }

                object->scaleMode_   = static_cast<EntityScaleMode>(scale_mode);
                object->category_    = object_category;
                object->role_        = static_cast<scenarioengine::Object::Role>(object_role);
                object->boundingbox_ = bb;
                object->name_        = (object_name == nullptr) ? "obj_" + std::to_string(object->id_) : object_name;

                if (model_3d != nullptr && strlen(model_3d) > 0)
                {
                    object->SetModel3DFullPath(model_3d);
                }
                else if (model_id != -1)
                {
                    object->model_id_ = model_id;
                    object->SetModel3DFullPath(SE_Env::Inst().GetModelFilenameById(model_id));
                }

                if (object_type == scenarioengine::Object::Type::VEHICLE || object_type == scenarioengine::Object::Type::PEDESTRIAN)
                {
                    Controller::InitArgs args = {"", "", 0, 0, 0};
                    args.type                 = CONTROLLER_EXTERNAL_TYPE_NAME;
                    Controller *ctrl          = InstantiateControllerExternal(&args);
                    if (ctrl != nullptr)
                    {
                        player->scenarioEngine->scenarioReader->AddController(ctrl);
                        object->AssignController(ctrl);
                        ctrl->Activate(
                            {ControlActivationMode::ON, ControlActivationMode::ON, ControlActivationMode::OFF, ControlActivationMode::OFF});
                    }
                }

                player->scenarioEngine->entities_.addObject(object, true);
            }
            else
            {
                LOG_ERROR("SE_AddObject: Object type {} not supported yet", object_type);
                return -1;
            }

            return object->id_;
        }

        return -1;
    }

    SE_DLL_API int SE_DeleteObject(int object_id)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            // Object does not exist
            return -1;
        }

        if (player != nullptr)
        {
            for (auto &ctrl : obj->controllers_)
            {
                obj->UnassignController(ctrl);
                ctrl->UnlinkObject();
                player->scenarioEngine->scenarioReader->RemoveController(ctrl);
            }
            player->scenarioEngine->entities_.removeObject(object_id);
            return 0;
        }

        return -1;
    }

    SE_DLL_API int SE_ReportObjectPos(int object_id, double x, double y, double z, double h, double p, double r)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->pos_.SetInertiaPos(x, y, z, h, p, r);
        obj->dirty_.SetBits(Object::DirtyBit::LONGITUDINAL | Object::DirtyBit::LATERAL);

        return 0;
    }

    SE_DLL_API int SE_ReportObjectPosMode(int object_id, double x, double y, double z, double h, double p, double r, int mode)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->pos_.SetInertiaPosMode(x, y, z, h, p, r, mode);
        obj->dirty_.SetBits(Object::DirtyBit::LONGITUDINAL | Object::DirtyBit::LATERAL);

        return 0;
    }

    SE_DLL_API int SE_ReportObjectPosXYH(int object_id, double x, double y, double h)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->pos_.SetInertiaPos(x, y, h);
        obj->dirty_.SetBits(Object::DirtyBit::LONGITUDINAL | Object::DirtyBit::LATERAL);

        return 0;
    }

    SE_DLL_API int SE_ReportObjectRoadPos(int object_id, id_t roadId, int laneId, double laneOffset, double s)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->pos_.SetLanePos(roadId, laneId, s, laneOffset);
        obj->dirty_.SetBits(Object::DirtyBit::LONGITUDINAL | Object::DirtyBit::LATERAL);

        return 0;
    }

    SE_DLL_API int SE_ReportObjectSpeed(int object_id, double speed)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->SetSpeed(speed);

        return 0;
    }

    SE_DLL_API int SE_ReportObjectLateralPosition(int object_id, double t)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->pos_.SetTrackPos(obj->pos_.GetTrackId(), obj->pos_.GetS(), t);
        obj->dirty_.SetBits(Object::DirtyBit::LATERAL);

        return 0;
    }

    SE_DLL_API int SE_ReportObjectLateralLanePosition(int object_id, int laneId, double laneOffset)
    {
        (void)laneId;
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->pos_.SetLanePos(obj->pos_.GetTrackId(), obj->pos_.GetLaneId(), obj->pos_.GetS(), laneOffset);
        obj->dirty_.SetBits(Object::DirtyBit::LONGITUDINAL | Object::DirtyBit::LATERAL);

        return 0;
    }

    SE_DLL_API int SE_ReportObjectVel(int object_id, double x_vel, double y_vel, double z_vel)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->SetVel(x_vel, y_vel, z_vel);
        obj->dirty_.SetBits(Object::DirtyBit::VELOCITY);

        return 0;
    }

    SE_DLL_API int SE_ReportObjectAngularVel(int object_id, double h_rate, double p_rate, double r_rate)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->SetAngularVel(h_rate, p_rate, r_rate);
        obj->dirty_.SetBits(Object::DirtyBit::ANGULAR_RATE);

        return 0;
    }

    SE_DLL_API int SE_ReportObjectAcc(int object_id, double x_acc, double y_acc, double z_acc)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->SetAcc(x_acc, y_acc, z_acc);
        obj->dirty_.SetBits(Object::DirtyBit::ACCELERATION);

        return 0;
    }

    SE_DLL_API int SE_ReportObjectAngularAcc(int object_id, double h_acc, double p_acc, double r_acc)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->SetAngularAcc(h_acc, p_acc, r_acc);
        obj->dirty_.SetBits(Object::DirtyBit::ANGULAR_ACC);

        return 0;
    }

    SE_DLL_API int SE_ReportObjectWheelStatus(int object_id, double rotation, double angle)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        obj->wheel_rot_ = rotation;
        obj->dirty_.SetBits(Object::DirtyBit::WHEEL_ROTATION);

        obj->wheel_angle_ = angle;
        obj->dirty_.SetBits(Object::DirtyBit::WHEEL_ANGLE);

        return 0;
    }

    SE_DLL_API int SE_SetSnapLaneTypes(int object_id, int laneTypes)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        if (object_id >= 0 && object_id < static_cast<int>(player->scenarioEngine->entities_.object_.size()))
        {
            obj->pos_.SetSnapLaneTypes(laneTypes);
            obj->dirty_.SetBits(Object::DirtyBit::LANE_TYPE_SNAP_MASK);
        }
        else
        {
            return -1;
        }

        return 0;
    }

    SE_DLL_API int SE_SetLockOnLane(int object_id, bool mode)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        if (object_id >= 0 && object_id < static_cast<int>(player->scenarioEngine->entities_.object_.size()))
        {
            obj->pos_.SetLockOnLane(mode);
        }
        else
        {
            return -1;
        }

        return 0;
    }

    SE_DLL_API int SE_GetNumberOfObjects()
    {
        if (player == nullptr)
        {
            return -1;
        }

        return static_cast<int>(player->scenarioEngine->entities_.object_.size());
    }

    SE_DLL_API int SE_GetId(int index)
    {
        if (player != nullptr && index >= 0 && index < static_cast<int>(player->scenarioEngine->entities_.object_.size()))
        {
            return player->scenarioEngine->entities_.object_[static_cast<unsigned int>(index)]->id_;
        }

        return -1;
    }

    SE_DLL_API int SE_GetIdByName(const char *name)
    {
        if (player == nullptr)
        {
            return -1;
        }

        for (size_t i = 0; player->scenarioEngine && i < player->scenarioEngine->entities_.object_.size(); i++)
        {
            if (player->scenarioEngine->entities_.object_[i]->GetName() == name)
            {
                return player->scenarioEngine->entities_.object_[i]->GetId();
            }
        }

        return -1;
    }

    SE_DLL_API int SE_GetObjectState(int object_id, SE_ScenarioObjectState *state)
    {
        if (player == nullptr)
        {
            return -1;
        }

        Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);

        if (obj != nullptr)
        {
            copyStateFromScenarioObject(state, *obj);
            return 0;
        }

        return -1;
    }

    SE_DLL_API int SE_GetGeoPos(int object_id, double *lat, double *lon)
    {
        if (player == nullptr || lat == nullptr || lon == nullptr)
        {
            return -1;
        }

        Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);
        if (obj == nullptr)
        {
            return -1;
        }

        auto *odr = roadmanager::Position::GetOpenDrive();
        if (odr == nullptr)
        {
            return -1;
        }

        double x = obj->pos_.GetX();
        double y = obj->pos_.GetY();

        const auto &geo_offset = odr->GetGeoOffset();
        RotateVec2D(x, y, -geo_offset.hdg_, x, y);
        x -= geo_offset.x_;
        y -= geo_offset.y_;

        return odr->CartesianToGeoPosition(x, y, *lat, *lon) ? 0 : -1;
    }

    SE_DLL_API int SE_GetObjectLightState(int object_id, SE_VehicleLightType light_type, SE_LightState *light_state)
    {
        if (player == nullptr)
        {
            return -1;
        }

        Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);

        if (obj == nullptr)
        {
            return -1;
        }

        size_t type_idx         = static_cast<size_t>(light_type);
        auto  &light            = obj->vehLghtStsList[type_idx];
        light_state->light_mode = static_cast<int>(light.mode);

        if (light_type == SE_VehicleLightType::FOG_LIGHTS || light_type == SE_VehicleLightType::WARNING_LIGHTS)
        {
            light_state->emitting = (obj->vehLghtStsList[type_idx + 1].emitting && obj->vehLghtStsList[type_idx + 2].emitting);
        }
        else
        {
            light_state->emitting = light.emitting;
        }

        return 0;
    }

    SE_DLL_API int SE_GetObjectRouteStatus(int object_id)
    {
        if (player != nullptr)
        {
            Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);
            if (obj == nullptr)
            {
                return -1;
            }

            if (obj->pos_.route_ == nullptr)
            {
                return 0;
            }
            else
            {
                return obj->pos_.route_->OnRoute() ? 2 : 1;
            }
        }
        return -1;
    }

    SE_DLL_API int SE_GetObjectInLaneType(int object_id)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return 1;
        }

        return obj->pos_.GetInLaneType();
    }

    static roadmanager::LaneRoadMark *GetRoadMarkAtS(roadmanager::Lane *lane, roadmanager::LaneSection *lsec, double s)
    {
        if (lane == nullptr || lsec == nullptr)
        {
            return nullptr;
        }
        unsigned int n = lane->GetNumberOfRoadMarks();
        if (n == 0)
        {
            return nullptr;
        }
        roadmanager::LaneRoadMark *active = nullptr;
        double                     lsec_s = lsec->GetS();
        for (unsigned int i = 0; i < n; i++)
        {
            roadmanager::LaneRoadMark *rm = lane->GetLaneRoadMarkByIdx(i);
            if (rm != nullptr && (lsec_s + rm->GetSOffset()) <= s)
            {
                active = rm;
            }
        }
        return active;
    }

    static bool RoadMarkAllowsLaneChange(roadmanager::LaneRoadMark *rm, int direction)
    {
        if (rm == nullptr)
        {
            // no road mark info -> assume allowed
            return true;
        }
        roadmanager::LaneRoadMark::RoadMarkLaneChange lc = rm->GetLaneChange();
        if (lc == roadmanager::LaneRoadMark::BOTH)
        {
            return true;
        }
        if (lc == roadmanager::LaneRoadMark::NONE_LANECHANGE)
        {
            return false;
        }
        if (lc == roadmanager::LaneRoadMark::INCREASE && direction > 0)
        {
            return true;
        }
        if (lc == roadmanager::LaneRoadMark::DECREASE && direction < 0)
        {
            return true;
        }
        return false;
    }

    SE_DLL_API int SE_ObjectCanChangeLanes(int object_id)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        int lane_id = obj->pos_.GetLaneId();
        if (lane_id == 0)
        {
            return 0;
        }

        roadmanager::Road *road = obj->pos_.GetRoadById(obj->pos_.GetTrackId());
        if (road == nullptr)
        {
            return -1;
        }

        double s = obj->pos_.GetS();

        if (road->GetDrivingLaneById(s, lane_id) == nullptr)
        {
            return 0;
        }

        bool has_left  = (lane_id + 1 != 0) && (road->GetDrivingLaneById(s, lane_id + 1) != nullptr);
        bool has_right = (lane_id - 1 != 0) && (road->GetDrivingLaneById(s, lane_id - 1) != nullptr);

        roadmanager::LaneSection *lsec      = road->GetLaneSectionByS(s);
        bool                      can_left  = false;
        bool                      can_right = false;

        if (has_left && lsec != nullptr)
        {
            roadmanager::Lane         *markLane = (lane_id > 0) ? lsec->GetLaneById(lane_id) : lsec->GetLaneById(lane_id + 1);
            roadmanager::LaneRoadMark *rm       = GetRoadMarkAtS(markLane, lsec, s);
            can_left                            = RoadMarkAllowsLaneChange(rm, 1);
        }

        if (has_right && lsec != nullptr)
        {
            roadmanager::Lane         *markLane = (lane_id < 0) ? lsec->GetLaneById(lane_id) : lsec->GetLaneById(lane_id - 1);
            roadmanager::LaneRoadMark *rm       = GetRoadMarkAtS(markLane, lsec, s);
            can_right                           = RoadMarkAllowsLaneChange(rm, -1);
        }

        return (can_left ? 1 : 0) | (can_right ? 2 : 0);
    }

    SE_DLL_API int SE_GetOverrideActionStatus(int object_id, SE_OverrideActionList *list)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            printf("no obj\n");
            return -1;
        }

        return copyOverrideActionListfromScenarioEngine(list, obj);
    }

    SE_DLL_API const char *SE_GetObjectTypeName(int object_id)
    {
        static std::string returnString;
        Object            *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return 0;
        }

        returnString = obj->GetTypeName();
        return returnString.c_str();
    }

    SE_DLL_API const char *SE_GetObjectName(int object_id)
    {
        static std::string returnString;
        Object            *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return 0;
        }
        returnString = obj->name_;
        return returnString.c_str();
    }

    SE_DLL_API const char *SE_GetObjectModelFileName(int object_id)
    {
        static std::string returnString;
        Object            *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return 0;
        }
        returnString = obj->GetModelFileName();
        return returnString.c_str();
    }

    SE_DLL_API int SE_OpenCustomOSISocket(const char *ipaddr, unsigned int port, unsigned int data_max_size)
    {
#ifdef _USE_OSI
        if (player == nullptr)
        {
            return -1;
        }

        player->osiReporter->OpenSocket(ipaddr, port, data_max_size);
#else
        (void)ipaddr;
        (void)port;
        (void)data_max_size;
#endif  // _USE_OSI

        return 0;
    }

    SE_DLL_API int SE_OpenOSISocket(const char *ipaddr)
    {
#ifdef _USE_OSI
        if (player == nullptr)
        {
            return -1;
        }

        player->osiReporter->OpenSocket(ipaddr);
#else
        (void)ipaddr;
#endif  // _USE_OSI

        return 0;
    }

    SE_DLL_API void SE_SetOSIStaticReportMode(SE_OSIStaticReportMode mode)
    {
#ifdef _USE_OSI
        if (player != nullptr)
        {
            if (player->osiReporter->GetOSIFrequency() == 0)
            {
                player->osiReporter->SetOSIFrequency(1);
            }
            player->osiReporter->SetOSIStaticReportMode(static_cast<OSIReporter::OSIStaticReportMode>(mode));
        }
        else
        {
            SE_Env::Inst().GetOptions().SetOptionValue("osi_static_reporting", std::to_string(mode));
        }
#else
        (void)mode;
#endif  // _USE_OSI
        return;
    }

    SE_DLL_API const char *SE_GetOSIGroundTruth(int *size)
    {
#ifdef _USE_OSI
        if (player != nullptr)
        {
            if (player->osiReporter->GetOSIFrequency() == 0)
            {
                player->osiReporter->SetOSIFrequency(1);
            }
            player->osiReporter->UpdateOSIGroundTruth(player->scenarioEngine->entities_.object_);
            return player->osiReporter->GetOSIGroundTruth(size);
        }

        *size = 0;
#else
        (void)size;
#endif  // _USE_OSI
        return 0;
    }

    SE_DLL_API const char *SE_GetOSIGroundTruthRaw()
    {
#ifdef _USE_OSI
        if (player != nullptr)
        {
            if (player->osiReporter->GetOSIFrequency() == 0)
            {
                player->osiReporter->SetOSIFrequency(1);
            }
            player->osiReporter->UpdateOSIGroundTruth(player->scenarioEngine->entities_.object_);
            return player->osiReporter->GetOSIGroundTruthRaw();
        }
#endif  // _USE_OSI

        return 0;
    }

    SE_DLL_API const char *SE_GetOSITrafficCommandRaw()
    {
#ifdef _USE_OSI
        if (player != nullptr)
        {
            return player->osiReporter->GetOSITrafficCommandRaw();
        }
#endif  // _USE_OSI

        return 0;
    }

    SE_DLL_API int SE_SetOSISensorDataRaw(const char *sensordata)
    {
        (void)sensordata;

#ifdef _USE_OSI
        if (player != nullptr)
        {
#ifdef _USE_OSG
            if (player->viewer_)
            {
                const osi3::SensorData *sd = reinterpret_cast<const osi3::SensorData *>(sensordata);
                player->osiReporter->CreateSensorViewFromSensorData(*sd);
                if (player->osiReporter->GetSensorView())
                {
                    if (player->OSISensorDetection)
                    {
                        player->OSISensorDetection->SensorUpdate(player->osiReporter->GetSensorView());
                    }
                }
            }
#endif
        }
#endif  // _USE_OSI

        return 0;
    }

    SE_DLL_API const char *SE_GetOSIRoadLane(int *size, int object_id)
    {
#ifdef _USE_OSI
        if (player != nullptr)
        {
            return player->osiReporter->GetOSIRoadLane(player->scenarioEngine->entities_.object_, size, object_id);
        }

        *size = 0;
#else
        (void)size;
        (void)object_id;
#endif  // _USE_OSI

        return 0;
    }

    SE_DLL_API const char *SE_GetOSILaneBoundary(int *size, int g_id)
    {
#ifdef _USE_OSI
        if (player != nullptr)
        {
            return player->osiReporter->GetOSIRoadLaneBoundary(size, g_id);
        }

        *size = 0;
#else
        (void)size;
        (void)g_id;
#endif  // _USE_OSI

        return 0;
    }

    SE_DLL_API void SE_GetOSILaneBoundaryIds(int object_id, SE_LaneBoundaryId *ids)
    {
#ifdef _USE_OSI
        if (player != nullptr)
        {
            std::vector<id_t> ids_vector;
            player->osiReporter->GetOSILaneBoundaryIds(player->scenarioEngine->entities_.object_, ids_vector, object_id);
            if (!ids_vector.empty())
            {
                ids->far_left_lb_id  = ids_vector[0];
                ids->left_lb_id      = ids_vector[1];
                ids->right_lb_id     = ids_vector[2];
                ids->far_right_lb_id = ids_vector[3];
            }
        }
#else
        (void)object_id;
        (void)ids;
#endif  // _USE_OSI

        return;
    }

    SE_DLL_API void SE_ExcludeGhostFromGroundTruth()
    {
#ifdef _USE_OSI
        if (player != nullptr)
        {
            player->osiReporter->ExcludeGhost();
        }
        else
        {
            SE_Env::Inst().GetOptions().SetOptionValue("osi_exclude_ghost", "");
        }
#endif  // _USE_OSI
        return;
    }

    SE_DLL_API int SE_SetOSIFrequency(int frequency)
    {
#ifdef _USE_OSI
        if (player != nullptr)
        {
            player->osiReporter->SetOSIFrequency(frequency);
        }
        else
        {
            SE_Env::Inst().GetOptions().SetOptionValue("osi_freq", std::to_string(frequency));
        }
#else
        (void)frequency;
#endif  // _USE_OSI
        return 0;
    }

    SE_DLL_API void SE_CropOSIDynamicGroundTruth(int id, double radius)
    {
#ifdef _USE_OSI
        if (player != nullptr)
        {
            player->osiReporter->CropOSIDynamicGroundTruth(id, radius);
        }
        else
        {
            SE_Env::Inst().GetOptions().SetOptionValue("osi_crop_dynamic", std::to_string(id) + "," + std::to_string(radius), true);
        }
#else
        (void)id;
        (void)radius;
#endif  // _USE_OSI
    }

    SE_DLL_API const char *SE_GetOSISensorDataRaw()
    {
#ifdef _USE_OSI
        if (player != nullptr)
        {
            return player->osiReporter->GetOSISensorDataRaw();
        }
#endif  // _USE_OSI

        return 0;
    }

    SE_DLL_API int SE_OSISetTimeStamp(unsigned long long nanoseconds)
    {
#ifdef _USE_OSI
        SE_Env::Inst().SetOSITimeStamp(nanoseconds);
        return 0;
#else
        (void)nanoseconds;
        return -1;
#endif  // _USE_OSI
    }

    SE_DLL_API void SE_LogMessage(const char *message)
    {
        LOG_INFO(message);
    }

    SE_DLL_API void SE_CloseLogFile()
    {
        txtLogger.StopFileLogging();
    }

    SE_DLL_API int SE_ObjectHasGhost(int object_id)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return 0;
        }

        return obj->GetGhost() == nullptr ? 0 : 1;
    }

    SE_DLL_API int SE_GetObjectGhostId(int object_id)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        Object *ghost = obj->GetGhost();
        if (ghost != nullptr)
        {
            return ghost->GetId();
        }

        return -1;
    }

    SE_DLL_API int SE_GetObjectGhostState(int object_id, SE_ScenarioObjectState *state)
    {
        Object *ghost = nullptr;
        Object *obj   = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        ghost = obj->GetGhost();

        if (ghost)
        {
            copyStateFromScenarioObject(state, *ghost);
        }
        else
        {
            return -1;
        }

        return 0;
    }

    SE_DLL_API int SE_GetSpeedUnit()
    {
        roadmanager::OpenDrive *odr = roadmanager::Position::GetOpenDrive();
        if (odr != nullptr)
        {
            return static_cast<int>(odr->GetSpeedUnit());
        }

        return -1;
    }

    SE_DLL_API int SE_GetObjectNumberOfCollisions(int object_id)
    {
        Object *obj = nullptr;

        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        return static_cast<int>(obj->collisions_.size());
    }

    SE_DLL_API int SE_GetObjectCollision(int object_id, int index)
    {
        Object *obj = nullptr;

        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        if (index < 0 || index >= static_cast<int>(obj->collisions_.size()))
        {
            return -1;
        }

        return obj->collisions_[static_cast<unsigned int>(index)]->GetId();
    }

    SE_DLL_API double SE_GetObjectOdometer(int object_id)
    {
        if (player != nullptr)
        {
            Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);
            if (obj != nullptr)
            {
                return obj->odometer_;
            }
        }

        return std::nanf("");
    }

    SE_DLL_API double SE_GetObjectAcceleration(int object_id)
    {
        if (player != nullptr)
        {
            Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);
            if (obj != nullptr)
            {
                return obj->pos_.GetAcc();
            }
        }

        return std::nanf("");
    }

    SE_DLL_API int SE_GetObjectVelocityGlobalXYZ(int object_id, double *vel_x, double *vel_y, double *vel_z)
    {
        if (player == nullptr)
        {
            return -1;
        }
        Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);
        if (obj == nullptr)
        {
            return -1;
        }
        *vel_x = obj->pos_.GetVelX();
        *vel_y = obj->pos_.GetVelY();
        *vel_z = obj->pos_.GetVelZ();

        return 0;
    }

    SE_DLL_API int SE_GetObjectAngularVelocity(int object_id, double *h_rate, double *p_rate, double *r_rate)
    {
        if (player == nullptr)
        {
            return -1;
        }

        Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);
        if (obj == nullptr)
        {
            return -1;
        }
        *h_rate = obj->pos_.GetHRate();
        *p_rate = obj->pos_.GetPRate();
        *r_rate = obj->pos_.GetRRate();
        return 0;
    }

    SE_DLL_API int SE_GetObjectAngularAcceleration(int object_id, double *h_acc, double *p_acc, double *r_acc)
    {
        if (player == nullptr)
        {
            return -1;
        }

        Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);
        if (obj == nullptr)
        {
            return -1;
        }
        *h_acc = obj->pos_.GetHAcc();
        *p_acc = obj->pos_.GetPAcc();
        *r_acc = obj->pos_.GetRAcc();
        return 0;
    }

    SE_DLL_API int SE_GetObjectAccelerationGlobalXYZ(int object_id, double *acc_x, double *acc_y, double *acc_z)
    {
        if (player != nullptr)
        {
            Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);
            if (obj != nullptr && (acc_x != nullptr || acc_y != nullptr || acc_z != nullptr))
            {
                if (acc_x != nullptr)
                {
                    *acc_x = obj->pos_.GetAccX();
                }
                if (acc_y != nullptr)
                {
                    *acc_y = obj->pos_.GetAccY();
                }
                if (acc_z != nullptr)
                {
                    *acc_z = obj->pos_.GetAccZ();
                }
                return 0;
            }
        }

        return -1;
    }

    SE_DLL_API int SE_GetObjectAccelerationLocalLatLong(int object_id, double *acc_lat, double *acc_long)
    {
        if (player != nullptr)
        {
            Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);
            if (obj != nullptr && (acc_lat != nullptr || acc_long != nullptr))
            {
                if (acc_lat != nullptr)
                {
                    *acc_lat = obj->pos_.GetAccLat();
                }
                if (acc_long != nullptr)
                {
                    *acc_long = obj->pos_.GetAccLong();
                }
                return 0;
            }
        }

        return -1;
    }

    SE_DLL_API int SE_GetObjectNumberOfWheels(int object_id)
    {
        Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);

        if (obj != nullptr && obj->GetType() == Object::Type::VEHICLE)
        {
            return static_cast<int>(static_cast<Vehicle *>(obj)->GetWheelData().size());
        }

        return -1;
    }

    SE_DLL_API int SE_GetObjectWheelData(int object_id, int wheel_index, SE_WheelData *wheeldata)
    {
        Object *obj = player->scenarioEngine->entities_.GetObjectById(object_id);

        if (wheel_index >= 0 && obj != nullptr && obj->GetType() == Object::Type::VEHICLE)
        {
            copyWheelDataFromScenarioObject(wheeldata, static_cast<Vehicle &>(*obj), static_cast<unsigned int>(wheel_index));
            return 0;
        }

        return -1;
    }

    SE_DLL_API int SE_GetObjectStates(int *nObjects, SE_ScenarioObjectState *state)
    {
        if (player == nullptr)
        {
            *nObjects = 0;
            return -1;
        }

        *nObjects = static_cast<int>(player->scenarioEngine->entities_.object_.size());

        for (unsigned int i = 0; i < player->scenarioEngine->entities_.object_.size(); i++)
        {
            copyStateFromScenarioObject(&state[i], *player->scenarioEngine->entities_.object_[i]);
        }

        return 0;
    }

    SE_DLL_API int
    SE_AddObjectSensor(int object_id, double x, double y, double z, double h, double rangeNear, double rangeFar, double fovH, int maxObj)
    {
        Object *obj = nullptr;

        if (player == nullptr)
        {
            return -1;
        }

        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        return player->AddObjectSensor(obj, x, y, z, h, rangeNear, rangeFar, fovH, maxObj);
    }

    SE_DLL_API int SE_GetNumberOfObjectSensors()
    {
        if (player == nullptr)
        {
            return -1;
        }

        return player->GetNumberOfObjectSensors();
    }

    SE_DLL_API int SE_ViewSensorData(int object_id)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        player->AddOSIDetection(object_id);
        player->ShowObjectSensors(false);

        return 0;
    }

    SE_DLL_API void SE_DisableOSIFiles()
    {
#ifdef _USE_OSI
        SE_DisableOSIFileEx(SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL);
        SE_DisableOSIFileEx(SE_OSI_TRAFFIC_COMMAND, SE_TRACE_SINGLE_CHANNEL);
#endif
    }

    SE_DLL_API void SE_DisableOSIFile()
    {
#ifdef _USE_OSI
        SE_DisableOSIFileEx(SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL);
#endif
    }

    SE_DLL_API int SE_DisableOSIFileEx(SE_OSITraceMessage message, SE_TraceType type)
    {
#ifdef _USE_OSI
        (void)type;  // Placeholder
        const auto trace_message = ToOSITraceMessage(message);
        if (!trace_message)
        {
            return -1;
        }
        const std::string option = trace_message->second;
        SE_Env::Inst().GetOptions().UnsetOption(option);
        SE_Env::Inst().GetOptions().UnsetOption(option + "_suffix");
        if (player == nullptr)
        {
            return 0;
        }
        if (player->osiReporter == nullptr)
        {
            LOG_ERROR("SE_DisableOSIFileEx: OSI reporter unavailable");
            return -1;
        }
        return player->osiReporter->CloseOSIFile(trace_message->first) ? 0 : -1;
#else
        (void)message;
        (void)type;
        LOG_ERROR("SE_DisableOSIFileEx requires OSI support");
        return -1;
#endif
    }

    SE_DLL_API void SE_EnableOSIFiles(const char *suffix)
    {
#ifdef _USE_OSI
        SE_EnableOSIFileEx(0, suffix, SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL);
        SE_EnableOSIFileEx(0, suffix, SE_OSI_TRAFFIC_COMMAND, SE_TRACE_SINGLE_CHANNEL);
#else
        (void)suffix;
#endif  // _USE_OSI
    }

    SE_DLL_API void SE_EnableOSIFile(const char *filename)
    {
#ifdef _USE_OSI
        SE_EnableOSIFileEx(filename, 0, SE_OSI_GROUND_TRUTH, SE_TRACE_SINGLE_CHANNEL);
#else
        (void)filename;
#endif  // _USE_OSI
    }

    SE_DLL_API int SE_EnableOSIFileEx(const char *filename, const char *suffix, SE_OSITraceMessage message, SE_TraceType type)
    {
#ifdef _USE_OSI

        (void)type;  // Placeholder
        const auto trace_message = ToOSITraceMessage(message);
        if (!trace_message)
        {
            return -1;
        }
        const std::string option  = trace_message->second;
        auto             &options = SE_Env::Inst().GetOptions();
        options.ClearOption(option);
        options.ClearOption(option + "_suffix");
        if (options.SetOptionValue(option, filename == nullptr ? "" : filename) != 0 ||
            options.SetOptionValue(option + "_suffix", suffix == nullptr ? "" : suffix) != 0)
        {
            return -1;
        }
        if (player == nullptr)
        {
            return 0;
        }
        if (player->osiReporter == nullptr)
        {
            LOG_ERROR("SE_EnableOSIFileEx: OSI reporter unavailable");
            return -1;
        }
        if (!player->OpenOSIFile(options.GetOptionValue(option).c_str(), trace_message->first))
        {
            return -1;
        }
        if (message == SE_OSI_GROUND_TRUTH && player->osiReporter->UpdateOSIGroundTruth(player->scenarioEngine->entities_.object_) < 0)
        {
            return -1;
        }
        return 0;
#else
        (void)filename;
        (void)suffix;
        (void)message;
        (void)type;
        LOG_ERROR("SE_EnableOSIFileEx requires OSI support");
        return -1;
#endif  // _USE_OSI
    }

    SE_DLL_API void SE_FlushOSIFile()
    {
#ifdef _USE_OSI
        if (player != nullptr && player->osiReporter != nullptr)
        {
            player->osiReporter->FlushAllOSIFiles();
        }
#endif  // _USE_OSI
    }

    SE_DLL_API int SE_FlushOSIFileEx(SE_OSITraceMessage message, SE_TraceType type)
    {
#ifdef _USE_OSI
        (void)type;  // Placeholder
        const auto trace_message = ToOSITraceMessage(message);
        if (!trace_message)
        {
            return -1;
        }
        if (player == nullptr || player->osiReporter == nullptr)
        {
            LOG_ERROR("SE_FlushOSIFileEx requires an initialized scenario");
            return -1;
        }
        if (!player->osiReporter->IsFileOpen(trace_message->first))
        {
            LOG_ERROR("SE_FlushOSIFileEx: no open OSI tracefile for message type {}", static_cast<int>(message));
            return -1;
        }
        return player->osiReporter->FlushOSIFile(trace_message->first) ? 0 : -1;
#else
        (void)message;
        (void)type;
        LOG_ERROR("SE_FlushOSIFileEx requires OSI support");
        return -1;
#endif
    }

    SE_DLL_API int SE_FetchSensorObjectList(int sensor_id, int *list)
    {
        if (player != nullptr)
        {
            if (sensor_id < 0 || sensor_id >= static_cast<int>(player->sensor.size()))
            {
                LOG_ERROR("Invalid sensor_id ({} specified / {} available)", sensor_id, player->sensor.size());
                return -1;
            }

            for (int i = 0; i < player->sensor[static_cast<unsigned int>(sensor_id)]->nObj_; i++)
            {
                list[i] = player->sensor[static_cast<unsigned int>(sensor_id)]->hitList_[i].obj_->id_;
            }

            return player->sensor[static_cast<unsigned int>(sensor_id)]->nObj_;
        }

        return -1;
    }

    SE_DLL_API int SE_GetRoadInfoAtDistance(int          object_id,
                                            double       lookahead_distance,
                                            SE_RoadInfo *data,
                                            int          lookAheadMode,
                                            bool         inRoadDrivingDirection)
    {
        return GetRoadInfoAtDistance(object_id, lookahead_distance, inRoadDrivingDirection, data, lookAheadMode, false);
    }

    SE_DLL_API int SE_GetRoadInfoAlongRoute(int          object_id,
                                            double       lookahead_distance,
                                            SE_RoadInfo *data,
                                            int          lookAheadMode,
                                            bool         inRoadDrivingDirection)
    {
        return GetRoadInfoAtDistance(object_id, lookahead_distance, inRoadDrivingDirection, data, lookAheadMode, true);
    }

    SE_DLL_API int SE_GetRoadInfoAlongGhostTrail(int object_id, double lookahead_distance, SE_RoadInfo *data, double *speed_ghost, double *timestamp)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        return GetRoadInfoAlongGhostTrail(object_id, lookahead_distance, data, speed_ghost, timestamp);
    }

    SE_DLL_API int SE_GetRoadInfoGhostTrailTime(int object_id, double time, SE_RoadInfo *data, double *speed_ghost)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        return GetRoadInfoAtGhostTrailTime(object_id, time, data, speed_ghost);
    }

    SE_DLL_API int SE_GetDistanceToObject(int object_a_id, int object_b_id, bool free_space, SE_PositionDiff *pos_diff)
    {
        bool obj_found = false;

        Object *obj_a = nullptr;
        if (getObjectById(object_a_id, obj_a) == -1)
        {
            return -1;
        }

        Object *obj_b = nullptr;
        if (getObjectById(object_b_id, obj_b) == -1)
        {
            return -1;
        }

        roadmanager::PositionDiff diff;

        if (free_space)
        {
            obj_found = (obj_a->FreeSpaceDistanceObjectRoadLane(obj_b, &diff, roadmanager::CoordinateSystem::CS_ROAD) == 0);
        }
        else
        {
            obj_found = obj_a->pos_.Delta(&obj_b->pos_, diff, true, 1000);  // look only 1000 meters
        }

        if (obj_found)
        {
            pos_diff->dLaneId       = diff.dLaneId;
            pos_diff->ds            = diff.ds;
            pos_diff->dt            = diff.dt;
            pos_diff->dx            = diff.dx;
            pos_diff->dy            = diff.dy;
            pos_diff->oppositeLanes = diff.dOppLane;
        }

        return obj_found ? 0 : -2;
    }

    SE_DLL_API int SE_SimpleGetDistanceToObject(const int               object_a_id,
                                                const int               object_b_id,
                                                SE_RelativeDistanceType dist_type,
                                                const double            tracking_limit,
                                                double                 *distance,
                                                double                 *timestamp)
    {
        Object *obj_a = nullptr;
        if (getObjectById(object_a_id, obj_a) == -1)
        {
            return -1;
        }

        Object *obj_b = nullptr;
        if (getObjectById(object_b_id, obj_b) == -1)
        {
            return -1;
        }

        int obj_found = player->scenarioEngine->GetDistance(obj_a,
                                                            obj_b,
                                                            static_cast<roadmanager::RelativeDistanceType>(dist_type),
                                                            tracking_limit,
                                                            distance,
                                                            timestamp);

        return obj_found;
    }

    SE_DLL_API int SE_GetTimeToCollision(int object_a_id, int object_b_id, int cs, SE_RelativeDistanceType dist_type, bool free_space, double *ttc)
    {
        if (ttc == nullptr)
        {
            return -1;
        }

        Object *obj_a = nullptr;
        if (getObjectById(object_a_id, obj_a) == -1)
        {
            return -1;
        }

        Object *obj_b = nullptr;
        if (getObjectById(object_b_id, obj_b) == -1)
        {
            return -1;
        }

        return obj_a->TimeToCollision(obj_b,
                                      static_cast<roadmanager::CoordinateSystem>(cs),
                                      static_cast<roadmanager::RelativeDistanceType>(dist_type),
                                      free_space,
                                      *ttc);
    }

    void objCallbackFn(scenarioengine::Object *obj, void *my_data)
    {
        for (size_t i = 0; i < objCallback.size(); i++)
        {
            if (objCallback[i].id == obj->GetId())
            {
                SE_ScenarioObjectState se_state;
                copyStateFromScenarioObject(&se_state, *obj);
                objCallback[i].func(&se_state, my_data);
            }
        }
    }

    SE_DLL_API void SE_RegisterObjectCallback(int object_id, void (*fnPtr)(SE_ScenarioObjectState *, void *), void *user_data)
    {
        SE_ObjCallback cb;
        cb.id   = object_id;
        cb.func = fnPtr;
        cb.data = nullptr;
        objCallback.push_back(cb);
        player->RegisterObjCallback(object_id, objCallbackFn, user_data);
    }

    SE_DLL_API void SE_RegisterConditionCallback(void (*fnPtr)(const char *name, double timestamp))
    {
        OSCCondition::conditionCallback = fnPtr;
    }

    SE_DLL_API void SE_RegisterStoryBoardElementStateChangeCallback(void (*fnPtr)(const char *name, int type, int state, const char *full_path))
    {
        StoryBoardElement::stateChangeCallback = fnPtr;
    }

    SE_DLL_API unsigned int SE_GetNumberOfRoadSigns(id_t road_id)
    {
        if (player != nullptr)
        {
            roadmanager::Road *road = player->odr_manager->GetRoadById(road_id);
            if (road != NULL)
            {
                return road->GetNumberOfSignals();
            }
        }
        return 0;
    }

    SE_DLL_API int SE_GetRoadSign(id_t road_id, unsigned int index, SE_RoadSign *road_sign)
    {
        static std::string returnString;

        if (player != nullptr)
        {
            roadmanager::Road *road = player->odr_manager->GetRoadById(road_id);
            if (road != NULL)
            {
                roadmanager::Signal *s = road->GetSignal(index);

                if (s)
                {
                    // Resolve global cartesian position (x, y, z, h) from the road coordinate
                    roadmanager::Position pos;
                    pos.SetTrackPos(road_id, s->GetS(), s->GetT());

                    road_sign->id          = s->GetId();
                    returnString           = s->GetName();
                    road_sign->name        = returnString.c_str();
                    road_sign->x           = pos.GetX();
                    road_sign->y           = pos.GetY();
                    road_sign->z           = pos.GetZ();
                    road_sign->h           = pos.GetH();
                    road_sign->s           = pos.GetS();
                    road_sign->t           = pos.GetT();
                    road_sign->orientation = s->GetOrientation() == roadmanager::Signal::Orientation::NEGATIVE ? -1 : 1;
                    road_sign->z_offset    = s->GetZOffset();
                    road_sign->length      = s->GetLength();
                    road_sign->height      = s->GetHeight();
                    road_sign->width       = s->GetWidth();

                    return 0;
                }
            }
        }

        // Couldn't find the sign
        return -1;
    }

    SE_DLL_API unsigned int SE_GetNumberOfRoadSignValidityRecords(id_t road_id, unsigned int index)
    {
        if (player != nullptr)
        {
            roadmanager::Road *road = player->odr_manager->GetRoadById(road_id);
            if (road != nullptr)
            {
                roadmanager::Signal *s = road->GetSignal(index);
                return static_cast<unsigned int>(s->validity_.size());
            }
        }

        return 0;
    }

    SE_DLL_API int SE_GetRoadSignValidityRecord(id_t road_id, unsigned int signIndex, unsigned int validityIndex, SE_RoadObjValidity *validity)
    {
        if (player != nullptr)
        {
            roadmanager::Road *road = player->odr_manager->GetRoadById(road_id);
            if (road != NULL)
            {
                roadmanager::Signal *s = road->GetSignal(signIndex);
                if (validityIndex < s->validity_.size())
                {
                    validity->fromLane = s->validity_[validityIndex].fromLane_;
                    validity->toLane   = s->validity_[validityIndex].toLane_;
                    return 0;
                }
            }
        }

        return -1;
    }

    SE_DLL_API const char *SE_GetRoadIdString(id_t road_id)
    {
        if (player != nullptr)
        {
            roadmanager::Road *road = player->odr_manager->GetRoadById(road_id);
            if (road != NULL)
            {
                return road->GetIdStrRef().c_str();
            }
        }

        return "";
    }

    SE_DLL_API id_t SE_GetRoadIdFromString(const char *road_id_str)
    {
        if (player != nullptr)
        {
            roadmanager::Road *road = player->odr_manager->GetRoadByIdStr(road_id_str);
            if (road != NULL)
            {
                return road->GetId();
            }
        }

        return ID_UNDEFINED;
    }

    SE_DLL_API const char *SE_GetJunctionIdString(id_t junction_id)
    {
        if (player != nullptr)
        {
            roadmanager::Junction *junction = player->odr_manager->GetJunctionById(junction_id);
            if (junction != NULL)
            {
                return junction->GetIdStrRef().c_str();
            }
        }

        return "";
    }

    SE_DLL_API id_t SE_GetJunctionIdFromString(const char *junction_id_str)
    {
        if (player != nullptr)
        {
            roadmanager::Junction *junction = player->odr_manager->GetJunctionByIdStr(junction_id_str);
            if (junction != NULL)
            {
                return junction->GetId();
            }
        }

        return ID_UNDEFINED;
    }

    SE_DLL_API void SE_ViewerShowFeature(int featureType, bool enable)
    {
#ifdef _USE_OSG
        if (player != nullptr && player->viewer_)
        {
            player->viewer_->SetNodeMaskBits(featureType, enable ? featureType : 0x0);
        }
#else
        (void)featureType;
        (void)enable;
#endif
    }

    // Simple vehicle
    SE_DLL_API void *SE_SimpleVehicleCreate(double x, double y, double h, double length, double speed)
    {
        vehicle::Vehicle *v = new vehicle::Vehicle(x, y, h, length, speed);
        return (void *)v;
    }

    SE_DLL_API void SE_SimpleVehicleDelete(void *handleSimpleVehicle)
    {
        if (handleSimpleVehicle)
        {
            delete ((vehicle::Vehicle *)handleSimpleVehicle);
            // cppcheck-suppress uselessAssignmentPtrArg
            // Assigning nullptr as a defensive pattern to make it clear the pointer is no longer valid after deletion.

            // cppcheck-suppress unreadVariable
            // The pointer is assigned nullptr purely for clarity; it's not used afterward, which is expected.
            handleSimpleVehicle = 0;
        }
    }

    SE_DLL_API void SE_SimpleVehicleControlBinary(void *handleSimpleVehicle, double dt, int throttle, int steering)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }

        ((vehicle::Vehicle *)handleSimpleVehicle)->DrivingControlBinary(dt, (vehicle::THROTTLE)throttle, (vehicle::STEERING)steering);
    }

    SE_DLL_API void SE_SimpleVehicleControlAnalog(void *handleSimpleVehicle, double dt, double throttle, double steering)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }

        ((vehicle::Vehicle *)handleSimpleVehicle)->DrivingControlAnalog(dt, throttle, steering);
    }

    SE_DLL_API void SE_SimpleVehicleControlAccAndSteer(void *handleSimpleVehicle, double dt, double acceleration, double steering_angle)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }

        ((vehicle::Vehicle *)handleSimpleVehicle)->DrivingControlAccAndSteer(dt, acceleration, steering_angle);
    }

    SE_DLL_API void SE_SimpleVehicleSetSpeed(void *handleSimpleVehicle, double speed)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }

        ((vehicle::Vehicle *)handleSimpleVehicle)->SetSpeed(speed);
    }

    SE_DLL_API void SE_SimpleVehicleSetThrottleDisabled(void *handleSimpleVehicle, bool disabled)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }

        ((vehicle::Vehicle *)handleSimpleVehicle)->SetThrottleDisabled(disabled);
    }

    SE_DLL_API void SE_SimpleVehicleSetSteeringDisabled(void *handleSimpleVehicle, bool disabled)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }

        ((vehicle::Vehicle *)handleSimpleVehicle)->SetSteeringDisabled(disabled);
    }

    SE_DLL_API void SE_SimpleVehicleControlTarget(void *handleSimpleVehicle, double dt, double target_speed, double heading_to_target)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }

        ((vehicle::Vehicle *)handleSimpleVehicle)->DrivingControlTarget(dt, target_speed, heading_to_target);
    }

    SE_DLL_API void SE_SimpleVehicleSetMaxSpeed(void *handleSimpleVehicle, double speed)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }
        ((vehicle::Vehicle *)handleSimpleVehicle)->SetMaxSpeed(speed / 3.6);
    }

    SE_DLL_API void SE_SimpleVehicleSetMaxAcceleration(void *handleSimpleVehicle, double maxAcceleration)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }
        ((vehicle::Vehicle *)handleSimpleVehicle)->SetMaxAcc(maxAcceleration);
    }

    SE_DLL_API void SE_SimpleVehicleSetMaxDeceleration(void *handleSimpleVehicle, double maxDeceleration)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }
        ((vehicle::Vehicle *)handleSimpleVehicle)->SetMaxDec(maxDeceleration);
    }

    SE_DLL_API void SE_SimpleVehicleSetEngineBrakeFactor(void *handleSimpleVehicle, double engineBrakeFactor)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }
        ((vehicle::Vehicle *)handleSimpleVehicle)->SetEngineBrakeFactor(engineBrakeFactor);
    }

    SE_DLL_API void SE_SimpleVehicleSteeringScale(void *handleSimpleVehicle, double steeringScale)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }
        ((vehicle::Vehicle *)handleSimpleVehicle)->SetSteeringScale(steeringScale);
    }

    SE_DLL_API void SE_SimpleVehicleSteeringReturnFactor(void *handleSimpleVehicle, double steeringReturnFactor)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }
        ((vehicle::Vehicle *)handleSimpleVehicle)->SetSteeringReturnFactor(steeringReturnFactor);
    }

    SE_DLL_API void SE_SimpleVehicleSteeringRate(void *handleSimpleVehicle, double steeringRate)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }
        ((vehicle::Vehicle *)handleSimpleVehicle)->SetSteeringRate(steeringRate);
    }

    SE_DLL_API void SE_SimpleVehicleGetState(void *handleSimpleVehicle, SE_SimpleVehicleState *state)
    {
        if (handleSimpleVehicle == 0)
        {
            return;
        }
        state->x              = ((vehicle::Vehicle *)handleSimpleVehicle)->posX_;
        state->y              = ((vehicle::Vehicle *)handleSimpleVehicle)->posY_;
        state->z              = ((vehicle::Vehicle *)handleSimpleVehicle)->posZ_;
        state->h              = ((vehicle::Vehicle *)handleSimpleVehicle)->heading_;
        state->p              = ((vehicle::Vehicle *)handleSimpleVehicle)->pitch_;
        state->speed          = ((vehicle::Vehicle *)handleSimpleVehicle)->speed_;
        state->wheel_rotation = ((vehicle::Vehicle *)handleSimpleVehicle)->wheelRotation_;
        state->wheel_angle    = ((vehicle::Vehicle *)handleSimpleVehicle)->wheelAngle_;
    }

    SE_DLL_API int SE_SaveImagesToRAM(bool state)
    {
#ifdef _USE_OSG
        // prioritize setting via player, else update environment variable for next run
        if (player)
        {
            player->SaveImagesToRAM(state);
        }
        else
        {
            SE_Env::Inst().SaveImagesToRAM(state);
        }
        return 0;
#else
        (void)state;
        return -1;
#endif
    }

    SE_DLL_API int SE_SaveImagesToFile(int nrOfFrames)
    {
#ifdef _USE_OSG
        if (player)
        {
            return player->SaveImagesToFile(nrOfFrames);
        }
#else
        (void)nrOfFrames;
#endif
        return -1;
    }

    SE_DLL_API int SE_FetchImage(SE_Image *image)
    {
#ifdef _USE_OSG
        if (player)
        {
            OffScreenImage *offScrImg = nullptr;
            if ((offScrImg = player->FetchCapturedImagePtr()) == nullptr)
            {
                return -1;
            }
            image->width       = offScrImg->width;
            image->height      = offScrImg->height;
            image->pixelSize   = offScrImg->pixelSize;
            image->pixelFormat = offScrImg->pixelFormat;
            image->data        = offScrImg->data;
        }

        return 0;
#else
        (void)image;
        return -1;
#endif
    }

    SE_DLL_API void SE_RegisterImageCallback(void (*fnPtr)(SE_Image *, void *), void *user_data)
    {
#ifdef _USE_OSG
        RegisterImageCallback((viewer::ImageCallbackFunc)fnPtr, user_data);  // ensure SE_Image and OffScrImage is compatible
#else
        (void)fnPtr;
        (void)user_data;
#endif
    }

    SE_DLL_API int
    SE_WritePPMImage(const char *filename, int width, int height, const unsigned char *data, int pixelSize, int pixelFormat, bool upsidedown)
    {
        return SE_WritePPM(filename, width, height, data, pixelSize, pixelFormat, upsidedown);
    }

    SE_DLL_API int
    SE_WriteTGAImage(const char *filename, int width, int height, const unsigned char *data, int pixelSize, int pixelFormat, bool upsidedown)
    {
        return SE_WriteTGA(filename, width, height, data, pixelSize, pixelFormat, upsidedown);
    }

    SE_DLL_API int SE_SaveGeneratedModelToFileAll(const char *filename)
    {
#if _USE_OSG
        if (player && player->viewer_ && player->viewer_->roadGeom)
        {
            player->viewer_->SaveModelToFileAll(filename);
            return 0;
        }
#else
        (void)filename;
#endif
        return -1;
    }

    SE_DLL_API int SE_SaveGeneratedModelToFileVisible(const char *filename)
    {
#if _USE_OSG
        if (player && player->viewer_ && player->viewer_->roadGeom)
        {
            player->viewer_->SaveModelToFileVisible(filename);
            return 0;
        }
#else
        (void)filename;
#endif
        return -1;
    }

    SE_DLL_API int SE_SaveGeneratedModelToFileFiltered(const char *filename, unsigned int mask)
    {
#if _USE_OSG
        if (player && player->viewer_ && player->viewer_->roadGeom)
        {
            player->viewer_->SaveModelToFileVisible(filename, mask);
            return 0;
        }
#else
        (void)filename;
        (void)mask;
#endif
        return -1;
    }

    SE_DLL_API int SE_AddCustomCamera(double x, double y, double z, double h, double p)
    {
#ifdef _USE_OSG
        if (player)
        {
            return player->AddCustomCamera(x, y, z, h, p, false);
        }
#else
        (void)x;
        (void)y;
        (void)z;
        (void)h;
        (void)p;
#endif
        return -1;
    }

    SE_DLL_API int SE_AddCustomFixedCamera(double x, double y, double z, double h, double p)
    {
#ifdef _USE_OSG
        if (player)
        {
            return player->AddCustomCamera(x, y, z, h, p, true);
        }
#else
        (void)x;
        (void)y;
        (void)z;
        (void)h;
        (void)p;
#endif
        return -1;
    }

    SE_DLL_API int SE_AddCustomAimingCamera(double x, double y, double z)
    {
#ifdef _USE_OSG
        if (player)
        {
            return player->AddCustomCamera(x, y, z, false);
        }
#else
        (void)x;
        (void)y;
        (void)z;
#endif
        return -1;
    }

    SE_DLL_API int SE_AddCustomFixedAimingCamera(double x, double y, double z)
    {
#ifdef _USE_OSG
        if (player)
        {
            return player->AddCustomCamera(x, y, z, true);
        }
#else
        (void)x;
        (void)y;
        (void)z;
#endif
        return -1;
    }

    SE_DLL_API int SE_AddCustomFixedTopCamera(double x, double y, double z, double rot)
    {
#ifdef _USE_OSG
        if (player)
        {
            return player->AddCustomFixedTopCamera(x, y, z, rot);
        }
#else
        (void)x;
        (void)y;
        (void)z;
        (void)rot;
#endif
        return -1;
    }

    SE_DLL_API int SE_SetCameraMode(int mode)
    {
#ifdef _USE_OSG
        if (player && player->viewer_)
        {
            player->viewer_->SetCameraMode(mode);
            return 0;
        }
#else
        (void)mode;
#endif
        return -1;
    }

    SE_DLL_API int SE_SetCameraObjectFocus(int object_id)
    {
#ifdef _USE_OSG
        if (player && player->viewer_)
        {
            for (size_t i = 0; i < player->scenarioEngine->entities_.object_.size(); i++)
            {
                if (player->scenarioEngine->entities_.object_[i]->GetId() == object_id)
                {
                    player->viewer_->SetVehicleInFocus(static_cast<int>(i));
                }
            }
            return 0;
        }
#else
        (void)object_id;
#endif
        return -1;
    }

    SE_DLL_API int SE_GetObjectInCameraFocus()
    {
#ifdef _USE_OSG
        if (player && player->viewer_)
        {
            return SE_GetId(player->viewer_->GetEntityInFocus());
        }
#endif
        return -1;
    }

    SE_DLL_API int SE_GetCameraPos(double *x, double *y, double *z, double *h, double *p, double *r)
    {
#ifdef _USE_OSG
        if (player && player->viewer_)
        {
            osg::Vec3 pos;
            osg::Vec3 rot;
            player->viewer_->GetCameraPosAndRot(pos, rot);
            *x = pos[0];
            *y = pos[1];
            *z = pos[2];
            *h = rot[0];
            *p = rot[1];
            *r = rot[2];
            return 0;
        }
#else
        (void)x;
        (void)y;
        (void)z;
        (void)h;
        (void)p;
        (void)r;
#endif  // _USE_OSG
        return -1;
    }

    SE_DLL_API int SE_GetNumberOfRoutePoints(int object_id)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        if (obj->pos_.GetRoute())
        {
            return static_cast<int>(obj->pos_.GetRoute()->all_waypoints_.size());
        }
        else
        {
            return 0;
        }
    }

    SE_DLL_API int SE_GetRoutePoint(int object_id, unsigned int route_index, SE_RouteInfo *routeinfo)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        roadmanager::Route *route = obj->pos_.GetRoute();

        if (route == nullptr)
        {
            LOG_ERROR("Object {} (id {}) has currently no assigned route", obj->GetName(), object_id);
            return -1;
        }

        if (route_index >= route->all_waypoints_.size())
        {
            LOG_INFO("Requested waypoint index {} invalid, only {} registered", route_index, route->all_waypoints_.size());
            return -1;
        }

        roadmanager::Road *road = player->odr_manager->GetRoadById(route->all_waypoints_[route_index].GetTrackId());

        routeinfo->x          = route->all_waypoints_[route_index].GetX();
        routeinfo->y          = route->all_waypoints_[route_index].GetY();
        routeinfo->z          = route->all_waypoints_[route_index].GetZ();
        routeinfo->h          = route->all_waypoints_[route_index].GetH();
        routeinfo->roadId     = route->all_waypoints_[route_index].GetTrackId();
        routeinfo->junctionId = route->all_waypoints_[route_index].GetJunctionId();
        routeinfo->laneId     = route->all_waypoints_[route_index].GetLaneId();
        routeinfo->osiLaneId  = static_cast<int>(
            road->GetDrivingLaneById(route->all_waypoints_[route_index].GetS(), route->all_waypoints_[route_index].GetLaneId())->GetGlobalId());
        routeinfo->laneOffset = route->all_waypoints_[route_index].GetOffset();
        routeinfo->s          = route->all_waypoints_[route_index].GetS();
        routeinfo->t          = route->all_waypoints_[route_index].GetT();

        return 0;
    }

    SE_DLL_API double SE_GetRouteTotalLength(int object_id)
    {
        Object *obj = nullptr;
        if (getObjectById(object_id, obj) == -1)
        {
            return -1;
        }

        roadmanager::Route *route = obj->pos_.GetRoute();

        if (route != nullptr)
        {
            return route->GetLength();
        }

        return 0.0;
    }

    SE_DLL_API void SE_InjectSpeedAction(SE_SpeedActionStruct *action)
    {
        if (player)
        {
            player->player_server_->InjectSpeedAction(*((SpeedActionStruct *)action));
        }
    }

    SE_DLL_API void SE_InjectLaneChangeAction(SE_LaneChangeActionStruct *action)
    {
        if (player)
        {
            player->player_server_->InjectLaneChangeAction(*((LaneChangeActionStruct *)action));
        }
    }

    SE_DLL_API void SE_InjectLaneOffsetAction(SE_LaneOffsetActionStruct *action)
    {
        if (player)
        {
            player->player_server_->InjectLaneOffsetAction(*((LaneOffsetActionStruct *)action));
        }
    }

    SE_DLL_API bool SE_InjectedActionOngoing(int action_type)
    {
        if (player)
        {
            return player->player_server_->InjectedActionOngoing(action_type);
        }

        return false;
    }
}
