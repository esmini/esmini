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

#pragma once

#include "UDP.hpp"
#include "IdealSensor.hpp"
#include "ScenarioEngine.hpp"
#include <osi_sensordata.pb.h>
#include <osi_object.pb.h>
#include <osi_groundtruth.pb.h>
#include <osi_sensorview.pb.h>
#include <osi_version.pb.h>
#include <osi_common.pb.h>
#include <osi_trafficcommand.pb.h>
#include <osi_trafficupdate.pb.h>
#include <osi_version.pb.h>
#include <google/protobuf/io/gzip_stream.h>
#include <google/protobuf/io/zero_copy_stream_impl.h>
#include <google/protobuf/stubs/common.h>
#include <iostream>
#include <fstream>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <unordered_map>
#include <math.h>

#define DEFAULT_OSI_TRACE_FILENAME "ground_truth.osi"

#define DEFAULT_OSI_OUT_PORT 48198
#define MINIMUM_OSI_OUT_PORT 1024
#define MAXIMUM_OSI_OUT_PORT 65535

#define DEFAULT_OSI_UDP_DATA_SIZE 8192
// Note: maximum size is datagram payload size:
// 64kb - 1 - IPv4 header size - UDP header -> 65536 - 1 - 20 - 8 = 65507 (OpenSocket clamps further to 65499)
#define MAXIMUM_OSI_UDP_DATA_SIZE 65507
// Note: minimum size is less than common MTU (1500). It makes no sense to set it lower.
// 1500 - IPv4 header size - UDP header - osi header = 1500 - 20 - 8 - 8 = 1464
#define MINIMUM_OSI_UDP_DATA_SIZE 1464

using namespace scenarioengine;

class OSITraceWriter
{
public:
    OSITraceWriter() = default;
    ~OSITraceWriter();
    OSITraceWriter(const OSITraceWriter&)            = delete;
    OSITraceWriter& operator=(const OSITraceWriter&) = delete;
    OSITraceWriter(OSITraceWriter&&)                 = delete;
    OSITraceWriter& operator=(OSITraceWriter&&)      = delete;

    bool Open(const std::string& filename, bool is_iso_filename, bool compress);
    bool Write(const std::string& serialized_message);
    bool Flush();
    bool Close();
    bool IsOpen() const;

private:
    bool RenameISOFile();

    std::ofstream file_;
    std::string   filename_;
    bool          is_iso_filename_ = false;
    size_t        frames_written_  = 0;

    std::unique_ptr<google::protobuf::io::OstreamOutputStream> raw_output_;
    std::unique_ptr<google::protobuf::io::GzipOutputStream>    gzip_output_;
};

class OSIReporter
{
    using RoadObjectInstances = std::unordered_map<const roadmanager::RMObject*, std::vector<roadmanager::RepeatInstance>>;
    int UpdateOSILaneBoundaryWithInstances(const RoadObjectInstances* object_instances);

public:
    OSIReporter(ScenarioEngine* scenarioengine);
    ~OSIReporter();

    typedef struct
    {
        OSCPrivateAction*             action;
        StoryBoardElement::State      state;
        StoryBoardElement::Transition transition;
    } TrafficCommandStateChange;

    enum class OSIStaticReportMode
    {
        DEFAULT,
        API,
        API_AND_LOG,
    };

    enum class OSITraceMessage
    {
        GROUND_TRUTH,
        TRAFFIC_COMMAND,
        COUNT,
    };

    std::string CreateOSIFilename(const std::string& type, const std::string& custom_name = "");
    /**
    Creates and opens osi file
    @param filename Filename, including path.
    @param is_iso_filename Update the frame-count field of a generated ISO filename when closing.
    */
    bool OpenOSIFile(const char* filename, bool is_iso_filename = false, const OSITraceMessage message = OSITraceMessage::GROUND_TRUTH);
    /**
    Closes any open osi file
    */
    bool CloseOSIFile(const OSITraceMessage message = OSITraceMessage::GROUND_TRUTH);
    void CloseAllOSIFiles();
    /**
    Writes GroundTruth in the OSI file
    */
    bool WriteOSIFile();
    bool WriteOSIFile(OSITraceMessage message, const std::string& serialized_message);
    /**
    Flush (force write) the OSI file
    */
    bool FlushOSIFile(OSITraceMessage message = OSITraceMessage::GROUND_TRUTH);
    void FlushAllOSIFiles();
    /**
    Decide how the static data should be handled during each frame
    */
    void SetOSIStaticReportMode(OSIStaticReportMode mode);
    /**
    Calls UpdateOSIStaticGroundTruth and UpdateOSIDynamicGroundTruth
    */
    int UpdateOSIGroundTruth(const std::vector<scenarioengine::Object*>& objects);
    /**
    Fills up the osi message with static GroundTruth from OpenDRIVE. Should only be called once.
    @return -1 on error, 0 on no updates performed, else number of odr objects updated
    */
    int CreateOSIStaticGroundTruthFromODR();
    /**
    Fills up the osi message with  static GroundTruth
    @return -1 on error, 0 on no updates performed, else number of misc objects updated
    */
    int UpdateOSIStaticGroundTruth(const std::vector<scenarioengine::Object*>& objects);
    /**
    Fills up the osi message with dynamic GroundTruth
    */
    int UpdateOSIDynamicGroundTruth(const std::vector<scenarioengine::Object*>& objects);
    /**
    Fills up the osi message with Stationary Object from the OpenDRIVE description
    */
    int UpdateOSIStationaryObjectODR(roadmanager::RMObject* object, const std::vector<roadmanager::RepeatInstance>& resolved_instances);
    /**
    Fills up the osi message with Road Markings of an OpenDRIVE road object (e.g. parking space lines)
    */
    int UpdateOSIRoadMarkingsODR(roadmanager::RMObject* object, const std::vector<roadmanager::RepeatInstance>& instances);
    /**
    Fills up the osi message with Stationary Object
    @return -1 on error, 0 on no updates performed, else 1
    */
    int UpdateOSIStationaryObject(scenarioengine::Object& obj);
    /**
    Fills up the osi message with Moving Object
    */
    int UpdateOSIMovingObject(const Object& obj);
    /**
    Fills up the osi message with Lane Boundary
    */
    int UpdateOSILaneBoundary();
    /**
    Fills up the osi message with Lanes
    */
    int UpdateOSIRoadLane();
    /**
    Fills the intersection type of lanes
    */
    int UpdateOSIIntersection();
    /**
    Fills the static Traffic Signals
    */
    int UpdateStaticTrafficSignals();
    /**
    Fills the dynamic Traffic Signals
    */
    int UpdateDynamicTrafficSignals();
    /**
    Fills the Traffic Commands (scenario events)
    */
    int UpdateOSITrafficCommand();
    /**
    Crops the dynamic groundtruth around an object
    */
    void CropOSIDynamicGroundTruth(const int id, const double radius);

    void ExcludeGhost()
    {
        report_ghost_ = false;
        LOG_INFO("Excluding ghost from ground truth");
    }

    /**
    Fills the Environment_condition
    */
    void UpdateEnvironment(const OSCEnvironment& environment);

    /**
    Fills the Weather_condition
    */
    void UpdateEnvironmentWeather(const OSCEnvironment& environment);

    /**
    Fills the fractional cloud state
    */
    void UpdateEnvironmentFractionalCloudState(const OSCEnvironment& environment);

    /**
    Fills the Sun
    */
    void UpdateEnvironmentSun(const OSCEnvironment& environment);

    /**
    Fills the TimeOfDay
    */
    void UpdateEnvironmentTimeOfDay(const OSCEnvironment& environment);

    /**
    Fills the Fog
    */
    void UpdateEnvironmentFog(const double visibility_range);

    /**
    Fills the precipitation
    */
    void UpdateEnvironmentPrecipitation(const double precipitation_intensity);

    /**
    Fills the road condition of the lanes
    */
    void UpdateEnvironmentRoadCondition(const OSCEnvironment& environment);

    std::vector<TrafficCommandStateChange> traffic_command_state_changes_;

    void RegisterTrafficCommandStateChange(OSCPrivateAction* action, StoryBoardElement::State state, StoryBoardElement::Transition transition)
    {
        traffic_command_state_changes_.push_back({action, state, transition});
    }

    /**
    Set model reference for stationary environment as defined in OpenScenario
    */
    void SetStationaryModelReference(std::string model_reference);

    /**
     Creates a SensorView from SensorData for plotting
    */
    int CreateSensorViewFromSensorData(const osi3::SensorData& sd);

    osi3::TrafficLight_Classification_Color LampColorMap(roadmanager::LampColor c);
    osi3::TrafficLight_Classification_Icon  LampIconMap(roadmanager::LampIcon i);
    osi3::TrafficLight_Classification_Mode  LampModeMap(roadmanager::Signal::LampMode m);

    const char*       GetOSIGroundTruth(int* size);
    const char*       GetOSIGroundTruthRaw();
    const char*       GetOSITrafficCommandRaw();
    const char*       GetOSIRoadLane(const std::vector<scenarioengine::Object*>& objects, int* size, int object_id);
    const char*       GetOSIRoadLaneBoundary(int* size, int g_id);
    void              GetOSILaneBoundaryIds(const std::vector<scenarioengine::Object*>& objects, std::vector<id_t>& ids, int object_id);
    const char*       GetOSISensorDataRaw();
    osi3::SensorView* GetSensorView();
    void              CheckDynamicTypeAndUpdate(const scenarioengine::Object& obj);
    bool              IsCentralOSILane(int lane_idx);
    idx_t             GetLaneIdxfromIdOSI(id_t lane_id);
    osi3::Lane*       GetOSILaneFromGlobalId(id_t g_id);
    SE_SOCKET OpenSocket(std::string ipaddr, unsigned int port = DEFAULT_OSI_OUT_PORT, unsigned int max_data_size = DEFAULT_OSI_UDP_DATA_SIZE);
    void      SerializeDynamicData();
    void      SerializeDynamicAndStaticData();
    void      AddTrafficLightToGt(osi3::GroundTruth* gt, roadmanager::Signal* signal);
    int       GetUDPClientStatus()
    {
        return (udp_client_ ? udp_client_->GetStatus() : -1);
    }
    bool IsFileOpen(OSITraceMessage message = OSITraceMessage::GROUND_TRUTH) const;
    void ReportSensors(std::vector<ObjectSensor*> sensor);

    void SetUpdated(bool value)
    {
        osi_updated_ = value;
    }

    bool GetUpdated() const
    {
        return osi_updated_;
    }

    void SetCounterPtr(int* counter)
    {
        osi_update_counter_ = counter;
    }

    int GetCounter() const
    {
        return osi_update_counter_ == nullptr ? -1 : *osi_update_counter_;
    }

    void UpdateCounterOffset()
    {
        counter_offset_ = GetCounter() + 1;  // Add 1, since counter is incremented before next OSI update
    }

    void SetOSIFrequency(int freq)
    {
        osi_freq_ = freq;
        UpdateCounterOffset();
    }

    int GetOSIFrequency() const
    {
        return osi_freq_;
    }

    osi3::StationaryObject_Classification_Type GetOSIStationaryObjectTypeFromString(std::string type);

    osi3::MovingObject_VehicleClassification_LightState_GenericLightState GetGenericLightMode(const Object::VehicleLightMode& mode) const;
    osi3::MovingObject_VehicleClassification_LightState_IndicatorState    GetIndicatorLightMode(const Object::VehicleLightMode& mode,
                                                                                                const Object::VehicleLightType& type) const;
    osi3::MovingObject_VehicleClassification_LightState_BrakeLightState   GetBrakeLightMode(const Object::VehicleLightMode& mode,
                                                                                            const double&                   luminousity) const;
    osi3::MovingObject_VehicleClassification_LightState_GenericLightState GetSpecialPurposeLightMode(const Object::VehicleLightMode& mode,
                                                                                                     const Object::Role&             role) const;
    osi3::MovingObject_VehicleClassification_LightState_GenericLightState GetServiceVehicleLightMode(const Object::VehicleLightMode& mode) const;

    /**
    Set explicit timestap
    @param nanoseconds Nano (1e-9) seconds since 1970-01-01 (epoch time)
    @return 0 if successful, -1 if not
    */
    int SetOSITimeStampExplicit(unsigned long long nanoseconds);

private:
    /**
    Fills the skeleton bones of a walking pedestrian (MovingObject.PedestrianAttributes), if enabled by --osi_pedestrian_bones
    */
    void UpdateOSIPedestrianBones(const Object& obj, osi3::MovingObject* mobj);

    struct EnvironmentTimeOfDayCache
    {
        std::string datetime;
        int64_t     epoch_time;
        uint32_t    seconds_since_midnight;
    };

    OSITraceWriter& GetTraceWriter(OSITraceMessage message)
    {
        return trace_writers_.at(static_cast<size_t>(message));
    }

    const OSITraceWriter& GetTraceWriter(OSITraceMessage message) const
    {
        return trace_writers_.at(static_cast<size_t>(message));
    }

    UDPClient*                                                              udp_client_;
    unsigned int                                                            udp_data_size_ = DEFAULT_OSI_UDP_DATA_SIZE;
    ScenarioEngine*                                                         scenario_engine_;
    std::array<OSITraceWriter, static_cast<size_t>(OSITraceMessage::COUNT)> trace_writers_;
    int*                                                                    osi_update_counter_ = nullptr;
    int                                                                     counter_offset_     = 0;
    int                                                                     osi_freq_           = 0;
    std::string                                                             stationary_model_reference;
    void                                                                    CreateMovingObjectFromSensorData(const osi3::SensorData& sd, int obj_nr);
    void                                     CreateLaneBoundaryFromSensordata(const osi3::SensorData& sd, int lane_boundary_nr);
    bool                                     osi_updated_        = false;
    bool                                     osi_initialized_    = false;
    bool                                     report_ghost_       = true;
    OSIStaticReportMode                      static_update_mode_ = OSIStaticReportMode::DEFAULT;
    std::vector<std::pair<int, double>>      osi_crop_           = {};  // id, radius
    std::optional<EnvironmentTimeOfDayCache> environment_time_of_day_cache_;
    std::optional<int64_t>                   environment_timestamp_offset_;  // Offset to apply to environment timestamp, in seconds
    std::optional<double>                    surface_water_film_;            // water film height currently applied to the OSI lanes, in mm
    std::vector<uint8_t>                     has_lightstate_action_ = {};
    osi3::InterfaceVersion                   current_osi_version_;
};
