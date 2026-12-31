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

#include "CommonMini.hpp"
#include "OSIReporter.hpp"
#include "OSITrafficCommand.hpp"
#include "PedestrianSkeleton.hpp"
#include <cmath>
#include <string>
#include <utility>
#include <array>
#include <algorithm>
#include <cctype>
#include <limits>
#include <google/protobuf/io/coded_stream.h>

#ifdef _WIN32
#include <winsock2.h>
#include <Ws2tcpip.h>
#else
/* Assume that any non-Windows platform uses POSIX-style sockets instead. */
#include <sys/socket.h>
#include <arpa/inet.h>
#include <netdb.h>  /* Needed for getaddrinfo() and freeaddrinfo() */
#include <unistd.h> /* Needed for close() */
#endif

constexpr const char *SOURCE_REF_TYPE_ODR = "net.asam.opendrive";
constexpr const char *SOURCE_REF_TYPE_OSC = "net.asam.openscenario";

// Large OSI messages needs to be split for UDP transmission
// This struct must be matched on receiver side.
// If struct schema changes, value of MAXIMUM_OSI_UDP_DATA_SIZE must be updated accordingly.
// On schema changes, consider struct alignment for calculations, or convert the struct
// to a packed struct.
static struct
{
    int          counter;
    unsigned int datasize;
    char         data[MAXIMUM_OSI_UDP_DATA_SIZE];
} osi_udp_buf;

constexpr unsigned int osi_udp_buf_header_size = static_cast<unsigned int>(sizeof(osi_udp_buf.counter) + sizeof(osi_udp_buf.datasize));

typedef struct
{
    std::string  ground_truth;
    unsigned int size;
} OSIGroundTruth;

typedef struct
{
    std::string  osi_lane_info;
    unsigned int size;
} OSIRoadLane;

typedef struct
{
    std::string  osi_lane_boundary_info;
    unsigned int size;
} OSIRoadLaneBoundary;

typedef struct
{
    std::string  traffic_command;
    unsigned int size;
} OSITrafficCommand;

static struct
{
    osi3::SensorData                 *sd;
    osi3::GroundTruth                *static_gt;
    osi3::GroundTruth                *static_updated_gt;
    osi3::GroundTruth                *dynamic_gt;
    osi3::StationaryObject           *sobj;
    osi3::TrafficSign                *ts;
    osi3::MovingObject               *mobj;
    std::vector<osi3::Lane *>         ln;
    std::vector<osi3::LaneBoundary *> lnb;
} obj_osi_internal;

static struct
{
    osi3::GroundTruth    *gt;
    osi3::SensorView     *sv;
    osi3::TrafficCommand *tc;
} obj_osi_external;

using namespace scenarioengine;

static OSIGroundTruth      osiGroundTruth;
static OSIRoadLane         osiRoadLane;
static OSIRoadLaneBoundary osiRoadLaneBoundary;
static OSITrafficCommand   osiTrafficCommand;

// ScenarioGateway

OSIReporter::OSIReporter(ScenarioEngine *scenarioengine)
{
    udp_client_      = nullptr;
    scenario_engine_ = scenarioengine;

    obj_osi_internal.static_gt         = new osi3::GroundTruth();
    obj_osi_internal.static_updated_gt = new osi3::GroundTruth();
    obj_osi_external.gt                = new osi3::GroundTruth();
    obj_osi_external.sv                = new osi3::SensorView();
    obj_osi_external.tc                = new osi3::TrafficCommand();

    // Read version number of the OSI code base
    current_osi_version_ = osi3::InterfaceVersion::descriptor()->file()->options().GetExtension(osi3::current_interface_version);

    obj_osi_internal.static_gt->mutable_version()->set_version_major(current_osi_version_.version_major());
    obj_osi_internal.static_gt->mutable_version()->set_version_minor(current_osi_version_.version_minor());
    obj_osi_internal.static_gt->mutable_version()->set_version_patch(current_osi_version_.version_patch());

    obj_osi_external.tc->mutable_timestamp()->set_seconds(0);
    obj_osi_external.tc->mutable_timestamp()->set_nanos(0);

    // Sensor Data
    obj_osi_internal.sd = new osi3::SensorData();
}

OSIReporter::~OSIReporter()
{
    if (obj_osi_internal.static_gt)
    {
        obj_osi_internal.static_gt->Clear();
        delete obj_osi_internal.static_gt;
    }

    if (obj_osi_internal.static_updated_gt)
    {
        obj_osi_internal.static_updated_gt->Clear();
        delete obj_osi_internal.static_updated_gt;
    }

    if (obj_osi_external.gt)
    {
        obj_osi_external.gt->Clear();
        delete obj_osi_external.gt;
    }

    if (obj_osi_internal.sd)
    {
        obj_osi_internal.sd->Clear();
        delete obj_osi_internal.sd;
    }

    if (obj_osi_external.sv)
    {
        obj_osi_external.sv->Clear();
        delete obj_osi_external.sv;
    }

    if (obj_osi_external.tc)
    {
        obj_osi_external.tc->Clear();
        delete obj_osi_external.tc;
    }

    obj_osi_internal.ln.clear();
    obj_osi_internal.lnb.clear();

    osiGroundTruth.size    = 0;
    osiRoadLane.size       = 0;
    osiTrafficCommand.size = 0;

    delete udp_client_;

    CloseAllOSIFiles();

    SE_Env::Inst().ResetOSITimeStamp();
}

SE_SOCKET OSIReporter::OpenSocket(std::string ipaddr, unsigned int port, unsigned int max_data_size)
{
    // Checks maximum datagram length, according to platform (i.e., commonly 65507, normally 9216 for Darwin)
    const unsigned int platform_max_udp_data_size = UDPClient::GetMaxUDPDatagramSize() - osi_udp_buf_header_size;
    if (max_data_size > platform_max_udp_data_size)
    {
        LOG_WARN("Requested OSI UDP data size {} exceeds maximum allowed size {}, using maximum instead", max_data_size, platform_max_udp_data_size);
        max_data_size = platform_max_udp_data_size;
    }
    if (max_data_size < MINIMUM_OSI_UDP_DATA_SIZE)
    {
        LOG_WARN("Requested OSI UDP data size {} is below minimum allowed size {}, using minimum instead", max_data_size, MINIMUM_OSI_UDP_DATA_SIZE);
        max_data_size = MINIMUM_OSI_UDP_DATA_SIZE;
    }
    if (port < MINIMUM_OSI_OUT_PORT || port > MAXIMUM_OSI_OUT_PORT)
    {
        LOG_WARN("Requested OSI UDP port {} is outside allowed range [{}, {}], using default port {}",
                 port,
                 MINIMUM_OSI_OUT_PORT,
                 MAXIMUM_OSI_OUT_PORT,
                 DEFAULT_OSI_OUT_PORT);
        port = DEFAULT_OSI_OUT_PORT;
    }
    if (nullptr != udp_client_)
    {
        delete udp_client_;
    }
    udp_client_    = new UDPClient(static_cast<unsigned short>(port), ipaddr);
    udp_data_size_ = max_data_size;

    return udp_client_->GetStatus();
}

void OSIReporter::ReportSensors(std::vector<ObjectSensor *> sensor)
{
    if (sensor.size() == 0)
    {
        return;
    }
    while (obj_osi_internal.sd->sensor_view_size() < static_cast<int>(sensor.size()))
    {
        obj_osi_internal.sd->add_sensor_view();
    }
    for (unsigned int i = 0; i < sensor.size(); i++)
    {
        // Clear history
        obj_osi_internal.sd->mutable_sensor_view(static_cast<int>(i))->mutable_global_ground_truth()->clear_moving_object();
        for (unsigned int j = 0; j < static_cast<unsigned int>(sensor[i]->nObj_); j++)
        {
            // Create moving object
            osi3::MovingObject *mobj;
            mobj = obj_osi_internal.sd->mutable_sensor_view(static_cast<int>(i))->mutable_global_ground_truth()->add_moving_object();

            // Populate sensor data
            mobj->mutable_id()->set_value(sensor[i]->hitList_[j].obj_->g_id_);
            mobj->mutable_base()->mutable_position()->set_x(sensor[i]->hitList_[j].x_ +
                                                            sensor[i]->hitList_[j].obj_->boundingbox_.center_.x_ * cos(sensor[i]->hitList_[j].yaw_));
            mobj->mutable_base()->mutable_position()->set_y(sensor[i]->hitList_[j].y_ +
                                                            sensor[i]->hitList_[j].obj_->boundingbox_.center_.x_ * sin(sensor[i]->hitList_[j].yaw_));
            mobj->mutable_base()->mutable_position()->set_z(sensor[i]->hitList_[j].z_);
            mobj->mutable_base()->mutable_velocity()->set_x(sensor[i]->hitList_[j].velX_);
            mobj->mutable_base()->mutable_velocity()->set_y(sensor[i]->hitList_[j].velY_);
            mobj->mutable_base()->mutable_velocity()->set_z(sensor[i]->hitList_[j].velZ_);
            mobj->mutable_base()->mutable_acceleration()->set_x(sensor[i]->hitList_[j].accX_);
            mobj->mutable_base()->mutable_acceleration()->set_y(sensor[i]->hitList_[j].accY_);
            mobj->mutable_base()->mutable_acceleration()->set_z(sensor[i]->hitList_[j].accZ_);
            mobj->mutable_base()->mutable_orientation()->set_yaw(sensor[i]->hitList_[j].yaw_);
            mobj->mutable_base()->mutable_orientation_rate()->set_yaw(sensor[i]->hitList_[j].yawRate_);
            mobj->mutable_base()->mutable_orientation_acceleration()->set_yaw(sensor[i]->hitList_[j].yawAcc_);
            mobj->mutable_base()->mutable_dimension()->set_height(sensor[i]->hitList_[j].obj_->boundingbox_.dimensions_.height_);
            mobj->mutable_base()->mutable_dimension()->set_length(sensor[i]->hitList_[j].obj_->boundingbox_.dimensions_.length_);
            mobj->mutable_base()->mutable_dimension()->set_width(sensor[i]->hitList_[j].obj_->boundingbox_.dimensions_.width_);
        }
    }
}

std::string OSIReporter::CreateOSIFilename(const std::string &type, const std::string &custom_name)
{
    std::string timestamp = SE_Env::Inst().CreateISOTimestamp();

    std::string version_major = std::to_string(current_osi_version_.version_major());
    std::string version_minor = std::to_string(current_osi_version_.version_minor());
    std::string version_patch = std::to_string(current_osi_version_.version_patch());
    std::string version       = version_major + version_minor + version_patch;

    constexpr int protobuf_version = GOOGLE_PROTOBUF_VERSION;
    std::string   min_protobuf_version =
        std::to_string(protobuf_version / 1000000) + std::to_string((protobuf_version / 1000) % 1000) + std::to_string(protobuf_version % 1000);

    std::string suffix = "";
    if (!custom_name.empty())
    {
        suffix += "_" + custom_name;
    }

    // Set _0 for the frames when file is created, updated to actual frames at file close
    return timestamp + "_" + type + "_" + version + "_" + min_protobuf_version + "_0" + suffix + ".osi";
}

bool OSIReporter::OpenOSIFile(const char *filename, bool is_iso_filename, const OSITraceMessage message)
{
    if (filename == nullptr || filename[0] == '\0')
    {
        LOG_ERROR("Cannot open OSI tracefile without a filename");
        return false;
    }

    return GetTraceWriter(message).Open(filename,
                                        is_iso_filename,
                                        SE_Env::Inst().GetOptions().GetOptionSetByEnum(esmini_options::CONFIG_ENUM::OSI_COMPRESS));
}

bool OSIReporter::CloseOSIFile(const OSITraceMessage message)
{
    return GetTraceWriter(message).Close();
}

void OSIReporter::CloseAllOSIFiles()
{
    for (auto &writer : trace_writers_)
    {
        writer.Close();
    }
}

bool OSIReporter::WriteOSIFile()
{
    return WriteOSIFile(OSITraceMessage::GROUND_TRUTH, osiGroundTruth.ground_truth);
}

bool OSIReporter::WriteOSIFile(OSITraceMessage message, const std::string &serialized_message)
{
    return GetTraceWriter(message).Write(serialized_message);
}

bool OSIReporter::FlushOSIFile(OSITraceMessage message)
{
    auto &writer = GetTraceWriter(message);
    if (writer.IsOpen())
    {
        return writer.Flush();
    }
    return true;
}

void OSIReporter::FlushAllOSIFiles()
{
    for (auto &writer : trace_writers_)
    {
        if (writer.IsOpen())
        {
            writer.Flush();
        }
    }
}

bool OSIReporter::IsFileOpen(OSITraceMessage message) const
{
    return GetTraceWriter(message).IsOpen();
}

OSITraceWriter::~OSITraceWriter()
{
    Close();
}

bool OSITraceWriter::Open(const std::string &filename, bool is_iso_filename, bool compress)
{
    if (!Close())
    {
        return false;
    }
    file_.clear();
    file_.open(filename, std::ios_base::binary);
    if (!file_.good())
    {
        LOG_ERROR("Failed open OSI tracefile {}", filename);
        return false;
    }

    filename_        = filename;
    is_iso_filename_ = is_iso_filename;
    frames_written_  = 0;
    if (compress)
    {
        google::protobuf::io::GzipOutputStream::Options options;
        options.format            = google::protobuf::io::GzipOutputStream::GZIP;
        options.compression_level = 1;
        raw_output_               = std::make_unique<google::protobuf::io::OstreamOutputStream>(&file_);
        gzip_output_              = std::make_unique<google::protobuf::io::GzipOutputStream>(raw_output_.get(), options);
    }
    LOG_INFO("OSI tracefile {} opened{}", filename_, compress ? " with compression" : "");
    return true;
}

bool OSITraceWriter::Close()
{
    if (!file_.is_open())
    {
        return true;
    }

    bool success = true;
    if (gzip_output_)
    {
        if (!gzip_output_->Close())
        {
            LOG_ERROR("Failed finalize compressed OSI tracefile {}", filename_);
            success = false;
        }
        gzip_output_.reset();
        raw_output_.reset();
    }
    file_.close();
    if (file_.fail())
    {
        LOG_ERROR("Failed close OSI tracefile {}", filename_);
        return false;
    }
    if (success && is_iso_filename_)
    {
        return RenameISOFile();
    }
    return success;
}

bool OSITraceWriter::RenameISOFile()
{
    std::string  name      = FileNameOf(filename_);
    const size_t name_pos  = filename_.size() - name.size();
    size_t       frame_pos = 0;
    for (int field = 0; field < 4; ++field)
    {
        frame_pos = name.find('_', frame_pos);
        if (frame_pos == std::string::npos)
        {
            LOG_ERROR("Invalid ISO trace filename {}", filename_);
            return false;
        }
        ++frame_pos;
    }
    if (frame_pos + 1 >= name.size() || name[frame_pos] != '0' || (name[frame_pos + 1] != '_' && name[frame_pos + 1] != '.'))
    {
        LOG_ERROR("Missing frame-count placeholder in ISO trace filename {}", filename_);
        return false;
    }
    name.replace(frame_pos, 1, std::to_string(frames_written_));
    const std::string renamed_path = filename_.substr(0, name_pos) + name;
    if (renamed_path != filename_)
    {
        if (!RenameFile(filename_, renamed_path))
        {
            return false;
        }
        filename_ = renamed_path;
        LOG_INFO("OSI tracefile name updated to {}", renamed_path);
    }
    return true;
}

bool OSITraceWriter::Write(const std::string &serialized_message)
{
    if (!file_.is_open() || !file_.good())
    {
        LOG_ERROR("Cannot write OSI tracefile {}: stream is not writable", filename_);
        return false;
    }
    if (serialized_message.size() > static_cast<size_t>(std::numeric_limits<int>::max()))
    {
        LOG_ERROR("OSI message too large for tracefile {}: {} bytes", filename_, serialized_message.size());
        return false;
    }
    const unsigned int size = static_cast<unsigned int>(serialized_message.size());

    // Nothing to write, we bail out
    if (size == 0)
    {
        return true;
    }

    if (gzip_output_)
    {
        // Destroy the coded stream before flushing the persistent gzip stream.
        {
            google::protobuf::io::CodedOutputStream coded_output(gzip_output_.get());
            coded_output.WriteRaw(reinterpret_cast<const char *>(&size), sizeof(size));
            coded_output.WriteRaw(serialized_message.data(), static_cast<int>(size));
            if (coded_output.HadError())
            {
                LOG_ERROR("Failed write compressed OSI tracefile {}", filename_);
                return false;
            }
        }
        if (!gzip_output_->Flush())
        {
            LOG_ERROR("Failed flush compressed OSI tracefile {}", filename_);
            return false;
        }
    }
    else
    {
        // write to file, first size of message then the message itself
        file_.write(reinterpret_cast<const char *>(&size), sizeof(size));
        file_.write(serialized_message.data(), size);
    }

    if (!file_.good())
    {
        LOG_ERROR("Failed write OSI tracefile {}", filename_);
        return false;
    }

    ++frames_written_;
    return true;
}

bool OSITraceWriter::Flush()
{
    if (!file_.is_open())
    {
        LOG_ERROR("Cannot flush OSI tracefile {}: stream is not open", filename_);
        return false;
    }
    if (gzip_output_ && !gzip_output_->Flush())
    {
        LOG_ERROR("Failed flush compressed OSI tracefile {}", filename_);
        return false;
    }
    file_.flush();
    if (!file_.good())
    {
        LOG_ERROR("Failed flush OSI tracefile {}", filename_);
        return false;
    }
    return true;
}

bool OSITraceWriter::IsOpen() const
{
    return file_.is_open();
}

void OSIReporter::SetOSIStaticReportMode(OSIStaticReportMode mode)
{
    static_update_mode_ = mode;
}

int OSIReporter::UpdateOSIGroundTruth(const std::vector<scenarioengine::Object *> &objects)
{
    if (osi_initialized_ && (GetUpdated() || (GetCounter() - counter_offset_) % osi_freq_ != 0))
    {
        return 0;
    }
    osiGroundTruth.ground_truth.clear();
    osiGroundTruth.size = 0;
    if (!osi_initialized_)
    {
        CreateOSIStaticGroundTruthFromODR();
        UpdateOSIStaticGroundTruth(objects);
        UpdateOSIDynamicGroundTruth(objects);

        if (!objects.empty())
        {
            obj_osi_internal.static_gt->mutable_host_vehicle_id()->set_value(objects.front()->g_id_);
        }

        if (IsFileOpen() || GetUDPClientStatus() == 0)
        {
            SerializeDynamicAndStaticData();
        }

        obj_osi_external.gt->MergeFrom(*obj_osi_internal.static_gt);

        counter_offset_  = GetCounter();
        osi_initialized_ = true;
    }
    else
    {
        // We always want to update the dynamic ground truth
        UpdateOSIDynamicGroundTruth(objects);
        UpdateOSIStaticGroundTruth(objects);

        switch (static_update_mode_)
        {
            case OSIStaticReportMode::DEFAULT:  // Only log and transmit dynamic ground truth
                if (IsFileOpen() || GetUDPClientStatus() == 0)
                {
                    SerializeDynamicData();
                }
                // include any added misc objects
                if (obj_osi_internal.static_updated_gt->stationary_object_size() > 0)
                {
                    obj_osi_external.gt->MergeFrom(*obj_osi_internal.static_updated_gt);
                }
                break;
            case OSIStaticReportMode::API:  // Log dynamic ground truth, serialize and transmit combined ground truth
                if (IsFileOpen() || GetUDPClientStatus() == 0)
                {
                    SerializeDynamicData();
                }

                obj_osi_external.gt->MergeFrom(*obj_osi_internal.static_gt);  // Merge for API
                break;
            case OSIStaticReportMode::API_AND_LOG:  // Log combined ground truth, serialize and transmit combined ground truth
                if (IsFileOpen() || GetUDPClientStatus() == 0)
                {
                    SerializeDynamicAndStaticData();
                }

                obj_osi_external.gt->MergeFrom(*obj_osi_internal.static_gt);  // Merge for API
                break;
        }
    }

    if (IsFileOpen())
    {
        WriteOSIFile();
    }

    if (GetUDPClientStatus() == 0)
    {
        // send over udp - split large OSI messages in multiple transmissions
        unsigned int sentDataBytes = 0;

        for (osi_udp_buf.counter = 1; sentDataBytes < osiGroundTruth.size; osi_udp_buf.counter++)
        {
            osi_udp_buf.datasize = MIN(osiGroundTruth.size - sentDataBytes, udp_data_size_);
            memcpy(osi_udp_buf.data, &osiGroundTruth.ground_truth.c_str()[sentDataBytes], osi_udp_buf.datasize);
            const int packSize = static_cast<int>(osi_udp_buf_header_size + osi_udp_buf.datasize);

            if (sentDataBytes + osi_udp_buf.datasize >= osiGroundTruth.size)
            {
                // Last package indicated by negative counter number
                osi_udp_buf.counter = -osi_udp_buf.counter;
            }

            int sendResult = udp_client_->Send(reinterpret_cast<char *>(&osi_udp_buf), static_cast<unsigned int>(packSize));

            if (sendResult != packSize)
            {
                LOG_ERROR("Failed send osi package over UDP");
                sentDataBytes = osiGroundTruth.size;  // Giving up on sending the rest of the data
            }
            else
            {
                sentDataBytes += osi_udp_buf.datasize;
            }
        }
    }

    SetUpdated(true);
    return 0;
}

void OSIReporter::SerializeDynamicData()
{
    obj_osi_internal.static_updated_gt->AppendToString(&osiGroundTruth.ground_truth);
    obj_osi_external.gt->AppendToString(&osiGroundTruth.ground_truth);
    osiGroundTruth.size = static_cast<unsigned int>(osiGroundTruth.ground_truth.size());
}

void OSIReporter::SerializeDynamicAndStaticData()
{
    obj_osi_internal.static_gt->AppendToString(&osiGroundTruth.ground_truth);
    obj_osi_external.gt->AppendToString(&osiGroundTruth.ground_truth);
    osiGroundTruth.size = static_cast<unsigned int>(osiGroundTruth.ground_truth.size());
}

static bool HasObjectLaneBoundary(const roadmanager::RMObject *object)
{
    return (object->GetType() == roadmanager::RMObject::ObjectType::BARRIER || object->GetType() == roadmanager::RMObject::ObjectType::RAILING) &&
           object->GetTunnelComponentType() == roadmanager::RMObject::TunnelComponentType::NO_TUNNEL;
}

int OSIReporter::CreateOSIStaticGroundTruthFromODR()
{
    int retval = 0;
    // Keep barrier instances until boundary emission to preserve the global ID order.
    RoadObjectInstances boundary_instances;
    // First pick objects from the OpenSCENARIO description
    static roadmanager::OpenDrive *opendrive = roadmanager::Position::GetOpenDrive();
    for (unsigned i = 0; i < opendrive->GetNumOfRoads(); i++)
    {
        roadmanager::Road *road = opendrive->GetRoadByIdx(i);
        if (road)
        {
            for (unsigned int j = 0; j < road->GetNumberOfObjects(); j++)
            {
                roadmanager::RMObject *object = road->GetRoadObject(j);
                if (object)
                {
                    auto instances = object->GetRepeatInstances(road);
                    if (UpdateOSIStationaryObjectODR(object, instances))
                    {
                        retval = -1;
                    }
                    else if (retval > -1)
                    {
                        retval++;
                    }

                    if (object->GetNumberOfMarkings() > 0)
                    {
                        UpdateOSIRoadMarkingsODR(object, instances);
                    }
                    if (HasObjectLaneBoundary(object))
                    {
                        boundary_instances.emplace(object, std::move(instances));
                    }
                }
            }
        }
    }

    UpdateOSIRoadLane();
    UpdateOSILaneBoundaryWithInstances(&boundary_instances);
    UpdateOSIIntersection();
    UpdateStaticTrafficSignals();

    // Set the original geo reference string as is
    std::string proj_string_delimiter = "";
    if (!opendrive->GetGeoReferenceOriginalString().empty() && !opendrive->GetGeoOffsetOriginalString().empty())
    {
        proj_string_delimiter = ";";
    }
    obj_osi_internal.static_gt->set_proj_string(
        (opendrive->GetGeoReferenceOriginalString() + proj_string_delimiter + opendrive->GetGeoOffsetOriginalString()).c_str());
    obj_osi_internal.static_gt->set_map_reference(opendrive->GetGeoReferenceAsString());
    obj_osi_internal.static_gt->set_model_reference(stationary_model_reference);

    return retval;
}

int OSIReporter::UpdateOSIStaticGroundTruth(const std::vector<scenarioengine::Object *> &objects)
{
    int retval = 0;

    obj_osi_internal.static_updated_gt->Clear();

    // Pick objects from the OpenSCENARIO description
    for (const auto &obj : objects)
    {
        if (obj->GetType() == Object::Type::VEHICLE || obj->GetType() == Object::Type::PEDESTRIAN)
        {
            // do nothing
        }
        else if (obj->GetType() == Object::Type::MISC_OBJECT)
        {
            retval += UpdateOSIStationaryObject(*obj);
        }
        else
        {
            LOG_WARN("Warning: Object type {} is not supported in OSIReporter, and hence no OSI update for this object", obj->GetType());
            retval = -1;
        }
    }

    // add any created stationary misc objects for serialization
    obj_osi_internal.static_gt->MergeFrom(*obj_osi_internal.static_updated_gt);

    return retval;
}

void OSIReporter::CropOSIDynamicGroundTruth(const int id, const double radius)
{
    if (osi_crop_.empty() && radius > SMALL_NUMBER)
    {
        osi_crop_.emplace_back(id, radius);
    }
    else
    {
        for (size_t i = 0; i < osi_crop_.size(); i++)
        {
            if (osi_crop_[i].first == id)
            {
                if (radius > SMALL_NUMBER)
                {
                    osi_crop_[i].second = radius;
                }
                else
                {
                    osi_crop_.erase(osi_crop_.begin() + static_cast<int>(i));
                    LOG_INFO("CropGroundTruth: Removed crop for entity id {}", id);
                }
                return;
            }
        }
        if (radius > SMALL_NUMBER)
        {
            osi_crop_.emplace_back(id, radius);
        }
    }
    LOG_INFO("CropGroundTruth: Added crop for entity id {} with radius {}", id, radius);
}

void OSIReporter::UpdateOSIPedestrianBones(const Object &obj, osi3::MovingObject *mobj)
{
    if (obj.GetType() != Object::Type::PEDESTRIAN || obj.category_ != static_cast<int>(Pedestrian::Category::PEDESTRIAN) ||
        !SE_Env::Inst().GetOptions().GetOptionSetByEnum(esmini_options::CONFIG_ENUM::OSI_PEDESTRIAN_BONES))
    {
        return;
    }

#ifdef _OSI_PEDESTRIAN_BONES
    // Bone frames and root follow ASAM OpenMATERIAL 3D. All bone values are given in the root frame, the bone velocities
    // are relative to the root, i.e. they do not include the motion of the pedestrian itself (see the object velocity).
    const Pedestrian &pedestrian = static_cast<const Pedestrian &>(obj);
    const double      height     = obj.boundingbox_.dimensions_.height_;

    pedestrian_skeleton::SkeletonPose pose;
    pedestrian_skeleton::Evaluate(pedestrian.GetGaitPhase(),
                                  pedestrian.GetGaitPhaseRate(),
                                  pedestrian_skeleton::WalkWeight(pedestrian.GetSpeed()),
                                  height,
                                  pose);

    osi3::MovingObject_PedestrianAttributes *attributes = mobj->mutable_pedestrian_attributes();

    // root at the ground projection of the bounding box center, as required by OpenMATERIAL 3D
    attributes->mutable_bbcenter_to_root()->set_x(0.0);
    attributes->mutable_bbcenter_to_root()->set_y(0.0);
    attributes->mutable_bbcenter_to_root()->set_z(-0.5 * height);

    for (size_t i = 0; i < pose.size(); i++)
    {
        const pedestrian_skeleton::BonePose          &bone_pose = pose[i];
        osi3::MovingObject_PedestrianAttributes_Bone *bone      = attributes->add_skeleton_bone();

        bone->set_type(static_cast<osi3::MovingObject_PedestrianAttributes_Bone_Type>(i));
        bone->mutable_position()->set_x(bone_pose.position[0]);
        bone->mutable_position()->set_y(bone_pose.position[1]);
        bone->mutable_position()->set_z(bone_pose.position[2]);
        bone->mutable_orientation()->set_yaw(bone_pose.orientation[0]);
        bone->mutable_orientation()->set_pitch(bone_pose.orientation[1]);
        bone->mutable_orientation()->set_roll(bone_pose.orientation[2]);
        bone->set_length(static_cast<float>(bone_pose.length));
        bone->mutable_velocity()->set_x(bone_pose.velocity[0]);
        bone->mutable_velocity()->set_y(bone_pose.velocity[1]);
        bone->mutable_velocity()->set_z(bone_pose.velocity[2]);
        bone->mutable_orientation_rate()->set_yaw(bone_pose.orientation_rate[0]);
        bone->mutable_orientation_rate()->set_pitch(bone_pose.orientation_rate[1]);
        bone->mutable_orientation_rate()->set_roll(bone_pose.orientation_rate[2]);
    }
#else
    (void)mobj;
    LOG_WARN_ONCE("--osi_pedestrian_bones ignored: pedestrian skeleton bones require esmini built with OSI 3.8 or later");
#endif
}

void OSIReporter::CheckDynamicTypeAndUpdate(const scenarioengine::Object &obj)
{
    if (obj.GetType() == Object::Type::VEHICLE || obj.GetType() == Object::Type::PEDESTRIAN)
    {
        if (obj.GetControllerTypeActiveOnDomain(ControlDomains::DOMAIN_LONG) != Controller::Type::GHOST_RESERVED_TYPE || report_ghost_)
        {
            UpdateOSIMovingObject(obj);
            // All non-ghost objects are always updated. Ghosts only on request.
        }
    }
    else if (obj.GetType() == Object::Type::MISC_OBJECT)
    {
        // do nothing
    }
    else
    {
        LOG_WARN("Warning: Object type {} is not supported in OSIReporter, and hence no OSI update for this object", obj.GetType());
    }
}

int OSIReporter::UpdateOSIDynamicGroundTruth(const std::vector<scenarioengine::Object *> &objects)
{
    obj_osi_external.gt->Clear();

    if (SE_Env::Inst().IsOSITimeStampSet())
    {
        // use excplicit timestamp
        obj_osi_external.gt->mutable_timestamp()->set_seconds(static_cast<int64_t>((SE_Env::Inst().GetOSITimeStamp() / 1000000000)));
        obj_osi_external.gt->mutable_timestamp()->set_nanos(static_cast<uint32_t>((SE_Env::Inst().GetOSITimeStamp() % 1000000000)));
    }
    else
    {
        // report simulation time
        double   time    = scenario_engine_->getSimulationTime();
        uint32_t seconds = static_cast<uint32_t>(floor(time));
        obj_osi_external.gt->mutable_timestamp()->set_seconds(seconds);
        obj_osi_external.gt->mutable_timestamp()->set_nanos(static_cast<uint32_t>((time - seconds) * 1e9));
    }

    // Set OSI Moving Object Position
    // As OSI defines the origin of the object coordinates in the center of the bounding box and esmini (as OpenSCENARIO)
    // at the center of the rear axle, the position needs to be transformed.
    // For the transformation the orientation of the object has to be taken into account.
    for (auto &obj : objects)
    {
        obj->pos_.SetOsiXYZ(obj->boundingbox_.center_.x_, obj->boundingbox_.center_.y_, obj->boundingbox_.center_.z_);
    }

    if (osi_crop_.empty())
    {
        for (const auto &obj : objects)
        {
            CheckDynamicTypeAndUpdate(*obj);
        }
    }
    else
    {
        std::unordered_set<int> ids_added;
        for (const auto &crop : osi_crop_)
        {
            const Object *crop_obj = nullptr;

            std::vector<Object *>::const_iterator itr =
                std::find_if(objects.begin(), objects.end(), [crop](const Object *obj) { return obj->id_ == crop.first; });
            if (itr != objects.end())
            {
                crop_obj = *itr;
            }
            else
            {
                LOG_WARN("Warning: Object with id {} not found in the scenario, and hence no OSI update around this object", crop.first);
                continue;
            }

            for (const auto &obj : objects)
            {
                bool update = false;
                if (crop_obj->id_ == obj->id_)  // Update the crop object itself
                {
                    update = true;
                }
                else
                {
                    // Check OSI relative distance
                    double rel_dist = pow(crop_obj->pos_.GetOsiX() - obj->pos_.GetOsiX(), 2) +
                                      pow(crop_obj->pos_.GetOsiY() - obj->pos_.GetOsiY(), 2) + pow(crop_obj->pos_.GetOsiZ() - obj->pos_.GetOsiZ(), 2);

                    if (rel_dist < crop.second * crop.second)  // Update the object if it is within the crop distance
                    {
                        update = true;
                    }
                }

                if (update && !ids_added.count(obj->id_))  // Update only once
                {
                    ids_added.insert(obj->id_);
                    CheckDynamicTypeAndUpdate(*obj);
                }
            }
        }
    }

    UpdateEnvironment(scenario_engine_->environment);
    UpdateDynamicTrafficSignals();

    return 0;
}

int OSIReporter::UpdateOSIStationaryObjectODR(roadmanager::RMObject *object, const std::vector<roadmanager::RepeatInstance> &resolved_instances)
{
    // Build the OSI base polygon (object local 2D frame) into 'base' and return the average corner
    // height. The average corner base z (world, incl. any corner z offset) is returned in 'base_z'.
    // The polygon is reported relative to the instance position/orientation (base.position /
    // base.orientation). The corner positions were resolved once in RMObject::GetRepeatInstances and are
    // stored on the instance in the local frame, so here they are copied straight into base_polygon (and
    // shared with the viewer). cornerRoad corners follow the road curvature (and therefore differ between
    // repeat instances on a curve); cornerLocal corners keep a fixed local shape.
    auto build_outline_polygon = [&](osi3::BaseStationary *base, const roadmanager::RepeatInstance &ri, double &base_z) -> double
    {
        double       height_sum   = 0.0;
        double       z_sum        = 0.0;
        unsigned int corner_count = 0;

        for (unsigned int k = 0; k < ri.outline_corners.size(); k++)
        {
            const std::vector<roadmanager::ResolvedOutlineCorner> &corners = ri.outline_corners[k];
            const roadmanager::Outline                            *outline = object->GetOutline(k);

            const int start = base->base_polygon_size();
            for (const roadmanager::ResolvedOutlineCorner &corner : corners)
            {
                osi3::Vector2d *vec = base->add_base_polygon();
                if (object->GetPerpToRoad())
                {
                    const double cp = cos(ri.p), sp = sin(ri.p), cr = cos(ri.r), sr = sin(ri.r);
                    const double dz = corner.z - ri.z;
                    vec->set_x(cp * corner.x - sp * dz);
                    vec->set_y(sp * sr * corner.x + cr * corner.y + cp * sr * dz);
                    z_sum += sp * cr * corner.x - sr * corner.y + cp * cr * dz;
                }
                else
                {
                    vec->set_x(corner.x);
                    vec->set_y(corner.y);
                    z_sum += corner.z;
                }
                height_sum += corner.height;
                corner_count++;
            }

            if (outline != nullptr && !outline->closed_)
            {
                // Repeat intermediate vertices to close the polygon, avoiding single edge between last and first vertices
                for (int l = static_cast<int>(corners.size()) - 2; l > 0; l--)
                {
                    int desired_idx = start + l;
                    if (desired_idx >= 0)
                    {
                        osi3::Vector2d *vec = base->add_base_polygon();
                        vec->set_x(base->base_polygon().at(desired_idx).x());
                        vec->set_y(base->base_polygon().at(desired_idx).y());
                    }
                }
            }
        }

        if (corner_count == 0)
        {
            base_z = object->GetPerpToRoad() ? 0.0 : ri.z;
            return 0.0;
        }

        base_z = z_sum / static_cast<double>(corner_count);
        return height_sum / static_cast<double>(corner_count);
    };

    // Emit a single OSI stationary object for one instance of the road object. The classification and
    // source reference are the same for every instance; the position, orientation and dimension are
    // instance specific. The first instance keeps the object's reserved global id, additional repeated
    // instances get fresh global ids.
    bool first_instance = true;
    auto emit_instance  = [&](const roadmanager::RepeatInstance &ri)
    {
        obj_osi_internal.sobj = obj_osi_internal.static_gt->add_stationary_object();

        // SOURCE REFERENCE
        auto source_reference = obj_osi_internal.sobj->add_source_reference();
        source_reference->set_type(SOURCE_REF_TYPE_ODR);
        std::string src_ref_type = "object";

        // Set OSI Stationary Object Mutable ID (unique per emitted instance)
        obj_osi_internal.sobj->mutable_id()->set_value(first_instance ? object->GetGlobalId() : GetNewGlobalId());
        first_instance = false;

        // Set OSI Stationary Object Type and Classification
        auto obj_type = object->GetType();
        if (obj_type == roadmanager::RMObject::ObjectType::POLE)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_POLE);
        }
        else if (obj_type == roadmanager::RMObject::ObjectType::TREE)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_TREE);
        }
        else if (obj_type == roadmanager::RMObject::ObjectType::VEGETATION)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_VEGETATION);
        }
        else if (obj_type == roadmanager::RMObject::ObjectType::BARRIER || obj_type == roadmanager::RMObject::ObjectType::RAILING)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_BARRIER);
        }
        else if (obj_type == roadmanager::RMObject::ObjectType::BUILDING)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_BUILDING);
        }
        else if (obj_type == roadmanager::RMObject::ObjectType::PARKINGSPACE)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_OTHER);
            obj_osi_internal.sobj->mutable_classification()->set_material(
                osi3::StationaryObject_Classification_Material::StationaryObject_Classification_Material_MATERIAL_CONCRETE);
            obj_osi_internal.sobj->mutable_classification()->set_density(
                osi3::StationaryObject_Classification_Density::StationaryObject_Classification_Density_DENSITY_SOLID);
            obj_osi_internal.sobj->mutable_classification()->set_color(
                osi3::StationaryObject_Classification_Color::StationaryObject_Classification_Color_COLOR_GREY);

            std::string restrictions_str = fmt::format("restrictions:{}", object->GetParkingSpace().GetRestrictions());
            source_reference->add_identifier(restrictions_str);
        }
        else if (obj_type == roadmanager::RMObject::ObjectType::BRIDGE)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_BRIDGE);
            src_ref_type = "bridge";
        }
        else
        {
            // If not matched so far esmini will try map subtype directly to OSI type
            osi3::StationaryObject_Classification_Type osi_type = GetOSIStationaryObjectTypeFromString(object->GetSubType());

            if (osi_type != osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_UNKNOWN)
            {
                obj_osi_internal.sobj->mutable_classification()->set_type(osi_type);
            }
            else if (obj_type == roadmanager::RMObject::ObjectType::OBSTACLE || obj_type == roadmanager::RMObject::ObjectType::ROADMARK ||
                     obj_type == roadmanager::RMObject::ObjectType::PATCH || obj_type == roadmanager::RMObject::ObjectType::TRAFFICISLAND ||
                     obj_type == roadmanager::RMObject::ObjectType::CROSSWALK || obj_type == roadmanager::RMObject::ObjectType::STREETLAMP ||
                     obj_type == roadmanager::RMObject::ObjectType::GANTRY || obj_type == roadmanager::RMObject::ObjectType::SOUNDBARRIER ||
                     obj_type == roadmanager::RMObject::ObjectType::WIND)
            {
                // if subtype not matched, but the object type is one of the known types, classify as TYPE_OTHER
                obj_osi_internal.sobj->mutable_classification()->set_type(
                    osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_OTHER);
            }
            else
            {
                // if subtype not matched and the object type is unknown, classify as TYPE_UNKNOWN
                obj_osi_internal.sobj->mutable_classification()->set_type(
                    osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_UNKNOWN);

                if (obj_type != roadmanager::RMObject::ObjectType::NONE)
                {
                    LOG_ERROR("OSIReporter::UpdateOSIStationaryObjectODR -> Unsupported stationary object category {}", obj_type);
                }
            }
        }

        std::string type_str = fmt::format("object_type:{}", src_ref_type);
        std::string id_str   = fmt::format("object_id:{}", object->GetId());
        source_reference->add_identifier(type_str);
        source_reference->add_identifier(id_str);

        // Set OSI Stationary Object Orientation
        obj_osi_internal.sobj->mutable_base()->mutable_orientation()->set_roll(GetAngleInIntervalMinusPIPlusPI(ri.r));
        obj_osi_internal.sobj->mutable_base()->mutable_orientation()->set_pitch(GetAngleInIntervalMinusPIPlusPI(ri.p));
        obj_osi_internal.sobj->mutable_base()->mutable_orientation()->set_yaw(GetAngleInIntervalMinusPIPlusPI(ri.h));

        // Outline based objects report their footprint as the OSI base polygon and derive the height
        // from the (scaled) average outline corner height and their base z from the average corner z
        // (which includes any corner z offset, e.g. a tunnel roof); other objects use the bounding box.
        double height = ri.inst_hgt;
        double base_z = ri.z;
        if (object->GetNumberOfOutlines() > 0)
        {
            height = build_outline_polygon(obj_osi_internal.sobj->mutable_base(), ri, base_z);
        }

        // Set OSI Stationary Object Boundingbox
        obj_osi_internal.sobj->mutable_base()->mutable_dimension()->set_height(height);
        obj_osi_internal.sobj->mutable_base()->mutable_dimension()->set_width(ri.inst_wid);
        obj_osi_internal.sobj->mutable_base()->mutable_dimension()->set_length(ri.inst_len);

        // Set OSI Stationary Object Position (OSI origin is the center of the bounding box)
        const double half_height = height / 2.0;
        const bool   is_box      = object->GetNumberOfOutlines() == 0;
        const bool   tilted      = is_box || object->GetPerpToRoad();
        const double offset      = half_height + (object->GetPerpToRoad() && !is_box ? base_z : 0.0);
        const double dx          = tilted ? offset * (cos(ri.h) * sin(ri.p) * cos(ri.r) + sin(ri.h) * sin(ri.r)) : 0.0;
        const double dy          = tilted ? offset * (sin(ri.h) * sin(ri.p) * cos(ri.r) - cos(ri.h) * sin(ri.r)) : 0.0;
        const double dz          = tilted ? offset * cos(ri.p) * cos(ri.r) : half_height;
        obj_osi_internal.sobj->mutable_base()->mutable_position()->set_x(ri.x + dx);
        obj_osi_internal.sobj->mutable_base()->mutable_position()->set_y(ri.y + dy);
        obj_osi_internal.sobj->mutable_base()->mutable_position()->set_z((object->GetPerpToRoad() && !is_box ? ri.z : base_z) + dz);

        if (!object->GetModel3DFullPath().empty())
        {
            // Set 3D model file as OSI model reference
            obj_osi_internal.sobj->set_model_reference(object->GetModel3DFullPath());
        }
    };

    // Approximate continuous objects with flat OSI polygons at individual elevations.
    for (const roadmanager::RepeatInstance &resolved : resolved_instances)
    {
        roadmanager::RepeatInstance ri                    = resolved;
        bool                        has_remaining_outline = false;
        bool                        has_segmented_outline = false;
        for (unsigned int k = 0; k < ri.outline_corners.size(); k++)
        {
            std::vector<roadmanager::ResolvedOutlineCorner> &corners = ri.outline_corners[k];
            const roadmanager::Outline                      *outline = object->GetOutline(k);
            if ((object->GetNumberOfRepeats() == 0 && object->GetTunnelComponentType() == roadmanager::RMObject::TunnelComponentType::NO_TUNNEL) ||
                outline == nullptr || outline->GetCountourType() != roadmanager::Outline::ContourType::CONTOUR_TYPE_QUAD_STRIP ||
                corners.size() < 4 || corners.size() % 2 != 0)
            {
                has_remaining_outline = has_remaining_outline || !corners.empty();
                continue;
            }
            has_segmented_outline = true;

            // Quad strips store one side forwards and the other backwards. Reuse the same
            // edge vertices for neighboring OSI polygons, but give each segment its own elevation.
            roadmanager::RepeatInstance segment;
            segment.h = ri.h;
            segment.outline_corners.resize(k + 1);
            std::vector<roadmanager::ResolvedOutlineCorner> &polygon = segment.outline_corners[k];
            const double                                     ch      = cos(ri.h);
            const double                                     sh      = sin(ri.h);
            for (size_t j = 0; j + 1 < corners.size() / 2; j++)
            {
                polygon      = {corners[j], corners[j + 1], corners[corners.size() - 2 - j], corners[corners.size() - 1 - j]};
                double min_x = polygon.front().x;
                double max_x = min_x;
                double min_y = polygon.front().y;
                double max_y = min_y;
                for (const roadmanager::ResolvedOutlineCorner &corner : polygon)
                {
                    min_x = std::min(min_x, corner.x);
                    max_x = std::max(max_x, corner.x);
                    min_y = std::min(min_y, corner.y);
                    max_y = std::max(max_y, corner.y);
                }

                const double center_x = (min_x + max_x) / 2.0;
                const double center_y = (min_y + max_y) / 2.0;
                segment.x             = ri.x + center_x * ch - center_y * sh;
                segment.y             = ri.y + center_x * sh + center_y * ch;
                segment.inst_len      = max_x - min_x;
                segment.inst_wid      = max_y - min_y;
                if (object->GetPerpToRoad())
                {
                    double nx = 0.0, ny = 0.0, nz = 0.0;
                    segment.z = 0.0;
                    for (const auto &corner : polygon)
                    {
                        nx += corner.nx;
                        ny += corner.ny;
                        nz += corner.nz;
                        segment.z += corner.z;
                    }
                    const double norm = sqrt(nx * nx + ny * ny + nz * nz);
                    if (norm > SMALL_NUMBER)
                    {
                        nx /= norm;
                        ny /= norm;
                        nz /= norm;
                        segment.r = asin(std::max(-1.0, std::min(1.0, nx * sh - ny * ch)));
                        segment.p = atan2(nx * ch + ny * sh, nz);
                    }
                    segment.z /= static_cast<double>(polygon.size());
                }
                for (roadmanager::ResolvedOutlineCorner &corner : polygon)
                {
                    corner.x -= center_x;
                    corner.y -= center_y;
                }

                // A single OSI polygon is planar; on curved roads each segment approximates its local surface.
                emit_instance(segment);
            }
            corners.clear();
        }

        if (!has_segmented_outline || has_remaining_outline)
        {
            emit_instance(ri);
        }
    }

    return 0;
}

static osi3::RoadMarking_Classification_Color ODRColor2OSIMarkingColor(roadmanager::RoadMarkColor color)
{
    switch (color)
    {
        case roadmanager::RoadMarkColor::WHITE:
        case roadmanager::RoadMarkColor::STANDARD:
            return osi3::RoadMarking_Classification_Color_COLOR_WHITE;
        case roadmanager::RoadMarkColor::YELLOW:
            return osi3::RoadMarking_Classification_Color_COLOR_YELLOW;
        case roadmanager::RoadMarkColor::BLUE:
            return osi3::RoadMarking_Classification_Color_COLOR_BLUE;
        case roadmanager::RoadMarkColor::RED:
            return osi3::RoadMarking_Classification_Color_COLOR_RED;
        case roadmanager::RoadMarkColor::GREEN:
            return osi3::RoadMarking_Classification_Color_COLOR_GREEN;
        case roadmanager::RoadMarkColor::VIOLET:
            return osi3::RoadMarking_Classification_Color_COLOR_VIOLET;
        case roadmanager::RoadMarkColor::ORANGE:
            return osi3::RoadMarking_Classification_Color_COLOR_ORANGE;
        default:
            return osi3::RoadMarking_Classification_Color_COLOR_OTHER;
    }
}

int OSIReporter::UpdateOSIRoadMarkingsODR(roadmanager::RMObject *object, const std::vector<roadmanager::RepeatInstance> &instances)
{
    // Build and report one osi3::RoadMarking for the given marking, placed at a single object instance.
    // Outline (cornerReference) markings reuse the outline corner positions resolved once in
    // RMObject::GetRepeatInstances (so they follow the road curvature for cornerRoad and keep a fixed
    // shape for cornerLocal, consistent with the outline geometry and the viewer). Bounding box side
    // markings are placed in the object local frame and rigidly transformed to the instance.
    auto emit_marking = [&](const roadmanager::ObjectMarking *marking, unsigned int marking_index, const roadmanager::RepeatInstance &ri)
    {
        if (marking == nullptr)
        {
            return;
        }

        std::vector<std::array<double, 3>> points = ri.GetMarkingPoints(*marking);
        if (!marking->UsesOutline())
        {
            // OSI historically reports the opposite direction to the viewer.
            std::reverse(points.begin(), points.end());
        }

        if (points.size() < 2)
        {
            return;
        }

        osi3::RoadMarking *road_marking = obj_osi_internal.static_gt->add_road_marking();
        road_marking->mutable_id()->set_value(GetNewGlobalId());

        // Classification
        road_marking->mutable_classification()->set_type(osi3::RoadMarking_Classification_Type_TYPE_OTHER);
        road_marking->mutable_classification()->set_monochrome_color(ODRColor2OSIMarkingColor(marking->color_));

        // Source reference back to the OpenDRIVE object and marking index
        auto source_reference = road_marking->add_source_reference();
        source_reference->set_type(SOURCE_REF_TYPE_ODR);
        std::string id_str            = fmt::format("object_id:{}", object->GetId());
        std::string marking_index_str = fmt::format("marking_index:{}", marking_index);
        source_reference->add_identifier(id_str);
        source_reference->add_identifier(marking_index_str);

        // Compute centroid for the base position and report the polyline relative to it
        double cx = 0.0, cy = 0.0, cz = 0.0;
        for (const auto &p : points)
        {
            cx += p[0];
            cy += p[1];
            cz += p[2];
        }
        cx /= static_cast<double>(points.size());
        cy /= static_cast<double>(points.size());
        cz /= static_cast<double>(points.size());

        road_marking->mutable_base()->mutable_position()->set_x(cx);
        road_marking->mutable_base()->mutable_position()->set_y(cy);
        road_marking->mutable_base()->mutable_position()->set_z(cz);
        road_marking->mutable_base()->mutable_dimension()->set_width(marking->width_);

        for (const auto &p : points)
        {
            osi3::Vector2d *vec = road_marking->mutable_base()->add_base_polygon();
            vec->set_x(p[0] - cx);
            vec->set_y(p[1] - cy);
        }
    };

    // Replicate the markings for each resolved instance (single object, or one per repeat copy). The
    // instance placement and corner resolution are computed once in RoadManager so the viewer and OSI
    // stay in sync.
    for (const roadmanager::RepeatInstance &ri : instances)
    {
        for (unsigned int m = 0; m < object->GetNumberOfMarkings(); m++)
        {
            emit_marking(object->GetMarking(m), m, ri);
        }
    }

    return 0;
}

int OSIReporter::UpdateOSIStationaryObject(Object &obj)
{
    // First check if the object has already been created, in case we don't need to update it
    if (obj.GetOSIIndex() != ID_UNDEFINED)
    {
        return 0;
    }

    // Create OSI Stationary Object
    obj_osi_internal.sobj = obj_osi_internal.static_updated_gt->add_stationary_object();

    // Set OSI Stationary Object Mutable ID
    obj_osi_internal.sobj->mutable_id()->set_value(obj.g_id_);

    // Set OSI Stationary Object Type and Classification
    if (obj.GetType() == Object::Type::MISC_OBJECT)
    {
        if (obj.category_ == MiscObject::Category::NONE)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_UNKNOWN);
        }
        else if (obj.category_ == MiscObject::Category::POLE)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_POLE);
        }
        else if (obj.category_ == MiscObject::Category::TREE)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_TREE);
        }
        else if (obj.category_ == MiscObject::Category::VEGETATION)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_VEGETATION);
        }
        else if (obj.category_ == MiscObject::Category::BARRIER || obj.category_ == MiscObject::Category::RAILING)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_BARRIER);
        }
        else if (obj.category_ == MiscObject::Category::BUILDING)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_BUILDING);
        }
        else if (obj.category_ == MiscObject::Category::OBSTACLE || obj.category_ == MiscObject::Category::PARKINGSPACE ||
                 obj.category_ == MiscObject::Category::ROADMARK || obj.category_ == MiscObject::Category::PATCH ||
                 obj.category_ == MiscObject::Category::TRAFFICISLAND || obj.category_ == MiscObject::Category::CROSSWALK ||
                 obj.category_ == MiscObject::Category::STREETLAMP || obj.category_ == MiscObject::Category::GANTRY ||
                 obj.category_ == MiscObject::Category::SOUNDBARRIER || obj.category_ == MiscObject::Category::WIND)
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_OTHER);
        }
        else
        {
            obj_osi_internal.sobj->mutable_classification()->set_type(
                osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_UNKNOWN);

            LOG_WARN("OSIReporter::UpdateOSIStationaryObject -> Unsupported stationary object category {}", obj.category_);
        }
    }

    // Set OSI Stationary Object Boundingbox
    obj_osi_internal.sobj->mutable_base()->mutable_dimension()->set_height(obj.boundingbox_.dimensions_.height_);
    obj_osi_internal.sobj->mutable_base()->mutable_dimension()->set_width(obj.boundingbox_.dimensions_.width_);
    obj_osi_internal.sobj->mutable_base()->mutable_dimension()->set_length(obj.boundingbox_.dimensions_.length_);

    // Set 3D model file as OSI model reference
    obj_osi_internal.sobj->set_model_reference(obj.GetModel3DFullPath());

    // SOURCE REFERENCE
    auto source_reference = obj_osi_internal.sobj->add_source_reference();
    source_reference->set_type(SOURCE_REF_TYPE_OSC);
    source_reference->add_identifier("object_type:MiscObject");
    std::string obj_name = fmt::format("object_name:{}", obj.name_);
    source_reference->add_identifier(obj_name);
    std::string id_str = fmt::format("object_id:{}", obj.GetId());
    source_reference->add_identifier(id_str);

    // Add source reference if available in scenario
    if (!obj.GetSourceReference().empty())
    {
        for (const auto &ref : obj.GetSourceReference())
        {
            source_reference->add_identifier(ref);
        }
    }

    // Color
    if (!obj.GetColorStr().empty())
    {
        auto rgb = obj.GetColorRgb();
        obj_osi_internal.sobj->mutable_color_description()->mutable_rgb()->set_red(rgb.r);
        obj_osi_internal.sobj->mutable_color_description()->mutable_rgb()->set_green(rgb.g);
        obj_osi_internal.sobj->mutable_color_description()->mutable_rgb()->set_blue(rgb.b);
    }

    // Set OSI Stationary Object Position
    obj_osi_internal.sobj->mutable_base()->mutable_position()->set_x(obj.pos_.GetX() + obj.boundingbox_.center_.x_ * cos(obj.pos_.GetH()));
    obj_osi_internal.sobj->mutable_base()->mutable_position()->set_y(obj.pos_.GetY() + obj.boundingbox_.center_.x_ * sin(obj.pos_.GetH()));
    obj_osi_internal.sobj->mutable_base()->mutable_position()->set_z(obj.pos_.GetZ() + obj.boundingbox_.dimensions_.height_ / 2.0);

    // Set OSI Stationary Object Orientation
    obj_osi_internal.sobj->mutable_base()->mutable_orientation()->set_roll(GetAngleInIntervalMinusPIPlusPI(obj.pos_.GetR()));
    obj_osi_internal.sobj->mutable_base()->mutable_orientation()->set_pitch(GetAngleInIntervalMinusPIPlusPI(obj.pos_.GetP()));
    obj_osi_internal.sobj->mutable_base()->mutable_orientation()->set_yaw(GetAngleInIntervalMinusPIPlusPI(obj.pos_.GetH()));

    // Set outline for scenario MiscObjects, if available
    for (const auto &p : obj.outline_2d_)
    {
        osi3::Vector2d *vec = obj_osi_internal.sobj->mutable_base()->add_base_polygon();
        vec->set_x(p.x);
        vec->set_y(p.y);
    }

    obj.SetOSIIndex(static_cast<unsigned int>(obj_osi_internal.static_gt->stationary_object_size()));

    return 1;
}

int OSIReporter::UpdateOSIMovingObject(const Object &obj)
{
    // Create OSI Moving object
    obj_osi_internal.mobj = obj_osi_external.gt->add_moving_object();

    // Set OSI Moving Object Mutable ID
    obj_osi_internal.mobj->mutable_id()->set_value(obj.g_id_);

    // Set OSI Moving Object Type and Classification
    if (obj.GetType() == Object::Type::VEHICLE)
    {
        obj_osi_internal.mobj->set_type(osi3::MovingObject::Type::MovingObject_Type_TYPE_VEHICLE);

        switch (static_cast<Vehicle::Category>(obj.category_))
        {
            case Vehicle::Category::CAR:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_type(osi3::MovingObject_VehicleClassification::TYPE_MEDIUM_CAR);
                break;
            case Vehicle::Category::VAN:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_type(osi3::MovingObject_VehicleClassification::TYPE_DELIVERY_VAN);
                break;
            case Vehicle::Category::TRUCK:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_type(osi3::MovingObject_VehicleClassification::TYPE_HEAVY_TRUCK);
                break;
            case Vehicle::Category::SEMITRAILER:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_type(osi3::MovingObject_VehicleClassification::TYPE_SEMITRAILER);
                break;
            case Vehicle::Category::TRAILER:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_type(osi3::MovingObject_VehicleClassification::TYPE_TRAILER);
                break;
            case Vehicle::Category::BUS:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_type(osi3::MovingObject_VehicleClassification::TYPE_BUS);
                break;
            case Vehicle::Category::MOTORBIKE:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_type(osi3::MovingObject_VehicleClassification::TYPE_MOTORBIKE);
                break;
            case Vehicle::Category::BICYCLE:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_type(osi3::MovingObject_VehicleClassification::TYPE_BICYCLE);
                break;
            case Vehicle::Category::TRAIN:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_type(osi3::MovingObject_VehicleClassification::TYPE_TRAIN);
                break;
            case Vehicle::Category::TRAM:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_type(osi3::MovingObject_VehicleClassification::TYPE_DELIVERY_VAN);
                break;
            default:
                LOG_ERROR("OSIReporter::UpdateOSIMovingObject -> Unsupported moving object vehicle category: {} ({}). Set to UNKNOWN.",
                          obj.category_,
                          Vehicle::Category2String(obj.category_));
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_type(osi3::MovingObject_VehicleClassification::TYPE_UNKNOWN);
                break;
        }

        switch (static_cast<Object::Role>(obj.role_))
        {
            case Object::Role::NONE:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_role(osi3::MovingObject_VehicleClassification::ROLE_UNKNOWN);
                break;
            case Object::Role::AMBULANCE:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_role(osi3::MovingObject_VehicleClassification::ROLE_AMBULANCE);
                break;
            case Object::Role::CIVIL:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_role(osi3::MovingObject_VehicleClassification::ROLE_CIVIL);
                break;
            case Object::Role::FIRE:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_role(osi3::MovingObject_VehicleClassification::ROLE_FIRE);
                break;
            case Object::Role::MILITARY:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_role(osi3::MovingObject_VehicleClassification::ROLE_MILITARY);
                break;
            case Object::Role::POLICE:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_role(osi3::MovingObject_VehicleClassification::ROLE_POLICE);
                break;
            case Object::Role::PUBLIC_TRANSPORT:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_role(osi3::MovingObject_VehicleClassification::ROLE_PUBLIC_TRANSPORT);
                break;
            case Object::Role::ROAD_ASSISTANCE:
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_role(osi3::MovingObject_VehicleClassification::ROLE_ROAD_ASSISTANCE);
                break;
            default:
                LOG_ERROR("OSIReporter::UpdateOSIMovingObject -> Unsupported moving object vehicle role: {} ({}). Set classification UNKNOWN.",
                          obj.role_,
                          Vehicle::Role2String(obj.role_).c_str());
                obj_osi_internal.mobj->mutable_vehicle_classification()->set_role(osi3::MovingObject_VehicleClassification::ROLE_UNKNOWN);
                break;
        }
    }
    else if (obj.GetType() == Object::Type::PEDESTRIAN)
    {
        switch (static_cast<Pedestrian::Category>(obj.category_))
        {
            case Pedestrian::Category::PEDESTRIAN:
                obj_osi_internal.mobj->set_type(osi3::MovingObject::Type::MovingObject_Type_TYPE_PEDESTRIAN);
                break;
            case Pedestrian::Category::WHEELCHAIR:
                obj_osi_internal.mobj->set_type(osi3::MovingObject::Type::MovingObject_Type_TYPE_OTHER);
                break;
            case Pedestrian::Category::ANIMAL:
                obj_osi_internal.mobj->set_type(osi3::MovingObject::Type::MovingObject_Type_TYPE_ANIMAL);
                break;
            default:
                LOG_ERROR("OSIReporter::UpdateOSIMovingObject -> Unsupported moving object pedestrian category: {} ({}). Set type UNKNOWN.",
                          obj.category_,
                          Pedestrian::Category2String(obj.category_));
                obj_osi_internal.mobj->set_type(osi3::MovingObject::Type::MovingObject_Type_TYPE_UNKNOWN);
                break;
        }
    }
    else
    {
        LOG_ERROR("OSIReporter::UpdateOSIMovingObject -> Unsupported moving object type: {} ({}). Set UNKNOWN.",
                  obj.GetType(),
                  Object::Type2String(obj.GetType()));
        obj_osi_internal.mobj->set_type(osi3::MovingObject::Type::MovingObject_Type_TYPE_UNKNOWN);
    }

    // Update LightState
    id_t obj_id = static_cast<id_t>(obj.id_);
    if (obj.dirty_.Check(static_cast<uint64_t>(Object::DirtyBit::LIGHT_STATE)))
    {
        if (obj_id >= has_lightstate_action_.size())
        {
            has_lightstate_action_.resize(obj_id + 1, 0);
        }

        has_lightstate_action_[obj_id] = 1;
    }

    if (obj_id < has_lightstate_action_.size() && has_lightstate_action_[obj_id] == 1)
    {
        auto light_state     = obj_osi_internal.mobj->mutable_vehicle_classification()->mutable_light_state();
        auto indicator_state = osi3::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_OFF;

        for (size_t i = 0; i < static_cast<size_t>(Object::VehicleLightType::VEHICLE_LIGHT_SIZE); i++)
        {
            const Object::VehicleLightMode &light_mode = obj.vehLghtStsList[i].mode;

            if (light_mode == Object::VehicleLightMode::UNKNOWN)
            {
                continue;  // If mode not set, move to next light
            }

            const Object::VehicleLightType &light_type = obj.vehLghtStsList[i].type;

            switch (light_type)
            {
                case Object::VehicleLightType::DAYTIME_RUNNING_LIGHTS:
                    light_state->set_head_light(GetGenericLightMode(light_mode));
                    break;
                case Object::VehicleLightType::LOW_BEAM:
                    if (obj.vehLghtStsList[static_cast<size_t>(Object::VehicleLightType::DAYTIME_RUNNING_LIGHTS)].mode ==
                            Object::VehicleLightMode::ON ||
                        obj.vehLghtStsList[static_cast<size_t>(Object::VehicleLightType::DAYTIME_RUNNING_LIGHTS)].mode ==
                            Object::VehicleLightMode::FLASHING)
                    {
                        break;
                    }
                    light_state->set_head_light(GetGenericLightMode(light_mode));
                    break;
                case Object::VehicleLightType::HIGH_BEAM:
                    light_state->set_high_beam(GetGenericLightMode(light_mode));
                    break;
                case Object::VehicleLightType::FOG_LIGHTS:
                    light_state->set_front_fog_light(GetGenericLightMode(light_mode));
                    light_state->set_rear_fog_light(GetGenericLightMode(light_mode));
                    break;
                case Object::VehicleLightType::FOG_LIGHTS_FRONT:
                    light_state->set_front_fog_light(GetGenericLightMode(light_mode));
                    break;
                case Object::VehicleLightType::FOG_LIGHTS_REAR:
                    light_state->set_rear_fog_light(GetGenericLightMode(light_mode));
                    break;
                case Object::VehicleLightType::BRAKE_LIGHTS:
                    light_state->set_brake_light_state(GetBrakeLightMode(light_mode, obj.vehLghtStsList[i].luminousIntensity));
                    break;
                case Object::VehicleLightType::WARNING_LIGHTS:
                    if (light_mode != Object::VehicleLightMode::OFF)
                    {
                        indicator_state = GetIndicatorLightMode(light_mode, light_type);
                    }
                    break;
                case Object::VehicleLightType::INDICATOR_LEFT:
                    if (indicator_state != osi3::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_WARNING)
                    {
                        auto mode = GetIndicatorLightMode(light_mode, light_type);
                        if (mode != osi3::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_OFF)
                        {
                            indicator_state = mode;
                        }
                    }
                    break;
                case Object::VehicleLightType::INDICATOR_RIGHT:
                    if (indicator_state != osi3::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_WARNING)
                    {
                        auto mode = GetIndicatorLightMode(light_mode, light_type);
                        if (mode != osi3::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_OFF)
                        {
                            indicator_state = mode;
                        }
                    }
                    break;
                case Object::VehicleLightType::REVERSING_LIGHTS:
                    light_state->set_reversing_light(GetGenericLightMode(light_mode));
                    break;
                case Object::VehicleLightType::TAIL_LIGHTS:
                    // supported in OSI 3.8
                    break;
                case Object::VehicleLightType::LICENSE_PLATE_ILLUMINATION:
                    light_state->set_license_plate_illumination_rear(GetGenericLightMode(light_mode));
                    break;
                case Object::VehicleLightType::SPECIAL_PURPOSE_LIGHTS:
                {
                    const auto &role = static_cast<Object::Role>(obj.role_);
                    if (role == Object::Role::AMBULANCE || role == Object::Role::POLICE || role == Object::Role::FIRE)
                    {
                        light_state->set_emergency_vehicle_illumination(GetSpecialPurposeLightMode(light_mode, role));
                    }
                    else
                    {
                        light_state->set_service_vehicle_illumination(GetServiceVehicleLightMode(light_mode));
                    }
                    break;
                }
                default:
                    break;
            }
        }

        light_state->set_indicator_state(indicator_state);
    }

    // Set OSI Moving Object Control Type
    obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_driver_id()->set_value(
        static_cast<uint64_t>(obj.GetControllerTypeActiveOnDomain(ControlDomains::DOMAIN_LONG)));

    // Set OSI Moving Object Boundingbox
    // + 0.0 to avoid -0.0
    obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_bbcenter_to_rear()->set_x(-obj.boundingbox_.center_.x_ + 0.0);
    obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_bbcenter_to_rear()->set_y(-obj.boundingbox_.center_.y_ + 0.0);
    obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_bbcenter_to_rear()->set_z(obj.rear_axle_.positionZ -
                                                                                           static_cast<double>(obj.boundingbox_.center_.z_) + 0.0);
    obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_bbcenter_to_front()->set_x(obj.front_axle_.positionX -
                                                                                            static_cast<double>(obj.boundingbox_.center_.x_) + 0.0);
    obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_bbcenter_to_front()->set_y(-obj.boundingbox_.center_.y_ + 0.0);
    obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_bbcenter_to_front()->set_z(obj.front_axle_.positionZ -
                                                                                            static_cast<double>(obj.boundingbox_.center_.z_) + 0.0);
    obj_osi_internal.mobj->mutable_base()->mutable_dimension()->set_height(obj.boundingbox_.dimensions_.height_);
    obj_osi_internal.mobj->mutable_base()->mutable_dimension()->set_width(obj.boundingbox_.dimensions_.width_);
    obj_osi_internal.mobj->mutable_base()->mutable_dimension()->set_length(obj.boundingbox_.dimensions_.length_);

    // OSI XYZ is center of BB, have been calculated in SetOsiXYZ
    obj_osi_internal.mobj->mutable_base()->mutable_position()->set_x(obj.pos_.GetOsiX());
    obj_osi_internal.mobj->mutable_base()->mutable_position()->set_y(obj.pos_.GetOsiY());
    obj_osi_internal.mobj->mutable_base()->mutable_position()->set_z(obj.pos_.GetOsiZ());

    // Set OSI Moving Object Orientation
    obj_osi_internal.mobj->mutable_base()->mutable_orientation()->set_roll(GetAngleInIntervalMinusPIPlusPI(obj.pos_.GetR()));
    obj_osi_internal.mobj->mutable_base()->mutable_orientation()->set_pitch(GetAngleInIntervalMinusPIPlusPI(obj.pos_.GetP()));
    obj_osi_internal.mobj->mutable_base()->mutable_orientation()->set_yaw(GetAngleInIntervalMinusPIPlusPI(obj.pos_.GetH()));
    obj_osi_internal.mobj->mutable_base()->mutable_orientation_rate()->set_yaw(obj.pos_.GetHRate());
    obj_osi_internal.mobj->mutable_base()->mutable_orientation_rate()->set_pitch(obj.pos_.GetPRate());
    obj_osi_internal.mobj->mutable_base()->mutable_orientation_rate()->set_roll(obj.pos_.GetRRate());
    obj_osi_internal.mobj->mutable_base()->mutable_orientation_acceleration()->set_yaw(obj.pos_.GetHAcc());
    obj_osi_internal.mobj->mutable_base()->mutable_orientation_acceleration()->set_pitch(obj.pos_.GetPAcc());
    obj_osi_internal.mobj->mutable_base()->mutable_orientation_acceleration()->set_roll(obj.pos_.GetRAcc());

    // Set OSI Moving Object Velocity
    obj_osi_internal.mobj->mutable_base()->mutable_velocity()->set_x(obj.pos_.GetVelX());
    obj_osi_internal.mobj->mutable_base()->mutable_velocity()->set_y(obj.pos_.GetVelY());
    obj_osi_internal.mobj->mutable_base()->mutable_velocity()->set_z(obj.pos_.GetVelZ());

    // Set OSI Moving Object Acceleration
    obj_osi_internal.mobj->mutable_base()->mutable_acceleration()->set_x(obj.pos_.GetAccX());
    obj_osi_internal.mobj->mutable_base()->mutable_acceleration()->set_y(obj.pos_.GetAccY());
    obj_osi_internal.mobj->mutable_base()->mutable_acceleration()->set_z(obj.pos_.GetAccZ());

    // Set ego lane
    obj_osi_internal.mobj->add_assigned_lane_id()->set_value(obj.pos_.GetLaneGlobalId());

    // simplified wheel info, set nr wheels based on object type
    // can be improved by considering axels and actual wheel configuration

    if (obj.GetType() == Object::Type::VEHICLE)
    {
        // Set some data for each wheel
        const Vehicle &vehicle = static_cast<const Vehicle &>(obj);

        for (unsigned int i = 0; i < vehicle.GetWheelData().size(); i++)
        {
            const WheelData &wd = vehicle.GetWheelData()[i];

            if (wd.axle > -1)
            {
                // create wheel data message
                int ii = static_cast<int>(i);
                obj_osi_internal.mobj->mutable_vehicle_attributes()->add_wheel_data();
                obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_wheel_data(ii)->mutable_position()->set_x(
                    wd.x - static_cast<double>(obj.boundingbox_.center_.x_));
                obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_wheel_data(ii)->mutable_position()->set_y(
                    wd.y - static_cast<double>(obj.boundingbox_.center_.y_));
                obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_wheel_data(ii)->mutable_position()->set_z(
                    wd.z - static_cast<double>(obj.boundingbox_.center_.z_));
                obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_wheel_data(ii)->mutable_orientation()->set_yaw(wd.h);
                obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_wheel_data(ii)->mutable_orientation()->set_pitch(wd.p);
                obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_wheel_data(ii)->set_friction_coefficient(wd.friction_coefficient);
                obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_wheel_data(ii)->set_axle(static_cast<unsigned int>(wd.axle));
                obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_wheel_data(ii)->set_index(
                    static_cast<unsigned int>(wd.index));  // Index along axis
                obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_wheel_data(ii)->set_wheel_radius(wd.wheel_radius);
                obj_osi_internal.mobj->mutable_vehicle_attributes()->mutable_wheel_data(ii)->set_rotation_rate(wd.rotation_rate);
                obj_osi_internal.mobj->mutable_vehicle_attributes()->set_number_wheels(static_cast<unsigned int>(vehicle.GetWheelData().size()));
            }
        }
    }

    UpdateOSIPedestrianBones(obj, obj_osi_internal.mobj);

    // Set 3D model file as OSI model reference
    obj_osi_internal.mobj->set_model_reference(obj.GetModel3DFullPath());

    // SOURCE REFERENCE
    auto source_reference = obj_osi_internal.mobj->add_source_reference();
    source_reference->set_type(SOURCE_REF_TYPE_OSC);

    // Set source reference if available
    if (!obj.GetSourceReference().empty())
    {
        for (const auto &ref : obj.GetSourceReference())
        {
            source_reference->add_identifier(ref);
        }
    }

    // Color
    if (!obj.GetColorStr().empty())
    {
        auto rgb = obj.GetColorRgb();
        obj_osi_internal.mobj->mutable_color_description()->mutable_rgb()->set_red(rgb.r);
        obj_osi_internal.mobj->mutable_color_description()->mutable_rgb()->set_green(rgb.g);
        obj_osi_internal.mobj->mutable_color_description()->mutable_rgb()->set_blue(rgb.b);
    }

    auto *odr = roadmanager::Position::GetOpenDrive();
    if (odr != nullptr)
    {
        double lat = 0.0;
        double lon = 0.0;
        double x   = obj.pos_.GetX();
        double y   = obj.pos_.GetY();

        const auto &geo_offset = odr->GetGeoOffset();
        RotateVec2D(x, y, -geo_offset.hdg_, x, y);
        x -= geo_offset.x_;
        y -= geo_offset.y_;

        if (odr->CartesianToGeoPosition(x, y, lat, lon))
        {
            char buf[48];
            int  len = snprintf(buf, sizeof(buf), "geo_pos:%.6f,%.6f", lat, lon);
            if (obj_osi_internal.mobj->source_reference_size() == 0)
            {
                obj_osi_internal.mobj->add_source_reference();
            }
            obj_osi_internal.mobj->mutable_source_reference(0)->add_identifier(buf, static_cast<size_t>(len));
        }
    }

    // Set outline if available
    for (const auto &p : obj.outline_2d_)
    {
        osi3::Vector2d *vec = obj_osi_internal.mobj->mutable_base()->add_base_polygon();
        vec->set_x(p.x);
        vec->set_y(p.y);
    }

    return 0;
}

osi3::MovingObject_VehicleClassification_LightState_GenericLightState OSIReporter::GetServiceVehicleLightMode(
    const Object::VehicleLightMode &mode) const
{
    switch (mode)
    {
        case Object::VehicleLightMode::OFF:
            return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_OFF;
        case Object::VehicleLightMode::FLASHING:
            return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_FLASHING_AMBER;
        case Object::VehicleLightMode::ON:
            return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_ON;
        default:
            return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_OTHER;
    }
}

osi3::MovingObject_VehicleClassification_LightState_GenericLightState OSIReporter::GetSpecialPurposeLightMode(const Object::VehicleLightMode &mode,
                                                                                                              const Object::Role &role) const
{
    switch (mode)
    {
        case Object::VehicleLightMode::OFF:
            return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_OFF;
        case Object::VehicleLightMode::FLASHING:
            if (role == Object::Role::AMBULANCE || role == Object::Role::POLICE)
            {
                return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_FLASHING_BLUE;
            }
            else if (role == Object::Role::FIRE)
            {
                return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_FLASHING_BLUE_AND_RED;
            }
            else
            {
                return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_ON;
            }
            break;
        case Object::VehicleLightMode::ON:
            return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_ON;
        default:
            return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_OTHER;
    }
}

osi3::MovingObject_VehicleClassification_LightState_BrakeLightState OSIReporter::GetBrakeLightMode(const Object::VehicleLightMode &mode,
                                                                                                   const double                   &luminousity) const
{
    switch (mode)
    {
        case Object::VehicleLightMode::OFF:
            return osi3::MovingObject_VehicleClassification_LightState::BRAKE_LIGHT_STATE_OFF;
        case Object::VehicleLightMode::FLASHING:
        case Object::VehicleLightMode::ON:
            return (luminousity > 6000.0 + SMALL_NUMBER) ? osi3::MovingObject_VehicleClassification_LightState::BRAKE_LIGHT_STATE_STRONG
                                                         : osi3::MovingObject_VehicleClassification_LightState::BRAKE_LIGHT_STATE_NORMAL;
        default:
            return osi3::MovingObject_VehicleClassification_LightState::BRAKE_LIGHT_STATE_OTHER;
    }
}

osi3::MovingObject_VehicleClassification_LightState_IndicatorState OSIReporter::GetIndicatorLightMode(const Object::VehicleLightMode &mode,
                                                                                                      const Object::VehicleLightType &type) const
{
    switch (mode)
    {
        case Object::VehicleLightMode::OFF:
            return osi3::MovingObject_VehicleClassification_LightState::INDICATOR_STATE_OFF;
        case Object::VehicleLightMode::FLASHING:
        case Object::VehicleLightMode::ON:
            if (type == Object::VehicleLightType::INDICATOR_LEFT)
            {
                return osi3::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_LEFT;
            }
            else if (type == Object::VehicleLightType::INDICATOR_RIGHT)
            {
                return osi3::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_RIGHT;
            }
            else if (type == Object::VehicleLightType::WARNING_LIGHTS)
            {
                return osi3::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_WARNING;
            }
            else
            {
                LOG_WARN("OSIReporter: Indicator type neither left/right/warning, setting other");
                return osi3::MovingObject_VehicleClassification_LightState::INDICATOR_STATE_OTHER;
            }
        default:
            return osi3::MovingObject_VehicleClassification_LightState::INDICATOR_STATE_OTHER;
    }
}

osi3::StationaryObject_Classification_Type OSIReporter::GetOSIStationaryObjectTypeFromString(std::string type)
{
    std::string name = type;
    std::transform(name.begin(), name.end(), name.begin(), [](char c) { return static_cast<char>(std::toupper(static_cast<unsigned char>(c))); });

    if (name.rfind("TYPE_", 0) != 0)
    {
        name = "TYPE_" + name;
    }

    // Match against the OSI enum value names, e.g. "TYPE_BARRIER"
    const google::protobuf::EnumValueDescriptor *value = osi3::StationaryObject_Classification_Type_descriptor()->FindValueByName(name);

    if (value == nullptr)
    {
        return osi3::StationaryObject_Classification_Type::StationaryObject_Classification_Type_TYPE_UNKNOWN;
    }

    return static_cast<osi3::StationaryObject_Classification_Type>(value->number());
}

osi3::MovingObject_VehicleClassification_LightState_GenericLightState OSIReporter::GetGenericLightMode(const Object::VehicleLightMode &mode) const
{
    switch (mode)
    {
        case Object::VehicleLightMode::OFF:
            return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_OFF;
        case Object::VehicleLightMode::FLASHING:
        case Object::VehicleLightMode::ON:
            return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_ON;
        default:
            return osi3::MovingObject_VehicleClassification_LightState::GENERIC_LIGHT_STATE_OTHER;
    }
}

int OSIReporter::UpdateOSIIntersection()
{
    // NOTE: for free_lane_boundary this algoritm will only work for open drive solid roadmarks in the junction (or atleast the outest driving lane's
    // roadmark)

    // tolerance to check if points are close or not
    double tolerance = 0.01;

    typedef struct
    {
        id_t                    road_id;
        double                  length;
        idx_t                   g_id;
        roadmanager::OSIPoints *osipoints;
    } LaneLengthStruct;

    roadmanager::Junction         *junction;
    roadmanager::Connection       *connection;
    roadmanager::JunctionLaneLink *junctionlanelink;
    roadmanager::Road             *incomming_road;
    roadmanager::Road             *outgoing_road;
    roadmanager::Road             *connecting_road;
    roadmanager::ContactPointType  contactpoint;
    roadmanager::RoadLink         *roadlink          = 0;
    LaneLengthStruct               left_lane_struct  = {0, 0.0, 0, nullptr};
    LaneLengthStruct               right_lane_struct = {0, 0.0, 0, nullptr};
    // s values to know where on the road to check for the lanes
    double incomming_s_value;
    double outgoing_s_value;
    double connecting_outgoing_s_value;

    // value for the linktype for the connecting road and the outgoing road
    roadmanager::LinkType connecting_road_link_type = roadmanager::LinkType::NONE;
    // value for the linktype for the incomming road and the connecting road
    roadmanager::LinkType incomming_road_link_type = roadmanager::LinkType::NONE;
    // some values used for fixing free lane boundary
    double                  length;
    bool                    new_connecting_road;
    idx_t                   g_id;
    roadmanager::OSIPoints *osipoints;

    static roadmanager::OpenDrive *opendrive = roadmanager::Position::GetOpenDrive();
    osi3::Lane                    *osi_lane  = nullptr;
    for (unsigned int i = 0; i < opendrive->GetNumOfJunctions(); i++)
    {
        // add check if it is an intersection or an highway exit/entry
        junction = opendrive->GetJunctionByIdx(i);

        if (junction->GetType() == roadmanager::Junction::JunctionType::DIRECT)
        {
            // resolve direct junction connections
            for (auto &c : junction->GetConnections())
            {
                roadmanager::Road        *road_in          = c->GetIncomingRoad();
                roadmanager::Road        *road_out         = c->GetConnectingRoad();
                roadmanager::LaneSection *lane_section_in  = road_in->GetLaneSectionByIdx(road_in->GetNumberOfLaneSections() - 1);
                roadmanager::LaneSection *lane_section_out = road_out->GetLaneSectionByIdx(0);
                for (unsigned int l = 0; l < c->GetNumberOfLaneLinks(); l++)
                {
                    roadmanager::JunctionLaneLink *ll             = c->GetLaneLink(l);
                    int                            from_lane_id   = ll->from_;
                    int                            to_lane_id     = ll->to_;
                    idx_t                          from_global_id = lane_section_in->GetLaneGlobalIdById(from_lane_id);
                    idx_t                          to_global_id   = lane_section_out->GetLaneGlobalIdById(to_lane_id);

                    // locate outgoing lane and register incoming lane
                    for (unsigned int jj = 0; jj < obj_osi_internal.ln.size(); jj++)
                    {
                        if (obj_osi_internal.ln[jj]->mutable_id()->value() == to_global_id)
                        {
                            osi_lane                                            = obj_osi_internal.ln[jj];
                            osi3::Lane_Classification_LanePairing *lane_pairing = nullptr;

                            if (osi_lane->mutable_classification()->mutable_lane_pairing()->size() == 0)
                            {
                                // create lane pairing element to add first connection to one of the ends
                                lane_pairing = osi_lane->mutable_classification()->add_lane_pairing();
                            }
                            else
                            {
                                if (osi_lane->mutable_classification()->mutable_lane_pairing()->size() > 1)
                                {
                                    LOG_ERROR("Unexpected lane pairing size for osi lane {}", to_global_id);
                                }
                                // reuse existing lane pairing element to add connection for the other end
                                lane_pairing = osi_lane->mutable_classification()->mutable_lane_pairing(0);
                            }

                            // all connections are mutual, i.e. any incoming->outgoing pair exists twice, one for each direction.
                            // Hence, register only one way here. Register if for the to-lane, since that direction is known.
                            if (c->GetContactPoint() == roadmanager::ContactPointType::CONTACT_POINT_END)
                            {
                                lane_pairing->mutable_successor_lane_id()->set_value(from_global_id);
                            }
                            else if (c->GetContactPoint() == roadmanager::ContactPointType::CONTACT_POINT_START)
                            {
                                lane_pairing->mutable_antecessor_lane_id()->set_value(from_global_id);
                            }
                            else
                            {
                                LOG_ERROR("Unexpected direct junction lane link contact point (junction {})", junction->GetId());
                            }
                            break;
                        }
                    }
                }
            }
        }
        else if (junction->IsOsiIntersection())
        {
            // genereric data for the junction
            osi_lane = obj_osi_internal.static_gt->add_lane();
            osi_lane->mutable_id()->set_value(junction->GetGlobalId());
            osi_lane->mutable_classification()->set_type(osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_INTERSECTION);
            std::vector<LaneLengthStruct> left_lane_lengths;
            std::vector<LaneLengthStruct> right_lane_lengths;
            std::vector<LaneLengthStruct> lane_lengths;
            std::vector<LaneLengthStruct> tmp_lane_lengths;
            std::set<id_t>                connected_roads;
            // check all connections in the junction
            for (unsigned int j = 0; j < junction->GetNumberOfConnections(); j++)
            {
                connection          = junction->GetConnectionByIdx(j);
                incomming_road      = connection->GetIncomingRoad();
                connecting_road     = connection->GetConnectingRoad();
                new_connecting_road = true;

                if (incomming_road == nullptr)
                {
                    LOG_WARN("WARNING: Can't find incoming road to intersection, can't establish an OSI intersection");
                    return -1;
                }

                if (connecting_road == nullptr)
                {
                    LOG_WARN("WARNING: Can't find connectiong road in intersection, can't establish an OSI intersection");
                    return -1;
                }

                // check if the connecting road has been used before
                for (unsigned int l = 0; l < lane_lengths.size(); l++)
                {
                    if (lane_lengths[l].road_id == connecting_road->GetId())
                    {
                        new_connecting_road = false;
                    }
                }

                for (unsigned int l = 0; l < left_lane_lengths.size(); l++)
                {
                    if (left_lane_lengths[l].road_id == connecting_road->GetId())
                    {
                        new_connecting_road = false;
                    }
                }

                // get needed info about the incomming road
                if (incomming_road->GetLink(roadmanager::LinkType::SUCCESSOR) != 0 &&
                    incomming_road->GetLink(roadmanager::LinkType::SUCCESSOR)->GetElementId() == connecting_road->GetJunction())
                {
                    // junction is a successor (at the end of) the incomming road
                    incomming_s_value        = incomming_road->GetLength();
                    incomming_road_link_type = roadmanager::LinkType::SUCCESSOR;
                }
                else if (incomming_road->GetLink(roadmanager::LinkType::PREDECESSOR) != 0 &&
                         incomming_road->GetLink(roadmanager::LinkType::PREDECESSOR)->GetElementId() == connecting_road->GetJunction())
                {
                    // junction is a predecessor (at the start of) the incomming road
                    incomming_s_value        = 0;
                    incomming_road_link_type = roadmanager::LinkType::PREDECESSOR;
                }
                else
                {
                    // junction is not directly linked to the incomming road
                    LOG_WARN("Unexpected: Junction {} is not directly linked to the incomming road {}", junction->GetId(), incomming_road->GetId());
                    continue;
                }

                // Get info about the connecting road, and to get the correct outgoing road - at the other end from incoming road
                contactpoint = connection->GetContactPoint();  // Contact point on the connectingRoad (at the connection to the incoming road)
                if (contactpoint == roadmanager::ContactPointType::CONTACT_POINT_START)
                {
                    connecting_road_link_type   = roadmanager::LinkType::SUCCESSOR;
                    roadlink                    = connecting_road->GetLink(connecting_road_link_type);
                    connecting_outgoing_s_value = connecting_road->GetLength();
                }
                else if (contactpoint == roadmanager::ContactPointType::CONTACT_POINT_END)
                {
                    connecting_road_link_type   = roadmanager::LinkType::PREDECESSOR;
                    roadlink                    = connecting_road->GetLink(connecting_road_link_type);
                    connecting_outgoing_s_value = 0;
                }
                else
                {
                    LOG_WARN("WARNING: Unknown connection detected, can't establish outgoing connection in OSI junction");
                    return -1;
                }

                if (roadlink == nullptr)
                {
                    LOG_WARN("Failed to resolve {} link of connected road id {} with incoming road id {}",
                             roadmanager::OpenDrive::LinkType2Str(connecting_road_link_type),
                             connecting_road->GetId(),
                             incomming_road->GetId());
                    continue;
                }

                if (roadlink->GetElementType() == roadmanager::RoadLink::ElementType::ELEMENT_TYPE_JUNCTION)
                {
                    LOG_WARN("Failed to resolve outgoing road of connecting road {} from incoming road id {}, link is a junction - not yet supported",
                             connecting_road->GetId(),
                             incomming_road->GetId());
                    continue;
                }
                outgoing_road = opendrive->GetRoadById(roadlink->GetElementId());
                connected_roads.insert(incomming_road->GetId());
                connected_roads.insert(outgoing_road->GetId());
                // Get neccesary info about the outgoing road
                if (outgoing_road->GetLink(roadmanager::LinkType::SUCCESSOR) != 0)
                {
                    if (outgoing_road->GetLink(roadmanager::LinkType::SUCCESSOR)->GetElementId() == connecting_road->GetJunction())
                    {
                        outgoing_s_value = outgoing_road->GetLength();
                    }
                    else
                    {
                        outgoing_s_value = 0;
                    }
                }
                else
                {
                    outgoing_s_value = 0;
                }

                if (new_connecting_road)
                {
                    left_lane_struct.road_id  = connecting_road->GetId();
                    left_lane_struct.length   = LARGE_NUMBER;
                    right_lane_struct.road_id = connecting_road->GetId();
                    right_lane_struct.length  = LARGE_NUMBER;

                    for (int l_id = 1; static_cast<unsigned int>(l_id) <= connecting_road->GetLaneSectionByS(0, 0)->GetNUmberOfLanesRight(); l_id++)
                    {
                        if (connecting_road->GetLaneSectionByS(0, 0)->GetLaneById(-l_id)->IsDriving())
                        {
                            // check if an roadmark exist or use a laneboundary
                            // NOTE: assumes only simple lines in an intersection
                            if (connecting_road->GetLaneSectionByS(0, 0)->GetLaneById(-l_id)->GetLaneBoundaryGlobalId() != ID_UNDEFINED)
                            {
                                osipoints = connecting_road->GetLaneSectionByS(0, 0)->GetLaneById(-l_id)->GetLaneBoundary()->GetOSIPoints();
                                length    = osipoints->GetLength();
                                g_id      = connecting_road->GetLaneSectionByS(0, 0)->GetLaneById(-l_id)->GetLaneBoundary()->GetGlobalId();
                            }
                            else
                            {
                                osipoints = connecting_road->GetLaneSectionByS(0, 0)
                                                ->GetLaneById(-l_id)
                                                ->GetLaneRoadMarkByIdx(0)
                                                ->GetLaneRoadMarkTypeByIdx(0)
                                                ->GetLaneRoadMarkTypeLineByIdx(0)
                                                ->GetOSIPoints();
                                length = connecting_road->GetLaneSectionByS(0, 0)
                                             ->GetLaneById(-l_id)
                                             ->GetLaneRoadMarkByIdx(0)
                                             ->GetLaneRoadMarkTypeByIdx(0)
                                             ->GetLaneRoadMarkTypeLineByIdx(0)
                                             ->GetOSIPoints()
                                             ->GetLength();
                                g_id = connecting_road->GetLaneSectionByS(0, 0)
                                           ->GetLaneById(-l_id)
                                           ->GetLaneRoadMarkByIdx(0)
                                           ->GetLaneRoadMarkTypeByIdx(0)
                                           ->GetLaneRoadMarkTypeLineByIdx(0)
                                           ->GetGlobalId();
                            }
                            if ((right_lane_struct.length > length) || (fabs(right_lane_struct.length - length) < tolerance))
                            {
                                right_lane_struct.length    = length;
                                right_lane_struct.g_id      = g_id;
                                right_lane_struct.osipoints = osipoints;
                            }
                        }
                    }
                    for (int l_id = 1; static_cast<unsigned int>(l_id) <= connecting_road->GetLaneSectionByS(0, 0)->GetNUmberOfLanesLeft(); l_id++)
                    {
                        if (connecting_road->GetLaneSectionByS(0)->GetLaneById(l_id)->IsDriving())
                        {
                            if (connecting_road->GetLaneSectionByS(0, 0)->GetLaneById(l_id)->GetLaneBoundaryGlobalId() != ID_UNDEFINED)
                            {
                                osipoints = connecting_road->GetLaneSectionByS(0, 0)->GetLaneById(l_id)->GetLaneBoundary()->GetOSIPoints();
                                length = connecting_road->GetLaneSectionByS(0, 0)->GetLaneById(l_id)->GetLaneBoundary()->GetOSIPoints()->GetLength();
                                g_id   = connecting_road->GetLaneSectionByS(0, 0)->GetLaneById(l_id)->GetLaneBoundary()->GetGlobalId();
                            }
                            else
                            {
                                osipoints = connecting_road->GetLaneSectionByS(0, 0)
                                                ->GetLaneById(l_id)
                                                ->GetLaneRoadMarkByIdx(0)
                                                ->GetLaneRoadMarkTypeByIdx(0)
                                                ->GetLaneRoadMarkTypeLineByIdx(0)
                                                ->GetOSIPoints();
                                length = connecting_road->GetLaneSectionByS(0, 0)
                                             ->GetLaneById(l_id)
                                             ->GetLaneRoadMarkByIdx(0)
                                             ->GetLaneRoadMarkTypeByIdx(0)
                                             ->GetLaneRoadMarkTypeLineByIdx(0)
                                             ->GetOSIPoints()
                                             ->GetLength();
                                g_id = connecting_road->GetLaneSectionByS(0, 0)
                                           ->GetLaneById(l_id)
                                           ->GetLaneRoadMarkByIdx(0)
                                           ->GetLaneRoadMarkTypeByIdx(0)
                                           ->GetLaneRoadMarkTypeLineByIdx(0)
                                           ->GetGlobalId();
                            }
                            if ((left_lane_struct.length > length) || (fabs(right_lane_struct.length - length) < tolerance))
                            {
                                left_lane_struct.length    = length;
                                left_lane_struct.g_id      = g_id;
                                left_lane_struct.osipoints = osipoints;
                            }
                        }
                    }
                    if (fabs(left_lane_struct.length - right_lane_struct.length) < SMALL_NUMBER)
                    {
                        left_lane_lengths.push_back(left_lane_struct);
                        right_lane_lengths.push_back(right_lane_struct);
                    }
                    else
                    {
                        if (left_lane_struct.length < right_lane_struct.length)
                        {
                            lane_lengths.push_back(left_lane_struct);
                        }
                        else
                        {
                            lane_lengths.push_back(right_lane_struct);
                        }
                    }
                }
                bool right_hand_traffic = (incomming_road->GetRule() == roadmanager::Road::RoadRule::RIGHT_HAND_TRAFFIC ||
                                           connecting_road->GetRule() == roadmanager::Road::RoadRule::RIGHT_HAND_TRAFFIC);
                // create all lane parings for the junction
                for (unsigned int l = 0; l < connection->GetNumberOfLaneLinks(); l++)
                {
                    junctionlanelink = connection->GetLaneLink(l);
                    // check if the connecting road has been checked before, otherwise get the shortest laneboundary

                    // TODO: will only work for right hand traffic right now
                    if ((((incomming_road_link_type == roadmanager::LinkType::SUCCESSOR && junctionlanelink->from_ < 0) ||
                          (incomming_road_link_type == roadmanager::LinkType::PREDECESSOR && junctionlanelink->from_ > 0)) &&
                         incomming_road->GetDrivingLaneById(incomming_s_value, junctionlanelink->from_) != 0 && right_hand_traffic) ||
                        (((incomming_road_link_type == roadmanager::LinkType::SUCCESSOR && junctionlanelink->from_ > 0) ||
                          (incomming_road_link_type == roadmanager::LinkType::PREDECESSOR && junctionlanelink->from_ < 0)) &&
                         incomming_road->GetDrivingLaneById(incomming_s_value, junctionlanelink->to_) != 0 && !right_hand_traffic))
                    {
                        osi3::Lane_Classification_LanePairing *laneparing = osi_lane->mutable_classification()->add_lane_pairing();
                        laneparing->mutable_antecessor_lane_id()->set_value(
                            incomming_road->GetDrivingLaneById(incomming_s_value, junctionlanelink->from_)->GetGlobalId());

                        roadmanager::Lane *lane = connecting_road->GetDrivingLaneById(connecting_outgoing_s_value, junctionlanelink->to_);
                        if (!lane)
                        {
                            LOG_ERROR("Connecting road {} incoming road {} failed get lane by id {}",
                                      connecting_road->GetId(),
                                      connection->GetIncomingRoad()->GetId(),
                                      junctionlanelink->to_);
                            continue;
                        }

                        roadmanager::LaneLink *lane_link = lane->GetLink(connecting_road_link_type);
                        if (!lane_link)
                        {
                            LOG_ERROR("Connecting road {} incoming road {} failed get lane by id {}, missing link: maybe vanishing lane?",
                                      connecting_road->GetId(),
                                      connection->GetIncomingRoad()->GetId(),
                                      junctionlanelink->to_);
                            continue;
                        }

                        roadmanager::Lane *successor_lane = outgoing_road->GetDrivingLaneById(outgoing_s_value, lane_link->GetId());
                        if (!successor_lane)
                        {
                            LOG_ERROR("Outgoing road {} incoming road {} failed get lane by id {}",
                                      outgoing_road->GetId(),
                                      connection->GetIncomingRoad()->GetId(),
                                      lane_link->GetId());
                            continue;
                        }

                        laneparing->mutable_successor_lane_id()->set_value(successor_lane->GetGlobalId());
                    }
                }
            }
            // sort the correct free-boundaries
            for (unsigned int j = 0; j < left_lane_lengths.size(); j++)
            {
                bool keep_right = true;
                bool keep_left  = true;
                for (unsigned int k = 0; k < lane_lengths.size(); k++)
                {
                    int same_left = roadmanager::CheckOverlapingOSIPoints(left_lane_lengths[j].osipoints, lane_lengths[k].osipoints, tolerance);
                    if (same_left < 0)
                    {
                        LOG_DEBUG(
                            "CheckOverlapingOSIPoints() -> left_lane_lengths road_id {} length {}, lane_lengths road_id {} length {}",
                            left_lane_lengths[j].road_id,
                            left_lane_lengths[j].osipoints == nullptr ? -1 : static_cast<int>(left_lane_lengths[j].osipoints->GetNumOfOSIPoints()),
                            lane_lengths[k].road_id,
                            lane_lengths[k].osipoints == nullptr ? -1 : static_cast<int>(lane_lengths[k].osipoints->GetNumOfOSIPoints()));
                    }
                    if (same_left > 0)
                    {
                        keep_left = false;
                    }
                    int same_right = roadmanager::CheckOverlapingOSIPoints(right_lane_lengths[j].osipoints, lane_lengths[k].osipoints, tolerance);
                    if (same_right < 0)
                    {
                        LOG_DEBUG(
                            "CheckOverlapingOSIPoints() -> right_lane_lengths road_id {} length {}, lane_lengths road_id {} length {}",
                            right_lane_lengths[j].road_id,
                            right_lane_lengths[j].osipoints == nullptr ? -1 : static_cast<int>(right_lane_lengths[j].osipoints->GetNumOfOSIPoints()),
                            lane_lengths[k].road_id,
                            lane_lengths[k].osipoints == nullptr ? -1 : static_cast<int>(lane_lengths[k].osipoints->GetNumOfOSIPoints()));
                    }
                    if (same_right > 0)
                    {
                        keep_right = false;
                    }
                }
                if (keep_left)
                {
                    tmp_lane_lengths.push_back(left_lane_lengths[j]);
                }
                else if (keep_right)
                {
                    tmp_lane_lengths.push_back(right_lane_lengths[j]);
                }
            }
            for (unsigned int j = 0; j < tmp_lane_lengths.size(); j++)
            {
                lane_lengths.push_back(tmp_lane_lengths[j]);
            }

            if (lane_lengths.size() == connected_roads.size())
            {
                for (unsigned int j = 0; j < lane_lengths.size(); j++)
                {
                    osi3::Identifier *free_lane_id = osi_lane->mutable_classification()->add_free_lane_boundary_id();
                    free_lane_id->set_value(lane_lengths[j].g_id);
                }
            }
            else
            {
                std::vector<int> ids_to_remove;
                for (unsigned int j = 0; j < lane_lengths.size(); j++)
                {
                    if (!(std::find(ids_to_remove.begin(), ids_to_remove.end(), static_cast<int>(j)) != ids_to_remove.end()))
                    {
                        for (unsigned int k = 0; k < lane_lengths.size(); k++)
                        {
                            if (k != j)
                            {
                                int same_points =
                                    roadmanager::CheckOverlapingOSIPoints(lane_lengths[k].osipoints, lane_lengths[j].osipoints, tolerance);
                                if (same_points > 0)
                                {
                                    if (lane_lengths[k].length < lane_lengths[j].length)
                                    {
                                        ids_to_remove.push_back(static_cast<int>(j));
                                    }
                                    else
                                    {
                                        ids_to_remove.push_back(static_cast<int>(k));
                                        continue;
                                    }
                                }
                            }
                        }
                    }
                }

                for (unsigned int j = 0; j < lane_lengths.size(); j++)
                {
                    if (!(std::find(ids_to_remove.begin(), ids_to_remove.end(), static_cast<int>(j)) != ids_to_remove.end()))
                    {
                        osi3::Identifier *free_lane_id = osi_lane->mutable_classification()->add_free_lane_boundary_id();
                        free_lane_id->set_value(lane_lengths[j].g_id);
                    }
                }
                LOG_WARN("Issues with the Intersection {} (global id {}) for the osi free lane boundary, not all lanes added.",
                         junction->GetId(),
                         junction->GetGlobalId());
            }
        }
    }

    // Lets Update the antecessor and successor lanes of the lanes that are not intersections
    // Get all the intersection lanes, this lanes have the predecessor and successor lanes information
    std::vector<osi3::Lane *> IntersectionLanes;
    for (int i = 0; i < obj_osi_internal.static_gt->lane_size(); ++i)
    {
        if (obj_osi_internal.static_gt->lane(i).classification().type() == osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_INTERSECTION)
        {
            IntersectionLanes.push_back(obj_osi_internal.static_gt->mutable_lane(i));
        }
    }

    // For each lane in OSI groundTruth
    for (int i = 0; i < obj_osi_internal.static_gt->lane_size(); ++i)
    {
        // Check if the lane is in the intersection
        for (unsigned int j = 0; j < IntersectionLanes.size(); ++j)
        {
            for (int k = 0; k < IntersectionLanes[j]->classification().lane_pairing_size(); ++k)
            {
                // Check predecessors
                if (IntersectionLanes[j]->classification().lane_pairing()[k].has_antecessor_lane_id())
                {
                    // It lane is in predecesor of the intersection
                    if (obj_osi_internal.static_gt->lane(i).id().value() ==
                        IntersectionLanes[j]->classification().lane_pairing()[k].antecessor_lane_id().value())
                    {
                        // then we add the intersection ID to the successor of the lane
                        if (obj_osi_internal.static_gt->mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
                        {
                            obj_osi_internal.static_gt->mutable_lane(i)
                                ->mutable_classification()
                                ->add_lane_pairing()
                                ->mutable_successor_lane_id()
                                ->set_value(IntersectionLanes[j]->id().value());
                        }
                    }
                }

                // Check successors
                if (IntersectionLanes[j]->classification().lane_pairing()[k].has_successor_lane_id())
                {
                    // It lane is in successor of the intersection
                    if (obj_osi_internal.static_gt->lane(i).id().value() ==
                        IntersectionLanes[j]->classification().lane_pairing()[k].successor_lane_id().value())
                    {
                        // then we add the intersection ID to the predecessor of the lane
                        if (obj_osi_internal.static_gt->mutable_lane(i)->mutable_classification()->lane_pairing_size() == 0)
                        {
                            obj_osi_internal.static_gt->mutable_lane(i)
                                ->mutable_classification()
                                ->add_lane_pairing()
                                ->mutable_antecessor_lane_id()
                                ->set_value(IntersectionLanes[j]->id().value());
                        }
                    }
                }
            }
        }
    }

    return 0;
}

int OSIReporter::UpdateOSILaneBoundary()
{
    return UpdateOSILaneBoundaryWithInstances(nullptr);
}

int OSIReporter::UpdateOSILaneBoundaryWithInstances(const RoadObjectInstances *object_instances)
{
    // Retrieve opendrive class from RoadManager
    static roadmanager::OpenDrive *opendrive = roadmanager::Position::GetOpenDrive();

    // Loop over all roads
    for (unsigned int i = 0; i < opendrive->GetNumOfRoads(); i++)
    {
        roadmanager::Road *road = opendrive->GetRoadByIdx(i);

        // loop over all lane sections
        for (unsigned int j = 0; j < road->GetNumberOfLaneSections(); j++)
        {
            roadmanager::LaneSection *lane_section = road->GetLaneSectionByIdx(j);

            // loop over all lanes
            for (unsigned int k = 0; k < lane_section->GetNumberOfLanes(); k++)
            {
                roadmanager::Lane *lane = lane_section->GetLaneByIdx(k);

                unsigned int n_roadmarks = lane->GetNumberOfRoadMarks();
                if (n_roadmarks != 0)  // if there are road marks
                {
                    // loop over RoadMarks
                    for (unsigned int ii = 0; ii < lane->GetNumberOfRoadMarks(); ii++)
                    {
                        roadmanager::LaneRoadMark *laneroadmark = lane->GetLaneRoadMarkByIdx(ii);

                        // loop over road mark types
                        for (unsigned int jj = 0; jj < laneroadmark->GetNumberOfRoadMarkTypes(); jj++)
                        {
                            roadmanager::LaneRoadMarkType *laneroadmarktype = laneroadmark->GetLaneRoadMarkTypeByIdx(jj);

                            idx_t inner_index = ID_UNDEFINED;
                            if (laneroadmark->GetType() == roadmanager::LaneRoadMark::RoadMarkType::BROKEN_SOLID ||
                                laneroadmark->GetType() == roadmanager::LaneRoadMark::RoadMarkType::SOLID_BROKEN)
                            {
                                if (laneroadmarktype->GetNumberOfRoadMarkTypeLines() < 2)
                                {
                                    LOG_ERROR_AND_QUIT("You need to specify at least 2 line for broken solid or solid broken roadmark type");
                                    break;
                                }
                                std::vector<double> sort_solidbroken_brokensolid;
                                for (unsigned int q = 0; q < laneroadmarktype->GetNumberOfRoadMarkTypeLines(); q++)
                                {
                                    sort_solidbroken_brokensolid.push_back(laneroadmarktype->GetLaneRoadMarkTypeLineByIdx(q)->GetTOffset());
                                }

                                if (lane->GetId() < 0 || lane->GetId() == 0)
                                {
                                    inner_index = static_cast<unsigned int>(
                                        std::max_element(sort_solidbroken_brokensolid.begin(), sort_solidbroken_brokensolid.end()) -
                                        sort_solidbroken_brokensolid.begin());
                                }
                                else
                                {
                                    inner_index = static_cast<unsigned int>(
                                        std::min_element(sort_solidbroken_brokensolid.begin(), sort_solidbroken_brokensolid.end()) -
                                        sort_solidbroken_brokensolid.begin());
                                }
                            }

                            // loop over LaneRoadMarkTypeLine
                            for (unsigned int kk = 0; kk < laneroadmarktype->GetNumberOfRoadMarkTypeLines(); kk++)
                            {
                                roadmanager::LaneRoadMarkTypeLine *laneroadmarktypeline = laneroadmarktype->GetLaneRoadMarkTypeLineByIdx(kk);

                                bool broken = false;
                                if (laneroadmark->GetType() == roadmanager::LaneRoadMark::RoadMarkType::BROKEN_SOLID)
                                {
                                    if (inner_index == kk)
                                    {
                                        broken = true;
                                    }
                                }

                                if (laneroadmark->GetType() == roadmanager::LaneRoadMark::RoadMarkType::SOLID_BROKEN)
                                {
                                    broken = true;
                                    if (inner_index == kk)
                                    {
                                        broken = false;
                                    }
                                }

                                if (laneroadmark->GetType() == roadmanager::LaneRoadMark::RoadMarkType::BROKEN ||
                                    laneroadmark->GetType() == roadmanager::LaneRoadMark::RoadMarkType::BROKEN_BROKEN)
                                {
                                    broken = true;
                                }

                                osi3::LaneBoundary *osi_laneboundary = 0;

                                idx_t line_id = laneroadmarktypeline->GetGlobalId();

                                // Check if this line is already pushed to OSI
                                for (unsigned int h = 0; h < obj_osi_internal.lnb.size(); h++)
                                {
                                    if (obj_osi_internal.lnb[h]->mutable_id()->value() == line_id)
                                    {
                                        osi_laneboundary = obj_osi_internal.lnb[h];
                                    }
                                }
                                if (!osi_laneboundary)
                                {
                                    osi_laneboundary = obj_osi_internal.static_gt->add_lane_boundary();

                                    // update id
                                    osi_laneboundary->mutable_id()->set_value(line_id);

                                    unsigned int n_osi_points = laneroadmarktypeline->GetOSIPoints()->GetNumOfOSIPoints();
                                    bool         startpoint   = true;
                                    for (unsigned int h = 0; h < n_osi_points; h++)
                                    {
                                        bool endpoint = laneroadmarktypeline->GetOSIPoints()->GetPoint(h).endpoint;

                                        if (broken && !startpoint && !endpoint)
                                        {
                                            // skip intermediate points
                                            continue;
                                        }

                                        osi3::LaneBoundary_BoundaryPoint *boundary_point = osi_laneboundary->add_boundary_line();
                                        boundary_point->mutable_position()->set_x(laneroadmarktypeline->GetOSIPoints()->GetXfromIdx(h));
                                        boundary_point->mutable_position()->set_y(laneroadmarktypeline->GetOSIPoints()->GetYfromIdx(h));
                                        boundary_point->mutable_position()->set_z(laneroadmarktypeline->GetOSIPoints()->GetZfromIdx(h));
                                        boundary_point->set_width(laneroadmarktypeline->GetWidth());
                                        boundary_point->set_height(laneroadmark->GetHeight());

                                        startpoint = endpoint ? true : false;
                                    }

                                    // update classification type
                                    osi3::LaneBoundary_Classification_Type classific_type;
                                    switch (laneroadmark->GetType())
                                    {
                                        case roadmanager::LaneRoadMark::RoadMarkType::NONE_TYPE:
                                            classific_type = osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_NO_LINE;
                                            break;
                                        case roadmanager::LaneRoadMark::RoadMarkType::SOLID:
                                            classific_type = osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_SOLID_LINE;
                                            break;
                                        case roadmanager::LaneRoadMark::RoadMarkType::SOLID_SOLID:
                                            classific_type = osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_SOLID_LINE;
                                            break;
                                        case roadmanager::LaneRoadMark::RoadMarkType::BROKEN:
                                            classific_type =
                                                osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_DASHED_LINE;
                                            break;
                                        case roadmanager::LaneRoadMark::RoadMarkType::BROKEN_BROKEN:
                                            classific_type =
                                                osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_DASHED_LINE;
                                            break;
                                        case roadmanager::LaneRoadMark::RoadMarkType::SOLID_BROKEN:
                                            if (broken)
                                            {
                                                classific_type =
                                                    osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_DASHED_LINE;
                                            }
                                            else
                                            {
                                                classific_type =
                                                    osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_SOLID_LINE;
                                            }
                                            break;
                                        case roadmanager::LaneRoadMark::RoadMarkType::BROKEN_SOLID:
                                            if (broken)
                                            {
                                                classific_type =
                                                    osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_DASHED_LINE;
                                            }
                                            else
                                            {
                                                classific_type =
                                                    osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_SOLID_LINE;
                                            }
                                            break;
                                        case roadmanager::LaneRoadMark::RoadMarkType::BOTTS_DOTS:
                                            classific_type = osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_BOTTS_DOTS;
                                            break;
                                        case roadmanager::LaneRoadMark::RoadMarkType::EDGE:
                                            classific_type = osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_ROAD_EDGE;
                                            break;
                                        default:
                                            classific_type = osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_SOLID_LINE;
                                    }
                                    osi_laneboundary->mutable_classification()->set_type(classific_type);

                                    // update classification color
                                    osi3::LaneBoundary_Classification_Color classific_col;
                                    switch (laneroadmark->GetColor())
                                    {
                                        case roadmanager::RoadMarkColor::STANDARD:
                                            classific_col = osi3::LaneBoundary_Classification_Color::LaneBoundary_Classification_Color_COLOR_WHITE;
                                            break;
                                        case roadmanager::RoadMarkColor::BLUE:
                                            classific_col = osi3::LaneBoundary_Classification_Color::LaneBoundary_Classification_Color_COLOR_BLUE;
                                            break;
                                        case roadmanager::RoadMarkColor::GREEN:
                                            classific_col = osi3::LaneBoundary_Classification_Color::LaneBoundary_Classification_Color_COLOR_GREEN;
                                            break;
                                        case roadmanager::RoadMarkColor::RED:
                                            classific_col = osi3::LaneBoundary_Classification_Color::LaneBoundary_Classification_Color_COLOR_RED;
                                            break;
                                        case roadmanager::RoadMarkColor::WHITE:
                                            classific_col = osi3::LaneBoundary_Classification_Color::LaneBoundary_Classification_Color_COLOR_WHITE;
                                            break;
                                        case roadmanager::RoadMarkColor::YELLOW:
                                            classific_col = osi3::LaneBoundary_Classification_Color::LaneBoundary_Classification_Color_COLOR_YELLOW;
                                            break;
                                        default:
                                            classific_col = osi3::LaneBoundary_Classification_Color::LaneBoundary_Classification_Color_COLOR_WHITE;
                                    }
                                    osi_laneboundary->mutable_classification()->set_color(classific_col);

                                    // update limiting structure id only if the type of lane boundary is set to TYPE_STRUCTURE - for now it is not
                                    // implemented
                                    // osi_laneboundary->mutable_classification()->mutable_limiting_structure_id(0)->set_value(0);

                                    obj_osi_internal.lnb.push_back(osi_laneboundary);
                                }
                            }
                        }
                    }
                }
                else  // if there are no road marks I take the lane boundary
                {
                    roadmanager::LaneBoundaryOSI *laneboundary = lane->GetLaneBoundary();
                    // Check if this line is already pushed to OSI
                    idx_t               boundary_id      = laneboundary->GetGlobalId();
                    osi3::LaneBoundary *osi_laneboundary = 0;
                    for (unsigned int h = 0; h < obj_osi_internal.lnb.size(); h++)
                    {
                        if (obj_osi_internal.lnb[h]->mutable_id()->value() == boundary_id)
                        {
                            osi_laneboundary = obj_osi_internal.lnb[h];
                        }
                    }
                    if (!osi_laneboundary)
                    {
                        osi_laneboundary = obj_osi_internal.static_gt->add_lane_boundary();

                        // update id
                        osi_laneboundary->mutable_id()->set_value(boundary_id);

                        unsigned int n_osi_points = laneboundary->GetOSIPoints()->GetNumOfOSIPoints();
                        for (unsigned int h = 0; h < n_osi_points; h++)
                        {
                            osi3::LaneBoundary_BoundaryPoint *boundary_point = osi_laneboundary->add_boundary_line();
                            boundary_point->mutable_position()->set_x(laneboundary->GetOSIPoints()->GetXfromIdx(h));
                            boundary_point->mutable_position()->set_y(laneboundary->GetOSIPoints()->GetYfromIdx(h));
                            boundary_point->mutable_position()->set_z(laneboundary->GetOSIPoints()->GetZfromIdx(h));
                            // boundary_point->set_width(laneboundary->GetWidth());
                            // boundary_point->set_height(laneroadmark->GetHeight());
                        }

                        if (lane->IsRoadEdge())
                        {
                            osi_laneboundary->mutable_classification()->set_type(
                                osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_ROAD_EDGE);
                        }
                        else
                        {
                            osi_laneboundary->mutable_classification()->set_type(
                                osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_NO_LINE);
                        }

                        osi3::LaneBoundary_Classification_Color classific_col =
                            osi3::LaneBoundary_Classification_Color::LaneBoundary_Classification_Color_COLOR_UNKNOWN;
                        osi_laneboundary->mutable_classification()->set_color(classific_col);

                        obj_osi_internal.lnb.push_back(osi_laneboundary);
                    }
                }
            }
        }
    }

    // set any tunnel boundaries
    for (unsigned int i = 0; i < opendrive->GetNumOfRoads(); i++)
    {
        roadmanager::Road *road = opendrive->GetRoadByIdx(i);
        for (unsigned int j = 0; j < road->GetNumberOfTunnels(); j++)
        {
            roadmanager::Tunnel *tunnel = road->GetTunnel(j);

            // create 10 m points for tunnel
            for (unsigned int k = 0; k < 2; k++)
            {
                osi3::LaneBoundary *osi_laneboundary = obj_osi_internal.static_gt->add_lane_boundary();

                // set id and points
                osi_laneboundary->mutable_id()->set_value(tunnel->id_);
                for (unsigned int l = 0; l < tunnel->boundary_[k].GetOSIPoints()->GetPoints().size(); l++)
                {
                    roadmanager::PointStruct         &p              = tunnel->boundary_[k].GetOSIPoints()->GetPoints()[l];
                    osi3::LaneBoundary_BoundaryPoint *boundary_point = osi_laneboundary->add_boundary_line();
                    boundary_point->mutable_position()->set_x(p.x);
                    boundary_point->mutable_position()->set_y(p.y);
                    boundary_point->mutable_position()->set_z(p.z);
                }
                // set STRUCTURE type which covers tunnel
                osi_laneboundary->mutable_classification()->set_type(
                    osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_STRUCTURE);
                obj_osi_internal.lnb.push_back(osi_laneboundary);
            }
        }
    }

    for (unsigned int i = 0; i < opendrive->GetNumOfRoads(); i++)
    {
        roadmanager::Road *road = opendrive->GetRoadByIdx(i);
        for (unsigned int j = 0; j < road->GetNumberOfObjects(); j++)
        {
            roadmanager::RMObject *object = road->GetRoadObject(j);
            if (!HasObjectLaneBoundary(object))
            {
                continue;
            }

            auto create_boundary = [&]()
            {
                osi3::LaneBoundary *boundary = obj_osi_internal.static_gt->add_lane_boundary();
                boundary->mutable_id()->set_value(GetNewGlobalId());
                boundary->mutable_classification()->set_type(
                    object->GetType() == roadmanager::RMObject::ObjectType::RAILING ||
                            (object->GetType() == roadmanager::RMObject::ObjectType::BARRIER && object->GetSubType() == "guardRail")
                        ? osi3::LaneBoundary_Classification_Type_TYPE_GUARD_RAIL
                        : osi3::LaneBoundary_Classification_Type_TYPE_BARRIER);
                auto source_reference = boundary->add_source_reference();
                source_reference->set_type(SOURCE_REF_TYPE_ODR);
                source_reference->add_identifier("object_type:object");
                source_reference->add_identifier(fmt::format("object_id:{}", object->GetId()));
                obj_osi_internal.lnb.push_back(boundary);
                return boundary;
            };

            std::vector<roadmanager::RepeatInstance>        fallback_instances;
            const std::vector<roadmanager::RepeatInstance> *instances = nullptr;
            if (object_instances != nullptr)
            {
                auto it = object_instances->find(object);
                if (it != object_instances->end())
                {
                    instances = &it->second;
                }
            }
            if (instances == nullptr)
            {
                fallback_instances = object->GetRepeatInstances(road);
                instances          = &fallback_instances;
            }
            std::vector<const roadmanager::RepeatInstance *> reference_instances;
            for (const roadmanager::RepeatInstance &ri : *instances)
            {
                auto emit_boundary = [&](const std::vector<roadmanager::ResolvedOutlineCorner> &points, const std::vector<double> &widths)
                {
                    if (points.size() < 2)
                    {
                        return;
                    }
                    osi3::LaneBoundary *boundary = create_boundary();

                    const double ch = cos(ri.h);
                    const double sh = sin(ri.h);
                    for (size_t k = 0; k < points.size(); k++)
                    {
                        const roadmanager::ResolvedOutlineCorner &point          = points[k];
                        auto                                      boundary_point = boundary->add_boundary_line();
                        boundary_point->mutable_position()->set_x(ri.x + point.x * ch - point.y * sh);
                        boundary_point->mutable_position()->set_y(ri.y + point.x * sh + point.y * ch);
                        boundary_point->mutable_position()->set_z(point.z);
                        boundary_point->set_height(point.height);
                        boundary_point->set_width(widths[k]);
                    }
                };

                if (object->GetNumberOfOutlines() == 0)
                {
                    if (ri.inst_len > SMALL_NUMBER)
                    {
                        roadmanager::ResolvedOutlineCorner start, end;
                        start.x      = -ri.inst_len / 2.0 * cos(ri.p);
                        end.x        = -start.x;
                        start.z      = ri.z + ri.inst_len / 2.0 * sin(ri.p);
                        end.z        = ri.z - ri.inst_len / 2.0 * sin(ri.p);
                        start.height = end.height = ri.inst_hgt;
                        emit_boundary({start, end}, {ri.inst_wid, ri.inst_wid});
                    }
                    continue;
                }

                for (unsigned int k = 0; k < ri.outline_corners.size(); k++)
                {
                    const roadmanager::Outline *outline = object->GetOutline(k);
                    const auto                 &corners = ri.outline_corners[k];
                    if (outline == nullptr || corners.size() < 2)
                    {
                        continue;
                    }
                    if (object->IsRepeatDiscrete() && outline->closed_ &&
                        outline->GetCountourType() != roadmanager::Outline::ContourType::CONTOUR_TYPE_QUAD_STRIP)
                    {
                        // Closed repeat footprints describe the instances, not the boundary path.
                        if (reference_instances.empty() || reference_instances.back() != &ri)
                        {
                            reference_instances.push_back(&ri);
                        }
                        continue;
                    }
                    std::vector<roadmanager::ResolvedOutlineCorner> points;
                    std::vector<double>                             widths;
                    if (outline->GetCountourType() == roadmanager::Outline::ContourType::CONTOUR_TYPE_QUAD_STRIP && corners.size() >= 4 &&
                        corners.size() % 2 == 0)
                    {
                        // Only quad strips guarantee matching sides in forward/reverse order.
                        for (size_t l = 0; l < corners.size() / 2; l++)
                        {
                            const auto                        &right = corners[l];
                            const auto                        &left  = corners[corners.size() - 1 - l];
                            roadmanager::ResolvedOutlineCorner point;
                            point.x      = (right.x + left.x) / 2.0;
                            point.y      = (right.y + left.y) / 2.0;
                            point.z      = (right.z + left.z) / 2.0;
                            point.height = (right.height + left.height) / 2.0;
                            points.push_back(point);
                            widths.push_back(std::hypot(right.x - left.x, right.y - left.y));
                        }
                    }
                    else
                    {
                        points = corners;
                        if (outline->closed_ &&
                            (points.front().x != points.back().x || points.front().y != points.back().y || points.front().z != points.back().z))
                        {
                            points.push_back(points.front());
                        }
                        widths.assign(points.size(), ri.inst_wid);
                    }
                    emit_boundary(points, widths);
                }
            }
            if (reference_instances.size() >= 2)
            {
                osi3::LaneBoundary *boundary = create_boundary();
                for (const roadmanager::RepeatInstance *ri : reference_instances)
                {
                    auto point = boundary->add_boundary_line();
                    point->mutable_position()->set_x(ri->x);
                    point->mutable_position()->set_y(ri->y);
                    point->mutable_position()->set_z(ri->z);
                    point->set_width(ri->inst_wid);
                    point->set_height(ri->inst_hgt);
                }
            }
        }
    }

    return 0;
}

int OSIReporter::UpdateOSIRoadLane()
{
    // road network is static, needs to be processed only once
    if (obj_osi_internal.ln.size() > 0)
    {
        return 0;
    }

    // Retrieve opendrive class from RoadManager
    static roadmanager::OpenDrive *opendrive = roadmanager::Position::GetOpenDrive();

    // Loop over all roads
    for (unsigned int i = 0; i < opendrive->GetNumOfRoads(); i++)
    {
        roadmanager::Road *road = opendrive->GetRoadByIdx(i);

        // loop over all lane sections
        for (unsigned int j = 0; j < road->GetNumberOfLaneSections(); j++)
        {
            roadmanager::LaneSection *lane_section = road->GetLaneSectionByIdx(j);

            // loop over all lanes
            for (unsigned int k = 0; k < lane_section->GetNumberOfLanes(); k++)
            {
                roadmanager::Lane *lane = lane_section->GetLaneByIdx(k);
                if ((!lane->IsCenter() && !lane->IsOSIIntersection()))
                {
                    idx_t lane_global_id = lane->GetGlobalId();
                    int   lane_id        = lane->GetId();

                    // LANE ID
                    osi3::Lane *osi_lane = obj_osi_internal.static_gt->add_lane();
                    osi_lane->mutable_id()->set_value(lane_global_id);

                    // CLASSIFICATION TYPE
                    roadmanager::Lane::LaneType       lanetype      = lane->GetLaneType();
                    osi3::Lane_Classification_Type    class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_UNKNOWN;
                    osi3::Lane_Classification_Subtype subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_UNKNOWN;
                    if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_DRIVING)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_DRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_NORMAL;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_PARKING)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_PARKING;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_BIDIRECTIONAL)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_DRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_NORMAL;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_STOP)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_STOP;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_BIKING)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_BIKING;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_SIDEWALK)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_SIDEWALK;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_BORDER)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_BORDER;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_RESTRICTED)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_RESTRICTED;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_ROADWORKS)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_OTHER;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_TRAM)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_OTHER;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_RAIL)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_OTHER;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_ENTRY)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_DRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_ENTRY;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_EXIT)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_DRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_EXIT;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_OFF_RAMP)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_DRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_OFFRAMP;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_ON_RAMP)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_DRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_ONRAMP;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_MEDIAN)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_OTHER;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_SHOULDER)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_SHOULDER;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_CURB)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_BORDER;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_CONNECTING_RAMP)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_DRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_CONNECTINGRAMP;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_SPECIAL1 ||
                             lanetype == roadmanager::Lane::LaneType::LANE_TYPE_SPECIAL2 ||
                             lanetype == roadmanager::Lane::LaneType::LANE_TYPE_SPECIAL3)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_OTHER;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_OTHER;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_BUS)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_RESTRICTED;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_HOV)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_NONDRIVING;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_RESTRICTED;
                    }
                    else if (lanetype == roadmanager::Lane::LaneType::LANE_TYPE_NONE)
                    {
                        class_type    = osi3::Lane_Classification_Type::Lane_Classification_Type_TYPE_UNKNOWN;
                        subclass_type = osi3::Lane_Classification_Subtype::Lane_Classification_Subtype_SUBTYPE_UNKNOWN;
                    }
                    osi_lane->mutable_classification()->set_type(class_type);
                    osi_lane->mutable_classification()->set_subtype(subclass_type);

                    // CENTERLINE POINTS
                    unsigned int n_osi_points = lane->GetOSIPoints()->GetNumOfOSIPoints();
                    for (unsigned int jj = 0; jj < n_osi_points; jj++)
                    {
                        osi3::Vector3d *centerLine = osi_lane->mutable_classification()->add_centerline();
                        centerLine->set_x(lane->GetOSIPoints()->GetXfromIdx(jj));
                        centerLine->set_y(lane->GetOSIPoints()->GetYfromIdx(jj));
                        centerLine->set_z(lane->GetOSIPoints()->GetZfromIdx(jj));
                    }

                    // DRIVING DIRECTION
                    bool driving_direction = true;
                    if ((lane_id >= 0 && road->GetRule() == roadmanager::Road::RoadRule::RIGHT_HAND_TRAFFIC) ||
                        (lane_id < 0 && road->GetRule() == roadmanager::Road::RoadRule::LEFT_HAND_TRAFFIC))
                    {
                        driving_direction = false;
                    }
                    osi_lane->mutable_classification()->set_centerline_is_driving_direction(driving_direction);

                    // LEFT AND RIGHT LANE IDS
                    std::vector<std::pair<int, int>> globalid_ids_left;
                    std::vector<std::pair<int, int>> globalid_ids_right;

                    if (lane_section->IsOSILaneById(lane_id + (1)))
                    {
                        globalid_ids_left.push_back(std::make_pair(lane_id - (1), lane_section->GetLaneGlobalIdById(lane_id + (1))));
                    }
                    else if (lane_section->IsOSILaneById(lane_id + (2)))
                    {
                        globalid_ids_left.push_back(std::make_pair(lane_id - (2), lane_section->GetLaneGlobalIdById(lane_id + (2))));
                    }

                    if (lane_section->IsOSILaneById(lane_id - (1)))
                    {
                        globalid_ids_right.push_back(std::make_pair(lane_id - (1), lane_section->GetLaneGlobalIdById(lane_id - (1))));
                    }
                    else if (lane_section->IsOSILaneById(lane_id - (2)))
                    {
                        globalid_ids_right.push_back(std::make_pair(lane_id - (2), lane_section->GetLaneGlobalIdById(lane_id - (2))));
                    }

                    // order global id with local id to maintain geographical order
                    std::sort(globalid_ids_left.begin(), globalid_ids_left.end());
                    std::sort(globalid_ids_right.begin(), globalid_ids_right.end());

                    for (unsigned int jj = 0; jj < globalid_ids_left.size(); jj++)
                    {
                        osi3::Identifier *left_id = osi_lane->mutable_classification()->add_left_adjacent_lane_id();
                        left_id->set_value(static_cast<uint64_t>(globalid_ids_left[jj].second));
                    }
                    for (unsigned int jj = 0; jj < globalid_ids_right.size(); jj++)
                    {
                        osi3::Identifier *right_id = osi_lane->mutable_classification()->add_right_adjacent_lane_id();
                        right_id->set_value(static_cast<uint64_t>(globalid_ids_right[jj].second));
                    }

                    // LANE BOUNDARY IDS
                    if (lane_id == 0)  // for central lane I use the laneboundary osi points as right and left boundary so that it can be used
                                       // from both sides
                    {
                        // check if lane has road mark
                        std::vector<id_t> line_ids = lane->GetLineGlobalIds();
                        if (!line_ids.empty())  // lane has RoadMarks
                        {
                            for (unsigned int jj = 0; jj < line_ids.size(); jj++)
                            {
                                osi3::Identifier *left_lane_bound_id = osi_lane->mutable_classification()->add_left_lane_boundary_id();
                                left_lane_bound_id->set_value(line_ids[jj]);
                                osi3::Identifier *right_lane_bound_id = osi_lane->mutable_classification()->add_right_lane_boundary_id();
                                right_lane_bound_id->set_value(line_ids[jj]);
                            }
                        }
                        else  // no road marks -> we take lane boundary
                        {
                            id_t laneboundary_global_id = lane->GetLaneBoundaryGlobalId();
                            if (laneboundary_global_id != ID_UNDEFINED)
                            {
                                osi3::Identifier *left_lane_bound_id = osi_lane->mutable_classification()->add_left_lane_boundary_id();
                                left_lane_bound_id->set_value(laneboundary_global_id);
                                osi3::Identifier *right_lane_bound_id = osi_lane->mutable_classification()->add_right_lane_boundary_id();
                                right_lane_bound_id->set_value(laneboundary_global_id);
                            }
                        }
                    }
                    else
                    {
                        // Set left/right laneboundary ID for left/right lanes- we use LaneMarks is they exist, if not we take laneboundary
                        std::vector<id_t> line_ids = lane->GetLineGlobalIds();
                        if (!line_ids.empty())  // lane has RoadMarks
                        {
                            for (unsigned int jj = 0; jj < line_ids.size(); jj++)
                            {
                                if (lane_id < 0)
                                {
                                    osi3::Identifier *left_lane_bound_id = osi_lane->mutable_classification()->add_right_lane_boundary_id();
                                    left_lane_bound_id->set_value(line_ids[jj]);
                                }
                                else
                                {
                                    osi3::Identifier *left_lane_bound_id = osi_lane->mutable_classification()->add_left_lane_boundary_id();
                                    left_lane_bound_id->set_value(line_ids[jj]);
                                }
                            }
                        }
                        else
                        {
                            id_t laneboundary_global_id = lane->GetLaneBoundaryGlobalId();
                            if (lane_id < 0 && laneboundary_global_id != ID_UNDEFINED)
                            {
                                osi3::Identifier *left_lane_bound_id = osi_lane->mutable_classification()->add_right_lane_boundary_id();
                                left_lane_bound_id->set_value(laneboundary_global_id);
                            }
                            else if (lane_id > 0 && laneboundary_global_id != ID_UNDEFINED)
                            {
                                osi3::Identifier *left_lane_bound_id = osi_lane->mutable_classification()->add_left_lane_boundary_id();
                                left_lane_bound_id->set_value(laneboundary_global_id);
                            }
                        }

                        // Set right/left laneboundary ID for left/right lanes - we look at neightbour lanes
                        int next_lane_id = 0;
                        if (lane_id < 0)  // if lane is on the right, then it contains its right boundary. So I need to look into its left lane
                                          // for the left boundary
                        {
                            next_lane_id = lane_id + 1;
                        }
                        else  // if lane is on the left, then it contains its left boundary. So I need to look into its right
                              // lane for the right boundary
                        {
                            next_lane_id = lane_id - 1;
                        }
                        // look at right lane and check if it has Lines for RoadMarks
                        roadmanager::Lane *next_lane = lane_section->GetLaneById(next_lane_id);
                        if (next_lane != nullptr)
                        {
                            std::vector<id_t> nextlane_line_ids = next_lane->GetLineGlobalIds();
                            if (!nextlane_line_ids.empty())
                            {
                                for (unsigned int jj = 0; jj < nextlane_line_ids.size(); jj++)
                                {
                                    if (lane_id < 0)
                                    {
                                        osi3::Identifier *right_lane_bound_id = osi_lane->mutable_classification()->add_left_lane_boundary_id();
                                        right_lane_bound_id->set_value(nextlane_line_ids[jj]);
                                    }
                                    else
                                    {
                                        osi3::Identifier *right_lane_bound_id = osi_lane->mutable_classification()->add_right_lane_boundary_id();
                                        right_lane_bound_id->set_value(nextlane_line_ids[jj]);
                                    }
                                }
                            }
                            else  // if the neightbour lane does not have Lines for RoadMakrs we take the LaneBoundary
                            {
                                id_t next_laneboundary_global_id = next_lane->GetLaneBoundaryGlobalId();
                                if (lane_id < 0 && next_laneboundary_global_id != ID_UNDEFINED)
                                {
                                    osi3::Identifier *right_lane_bound_id = osi_lane->mutable_classification()->add_left_lane_boundary_id();
                                    right_lane_bound_id->set_value(next_laneboundary_global_id);
                                }
                                else if (lane_id > 0 && next_laneboundary_global_id != ID_UNDEFINED)
                                {
                                    osi3::Identifier *right_lane_bound_id = osi_lane->mutable_classification()->add_right_lane_boundary_id();
                                    right_lane_bound_id->set_value(next_laneboundary_global_id);
                                }
                            }
                        }
                    }

                    // SOURCE REFERENCE
                    auto source_reference = osi_lane->add_source_reference();
                    source_reference->set_type(SOURCE_REF_TYPE_ODR);
                    std::string t_road_id = fmt::format("road_id:{}", road->GetId());
                    std::string t_road_s  = fmt::format("road_s:{}", lane_section->GetS());
                    std::string t_lane_id = fmt::format("lane_id:{}", lane->GetId());

                    source_reference->add_identifier(t_road_id);
                    source_reference->add_identifier(t_road_s);
                    source_reference->add_identifier(t_lane_id);

                    // Water film height defaults to dry road, updated from the OpenSCENARIO RoadCondition wetness
                    // in UpdateEnvironmentRoadCondition()
                    osi_lane->mutable_classification()->mutable_road_condition()->set_surface_water_film(OSCWetnessDryWaterFilm);

                    // STILL TO DO:
                    double temp = 0;
                    osi_lane->mutable_classification()->mutable_road_condition()->set_surface_temperature(temp);
                    osi_lane->mutable_classification()->mutable_road_condition()->set_surface_freezing_point(temp);
                    osi_lane->mutable_classification()->mutable_road_condition()->set_surface_ice(temp);
                    osi_lane->mutable_classification()->mutable_road_condition()->set_surface_roughness(temp);
                    osi_lane->mutable_classification()->mutable_road_condition()->set_surface_texture(temp);

                    obj_osi_internal.ln.push_back(osi_lane);
                }
            }
        }
    }

    // sort lanes by global id, for faster lookup
    std::sort(obj_osi_internal.ln.begin(), obj_osi_internal.ln.end(), [](osi3::Lane *a, osi3::Lane *b) { return a->id().value() < b->id().value(); });

    // now when all lanes has been collected, resolve lane connectivity
    for (unsigned int i = 0; i < opendrive->GetNumOfRoads(); i++)
    {
        roadmanager::Road *road = opendrive->GetRoadByIdx(i);

        // Get predecessor and successor roads if exists
        roadmanager::RoadLink *roadLink = nullptr;

        roadmanager::Road *predecessorRoad = nullptr;
        roadmanager::Road *successorRoad   = nullptr;

        roadmanager::Junction *predecessorJunction = nullptr;
        roadmanager::Junction *successorJunction   = nullptr;

        roadLink = road->GetLink(roadmanager::LinkType::PREDECESSOR);
        if (roadLink)
        {
            if (roadLink->GetElementType() == roadmanager::RoadLink::ElementType::ELEMENT_TYPE_ROAD)
            {
                predecessorRoad = opendrive->GetRoadById(roadLink->GetElementId());
            }
            else if (roadLink->GetElementType() == roadmanager::RoadLink::ElementType::ELEMENT_TYPE_JUNCTION)
            {
                predecessorJunction = opendrive->GetJunctionById(roadLink->GetElementId());
            }
        }

        roadLink = road->GetLink(roadmanager::LinkType::SUCCESSOR);
        if (roadLink)
        {
            if (roadLink->GetElementType() == roadmanager::RoadLink::ElementType::ELEMENT_TYPE_ROAD)
            {
                successorRoad = opendrive->GetRoadById(roadLink->GetElementId());
            }
            if (roadLink->GetElementType() == roadmanager::RoadLink::ElementType::ELEMENT_TYPE_JUNCTION)
            {
                successorJunction = opendrive->GetJunctionById(roadLink->GetElementId());
            }
        }

        // loop over all lane sections
        for (unsigned int j = 0; j < road->GetNumberOfLaneSections(); j++)
        {
            roadmanager::LaneSection *lane_section                   = road->GetLaneSectionByIdx(j);
            id_t                      global_predecessor_junction_id = ID_UNDEFINED;
            id_t                      global_successor_junction_id   = ID_UNDEFINED;

            // Get predecessor and successor lane_sections
            roadmanager::LaneSection *predecessor_lane_section = nullptr;
            roadmanager::LaneSection *successor_lane_section   = nullptr;

            // if there are more than 1 section we use the previous lane section in the same road
            if (j > 0)
            {
                predecessor_lane_section = road->GetLaneSectionByIdx(j - 1);
            }
            else
            {
                // Otherwise we use the last lane section of the predecessor road
                if (predecessorRoad)
                {
                    // get first or last lane section depending on road direction
                    if (predecessorRoad->GetLink(roadmanager::LinkType::PREDECESSOR))
                    {
                        if (predecessorRoad->GetLink(roadmanager::LinkType::PREDECESSOR)->GetElementId() == road->GetId())
                        {
                            predecessor_lane_section = predecessorRoad->GetLaneSectionByIdx(0);
                        }
                        else if (predecessorRoad->GetLink(roadmanager::LinkType::PREDECESSOR)->GetElementId() == road->GetJunction())
                        {
                            predecessor_lane_section = predecessorRoad->GetLaneSectionByIdx(0);
                        }
                    }
                    if (predecessorRoad->GetLink(roadmanager::LinkType::SUCCESSOR))
                    {
                        if (predecessorRoad->GetLink(roadmanager::LinkType::SUCCESSOR)->GetElementId() == road->GetId())
                        {
                            predecessor_lane_section = predecessorRoad->GetLaneSectionByIdx(predecessorRoad->GetNumberOfLaneSections() - 1);
                        }
                        else if (predecessorRoad->GetLink(roadmanager::LinkType::SUCCESSOR)->GetElementId() == road->GetJunction())
                        {
                            predecessor_lane_section = predecessorRoad->GetLaneSectionByIdx(predecessorRoad->GetNumberOfLaneSections() - 1);
                        }
                    }
                }
                else if (predecessorJunction && predecessorJunction->IsOsiIntersection())
                {
                    global_predecessor_junction_id = predecessorJunction->GetGlobalId();
                }
            }

            // If this is not the last lane section, pick next lane section as successor
            if (j + 1 < road->GetNumberOfLaneSections())
            {
                successor_lane_section = road->GetLaneSectionByIdx(j + 1);
            }
            else
            {
                // Otherwise (is the last lane section) we use the first lane section of the successor road if exists
                if (successorRoad)
                {
                    // get first or last lane section depending on road direction
                    if (successorRoad->GetLink(roadmanager::LinkType::PREDECESSOR))
                    {
                        if (successorRoad->GetLink(roadmanager::LinkType::PREDECESSOR)->GetElementId() == road->GetId())
                        {
                            successor_lane_section = successorRoad->GetLaneSectionByIdx(0);
                        }
                        else if (successorRoad->GetLink(roadmanager::LinkType::PREDECESSOR)->GetElementId() == road->GetJunction())
                        {
                            successor_lane_section = successorRoad->GetLaneSectionByIdx(0);
                        }
                    }
                    if (successorRoad->GetLink(roadmanager::LinkType::SUCCESSOR))
                    {
                        if (successorRoad->GetLink(roadmanager::LinkType::SUCCESSOR)->GetElementId() == road->GetId())
                        {
                            successor_lane_section = successorRoad->GetLaneSectionByIdx(successorRoad->GetNumberOfLaneSections() - 1);
                        }
                        else if (successorRoad->GetLink(roadmanager::LinkType::SUCCESSOR)->GetElementId() == road->GetJunction())
                        {
                            successor_lane_section = successorRoad->GetLaneSectionByIdx(successorRoad->GetNumberOfLaneSections() - 1);
                        }
                    }
                }
                else if (successorJunction && successorJunction->IsOsiIntersection())
                {
                    global_successor_junction_id = successorJunction->GetGlobalId();
                }
            }

            // loop over all lanes
            for (unsigned int k = 0; k < lane_section->GetNumberOfLanes(); k++)
            {
                roadmanager::Lane *lane = lane_section->GetLaneByIdx(k);
                if ((!lane->IsCenter() && !lane->IsOSIIntersection()))
                {
                    osi3::Lane *osi_lane       = GetOSILaneFromGlobalId(lane->GetGlobalId());
                    idx_t       lane_global_id = lane->GetGlobalId();

                    if (osi_lane == nullptr)
                    {
                        LOG_ERROR("OSI Lane with global id {} / id {} not found", lane_global_id, lane->GetId());
                        continue;
                    }

                    // Get the predecessor and successor lanes
                    roadmanager::Lane *predecessorLane = nullptr;
                    roadmanager::Lane *successorLane   = nullptr;

                    osi3::Lane_Classification_LanePairing *lane_pairing = nullptr;
                    if (predecessor_lane_section && lane->GetLink(roadmanager::LinkType::PREDECESSOR))
                    {
                        predecessorLane = predecessor_lane_section->GetLaneById(lane->GetLink(roadmanager::LinkType::PREDECESSOR)->GetId());
                        if (predecessorLane)
                        {
                            lane_pairing = osi_lane->mutable_classification()->add_lane_pairing();
                            lane_pairing->mutable_antecessor_lane_id()->set_value(predecessorLane->GetGlobalId());
                        }
                    }

                    if (successor_lane_section && lane->GetLink(roadmanager::LinkType::SUCCESSOR))
                    {
                        successorLane = successor_lane_section->GetLaneById(lane->GetLink(roadmanager::LinkType::SUCCESSOR)->GetId());
                        if (successorLane)
                        {
                            if (!lane_pairing)
                            {
                                lane_pairing = osi_lane->mutable_classification()->add_lane_pairing();
                            }
                            lane_pairing->mutable_successor_lane_id()->set_value(successorLane->GetGlobalId());
                        }
                    }

                    if (global_predecessor_junction_id != ID_UNDEFINED)
                    {
                        if (!lane_pairing)
                        {
                            lane_pairing = osi_lane->mutable_classification()->add_lane_pairing();
                        }
                        lane_pairing->mutable_antecessor_lane_id()->set_value(global_predecessor_junction_id);
                    }

                    if (global_successor_junction_id != ID_UNDEFINED)
                    {
                        if (!lane_pairing)
                        {
                            lane_pairing = osi_lane->mutable_classification()->add_lane_pairing();
                        }
                        lane_pairing->mutable_successor_lane_id()->set_value(global_successor_junction_id);
                    }
                    roadmanager::Junction *junction = opendrive->GetJunctionById(road->GetJunction());

                    // Update lanes that connect with junctions that are not intersections
                    if (junction && !junction->IsOsiIntersection())
                    {
                        roadmanager::LaneLink *link_predecessor = lane->GetLink(roadmanager::LinkType::PREDECESSOR);
                        roadmanager::LaneLink *link_successor   = lane->GetLink(roadmanager::LinkType::SUCCESSOR);

                        roadmanager::Lane *driving_lane_predecessor = 0;
                        roadmanager::Lane *driving_lane_successor   = 0;

                        if (link_predecessor && predecessor_lane_section)
                        {
                            driving_lane_predecessor =
                                predecessorRoad->GetDrivingLaneById(predecessor_lane_section->GetS(), link_predecessor->GetId());
                            if (!driving_lane_predecessor)
                            {
                                LOG_WARN("Lane {} on predecessor road {} s {:.2f} is not a driving lane",
                                         lane->GetId(),
                                         predecessorRoad->GetId(),
                                         predecessor_lane_section->GetS());
                            }
                        }

                        if (link_successor && successor_lane_section)
                        {
                            driving_lane_successor = successorRoad->GetDrivingLaneById(successor_lane_section->GetS(), link_successor->GetId());
                            if (!driving_lane_successor)
                            {
                                LOG_WARN("Lane {} on successor road {} s {:.2f} is not a driving lane",
                                         lane->GetId(),
                                         successorRoad->GetId(),
                                         successor_lane_section->GetS());
                            }
                        }

                        for (int l = 0; l < obj_osi_internal.static_gt->lane_size(); ++l)
                        {
                            lane_pairing = nullptr;

                            if (predecessorRoad && predecessor_lane_section && link_predecessor && driving_lane_predecessor &&
                                driving_lane_predecessor->GetGlobalId() == obj_osi_internal.static_gt->lane(l).id().value())
                            {
                                // find first empty pairing slot for successor lane
                                for (int m = 0; m < obj_osi_internal.static_gt->lane(l).classification().lane_pairing_size(); ++m)
                                {
                                    if (!obj_osi_internal.static_gt->lane(l).classification().lane_pairing(m).has_successor_lane_id())
                                    {
                                        lane_pairing = obj_osi_internal.static_gt->mutable_lane(l)->mutable_classification()->mutable_lane_pairing(m);
                                        break;
                                    }
                                }

                                if (lane_pairing == nullptr)
                                {
                                    // create a new lane pairing entry
                                    lane_pairing = obj_osi_internal.static_gt->mutable_lane(l)->mutable_classification()->add_lane_pairing();
                                }

                                if ((road->GetLink(roadmanager::LinkType::PREDECESSOR) != 0))
                                {
                                    lane_pairing->mutable_successor_lane_id()->set_value(lane_global_id);
                                }
                            }

                            if (successorRoad && successor_lane_section && link_successor && driving_lane_successor &&
                                driving_lane_successor->GetGlobalId() == obj_osi_internal.static_gt->lane(l).id().value())
                            {
                                // find first empty pairing slot for successor lane
                                for (int m = 0; m < obj_osi_internal.static_gt->lane(l).classification().lane_pairing_size(); ++m)
                                {
                                    if (!obj_osi_internal.static_gt->lane(l).classification().lane_pairing(m).has_antecessor_lane_id())
                                    {
                                        lane_pairing = obj_osi_internal.static_gt->mutable_lane(l)->mutable_classification()->mutable_lane_pairing(m);
                                        break;
                                    }
                                }

                                if (lane_pairing == nullptr)
                                {
                                    // create a new lane pairing entry
                                    lane_pairing = obj_osi_internal.static_gt->mutable_lane(l)->mutable_classification()->add_lane_pairing();
                                }

                                if ((road->GetLink(roadmanager::LinkType::SUCCESSOR) != 0))
                                {
                                    lane_pairing->mutable_antecessor_lane_id()->set_value(lane_global_id);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    return 0;
}

int OSIReporter::UpdateStaticTrafficSignals()
{
    // Create OSI Stationary Object
    // obj_osi_internal.ts = obj_osi_internal.gt->add_traffic_sign();

    // Retrieve opendrive class from RoadManager
    auto opendrive = roadmanager::Position::GetOpenDrive();

    // Loop over all roads
    for (unsigned int i = 0; i < opendrive->GetNumOfRoads(); i++)
    {
        roadmanager::Road *road = opendrive->GetRoadByIdx(i);
        for (unsigned int j = 0; j < road->GetNumberOfSignals(); ++j)
        {
            roadmanager::Signal *signal = road->GetSignal(j);

            if (signal)
            {
                if (!signal->IsDynamic())
                {
                    // Traffic Sign
                    osi3::TrafficSign *trafficSign = obj_osi_internal.static_gt->add_traffic_sign();
                    // Set ID, Value, Text
                    trafficSign->mutable_id()->set_value(signal->GetGlobalId());
                    trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value(signal->GetValue());
                    trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_text(signal->GetText());
                    const int  signal_osi_type   = signal->GetOSIType();
                    const auto traffic_sign_type = static_cast<osi3::TrafficSign_MainSign_Classification_Type>(signal_osi_type);
                    if (osi3::TrafficSign_MainSign_Classification_Type_IsValid(signal_osi_type))
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->set_type(traffic_sign_type);
                    }
                    else
                    {
                        LOG_WARN("Signal id {} has invalid OSI type {}. Falling back to TYPE_UNKNOWN.", signal->GetGlobalId(), signal_osi_type);
                        trafficSign->mutable_main_sign()->mutable_classification()->set_type(
                            osi3::TrafficSign_MainSign_Classification_Type::TrafficSign_MainSign_Classification_Type_TYPE_UNKNOWN);
                    }
                    trafficSign->mutable_main_sign()->mutable_classification()->set_country(signal->GetCountry());

                    // Set Unit
                    if (std::strcmp(signal->GetUnit().c_str(), "") == 0)
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_NO_UNIT);
                    }
                    else if (std::strcmp(signal->GetUnit().c_str(), "m") == 0)
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_METER);
                    }
                    else if (std::strcmp(signal->GetUnit().c_str(), "km") == 0)
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_KILOMETER);
                    }
                    else if (std::strcmp(signal->GetUnit().c_str(), "ft") == 0)
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_FEET);
                    }
                    else if (std::strcmp(signal->GetUnit().c_str(), "mile") == 0)
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_MILE);
                    }
                    else if (std::strcmp(signal->GetUnit().c_str(), "m/s") == 0)
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_OTHER);
                    }
                    else if (std::strcmp(signal->GetUnit().c_str(), "mph") == 0)
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_MILE_PER_HOUR);
                    }
                    else if (std::strcmp(signal->GetUnit().c_str(), "km/h") == 0)
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_KILOMETER_PER_HOUR);
                    }
                    else if (std::strcmp(signal->GetUnit().c_str(), "kg") == 0)
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_UNKNOWN);
                    }
                    else if (std::strcmp(signal->GetUnit().c_str(), "t") == 0)
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_METRIC_TON);
                    }
                    else if (std::strcmp(signal->GetUnit().c_str(), "%") == 0)
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_PERCENTAGE);
                    }
                    else
                    {
                        trafficSign->mutable_main_sign()->mutable_classification()->mutable_value()->set_value_unit(
                            osi3::TrafficSignValue_Unit::TrafficSignValue_Unit_UNIT_UNKNOWN);
                    }

                    // Set Pitch, Roll, Height, Width
                    trafficSign->mutable_main_sign()->mutable_base()->mutable_orientation()->set_pitch(
                        GetAngleInIntervalMinusPIPlusPI(signal->GetPitch()));
                    trafficSign->mutable_main_sign()->mutable_base()->mutable_orientation()->set_roll(
                        GetAngleInIntervalMinusPIPlusPI(signal->GetRoll()));
                    trafficSign->mutable_main_sign()->mutable_base()->mutable_orientation()->set_yaw(GetAngleInIntervalMinusPIPlusPI(
                        signal->GetH() + signal->GetHOffset() + M_PI));  // Add pi to have the yaw angle of actual sign face direction (normally
                                                                         // pointing 180 degrees wrt road construction direction)
                    trafficSign->mutable_main_sign()->mutable_base()->mutable_dimension()->set_height(signal->GetHeight());
                    trafficSign->mutable_main_sign()->mutable_base()->mutable_dimension()->set_width(signal->GetWidth());

                    // Set X, Y, Z based on s, t, and zOffset
                    trafficSign->mutable_main_sign()->mutable_base()->mutable_position()->set_x(signal->GetX());
                    trafficSign->mutable_main_sign()->mutable_base()->mutable_position()->set_y(signal->GetY());
                    trafficSign->mutable_main_sign()->mutable_base()->mutable_position()->set_z(signal->GetZ() + signal->GetZOffset() +
                                                                                                signal->GetHeight() / 2.0);

                    // SOURCE REFERENCE
                    auto source_reference = trafficSign->add_source_reference();
                    source_reference->set_type(SOURCE_REF_TYPE_ODR);
                    std::string sig_id = fmt::format("traffic_sign_id:{}", signal->GetId());
                    source_reference->add_identifier(sig_id);

                    if (!signal->GetModel3DFullPath().empty())
                    {
                        // Set 3D model file as OSI model reference
                        trafficSign->mutable_main_sign()->set_model_reference(signal->GetModel3DFullPath());
                    }
                }
                else if (!signal->GetHasOSCAction())
                {
                    AddTrafficLightToGt(obj_osi_internal.static_gt, signal);
                }
            }
        }
    }
    return 0;
}

int OSIReporter::UpdateDynamicTrafficSignals()
{
    obj_osi_external.gt->clear_traffic_light();

    for (auto signal : roadmanager::Position::GetOpenDrive()->GetDynamicSignals())
    {
        if (signal == nullptr || !signal->GetHasOSCAction())
        {
            continue;
        }

        AddTrafficLightToGt(obj_osi_external.gt, signal);
    }

    return 0;
}

void OSIReporter::AddTrafficLightToGt(osi3::GroundTruth *gt, roadmanager::Signal *signal)
{
    roadmanager::TrafficLight *tl = dynamic_cast<roadmanager::TrafficLight *>(signal);
    if (tl == nullptr)
    {
        return;
    }

    for (size_t i = 0; i < tl->GetNrLamps(); i++)
    {
        osi3::TrafficLight *trafficLight = gt->add_traffic_light();
        auto                lamp         = tl->GetLamp(i);

        trafficLight->mutable_id()->set_value(lamp->GetId());

        trafficLight->mutable_base()->mutable_orientation()->set_pitch(GetAngleInIntervalMinusPIPlusPI(signal->GetPitch()));
        trafficLight->mutable_base()->mutable_orientation()->set_roll(GetAngleInIntervalMinusPIPlusPI(signal->GetRoll()));
        trafficLight->mutable_base()->mutable_orientation()->set_yaw(GetAngleInIntervalMinusPIPlusPI(
            signal->GetH() + signal->GetHOffset() + M_PI));  // Add pi to have the yaw angle of actual sign face direction (normally
                                                             // pointing 180 degrees wrt road construction direction)

        trafficLight->mutable_base()->mutable_dimension()->set_height(lamp->GetHeight());
        trafficLight->mutable_base()->mutable_dimension()->set_width(lamp->GetWidth());

        trafficLight->mutable_base()->mutable_position()->set_x(lamp->GetX());
        trafficLight->mutable_base()->mutable_position()->set_y(lamp->GetY());
        trafficLight->mutable_base()->mutable_position()->set_z(lamp->GetZ());

        trafficLight->mutable_classification()->set_mode(LampModeMap(lamp->GetMode()));
        trafficLight->mutable_classification()->set_color(LampColorMap(lamp->GetColor()));
        trafficLight->mutable_classification()->set_icon(LampIconMap(lamp->GetIcon()));

        trafficLight->mutable_classification()->set_is_out_of_service(lamp->IsBroken());

        for (const auto &g_lane_id : tl->GetAllValidGlobalLanes())
        {
            trafficLight->mutable_classification()->add_assigned_lane_id()->set_value(g_lane_id);
        }

        // SOURCE REFERENCE
        auto source_reference = trafficLight->add_source_reference();
        source_reference->set_type(SOURCE_REF_TYPE_ODR);
        std::string tl_id = fmt::format("traffic_light_id:{}", signal->GetId());
        source_reference->add_identifier(tl_id);

        if (!signal->GetModel3DFullPath().empty())
        {
            trafficLight->set_model_reference(signal->GetModel3DFullPath());
        }
    }
}

int OSIReporter::UpdateOSITrafficCommand()
{
    obj_osi_external.tc->Clear();
    osiTrafficCommand.traffic_command.clear();
    osiTrafficCommand.size = 0;

    for (auto state_change : traffic_command_state_changes_)
    {
        if (state_change.transition == StoryBoardElement::Transition::START_TRANSITION && state_change.state == StoryBoardElement::State::RUNNING)
        {
            ReportTrafficCommand(obj_osi_external.tc, state_change.action, scenario_engine_->getSimulationTime());
        }
    }

    traffic_command_state_changes_.clear();

    if (GetUDPClientStatus() == 0 || IsFileOpen(OSITraceMessage::TRAFFIC_COMMAND))
    {
        if (!obj_osi_external.tc->SerializeToString(&osiTrafficCommand.traffic_command))
        {
            LOG_ERROR("Failed serialize OSI TrafficCommand");
            return -1;
        }
        osiTrafficCommand.size = static_cast<unsigned int>(osiTrafficCommand.traffic_command.size());
    }
    if (IsFileOpen(OSITraceMessage::TRAFFIC_COMMAND) && !WriteOSIFile(OSITraceMessage::TRAFFIC_COMMAND, osiTrafficCommand.traffic_command))
    {
        return -1;
    }

    return 0;
}

int OSIReporter::CreateSensorViewFromSensorData(const osi3::SensorData &sd)
{
    obj_osi_external.sv->Clear();
    for (int i = 0; i < sd.moving_object_size(); i++)
    {
        CreateMovingObjectFromSensorData(sd, i);
    }

    for (int i = 0; i < sd.lane_boundary_size(); i++)
    {
        CreateLaneBoundaryFromSensordata(sd, i);
    }
    return 0;
}

void OSIReporter::CreateMovingObjectFromSensorData(const osi3::SensorData &sd, int obj_nr)
{
    osi3::DetectedMovingObject object = sd.moving_object(obj_nr);
    double                     x      = object.base().position().x() + sd.mounting_position().position().x();
    double                     y      = object.base().position().y() + sd.mounting_position().position().y();
    double                     z      = object.base().position().z();
    double                     yaw    = object.base().orientation().yaw();

    yaw = sd.mounting_position().orientation().yaw() + yaw;
    yaw = sd.host_vehicle_location().orientation().yaw() + yaw;

    // Local2GlobalCoordinates(x, y,
    //     sd.mounting_position().position().x(),
    //     sd.mounting_position().position().y(),
    //     sd.mounting_position().orientation().yaw(), x,y);
    //
    //
    // Local2GlobalCoordinates(x, y,
    //     sd.host_vehicle_location().position().x(),
    //     sd.host_vehicle_location().position().y(),
    //     sd.host_vehicle_location().orientation().yaw(), x,y);

    osi3::MovingObject *obj = obj_osi_external.sv->mutable_global_ground_truth()->add_moving_object();

    obj->mutable_id()->set_value(object.header().tracking_id().value());
    obj->mutable_base()->mutable_position()->set_x(x);
    obj->mutable_base()->mutable_position()->set_y(y);
    obj->mutable_base()->mutable_position()->set_z(z);
    obj->mutable_base()->mutable_orientation()->set_yaw(yaw);

    obj->mutable_base()->mutable_dimension()->set_height(object.base().dimension().height());
    obj->mutable_base()->mutable_dimension()->set_length(object.base().dimension().length());
    obj->mutable_base()->mutable_dimension()->set_width(object.base().dimension().width());
}

void OSIReporter::CreateLaneBoundaryFromSensordata(const osi3::SensorData &sd, int lane_boundary_nr)
{
    osi3::DetectedLaneBoundary lane_boundary     = sd.lane_boundary(lane_boundary_nr);
    osi3::LaneBoundary        *new_lane_boundary = obj_osi_external.sv->mutable_global_ground_truth()->add_lane_boundary();

    for (int i = 0; i < sd.lane_boundary(lane_boundary_nr).boundary_line_size(); i++)
    {
        double x = lane_boundary.boundary_line(i).position().x() + sd.mounting_position().position().x();
        double y = lane_boundary.boundary_line(i).position().y() + sd.mounting_position().position().y();
        double z = lane_boundary.boundary_line(i).position().z();

        // Local2GlobalCoordinates(x, y,
        //     sd.mounting_position().position().x(),
        //     sd.mounting_position().position().y(),
        //     sd.mounting_position().orientation().yaw(), x, y);
        //
        // Local2GlobalCoordinates(x, y,
        //    sd.host_vehicle_location().position().x(),
        //    sd.host_vehicle_location().position().y(),
        //    sd.host_vehicle_location().orientation().yaw(), x,y);

        new_lane_boundary->mutable_id()->set_value(lane_boundary.header().ground_truth_id().at(0).value());
        osi3::LaneBoundary_BoundaryPoint *boundary_point = new_lane_boundary->add_boundary_line();

        boundary_point->mutable_position()->set_x(x);
        boundary_point->mutable_position()->set_y(y);
        boundary_point->mutable_position()->set_z(z);
    }
}

const char *OSIReporter::GetOSIGroundTruth(int *size)
{
    if (!(GetUDPClientStatus() == 0 || IsFileOpen()))
    {
        // Data has not been serialized
        obj_osi_external.gt->SerializeToString(&osiGroundTruth.ground_truth);
        osiGroundTruth.size = static_cast<unsigned int>(obj_osi_external.gt->ByteSizeLong());
    }
    *size = static_cast<int>(osiGroundTruth.size);
    return osiGroundTruth.ground_truth.data();
}

const char *OSIReporter::GetOSIGroundTruthRaw()
{
    return reinterpret_cast<char *>(obj_osi_external.gt);
}

const char *OSIReporter::GetOSITrafficCommandRaw()
{
    return reinterpret_cast<char *>(obj_osi_external.tc);
}

const char *OSIReporter::GetOSIRoadLane(const std::vector<scenarioengine::Object *> &objects, int *size, int object_id)
{
    // Check if object_id exists
    if (object_id >= static_cast<int>(objects.size()))
    {
        LOG_ERROR("Object {} not available, only {} registered", object_id, objects.size());
        *size = 0;
        return 0;
    }

    if (object_id < 0)
    {
        LOG_ERROR("Invalid object_id {}", object_id);
        return 0;
    }

    // Find position of the object
    roadmanager::Position pos;
    for (size_t i = 0; i < objects.size(); i++)
    {
        if (object_id == objects[i]->GetId())
        {
            pos = objects[i]->pos_;
            break;
        }
    }

    // find the lane in the sensor view and save its index in the sensor view
    id_t  lane_id_of_vehicle = pos.GetLaneGlobalId();
    idx_t idx                = IDX_UNDEFINED;
    for (unsigned int i = 0; i < obj_osi_internal.ln.size(); i++)
    {
        osi3::Identifier identifier = obj_osi_internal.ln[i]->id();
        id_t             found_id   = static_cast<unsigned int>(identifier.value());
        if (found_id == lane_id_of_vehicle)
        {
            idx = i;
            break;
        }
    }
    if (idx == IDX_UNDEFINED)
    {
        LOG_ERROR("Failed to locate vehicle lane id!");
        return 0;
    }
    // serialize to string the single lane
    obj_osi_internal.ln[idx]->SerializeToString(&osiRoadLane.osi_lane_info);
    osiRoadLane.size = static_cast<unsigned int>(obj_osi_internal.ln[idx]->ByteSizeLong());
    *size            = static_cast<int>(osiRoadLane.size);
    return osiRoadLane.osi_lane_info.data();
}

const char *OSIReporter::GetOSIRoadLaneBoundary(int *size, int g_id)
{
    // find the lane bounday in the sensor view and save its index
    int idx = -1;
    for (unsigned int i = 0; i < obj_osi_internal.lnb.size(); i++)
    {
        osi3::Identifier identifier = obj_osi_internal.lnb[i]->id();
        int              found_id   = static_cast<int>(identifier.value());
        if (found_id == g_id)
        {
            idx = static_cast<int>(i);
            break;
        }
    }

    if (idx == -1)
    {
        return 0;
    }

    // serialize to string the single lane
    obj_osi_internal.lnb[static_cast<unsigned int>(idx)]->SerializeToString(&osiRoadLaneBoundary.osi_lane_boundary_info);
    osiRoadLaneBoundary.size = static_cast<unsigned int>(obj_osi_internal.lnb[static_cast<unsigned int>(idx)]->ByteSizeLong());
    *size                    = static_cast<int>(osiRoadLaneBoundary.size);
    return osiRoadLaneBoundary.osi_lane_boundary_info.data();
}

bool OSIReporter::IsCentralOSILane(int lane_idx)
{
    // to check if the lane is a central lane we check if the right and left lane boundary have the same global id.
    osi3::Identifier Left_lb_id = obj_osi_internal.ln[static_cast<unsigned int>(lane_idx)]->mutable_classification()->left_lane_boundary_id(0);
    int              left_lb_id = static_cast<int>(Left_lb_id.value());

    osi3::Identifier Right_lb_id = obj_osi_internal.ln[static_cast<unsigned int>(lane_idx)]->mutable_classification()->right_lane_boundary_id(0);
    int              right_lb_id = static_cast<int>(Right_lb_id.value());

    if (left_lb_id == right_lb_id)
    {
        return true;
    }
    else
    {
        return false;
    }
}

idx_t OSIReporter::GetLaneIdxfromIdOSI(id_t lane_id)
{
    id_t idx = ID_UNDEFINED;
    for (unsigned int i = 0; i < obj_osi_internal.ln.size(); i++)
    {
        osi3::Identifier identifier = obj_osi_internal.ln[i]->id();
        id_t             found_id   = static_cast<unsigned int>(identifier.value());
        if (found_id == lane_id)
        {
            idx = i;
            break;
        }
    }
    return idx;
}

osi3::Lane *OSIReporter::GetOSILaneFromGlobalId(id_t g_id)
{
    auto it = std::lower_bound(obj_osi_internal.ln.begin(),
                               obj_osi_internal.ln.end(),
                               g_id,
                               [](osi3::Lane *lane, id_t gid) { return lane->id().value() < gid; });

    if (it != obj_osi_internal.ln.end() && (*it)->id().value() == g_id)
    {
        return *it;
    }

    return nullptr;
}

void OSIReporter::GetOSILaneBoundaryIds(const std::vector<scenarioengine::Object *> &objects, std::vector<id_t> &ids, int object_id)
{
    idx_t             idx_central, idx_left, idx_right;
    id_t              left_lb_id, right_lb_id;
    id_t              far_left_lb_id, far_right_lb_id;
    std::vector<id_t> final_lb_ids;

    // Check if object_id exists
    if (static_cast<unsigned int>(object_id) >= objects.size())
    {
        LOG_ERROR("Object {} not available, only {} registered", object_id, objects.size());
        ids = {ID_UNDEFINED, ID_UNDEFINED, ID_UNDEFINED, ID_UNDEFINED};
        return;
    }

    // Find position of the object
    roadmanager::Position *pos = nullptr;
    for (size_t i = 0; i < objects.size(); i++)
    {
        if (object_id == objects[i]->id_)
        {
            pos = &objects[i]->pos_;
            break;
        }
    }

    if (pos == nullptr)
    {
        LOG_WARN("GetOSILaneBoundaryIds: Object {} not found", object_id);
        return;
    }

    // find the lane in the sensor view and save its index
    id_t lane_id_of_vehicle = pos->GetLaneGlobalId();
    idx_central             = GetLaneIdxfromIdOSI(lane_id_of_vehicle);

    // find left and right lane boundary ids of central lane
    if (obj_osi_internal.ln[idx_central]->mutable_classification()->left_lane_boundary_id_size() == 0)
    {
        left_lb_id = ID_UNDEFINED;
    }
    else
    {
        osi3::Identifier left_lane = obj_osi_internal.ln[idx_central]->mutable_classification()->left_lane_boundary_id(0);
        left_lb_id                 = static_cast<unsigned int>(left_lane.value());
    }

    if (obj_osi_internal.ln[idx_central]->mutable_classification()->right_lane_boundary_id_size() == 0)
    {
        right_lb_id = ID_UNDEFINED;
    }
    else
    {
        osi3::Identifier right_lane = obj_osi_internal.ln[idx_central]->mutable_classification()->right_lane_boundary_id(0);
        right_lb_id                 = static_cast<unsigned int>(right_lane.value());
    }

    // find first left lane
    if (obj_osi_internal.ln[idx_central]->mutable_classification()->left_adjacent_lane_id_size() == 0)
    {
        far_left_lb_id = ID_UNDEFINED;
    }
    else
    {
        osi3::Identifier Left_lane_id = obj_osi_internal.ln[idx_central]->mutable_classification()->left_adjacent_lane_id(0);
        id_t             left_lane_id = static_cast<unsigned int>(Left_lane_id.value());
        idx_left                      = GetLaneIdxfromIdOSI(left_lane_id);

        // save left boundary of left lane as far left lane boundary of central lane
        if (obj_osi_internal.ln[idx_left]->mutable_classification()->left_lane_boundary_id_size() == 0)
        {
            far_left_lb_id = ID_UNDEFINED;
        }
        else
        {
            osi3::Identifier Far_left_lb_id = obj_osi_internal.ln[idx_left]->mutable_classification()->left_lane_boundary_id(0);
            far_left_lb_id                  = static_cast<unsigned int>(Far_left_lb_id.value());
        }
    }

    // now find first right lane
    if (obj_osi_internal.ln[idx_central]->mutable_classification()->right_adjacent_lane_id_size() == 0)
    {
        far_right_lb_id = ID_UNDEFINED;
    }
    else
    {
        osi3::Identifier Right_lane_id = obj_osi_internal.ln[idx_central]->mutable_classification()->right_adjacent_lane_id(0);
        id_t             right_lane_id = static_cast<unsigned int>(Right_lane_id.value());
        idx_right                      = GetLaneIdxfromIdOSI(right_lane_id);

        // save right boundary of right lane as far right lane boundary of central lane
        if (obj_osi_internal.ln[idx_right]->mutable_classification()->right_lane_boundary_id_size() == 0)
        {
            far_right_lb_id = ID_UNDEFINED;
        }
        else
        {
            osi3::Identifier Far_right_lb_id = obj_osi_internal.ln[idx_right]->mutable_classification()->right_lane_boundary_id(0);
            far_right_lb_id                  = static_cast<unsigned int>(Far_right_lb_id.value());
        }
    }

    // push all ids into output vector
    final_lb_ids.push_back(far_left_lb_id);
    final_lb_ids.push_back(left_lb_id);
    final_lb_ids.push_back(right_lb_id);
    final_lb_ids.push_back(far_right_lb_id);

    ids = final_lb_ids;

    return;
}

const char *OSIReporter::GetOSISensorDataRaw()
{
    return reinterpret_cast<const char *>(obj_osi_internal.sd);
}

osi3::SensorView *OSIReporter::GetSensorView()
{
    return obj_osi_external.sv;
}

int OSIReporter::SetOSITimeStampExplicit(unsigned long long nanoseconds)
{
    SE_Env::Inst().SetOSITimeStamp(nanoseconds);
    return 0;
}

void OSIReporter::SetStationaryModelReference(std::string model_reference)
{
    // Check registered paths for model3d
    stationary_model_reference = model_reference;
}

void OSIReporter::UpdateEnvironment(const OSCEnvironment &environment)
{
    if (environment.IsEnvironment())
    {
        obj_osi_external.gt->clear_environmental_conditions();
        if (environment.IsWeatherSet())
        {
            UpdateEnvironmentWeather(environment);
        }
        if (environment.IsTimeOfDaySet())
        {
            UpdateEnvironmentTimeOfDay(environment);
        }
        if (environment.IsRoadConditionSet())
        {
            UpdateEnvironmentRoadCondition(environment);
        }
    }
}

void OSIReporter::UpdateEnvironmentRoadCondition(const OSCEnvironment &environment)
{
    // water film height is derived from the wetness of the road condition, dry road if no wetness given
    const double water_film = environment.GetWaterFilmHeight();
    if (surface_water_film_.has_value() && water_film == surface_water_film_.value())
    {
        return;  // no change, avoid looping over all lanes
    }

    // OpenSCENARIO defines the wetness globally, while OSI defines the road condition per lane.
    // Hence apply the same water film height to all lanes.
    for (int i = 0; i < obj_osi_internal.static_gt->lane_size(); i++)
    {
        obj_osi_internal.static_gt->mutable_lane(i)->mutable_classification()->mutable_road_condition()->set_surface_water_film(water_film);
    }
    surface_water_film_ = water_film;
}

void OSIReporter::UpdateEnvironmentWeather(const OSCEnvironment &environment)
{
    if (environment.IsAtmosphericPressureSet())
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_atmospheric_pressure(environment.GetAtmosphericPressure());
    }
    if (environment.IsTemperatureSet())
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_temperature(environment.GetTemperature());
    }
    if (environment.IsFractionalCloudStateSet())
    {
        UpdateEnvironmentFractionalCloudState(environment);
    }
    if (environment.IsSunSet())
    {
        UpdateEnvironmentSun(environment);
    }
    if (environment.IsFogSet())
    {
        scenarioengine::Fog fog = environment.GetFog();
        UpdateEnvironmentFog(fog.visibility_range);
    }
    if (environment.IsPrecipitationIntensitySet())
    {
        UpdateEnvironmentPrecipitation(environment.GetPrecipitationIntensity());
    }
    if (environment.IsWindSet())
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_wind()->set_origin_direction(environment.GetWind().direction);
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_wind()->set_speed(environment.GetWind().speed);
    }
}

void OSIReporter::UpdateEnvironmentFractionalCloudState(const OSCEnvironment &environment)
{
    if (environment.GetFractionalCloudState() == "zeroOktas")
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_clouds()->set_fractional_cloud_cover(
            osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_ZERO_OKTAS);
    }
    else if (environment.GetFractionalCloudState() == "oneOktas")
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_clouds()->set_fractional_cloud_cover(
            osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_ONE_OKTAS);
    }
    else if (environment.GetFractionalCloudState() == "twoOktas")
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_clouds()->set_fractional_cloud_cover(
            osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_TWO_OKTAS);
    }
    else if (environment.GetFractionalCloudState() == "threeOktas")
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_clouds()->set_fractional_cloud_cover(
            osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_THREE_OKTAS);
    }
    else if (environment.GetFractionalCloudState() == "fourOktas")
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_clouds()->set_fractional_cloud_cover(
            osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_FOUR_OKTAS);
    }
    else if (environment.GetFractionalCloudState() == "fiveOktas")
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_clouds()->set_fractional_cloud_cover(
            osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_FIVE_OKTAS);
    }
    else if (environment.GetFractionalCloudState() == "sixOktas")
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_clouds()->set_fractional_cloud_cover(
            osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_SIX_OKTAS);
    }
    else if (environment.GetFractionalCloudState() == "sevenOktas")
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_clouds()->set_fractional_cloud_cover(
            osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_SEVEN_OKTAS);
    }
    else if (environment.GetFractionalCloudState() == "eightOktas")
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_clouds()->set_fractional_cloud_cover(
            osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_EIGHT_OKTAS);
    }
    else if (environment.GetFractionalCloudState() == "nineOktas")
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_clouds()->set_fractional_cloud_cover(
            osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_SKY_OBSCURED);
    }
    else
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_clouds()->set_fractional_cloud_cover(
            osi3::EnvironmentalConditions_CloudLayer_FractionalCloudCover_FRACTIONAL_CLOUD_COVER_OTHER);
    }
}

void OSIReporter::UpdateEnvironmentSun(const OSCEnvironment &environment)
{
    obj_osi_external.gt->mutable_environmental_conditions()->mutable_sun()->set_elevation(environment.GetSun().elevation);
    obj_osi_external.gt->mutable_environmental_conditions()->mutable_sun()->set_azimuth(environment.GetSun().azimuth);
    if (environment.IsSunIntensitySet())
    {
        double intensity = environment.GetSunIntensity();
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_sun()->set_intensity(intensity);
        if (intensity > 10000)
        {
            obj_osi_external.gt->mutable_environmental_conditions()->set_ambient_illumination(
                osi3::EnvironmentalConditions_AmbientIllumination_AMBIENT_ILLUMINATION_LEVEL9);
        }
        else if (intensity > 1000)
        {
            obj_osi_external.gt->mutable_environmental_conditions()->set_ambient_illumination(
                osi3::EnvironmentalConditions_AmbientIllumination_AMBIENT_ILLUMINATION_LEVEL8);
        }
        else if (intensity > 400)
        {
            obj_osi_external.gt->mutable_environmental_conditions()->set_ambient_illumination(
                osi3::EnvironmentalConditions_AmbientIllumination_AMBIENT_ILLUMINATION_LEVEL7);
        }
        else if (intensity > 20)
        {
            obj_osi_external.gt->mutable_environmental_conditions()->set_ambient_illumination(
                osi3::EnvironmentalConditions_AmbientIllumination_AMBIENT_ILLUMINATION_LEVEL6);
        }
        else if (intensity > 10)
        {
            obj_osi_external.gt->mutable_environmental_conditions()->set_ambient_illumination(
                osi3::EnvironmentalConditions_AmbientIllumination_AMBIENT_ILLUMINATION_LEVEL5);
        }
        else if (intensity > 3)
        {
            obj_osi_external.gt->mutable_environmental_conditions()->set_ambient_illumination(
                osi3::EnvironmentalConditions_AmbientIllumination_AMBIENT_ILLUMINATION_LEVEL4);
        }
        else if (intensity > 1)
        {
            obj_osi_external.gt->mutable_environmental_conditions()->set_ambient_illumination(
                osi3::EnvironmentalConditions_AmbientIllumination_AMBIENT_ILLUMINATION_LEVEL3);
        }
        else if (intensity > 0.01)
        {
            obj_osi_external.gt->mutable_environmental_conditions()->set_ambient_illumination(
                osi3::EnvironmentalConditions_AmbientIllumination_AMBIENT_ILLUMINATION_LEVEL2);
        }
        else if (intensity > 0)
        {
            obj_osi_external.gt->mutable_environmental_conditions()->set_ambient_illumination(
                osi3::EnvironmentalConditions_AmbientIllumination_AMBIENT_ILLUMINATION_LEVEL1);
        }
        else
        {
            obj_osi_external.gt->mutable_environmental_conditions()->set_ambient_illumination(
                osi3::EnvironmentalConditions_AmbientIllumination_AMBIENT_ILLUMINATION_OTHER);
        }
    }
}

void OSIReporter::UpdateEnvironmentTimeOfDay(const OSCEnvironment &environment)
{
    const auto time_of_day = environment.GetTimeOfDay();
    if (!environment_time_of_day_cache_.has_value() || environment_time_of_day_cache_->datetime != time_of_day.datetime)
    {
        int64_t epoch_time = 0;
        if (!ParseDateTimeToUTC(time_of_day.datetime, epoch_time))
        {
            epoch_time = -1;
        }

        environment_time_of_day_cache_ = EnvironmentTimeOfDayCache{time_of_day.datetime, epoch_time, GetSecondsSinceMidnight(time_of_day.datetime)};
    }

    const auto &cached_time_of_day = *environment_time_of_day_cache_;
    if (!time_of_day.animation)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->mutable_time_of_day()->set_seconds_since_midnight(
            cached_time_of_day.seconds_since_midnight);

        obj_osi_external.gt->mutable_environmental_conditions()->set_unix_timestamp(cached_time_of_day.epoch_time);
    }
    else
    {
        auto dyn_gt_timestamp = obj_osi_external.gt->mutable_timestamp()->seconds();
        if (!environment_timestamp_offset_.has_value() && dyn_gt_timestamp > 0)
        {
            environment_timestamp_offset_ = dyn_gt_timestamp;
        }

        obj_osi_external.gt->mutable_environmental_conditions()->mutable_time_of_day()->set_seconds_since_midnight(
            cached_time_of_day.seconds_since_midnight + static_cast<uint32_t>(dyn_gt_timestamp - environment_timestamp_offset_.value_or(0)));

        obj_osi_external.gt->mutable_environmental_conditions()->set_unix_timestamp(
            cached_time_of_day.epoch_time + dyn_gt_timestamp - environment_timestamp_offset_.value_or(0));  // plus simulation time, nanosec is wrong
    }
}

void OSIReporter::UpdateEnvironmentFog(const double visibility_range)
{
    if (visibility_range > 40000)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_fog(osi3::EnvironmentalConditions_Fog_FOG_EXCELLENT_VISIBILITY);
    }
    else if (visibility_range > 10000)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_fog(osi3::EnvironmentalConditions_Fog_FOG_GOOD_VISIBILITY);
    }
    else if (visibility_range > 4000)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_fog(osi3::EnvironmentalConditions_Fog_FOG_MODERATE_VISIBILITY);
    }
    else if (visibility_range > 2000)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_fog(osi3::EnvironmentalConditions_Fog_FOG_POOR_VISIBILITY);
    }
    else if (visibility_range > 1000)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_fog(osi3::EnvironmentalConditions_Fog_FOG_MIST);
    }
    else if (visibility_range > 200)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_fog(osi3::EnvironmentalConditions_Fog_FOG_LIGHT);
    }
    else if (visibility_range > 50)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_fog(osi3::EnvironmentalConditions_Fog_FOG_THICK);
    }
    else if (visibility_range >= 0)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_fog(osi3::EnvironmentalConditions_Fog_FOG_DENSE);
    }
    else
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_fog(osi3::EnvironmentalConditions_Fog_FOG_OTHER);
    }
}

void OSIReporter::UpdateEnvironmentPrecipitation(const double precipitation_intensity)
{
    if (precipitation_intensity > 149)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_precipitation(osi3::EnvironmentalConditions_Precipitation_PRECIPITATION_EXTREME);
    }
    else if (precipitation_intensity > 34)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_precipitation(
            osi3::EnvironmentalConditions_Precipitation_PRECIPITATION_VERY_HEAVY);
    }
    else if (precipitation_intensity > 8.1)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_precipitation(osi3::EnvironmentalConditions_Precipitation_PRECIPITATION_HEAVY);
    }
    else if (precipitation_intensity > 1.9)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_precipitation(
            osi3::EnvironmentalConditions_Precipitation_PRECIPITATION_MODERATE);
    }
    else if (precipitation_intensity > 0.5)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_precipitation(osi3::EnvironmentalConditions_Precipitation_PRECIPITATION_LIGHT);
    }
    else if (precipitation_intensity > 0.1)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_precipitation(
            osi3::EnvironmentalConditions_Precipitation_PRECIPITATION_VERY_LIGHT);
    }
    else if (precipitation_intensity >= 0)
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_precipitation(osi3::EnvironmentalConditions_Precipitation_PRECIPITATION_NONE);
    }
    else
    {
        obj_osi_external.gt->mutable_environmental_conditions()->set_precipitation(osi3::EnvironmentalConditions_Precipitation_PRECIPITATION_OTHER);
    }
}

// enum mappings
osi3::TrafficLight_Classification_Color OSIReporter::LampColorMap(roadmanager::LampColor c)
{
    switch (c)
    {
        case roadmanager::LampColor::COLOR_UNKNOWN:
            return osi3::TrafficLight_Classification_Color_COLOR_UNKNOWN;
        case roadmanager::LampColor::COLOR_OTHER:
            return osi3::TrafficLight_Classification_Color_COLOR_OTHER;
        case roadmanager::LampColor::COLOR_RED:
            return osi3::TrafficLight_Classification_Color_COLOR_RED;
        case roadmanager::LampColor::COLOR_YELLOW:
            return osi3::TrafficLight_Classification_Color_COLOR_YELLOW;
        case roadmanager::LampColor::COLOR_GREEN:
            return osi3::TrafficLight_Classification_Color_COLOR_GREEN;
        case roadmanager::LampColor::COLOR_BLUE:
            return osi3::TrafficLight_Classification_Color_COLOR_BLUE;
        case roadmanager::LampColor::COLOR_WHITE:
            return osi3::TrafficLight_Classification_Color_COLOR_WHITE;
        default:
            return osi3::TrafficLight_Classification_Color_COLOR_UNKNOWN;
    }
}

osi3::TrafficLight_Classification_Icon OSIReporter::LampIconMap(roadmanager::LampIcon i)
{
    switch (i)
    {
        case roadmanager::LampIcon::ICON_UNKNOWN:
            return osi3::TrafficLight_Classification_Icon_ICON_UNKNOWN;
        case roadmanager::LampIcon::ICON_OTHER:
            return osi3::TrafficLight_Classification_Icon_ICON_OTHER;
        case roadmanager::LampIcon::ICON_NONE:
            return osi3::TrafficLight_Classification_Icon_ICON_NONE;
        case roadmanager::LampIcon::ICON_ARROW_STRAIGHT_AHEAD:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_STRAIGHT_AHEAD;
        case roadmanager::LampIcon::ICON_ARROW_LEFT:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_LEFT;
        case roadmanager::LampIcon::ICON_ARROW_DIAG_LEFT:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_DIAG_LEFT;
        case roadmanager::LampIcon::ICON_ARROW_STRAIGHT_AHEAD_LEFT:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_STRAIGHT_AHEAD_LEFT;
        case roadmanager::LampIcon::ICON_ARROW_RIGHT:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_RIGHT;
        case roadmanager::LampIcon::ICON_ARROW_DIAG_RIGHT:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_DIAG_RIGHT;
        case roadmanager::LampIcon::ICON_ARROW_STRAIGHT_AHEAD_RIGHT:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_STRAIGHT_AHEAD_RIGHT;
        case roadmanager::LampIcon::ICON_ARROW_LEFT_RIGHT:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_LEFT_RIGHT;
        case roadmanager::LampIcon::ICON_ARROW_DOWN:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_DOWN;
        case roadmanager::LampIcon::ICON_ARROW_DOWN_LEFT:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_DOWN_LEFT;
        case roadmanager::LampIcon::ICON_ARROW_DOWN_RIGHT:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_DOWN_RIGHT;
        case roadmanager::LampIcon::ICON_ARROW_CROSS:
            return osi3::TrafficLight_Classification_Icon_ICON_ARROW_CROSS;
        case roadmanager::LampIcon::ICON_PEDESTRIAN:
            return osi3::TrafficLight_Classification_Icon_ICON_PEDESTRIAN;
        case roadmanager::LampIcon::ICON_WALK:
            return osi3::TrafficLight_Classification_Icon_ICON_WALK;
        case roadmanager::LampIcon::ICON_DONT_WALK:
            return osi3::TrafficLight_Classification_Icon_ICON_DONT_WALK;
        case roadmanager::LampIcon::ICON_BICYCLE:
            return osi3::TrafficLight_Classification_Icon_ICON_BICYCLE;
        case roadmanager::LampIcon::ICON_PEDESTRIAN_AND_BICYCLE:
            return osi3::TrafficLight_Classification_Icon_ICON_PEDESTRIAN_AND_BICYCLE;
        case roadmanager::LampIcon::ICON_COUNTDOWN_SECONDS:
            return osi3::TrafficLight_Classification_Icon_ICON_COUNTDOWN_SECONDS;
        case roadmanager::LampIcon::ICON_COUNTDOWN_PERCENT:
            return osi3::TrafficLight_Classification_Icon_ICON_COUNTDOWN_PERCENT;
        case roadmanager::LampIcon::ICON_TRAM:
            return osi3::TrafficLight_Classification_Icon_ICON_TRAM;
        case roadmanager::LampIcon::ICON_BUS:
            return osi3::TrafficLight_Classification_Icon_ICON_BUS;
        case roadmanager::LampIcon::ICON_BUS_AND_TRAM:
            return osi3::TrafficLight_Classification_Icon_ICON_BUS_AND_TRAM;
        default:
            return osi3::TrafficLight_Classification_Icon_ICON_UNKNOWN;
    }
}

osi3::TrafficLight_Classification_Mode OSIReporter::LampModeMap(roadmanager::Signal::LampMode m)
{
    switch (m)
    {
        case roadmanager::Signal::LampMode::MODE_UNKNOWN:
            return osi3::TrafficLight_Classification_Mode_MODE_UNKNOWN;
        case roadmanager::Signal::LampMode::MODE_OTHER:
            return osi3::TrafficLight_Classification_Mode_MODE_OTHER;
        case roadmanager::Signal::LampMode::MODE_OFF:
            return osi3::TrafficLight_Classification_Mode_MODE_OFF;
        case roadmanager::Signal::LampMode::MODE_CONSTANT:
            return osi3::TrafficLight_Classification_Mode_MODE_CONSTANT;
        case roadmanager::Signal::LampMode::MODE_FLASHING:
            return osi3::TrafficLight_Classification_Mode_MODE_FLASHING;
        case roadmanager::Signal::LampMode::MODE_COUNTING:
            return osi3::TrafficLight_Classification_Mode_MODE_COUNTING;
        default:
            return osi3::TrafficLight_Classification_Mode_MODE_UNKNOWN;
    }
}
