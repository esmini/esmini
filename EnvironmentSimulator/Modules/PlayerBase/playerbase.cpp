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

#include <iostream>
#include <string>
#include <random>

#include "PlayerServer.hpp"
#include "ScenarioEngine.hpp"
#include "RoadManager.hpp"
#include "CommonMini.hpp"
#include "Server.hpp"
#include "playerbase.hpp"
#include "helpText.hpp"
#include "OSCParameterDistribution.hpp"
#include "logger.hpp"
#include "Config.hpp"
#include "ConfigParser.hpp"

#ifdef _USE_OSG
#include "viewer.hpp"
#endif

using namespace scenarioengine;

#define GHOST_HEADSTART 2.5
#define TRAIL_Z_OFFSET  0.02

#ifdef _USE_OSG

static ImageCallBack imageCallback = {0, 0};

void RegisterImageCallback(viewer::ImageCallbackFunc func, void* data)
{
    imageCallback.func = func;
    imageCallback.data = data;
}
#endif

ScenarioPlayer::ScenarioPlayer(int argc, char* argv[])
    : maxStepSize(0.1),
      minStepSize(0.001),
      argc_(argc),
      argv_(argv),
      state_(PlayerState::PLAYER_STATE_PLAYING)
{
    quit_request              = false;
    threads                   = false;
    launch_server             = false;
    fixed_timestep_           = -1.0;
    osi_receiver_addr         = "";
    osi_updated_              = false;
    CSV_Log                   = NULL;
    osiReporter               = NULL;
    disable_controllers_      = false;
    frame_counter_            = 0;
    scenarioEngine            = nullptr;
    osiReporter               = nullptr;
    viewer_                   = nullptr;
    player_server_            = nullptr;
    vehicle_dynamics_enabled_ = false;

#ifdef _USE_OSG
    viewerState_ = ViewerState::VIEWER_STATE_NOT_STARTED;
#ifdef _USE_OSI
    OSISensorDetection = nullptr;
#endif  // _USE_OSI
#endif

    player_server_ = std::make_unique<PlayerServer>(this);
}

ScenarioPlayer::~ScenarioPlayer()
{
    if (launch_server)
    {
        StopServer();
    }

    if (SE_Env::Inst().GetOptions().GetOptionSet("player_server"))
    {
        player_server_->Stop();
    }

#ifdef _USE_OSG
    if (viewer_)
    {
        if (threads)
        {
            viewer_->SetQuitRequest(true);
            thread.Wait();
        }
        else
        {
            CloseViewer();
        }
    }
#endif  // _USE_OSG
    for (auto& s : sensor)
    {
        delete s;
    }
    if (scenarioEngine)
    {
        delete scenarioEngine;
        scenarioEngine = nullptr;
    }

#ifdef _USE_OSI
    if (osiReporter)
    {
        delete osiReporter;
        osiReporter = nullptr;
    }
#endif  // _USE_OSI

    SE_Env::Inst().GetOptions().Reset();
}

void ScenarioPlayer::SetOSIFileStatus(bool is_on, const char* filename)
{
    (void)is_on;
    (void)filename;
#ifdef _USE_OSI
    if (osiReporter)
    {
        if (is_on)
        {
            OpenOSIFile(filename, OSIReporter::OSITraceMessage::GROUND_TRUTH);
        }
        else
        {
            osiReporter->CloseOSIFile();
        }
    }
#endif  // _USE_OSI
}

#ifdef _USE_OSI
bool ScenarioPlayer::OpenOSIFile(const char* filename, OSIReporter::OSITraceMessage message)
{
    // Check if its a groundtruth message, if not we know its a TrafficCommand (for now)
    const bool ground_truth = message == OSIReporter::OSITraceMessage::GROUND_TRUTH;
    // Get the option of suffix depending on message type
    const std::string suffix_path = SE_Env::Inst().GetOptions().GetOptionValue(ground_truth ? "osi_file_suffix" : "osi_tc_file_suffix");
    // Extract suffix in case we have received a path and suffix
    std::string suffix = FileNameOf(suffix_path);
    // path is input filename, if set. Default value, indicated by '<#frames>', also means no explicit filename was set
    std::string path = (filename == nullptr || std::string(filename).find("<#frames>") != std::string::npos) ? "" : filename;
    // No path received through filename, then path is from the suffix option
    if (path.empty() || path == ".")
    {
        path = suffix_path.substr(0, suffix_path.size() - suffix.size());
    }
    if (suffix == ".")
    {
        suffix.clear();
    }
    // Create a filename based on ISO guidelines
    const std::string default_filename = osiReporter->CreateOSIFilename(ground_truth ? "gt" : "tc", suffix);
    path                               = esmini::common::ValidateAndCreateFilePath(path, default_filename, "osi");
    const bool is_iso_filename         = FileNameOf(path) == default_filename;
    if (!is_iso_filename && !suffix.empty())
    {
        path = FilePathWithoutExtOf(path) + "_" + suffix + FileNameExtOf(path);
    }
    if (OSCParameterDistribution::Inst().GetNumPermutations() > 0)
    {
        path = OSCParameterDistribution::Inst().AddInfoToFilepath(path);
    }
    return osiReporter->OpenOSIFile(path.c_str(), is_iso_filename, message);
}
#endif

void ScenarioPlayer::Draw()
{
    if (viewer_)
    {
#ifdef _USE_OSG
        if (!threads)
        {
            if (!viewer_->GetQuitRequest())
            {
                ViewerFrame();
            }

            if (viewer_->GetQuitRequest())
            {
                SetQuitRequest(true);
                CloseViewer();
            }
        }
#endif
    }
}

int ScenarioPlayer::Frame(double timestep_s, bool server_mode)
{
    int    retval        = 0;
    double ghost_solo_dt = (GetFixedTimestep() < 0.0) ? 0.05 : GetFixedTimestep();

    if (!IsPaused() || server_mode)
    {
#ifdef _USE_OSI
        if (osiReporter != nullptr)
        {
            osiReporter->SetUpdated(false);
        }
#endif

        scenarioEngine->mutex_.Lock();

        DirtyBits::SetReadFront();
        retval = ScenarioFrame(timestep_s, true);

        if (SE_Env::Inst().GetGhostMode() != GhostMode::NORMAL)
        {
            while (retval == 0 && SE_Env::Inst().GetGhostMode() != GhostMode::NORMAL && !IsQuitRequested())
            {
                Draw();
                if (!IsPaused() && !IsQuitRequested())
                {
                    scenarioEngine->ClearDirtyBits();
                    retval = ScenarioFrame(ghost_solo_dt, false);
                }
            }
        }

        if (GetState() == PlayerState::PLAYER_STATE_STEP)
        {
            SetState(PlayerState::PLAYER_STATE_PAUSE);
        }
        scenarioEngine->mutex_.Unlock();
    }

    if (!server_mode)
    {
        static bool messageShown = false;
        Draw();

        if (scenarioEngine->getSimulationTime() > 3600 && !messageShown)
        {
            LOG_INFO("Info: Simulation time > 1 hour. Put a stopTrigger for automatic ending");
            messageShown = true;
        }

        if (player_server_)
        {
            player_server_->Step();
        }
    }

    if (!IsPaused() || server_mode)
    {
        if (retval == 0)
        {
            scenarioEngine->mutex_.Lock();
            ScenarioPostFrame();
            scenarioEngine->SwapAndClearDirtyBits();
            DirtyBits::SetReadBack();
            scenarioEngine->mutex_.Unlock();
        }
    }

    return retval;
}

int ScenarioPlayer::Frame(bool server_mode)
{
    double dt;

    if ((dt = GetFixedTimestep()) < 0.0)
    {
        static __int64 time_stamp = 0;
        return Frame(SE_getSimTimeStep(time_stamp, minStepSize, maxStepSize), server_mode);
    }
    else
    {
        return Frame(dt, server_mode);
    }
}

int ScenarioPlayer::ScenarioFrame(double timestep_s, bool keyframe)
{
    int retval = 0;
    mutex.Lock();

    if ((retval = scenarioEngine->step(timestep_s)) == 0)
    {
        if (keyframe)
        {
            // Check for any callbacks to be made
            for (size_t i = 0; i < objCallback.size(); i++)
            {
                Object* obj = scenarioEngine->entities_.GetObjectById(objCallback[i].id);
                if (obj != nullptr)
                {
                    objCallback[i].func(obj, objCallback[i].data);
                }
            }
        }

        // Prepare ground truth for OSI and other consumers, including any reported states from callbacks
        scenarioEngine->prepareGroundTruth(timestep_s);

        // Write to dat
        WriteStatesToFile(scenarioEngine->getSimulationTime(), timestep_s);

        scenarioEngine->storyBoard.ClearStateChanges();

        if (CSV_Log)
        {
            UpdateCSV_Log();
        }

        if (keyframe)
        {
            frame_counter_++;
        }
    }

    scenarioEngine->UpdateGhostMode();

    mutex.Unlock();

    quit_request |= scenarioEngine->GetQuitFlag();

    return retval;
}

void ScenarioPlayer::WriteStatesToFile(const double simulation_time, const double dt)
{
    if (dat_writer_.IsWriteFileOpen())
    {
        dat_writer_.SetSimulationTime(simulation_time, dt);
        dat_writer_.WriteDtToDat();
        dat_writer_.WriteEnvironmentToDat(scenarioEngine->environment);
        dat_writer_.WriteTrafficLightsToDat(roadmanager::Position::GetOpenDrive()->GetDynamicSignals());
        dat_writer_.WriteStoryBoardStateChangesToDat(scenarioEngine->storyBoard.GetChanges());
        dat_writer_.WriteObjectStatesToDat(scenarioEngine->entities_.object_);
        dat_writer_.SetTimestampWritten(false);
    }
}

int ScenarioPlayer::RecordToFile(std::string filename, std::string odr_filename, std::string model_filename, std::string git_rev)
{
    if (filename.empty())
    {
        LOG_ERROR("Filename is empty");
        return -1;
    }

    return dat_writer_.Init(filename, odr_filename, model_filename, git_rev);
}

void ScenarioPlayer::ScenarioPostFrame()
{
    mutex.Lock();

    for (size_t i = 0; i < sensor.size(); i++)
    {
        sensor[i]->Update();
    }
#ifdef _USE_OSI
    if (NEAR_NUMBERS(scenarioEngine->getSimulationTime(), scenarioEngine->GetTrueTime()))
    {
        // Update OSI info
        if (osiReporter->GetOSIFrequency() > 0)
        {
            osiReporter->ReportSensors(sensor);
            osiReporter->UpdateOSIGroundTruth(scenarioEngine->entities_.object_);
            osiReporter->UpdateOSITrafficCommand();
        }
    }
#endif  // _USE_OSI

    mutex.Unlock();
}

#ifdef _USE_OSG
void ScenarioPlayer::ViewerFrame()
{
    if (viewer_ == nullptr)
    {
        return;
    }

    if (scenarioEngine->environment.IsEnvironment() && !scenarioEngine->environment.IsEnvironmentUpdatedInViewer())
    {
        scenarioEngine->environment.SetEnvironmentUpdatedInViewer(true);
        viewer_->CreateWeatherGroup(scenarioEngine->environment);
    }

    mutex.Lock();

    // remove deleted cars
    osg::Vec4 trail_color;
    trail_color.set(SE_Color::Color2RBG(SE_Color::Color::BLUE)[0],
                    SE_Color::Color2RBG(SE_Color::Color::BLUE)[1],
                    SE_Color::Color2RBG(SE_Color::Color::BLUE)[2],
                    1.0);
    for (size_t i = 0; i < viewer_->entities_.size() && i < scenarioEngine->entities_.object_.size(); i++)
    {
        if (scenarioEngine->entities_.object_[i]->name_ != viewer_->entities_[i]->name_ ||
            scenarioEngine->entities_.object_[i]->GetModel3DFilename() != FileNameOf(viewer_->entities_[i]->filename_))
        {
            // Object has most probably been deleted from the entity list
            viewer_->RemoveCar(static_cast<int>(i));
            i--;  // test same object again against next in viewer list
        }
    }

    // Add missing cars
    while (viewer_->entities_.size() < scenarioEngine->entities_.object_.size())
    {
        Object* obj = scenarioEngine->entities_.object_[viewer_->entities_.size()];
        viewer_->AddEntityModel(viewer_->CreateEntityModel(obj->GetModel3DFullPath(),
                                                           trail_color,
                                                           obj->type_ == Object::Type::VEHICLE      ? viewer::EntityModel::EntityType::VEHICLE
                                                           : obj->type_ == Object::Type::PEDESTRIAN ? viewer::EntityModel::EntityType::MOVING
                                                                                                    : viewer::EntityModel::EntityType::ENTITY,
                                                           false,
                                                           obj->name_,
                                                           &obj->boundingbox_,
                                                           obj->refpoint_x_offset_,
                                                           obj->model3d_x_offset_,
                                                           &obj->outline_2d_,
                                                           obj->scaleMode_,
                                                           obj->GetColorStr()));

        // Connect callback for setting transparency
        viewer::VisibilityCallback* cb = new viewer::VisibilityCallback(obj, viewer_->entities_.back());
        viewer_->entities_.back()->lod_->setUpdateCallback(cb);

        // initialize vehicle dynamics from templates
        obj->pitch_spring_ = pitch_spring_template_;
        obj->roll_spring_  = roll_spring_template_;

        InitVehicleModel(obj, static_cast<viewer::CarModel*>(viewer_->entities_.back()));
    }

    // remove obsolete cars
    while (viewer_->entities_.size() > scenarioEngine->entities_.object_.size())
    {
        if (viewer_->entities_.back()->trajectory_->activeRMTrajectory_)
        {
            viewer_->entities_.back()->trajectory_->Disable();
        }
        viewer_->RemoveCar(static_cast<int>(viewer_->entities_.size() - 1));
    }

    // Visualize entities

    double dt = 0.0;
    if (vehicle_dynamics_enabled_)
    {
        dt = GetFixedTimestep();
        if (dt < 0.0)
        {
            static __int64 time_stamp = 0;
            dt                        = SE_getSimTimeStep(time_stamp, minStepSize, maxStepSize);
        }
    }

    for (size_t i = 0; i < scenarioEngine->entities_.object_.size(); i++)
    {
        viewer::EntityModel* entity = viewer_->entities_[i];
        Object*              obj    = scenarioEngine->entities_.object_[i];

        entity->UpdatePositionAndOrientation(&obj->pos_);

        if (vehicle_dynamics_enabled_)
        {
            DynamicPitchUpdate(obj, dt);
            DynamicRollUpdate(obj, dt);
        }

        if (obj->pos_.GetTrajectory() && obj->pos_.GetTrajectory() != entity->trajectory_->activeRMTrajectory_)
        {
            entity->trajectory_->SetActiveRMTrajectory(obj->pos_.GetTrajectory());
        }
        else if (entity->trajectory_->activeRMTrajectory_ && !obj->pos_.GetTrajectory())
        {
            // Trajectory has been deactivated on the entity, disable visualization
            entity->trajectory_->Disable();
        }

        if (obj->dirty_.Check(Object::DirtyBit::ROUTE))
        {
            entity->routewaypoints_->SetWayPoints(obj->pos_.GetRoute());
            obj->dirty_.ClearBits(Object::DirtyBit::ROUTE);
        }
        else if (entity->routewaypoints_->group_all_wp_->getNumChildren() && obj->pos_.GetRoute() == nullptr)
        {
            entity->routewaypoints_->SetWayPoints(nullptr);
        }

        if (entity->IsMoving())
        {
            if (entity->IsVehicle())
            {
                viewer::CarModel* car = static_cast<viewer::CarModel*>(entity);

                if (vehicle_dynamics_enabled_ && static_cast<Vehicle*>(obj)->TowVehicle() == nullptr)  // skip trailers
                {
                    double pitch_capped = ABS_LIMIT(obj->pitch_spring_.GetValue(), static_cast<Vehicle*>(obj)->GetAllowedPitch());
                    car->UpdateWheels(obj->wheel_angle_,
                                      obj->wheel_rot_,
                                      obj->front_axle_.positionX - obj->rear_axle_.positionX,
                                      obj->front_axle_.trackWidth,
                                      pitch_capped,
                                      obj->roll_spring_.GetValue());

                    car->UpdatePitchAndRoll(pitch_capped, obj->roll_spring_.GetValue());
                }
                else
                {
                    car->UpdateWheels(obj->wheel_angle_, obj->wheel_rot_);
                }

                if (this->scenarioEngine->scenarioReader->HasLightStateAction())
                {
                    car->UpdateLight(obj->vehLghtStsList);
                }
            }

            viewer::MovingModel* mov = static_cast<viewer::MovingModel*>(entity);

            for (size_t j = 0; j < obj->custom_sensor_.size(); j++)
            {
                if (j >= mov->custom_sensor_.size())
                {
                    // add sensor to viewer if not already present
                    mov->custom_sensor_.push_back(
                        viewer_->CreateSensor({obj->custom_sensor_[j].r, obj->custom_sensor_[j].g, obj->custom_sensor_[j].b},
                                              {obj->pos_.GetX(), obj->pos_.GetY(), obj->pos_.GetZ()},
                                              true,
                                              false,
                                              obj->custom_sensor_[j].radius,
                                              3));
                }
                if (mov->custom_sensor_[j]->IsVisible())
                {
                    viewer_->SensorSetPivotPos(mov->custom_sensor_[j], obj->pos_.GetX(), obj->pos_.GetY(), obj->pos_.GetZ());
                    viewer_->SensorSetTargetPos(mov->custom_sensor_[j], obj->custom_sensor_[j].x, obj->custom_sensor_[j].y, obj->custom_sensor_[j].z);
                    viewer_->UpdateSensor(mov->custom_sensor_[j]);
                }
            }

            if (mov->lookahead_sensor_ && mov->lookahead_sensor_->IsVisible())
            {
                viewer_->SensorSetPivotPos(mov->lookahead_sensor_, obj->pos_.GetX(), obj->pos_.GetY(), obj->pos_.GetZ());
                viewer_->SensorSetTargetPos(mov->lookahead_sensor_,
                                            obj->lookahead_sensor_pos_[0],
                                            obj->lookahead_sensor_pos_[1],
                                            obj->lookahead_sensor_pos_[2]);
                viewer_->UpdateSensor(mov->lookahead_sensor_);
            }

            if (mov->trail_sensor_ && mov->trail_sensor_->IsVisible())
            {
                viewer_->SensorSetPivotPos(mov->trail_sensor_, obj->trail_closest_pos_.x, obj->trail_closest_pos_.y, obj->trail_closest_pos_.z);
                viewer_->SensorSetTargetPos(mov->trail_sensor_, obj->pos_.GetX(), obj->pos_.GetY(), obj->pos_.GetZ());
                viewer_->UpdateSensor(mov->trail_sensor_);
            }

            if (odr_manager->GetNumOfRoads() > 0 && mov->road_sensor_)
            {
                mov->ShowRouteSensor(obj->pos_.GetRoute() ? true : false);
                viewer_->UpdateRoadSensors(mov->road_sensor_, mov->route_sensor_, mov->lane_sensor_, &obj->pos_, obj->GetCurrentLaneLayer());
            }
        }

        if (entity->trail_->pline_vertex_data_->size() > obj->trail_.GetNumberOfVertices())
        {
            // Reset the trail, probably there has been a ghost restart
            entity->trail_->Reset();
            for (unsigned int j = 0; j < obj->trail_.GetNumberOfVertices(); j++)
            {
                entity->trail_->AddPoint(obj->trail_.vertex_[j].x,
                                         obj->trail_.vertex_[j].y,
                                         obj->trail_.vertex_[j].z + (obj->GetId() + 1) * TRAIL_Z_OFFSET);
            }
        }

        if (obj->trail_.GetNumberOfVertices() > entity->trail_->pline_vertex_data_->size())
        {
            entity->trail_->AddPoint(obj->pos_.GetX(), obj->pos_.GetY(), obj->pos_.GetZ() + (obj->GetId() + 1) * TRAIL_Z_OFFSET);
        }

        // on screen text following each entity
        snprintf(entity->on_screen_info_.string_,
                 sizeof(entity->on_screen_info_.string_),
                 " %s (%d) %.2fm\n %.2fkm/h road %d lane %d/%.2f s %.2f\n x %.2f y %.2f hdg %.2f\n osi gid %u x %.2f y %.2f \n|",
                 obj->name_.c_str(),
                 obj->GetId(),
                 obj->odometer_,
                 3.6 * obj->speed_,
                 obj->pos_.GetTrackId(),
                 obj->pos_.GetLaneId(),
                 fabs(obj->pos_.GetOffset()) < SMALL_NUMBER ? 0 : obj->pos_.GetOffset(),
                 obj->pos_.GetS(),
                 obj->pos_.GetX(),
                 obj->pos_.GetY(),
                 obj->pos_.GetH(),
                 obj->g_id_,
                 obj->pos_.GetX() + obj->boundingbox_.center_.x_ * cos(obj->pos_.GetH()),
                 obj->pos_.GetY() + obj->boundingbox_.center_.x_ * sin(obj->pos_.GetH()));
        entity->on_screen_info_.osg_text_->setText(entity->on_screen_info_.string_);
    }

    for (size_t j = 0; j < sensorFrustum.size(); j++)
    {
        sensorFrustum[j]->Update();
    }

    // Update traffic light visualization
    for (const auto& signal : roadmanager::Position::GetOpenDrive()->GetDynamicSignals())
    {
        auto tl = dynamic_cast<roadmanager::TrafficLight*>(signal);
        if (tl != nullptr)
        {
            auto light_model = viewer_->roadGeom->GetTrafficLightModel(tl->GetId());
            if (light_model != nullptr)
            {
                for (size_t k = 0; k < light_model->GetNrLamps(); k++)
                {
                    auto lamp = tl->GetLamp(k);
                    if (lamp->ReadAndConsumeDirtyFlag())
                    {
                        light_model->SetState(k, lamp->GetMode() == roadmanager::Signal::LampMode::MODE_CONSTANT);
                    }
                }
            }
        }
    }

    // Update info text
    static char str_buf[128];
    if (viewer_->currentCarInFocus_ >= 0 && static_cast<unsigned int>(viewer_->currentCarInFocus_) < viewer_->entities_.size())
    {
        Object* obj_in_focus = scenarioEngine->entities_.object_[static_cast<unsigned int>(viewer_->currentCarInFocus_)];
        snprintf(str_buf,
                 sizeof(str_buf),
                 "%.2fs entity[%d]: %s (%d) %.2fkm/h %.2fm (%d, %d, %.2f, %.2f) / (%.2f, %.2f %.2f)",
                 scenarioEngine->getSimulationTime(),
                 viewer_->currentCarInFocus_,
                 obj_in_focus->name_.c_str(),
                 obj_in_focus->GetId(),
                 3.6 * obj_in_focus->speed_,
                 obj_in_focus->odometer_,
                 obj_in_focus->pos_.GetTrackId(),
                 obj_in_focus->pos_.GetLaneId(),
                 fabs(obj_in_focus->pos_.GetOffset()) < SMALL_NUMBER ? 0 : obj_in_focus->pos_.GetOffset(),
                 obj_in_focus->pos_.GetS(),
                 obj_in_focus->pos_.GetX(),
                 obj_in_focus->pos_.GetY(),
                 obj_in_focus->pos_.GetH());
    }
    else
    {
        if (viewer_->currentCarInFocus_ < 0 && viewer_->entities_.size() > 1)
        {
            snprintf(str_buf, sizeof(str_buf), "%.2fs Environment in focus", scenarioEngine->getSimulationTime());
        }
        else if (viewer_->currentCarInFocus_ > 0 && static_cast<unsigned int>(viewer_->currentCarInFocus_) >= viewer_->entities_.size())
        {
            snprintf(str_buf, sizeof(str_buf), "%.2fs All entities in focus", scenarioEngine->getSimulationTime());
        }
        else
        {
            snprintf(str_buf, sizeof(str_buf), "%.2fs", scenarioEngine->getSimulationTime());
        }
    }

    viewer_->SetInfoText(str_buf);

    mutex.Unlock();

    viewer_->Frame(scenarioEngine->getSimulationTime());
}

void ScenarioPlayer::DynamicPitchUpdate(Object* obj, double dt, double a_min, double a_max) const
{
    double a_clamped = CLAMP(obj->pos_.GetAccLong(), a_min, a_max);

    // Linear map
    double pitch_target = -(a_clamped / a_max) * pitch_limit_;
    if (NEAR_NUMBERS(obj->pos_.GetAccLong(), 0.0) || obj->pos_.GetVelLong() < 1.0)
    {
        pitch_target = 0.0;
    }

    obj->pitch_spring_.SetTargetValue(pitch_target);
    obj->pitch_spring_.Update(dt);
}

void ScenarioPlayer::DynamicRollUpdate(Object* obj, double dt, double a_min, double a_max) const
{
    double a_clamped = CLAMP(obj->pos_.GetAccLat(), a_min, a_max);

    // Linear map
    double roll_target = a_clamped / a_max * roll_limit_;
    if (NEAR_NUMBERS(obj->pos_.GetAccLat(), 0.0) || obj->pos_.GetVelLong() < 1.0)
    {
        roll_target = 0.0;
    }

    obj->roll_spring_.SetTargetValue(roll_target);
    obj->roll_spring_.Update(dt);
}

int ScenarioPlayer::SaveImagesToRAM(bool state)
{
    SE_Env::Inst().SaveImagesToRAM(state);

    if (viewer_)
    {
        viewer_->imageMutex.Lock();
        viewer_->UpdateOffScreenStatus();
        viewer_->imageMutex.Unlock();
        return 0;
    }

    return -1;
}

int ScenarioPlayer::SaveImagesToFile(int nrOfFrames)
{
    if (viewer_)
    {
        viewer_->imageMutex.Lock();
        viewer_->SaveImagesToFile(nrOfFrames);
        viewer_->imageMutex.Unlock();
        return 0;
    }

    return -1;
}

OffScreenImage* ScenarioPlayer::FetchCapturedImagePtr()
{
    static OffScreenImage img;

    if (viewer_ && viewer_->IsOffScreenRequested())
    {
        viewer_->renderSemaphore.Wait();  // Wait until rendering is done

        if (viewer_->capturedImage_.data == nullptr)
        {
            LOG_ERROR("FetchCapturedImagePtr Error: No image data");
            return nullptr;
        }

        viewer_->imageMutex.Lock();

        OffScreenImage* tmpImg = &viewer_->capturedImage_;

        if (tmpImg != nullptr)
        {
            // Check whether image data has to be allocated due to first time or changed window size
            if (img.height * img.width != tmpImg->height * tmpImg->width)
            {
                if (img.data != nullptr)
                {
                    free(img.data);
                }
                if (tmpImg->height * tmpImg->width > 0)
                {
                    img.data = static_cast<unsigned char*>(
                        malloc(static_cast<unsigned int>(tmpImg->pixelSize * tmpImg->height * tmpImg->width) * sizeof(unsigned char)));
                }
            }
            if (img.data != nullptr)
            {
                img.height      = tmpImg->height;
                img.width       = tmpImg->width;
                img.pixelSize   = tmpImg->pixelSize;
                img.pixelFormat = tmpImg->pixelFormat;
                memcpy(img.data, tmpImg->data, static_cast<unsigned int>(tmpImg->pixelSize * tmpImg->height * tmpImg->width) * sizeof(unsigned char));
            }
        }

        viewer_->imageMutex.Unlock();

        return &img;
    }

    return nullptr;
}

int ScenarioPlayer::AddCustomCamera(double x, double y, double z, double h, double p, bool fixed_pos)
{
    if (viewer_)
    {
        viewer_->AddCustomCamera(x, y, z, h, p, fixed_pos);
        viewer_->SetCameraMode(-1);  // activate last camera which is the one just added
        return viewer_->GetNumberOfCameraModes() - 1;
    }

    return -1;
}

int ScenarioPlayer::AddCustomCamera(double x, double y, double z, bool fixed_pos)
{
    if (viewer_)
    {
        viewer_->AddCustomCamera(x, y, z, fixed_pos);
        viewer_->SetCameraMode(-1);  // activate last camera which is the one just added
        return viewer_->GetNumberOfCameraModes() - 1;
    }

    return -1;
}

int ScenarioPlayer::AddCustomFixedTopCamera(double x, double y, double z, double rot)
{
    if (viewer_)
    {
        viewer_->AddCustomFixedTopCamera(x, y, z, rot);
        viewer_->SetCameraMode(-1);  // activate last camera which is the one just added
        return viewer_->GetNumberOfCameraModes() - 1;
    }

    return -1;
}

int ScenarioPlayer::AddCustomLightSource(double x, double y, double z, double intensity)
{
    if (viewer_)
    {
        return viewer_->AddCustomLightSource(x, y, z, intensity);
    }

    return -1;
}

void ScenarioPlayer::CloseViewer()
{
    if (viewer_ != nullptr)
    {
        viewer::Viewer* viewer_tmp = viewer_;
        viewer_                    = nullptr;
        delete viewer_tmp;
    }
    viewerState_ = ScenarioPlayer::ViewerState::VIEWER_STATE_DONE;
}

int ScenarioPlayer::InitViewer()
{
    std::string arg_str;

    SE_Options& opt = SE_Env::Inst().GetOptions();

    // osg::ArgumentParser modifies given args array so we copy it for safe modification
    std::vector<char*> args      = {argv_, std::next(argv_, argc_)};
    int                arg_count = static_cast<int>(args.size());

    // Create viewer
    osg::ArgumentParser arguments(&arg_count, args.data());
    viewer_ = new viewer::Viewer(roadmanager::Position::GetOpenDrive(),
                                 scenarioEngine->getSceneGraphFilename().c_str(),
                                 scenarioEngine->getScenarioFilename().c_str(),
                                 exe_path_.c_str(),
                                 arguments,
                                 &opt);

    if (viewer_->osgViewer_ == 0)
    {
        viewerState_ = ViewerState::VIEWER_STATE_FAILED;
        return -1;
    }

    viewer_->osgViewer_->setKeyEventSetsDone(0);  // Disable default Escape key event handler, take over control

    if ((arg_str = opt.GetOptionValue("info_text")) != "")
    {
        int mask = strtoi(arg_str);
        if (mask < 0 || mask > 3)
        {
            LOG_ERROR_AND_QUIT("Invalid on-screen info mode {}. Valid range is 0-3", mask);
        }
        viewer_->SetNodeMaskBits(roadgeom::NodeMask::NODE_MASK_INFO | roadgeom::NodeMask::NODE_MASK_INFO_PER_OBJ,
                                 mask * roadgeom::NodeMask::NODE_MASK_INFO);
    }

    viewer_->RegisterImageCallback(imageCallback.func, imageCallback.data);

    if (opt.GetOptionSet("capture_screen"))
    {
        LOG_INFO("Activate continuous screen capture");
        viewer_->SaveImagesToFile(-1);
    }

    if ((arg_str = opt.GetOptionValue("trail_mode")) != "")
    {
        int mask = strtoi(arg_str);
        if (mask < 0 || mask > 3)
        {
            LOG_ERROR_AND_QUIT("Invalid trail_mode {}. Valid range is 0-3", mask);
        }
        viewer_->SetNodeMaskBits(roadgeom::NodeMask::NODE_MASK_TRAIL_LINES | roadgeom::NodeMask::NODE_MASK_TRAIL_DOTS,
                                 mask * roadgeom::NodeMask::NODE_MASK_TRAIL_LINES);
    }

    if (opt.GetOptionSet("hide_trajectories"))
    {
        LOG_INFO("Hide trajectories");
        viewer_->ClearNodeMaskBits(roadgeom::NodeMask::NODE_MASK_TRAJECTORY_LINES);
    }

    if (opt.GetOptionValue("road_features") == "on")
    {
        viewer_->SetNodeMaskBits(roadgeom::NodeMask::NODE_MASK_ODR_FEATURES);
    }
    else if (opt.GetOptionValue("road_features") == "off")
    {
        viewer_->ClearNodeMaskBits(roadgeom::NodeMask::NODE_MASK_ODR_FEATURES);
    }

    std::string light_mode            = opt.GetOptionValueByEnum(esmini_options::CONFIG_ENUM::LIGHT_MODE);
    bool        has_lightstate_action = this->scenarioEngine->scenarioReader->HasLightStateAction();
    if (light_mode == "on" || (light_mode == "auto" && has_lightstate_action))
    {
        viewer_->SetNodeMaskBits(roadgeom::NodeMask::NODE_MASK_LIGHT_STATE);
    }
    else
    {
        viewer_->ClearNodeMaskBits(roadgeom::NodeMask::NODE_MASK_LIGHT_STATE);
    }
    viewer_->SetShowLights(has_lightstate_action);

    if (opt.GetOptionSet("hide_route_waypoints"))
    {
        LOG_INFO("Disable route waypoint visualization");
        viewer_->ClearNodeMaskBits(roadgeom::NodeMask::NODE_MASK_ROUTE_WAYPOINTS);
    }

    if (opt.GetOptionSet("osi_lines"))
    {
        viewer_->SetNodeMaskBits(roadgeom::NodeMask::NODE_MASK_OSI_LINES);
    }

    if (opt.GetOptionSet("osi_points"))
    {
        viewer_->SetNodeMaskBits(roadgeom::NodeMask::NODE_MASK_OSI_POINTS);
    }

    if (opt.GetOptionSet("sensors"))
    {
        viewer_->SetNodeMaskBits(roadgeom::NodeMask::NODE_MASK_OBJECT_SENSORS);
    }

    if ((arg_str = opt.GetOptionValue("camera_mode")) != "")
    {
        if (arg_str == "orbit")
        {
            viewer_->SetCameraMode(osgGA::RubberbandManipulator::RB_MODE_ORBIT);
        }
        else if (arg_str == "fixed")
        {
            viewer_->SetCameraMode(osgGA::RubberbandManipulator::RB_MODE_FIXED);
        }
        else if (arg_str == "flex")
        {
            viewer_->SetCameraMode(osgGA::RubberbandManipulator::RB_MODE_RUBBER_BAND);
        }
        else if (arg_str == "flex-orbit")
        {
            viewer_->SetCameraMode(osgGA::RubberbandManipulator::RB_MODE_RUBBER_BAND_ORBIT);
        }
        else if (arg_str == "top")
        {
            viewer_->SetCameraMode(osgGA::RubberbandManipulator::RB_MODE_TOP);
        }
        else if (arg_str == "driver")
        {
            viewer_->SetCameraMode(osgGA::RubberbandManipulator::RB_MODE_DRIVER);
        }
        else if (arg_str == "custom")
        {
            viewer_->SetCameraMode(osgGA::RubberbandManipulator::RB_MODE_CUSTOM);
        }
        else
        {
            LOG_INFO("Unsupported camera mode: {} - using default (orbit)", arg_str);
        }
    }

    if (opt.GetOptionSet("custom_camera") == true)
    {
        unsigned int counter = 0;

        while ((arg_str = opt.GetOptionValue("custom_camera", counter)) != "")
        {
            const auto splitted = SplitString(arg_str, ',');

            if (splitted.size() == 3)
            {
                AddCustomCamera(strtod(splitted[0]), strtod(splitted[1]), strtod(splitted[2]), false);
                LOG_INFO("Created custom fixed camera {} ({}, {}, {})", counter, splitted[0], splitted[1], splitted[2]);
            }
            else if (splitted.size() == 5)
            {
                AddCustomCamera(strtod(splitted[0]), strtod(splitted[1]), strtod(splitted[2]), strtod(splitted[3]), strtod(splitted[4]), false);
                LOG_INFO("Created custom fixed camera {} ({}, {}, {}, {}, {})",
                         counter,
                         splitted[0],
                         splitted[1],
                         splitted[2],
                         splitted[3],
                         splitted[4]);
            }
            else
            {
                LOG_ERROR_AND_QUIT("Expected custom_camera <x,y,z>[,h,p]. Got {} values instead of 3 or 5.", splitted.size());
            }

            counter++;
        }
    }

    if (opt.GetOptionSet("custom_fixed_camera") == true)
    {
        unsigned int counter = 0;

        while ((arg_str = opt.GetOptionValue("custom_fixed_camera", counter)) != "")
        {
            const auto splitted = SplitString(arg_str, ',');

            if (splitted.size() == 3)
            {
                AddCustomCamera(strtod(splitted[0]), strtod(splitted[1]), strtod(splitted[2]), true);
                LOG_INFO("Created custom fixed camera {} ({}, {}, {})", counter, splitted[0], splitted[1], splitted[2]);
            }
            else if (splitted.size() == 5)
            {
                AddCustomCamera(strtod(splitted[0]), strtod(splitted[1]), strtod(splitted[2]), strtod(splitted[3]), strtod(splitted[4]), true);
                LOG_INFO("Created custom fixed camera {} ({}, {}, {}, {}, {})",
                         counter,
                         splitted[0],
                         splitted[1],
                         splitted[2],
                         splitted[3],
                         splitted[4]);
            }
            else
            {
                LOG_ERROR_AND_QUIT("Expected custom_fixed_camera <x,y,z>[,h,p]. Got {} values instead of 3 or 5.", splitted.size());
            }
            counter++;
        }
    }

    if (opt.GetOptionSet("custom_fixed_top_camera") == true)
    {
        unsigned int counter = 0;

        while ((arg_str = opt.GetOptionValue("custom_fixed_top_camera", counter)) != "")
        {
            const auto splitted = SplitString(arg_str, ',');
            if (splitted.size() != 4)
            {
                LOG_ERROR_AND_QUIT("Expected custom_fixed_top_camera <x,y,z,rot>. Got {} values instead of 4", splitted.size());
            }
            AddCustomFixedTopCamera(strtod(splitted[0]), strtod(splitted[1]), strtod(splitted[2]), strtod(splitted[3]));

            LOG_INFO("Created custom fixed top camera {} ({}, {}, {}, {})", counter, splitted[0], splitted[1], splitted[2], splitted[3]);
            counter++;
        }
    }

    if (opt.GetOptionSet("custom_light") == true)
    {
        unsigned int counter      = 0;
        int          lightCounter = 0;

        while ((arg_str = opt.GetOptionValue("custom_light", counter)) != "")
        {
            const auto splitted = SplitString(arg_str, ',');
            if (splitted.size() != 4)
            {
                LOG_ERROR_AND_QUIT("Expected custom_light <x,y,z,intensity>. Got {} values instead of 4", splitted.size());
            }
            if (AddCustomLightSource(strtod(splitted[0]), strtod(splitted[1]), strtod(splitted[2]), strtod(splitted[3])) == 0)
            {
                LOG_INFO("Created custom light source {} ({}, {}, {}, {})", lightCounter, splitted[0], splitted[1], splitted[2], splitted[3]);
                lightCounter++;
            }
            else
            {
                LOG_INFO("Max nr custom lights ({}) reached. Ignoring ({:.2f}, {:.2f}, {:.2f}, {:.2f})",
                         lightCounter,
                         splitted[0],
                         splitted[1],
                         splitted[2],
                         splitted[3]);
            }
            counter++;
        }
    }

    if (opt.GetOptionSet("view_mode"))
    {
        // Set visual representation of entities
        int         view_mode        = roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL;
        std::string view_mode_string = opt.GetOptionValue("view_mode");
        if (view_mode_string == "boundingbox")
        {
            view_mode = roadgeom::NodeMask::NODE_MASK_ENTITY_BB;
        }
        else if (view_mode_string == "both")
        {
            view_mode = roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL | roadgeom::NodeMask::NODE_MASK_ENTITY_BB;
        }
        else if (view_mode_string == "filled_boundingbox")
        {
            view_mode = roadgeom::NodeMask::NODE_MASK_ENTITY_BB_FILLED;
        }
        viewer_->SetNodeMaskBits(roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL | roadgeom::NodeMask::NODE_MASK_ENTITY_BB | NODE_MASK_ENTITY_BB_FILLED,
                                 view_mode);
    }
    else if (opt.GetOptionSet("bounding_boxes"))
    {
        viewer_->ClearNodeMaskBits(roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL);
        viewer_->SetNodeMaskBits(roadgeom::NodeMask::NODE_MASK_ENTITY_BB);
    }

    //  Create visual models
    for (size_t i = 0; i < scenarioEngine->entities_.object_.size(); i++)
    {
        osg::Vec4 trail_color;
        Object*   obj = scenarioEngine->entities_.object_[i];

        // Create trajectory/trails for all entities
        if (obj->GetId() == 0)
        {
            trail_color.set(SE_Color::Color2RBG(SE_Color::Color::WHITE)[0],
                            SE_Color::Color2RBG(SE_Color::Color::WHITE)[1],
                            SE_Color::Color2RBG(SE_Color::Color::WHITE)[2],
                            1.0);
        }
        else if (obj->IsGhost())
        {
            trail_color.set(SE_Color::Color2RBG(SE_Color::Color::BLACK)[0],
                            SE_Color::Color2RBG(SE_Color::Color::BLACK)[1],
                            SE_Color::Color2RBG(SE_Color::Color::BLACK)[2],
                            1.0);
        }
        else if (obj->IsAnyAssignedControllerOfType(Controller::Type::CONTROLLER_TYPE_EXTERNAL))
        {
            trail_color.set(SE_Color::Color2RBG(SE_Color::Color::YELLOW)[0],
                            SE_Color::Color2RBG(SE_Color::Color::YELLOW)[1],
                            SE_Color::Color2RBG(SE_Color::Color::YELLOW)[2],
                            1.0);
        }
        else
        {
            trail_color.set(SE_Color::Color2RBG(SE_Color::Color::RED)[0],
                            SE_Color::Color2RBG(SE_Color::Color::RED)[1],
                            SE_Color::Color2RBG(SE_Color::Color::RED)[2],
                            1.0);
        }

        //  Create vehicles for visualization
        bool road_sensor = false;
        if (obj->GetGhost() || obj->IsControllerActiveOnAnyOfDomains(static_cast<unsigned int>(ControlDomainMasks::DOMAIN_MASK_LAT_AND_LONG)))
        {
            road_sensor = true;
        }

        if (viewer_->AddEntityModel(viewer_->CreateEntityModel(obj->GetModel3DFullPath(),
                                                               trail_color,
                                                               obj->type_ == Object::Type::VEHICLE      ? viewer::EntityModel::EntityType::VEHICLE
                                                               : obj->type_ == Object::Type::PEDESTRIAN ? viewer::EntityModel::EntityType::MOVING
                                                                                                        : viewer::EntityModel::EntityType::ENTITY,
                                                               road_sensor,
                                                               obj->name_,
                                                               &obj->boundingbox_,
                                                               obj->refpoint_x_offset_,
                                                               obj->model3d_x_offset_,
                                                               &obj->outline_2d_,
                                                               obj->scaleMode_,
                                                               obj->GetColorStr())) != 0)
        {
            CloseViewer();
            return -1;
        }

        // Connect callback for setting transparency
        viewer::VisibilityCallback* cb = new viewer::VisibilityCallback(obj, viewer_->entities_.back());
        viewer_->entities_.back()->lod_->setUpdateCallback(cb);

        if (viewer_->entities_.back()->IsVehicle())
        {
            InitVehicleModel(obj, static_cast<viewer::CarModel*>(viewer_->entities_.back()));
            if (vehicle_dynamics_enabled_)
            {
                static_cast<Vehicle*>(obj)->SetAllowedPitch();
            }
        }

        // initialize vehicle dynamics from templates
        obj->pitch_spring_ = pitch_spring_template_;
        obj->roll_spring_  = roll_spring_template_;
    }

    // Choose vehicle to look at initially (switch with 'Tab')
    if (opt.GetOptionSet("follow_object"))
    {
        int follow_object_idx = 0;
        LOG_INFO("Follow object {}", strtoi(opt.GetOptionValue("follow_object")));
        std::string follow_object = opt.GetOptionValue("follow_object");
        if (follow_object == "ALL")
        {
            if (scenarioEngine->entities_.object_.size() > 0)
            {
                follow_object_idx = static_cast<int>(scenarioEngine->entities_.object_.size());
            }
        }
        else if (follow_object == "NONE")
        {
            if (viewer_->environment_ != nullptr)
            {
                follow_object_idx = -1;
            }
        }
        else
        {
            follow_object_idx = strtoi(opt.GetOptionValue("follow_object"));
        }
        viewer_->SetVehicleInFocus(follow_object_idx);
    }
    else
    {
        for (size_t i = 0; i < scenarioEngine->entities_.object_.size(); i++)
        {
            Object* obj = scenarioEngine->entities_.object_[i];

            if (obj->IsAnyAssignedControllerOfType(Controller::Type::CONTROLLER_TYPE_INTERACTIVE) ||
                obj->IsAnyAssignedControllerOfType(Controller::Type::CONTROLLER_TYPE_EXTERNAL) ||
                obj->IsAnyAssignedControllerOfType(Controller::Type::CONTROLLER_TYPE_FOLLOW_GHOST))
            {
                if (viewer_->GetEntityInFocus() == 0)
                {
                    // Focus on first vehicle of specified types
                    viewer_->SetVehicleInFocus(static_cast<int>(i));
                }
            }
        }
    }
    if (!opt.GetOptionSet("follow_object"))
    {
        // default to first object
        viewer_->SetVehicleInFocus(0);
    }

    // Decorate window border with application name and arguments
    viewer_->SetWindowTitleFromArgs(opt.GetOriginalArgs());
    viewer_->RegisterKeyEventCallback(ReportKeyEvent, this);

    viewerState_ = ViewerState::VIEWER_STATE_STARTED;

    return 0;
}

void viewer_thread(void* args)
{
    ScenarioPlayer* player = static_cast<ScenarioPlayer*>(args);

    if (player->InitViewer() != 0)
    {
        return;
    }

    player->viewer_init_semaphore.Release();
    player->player_init_semaphore.Wait();

    while (player->viewer_->GetQuitRequest() == 0)
    {
        player->ViewerFrame();
    }

    player->viewer_->renderSemaphore.Wait();
    player->SetQuitRequest(true);
    player->CloseViewer();
}

#endif

void ScenarioPlayer::InitControllersPostPlayer()
{
    if (!scenarioEngine->GetDisableControllersFlag())
    {
        //  Create relation between controllers and player
        for (size_t i = 0; i < scenarioEngine->entities_.object_.size(); i++)
        {
            if (scenarioEngine->entities_.object_[i]->controllers_.size() > 0)
            {
                for (auto ctrl : scenarioEngine->entities_.object_[i]->controllers_)
                {
                    ctrl->SetPlayer(this);
                    ctrl->InitPostPlayer();
                }
            }
        }
    }
}

int ScenarioPlayer::AddObjectSensor(Object* obj,
                                    double  pos_x,
                                    double  pos_y,
                                    double  pos_z,
                                    double  heading,
                                    double  near_dist,
                                    double  far_dist,
                                    double  fovH,
                                    int     maxObj)
{
    if (obj == nullptr)
    {
        return -1;
    }

    sensor.push_back(new ObjectSensor(&scenarioEngine->entities_, obj, pos_x, pos_y, pos_z, heading, near_dist, far_dist, fovH, maxObj));

#ifdef _USE_OSG
    if (viewer_)
    {
        int object_index = scenarioEngine->entities_.GetObjectIdxById(obj->GetId());
        if (object_index >= 0)
        {
            mutex.Lock();
            sensorFrustum.push_back(
                new viewer::SensorViewFrustum(viewer_, sensor.back(), viewer_->entities_[static_cast<unsigned int>(object_index)]->txNode_));
            mutex.Unlock();
        }
    }
#endif

    return static_cast<int>(sensor.size()) - 1;
}

int ScenarioPlayer::GetNumberOfObjectSensors() const
{
    return static_cast<int>(sensor.size());
}

int ScenarioPlayer::GetNumberOfSensorsAttachedToObject(const Object* obj) const
{
    if (obj == nullptr)
    {
        return -1;
    }

    int counter = 0;
    for (size_t i = 0; i < sensor.size(); i++)
    {
        if (sensor[i]->host_ == obj)
        {
            counter++;
        }
    }

    return counter;
}

#ifdef _USE_OSG
void ScenarioPlayer::InitVehicleModel(Object* obj, viewer::CarModel* model)
{
    // Add a sensor to show when query road info ahead
    model->lookahead_sensor_ = viewer_->CreateSensor(SE_Color::Color2RBG(SE_Color::Color::GREEN),
                                                     {obj->pos_.GetX(), obj->pos_.GetY(), obj->pos_.GetZ()},
                                                     true,
                                                     true,
                                                     0.4,
                                                     3);

    if (obj->ghost_)
    {
        // Show lookahead sensor when following a ghost
        model->lookahead_sensor_->Show();
    }
    else
    {
        // Otherwise hide it (as default)
        model->lookahead_sensor_->Hide();
    }

    // If following a ghost vehicle, add visual representation of closest point on ghost trail
    if (obj->GetGhost())
    {
        if (odr_manager->GetNumOfRoads() > 0)
        {
            model->trail_sensor_ = viewer_->CreateSensor(SE_Color::Color2RBG(SE_Color::Color::RED),
                                                         {obj->pos_.GetX(), obj->pos_.GetY(), obj->pos_.GetZ()},
                                                         true,
                                                         false,
                                                         0.4,
                                                         3);
        }
    }
    else if (obj->IsGhost())
    {
        obj->SetVisibilityMask(SE_Env::Inst().GetOptions().GetOptionSetByEnum(esmini_options::HIDE_GHOST)
                                   ? 0x0
                                   : obj->visibilityMask_ &= ~(Object::Visibility::SENSORS));
    }

    // Light material details
    if (this->scenarioEngine->scenarioReader->HasLightStateAction())
    {
        for (size_t i = 0; i < static_cast<size_t>(Object::VehicleLightType::VEHICLE_LIGHT_SIZE); i++)
        {
            auto light = &obj->vehLghtStsList[i];
            if (light->type != Object::VehicleLightType::UNDEFINED)
            {
                continue;
            }
            // Set the type of the light, as its been UNDEFINED until now
            light->type = static_cast<Object::VehicleLightType>(i);
            viewer_->SetLightMaterialAndColor(light, model);
        }
    }

    viewer_->entities_.back()->routewaypoints_->SetWayPoints(obj->pos_.GetRoute());
}
#endif

void ScenarioPlayer::AddOSIDetection(int object_index)
{
    (void)object_index;
#ifdef _USE_OSG
    if (viewer_)
    {
#ifdef _USE_OSI
        if (!OSISensorDetection)
        {
            mutex.Lock();
            OSISensorDetection = new viewer::OSISensorDetection(viewer_->entities_[static_cast<unsigned int>(object_index)]->txNode_);
            mutex.Unlock();
        }
#endif  // _USE_OSI
    }
#endif
}

void ScenarioPlayer::LookaheadSensorSetVisible(int object_index, bool value)
{
    (void)object_index;
    (void)value;
#ifdef _USE_OSG
    if (viewer_ == nullptr)
    {
        return;
    }

    int obj_index = scenarioEngine->entities_.GetObjectIdxById(object_index);
    if (obj_index >= 0 && obj_index < static_cast<int>(viewer_->entities_.size()))
    {
        viewer::EntityModel* m = viewer_->entities_[static_cast<unsigned int>(obj_index)];
        if (m->IsMoving())
        {
            if (value == true)
            {
                reinterpret_cast<viewer::MovingModel*>(m)->lookahead_sensor_->Show();
            }
            else
            {
                reinterpret_cast<viewer::MovingModel*>(m)->lookahead_sensor_->Hide();
            }
        }
    }
#endif
}

void ScenarioPlayer::ShowObjectSensors(bool mode)
{
    (void)mode;
    // Switch on sensor visualization as defult when sensors are added
#ifdef _USE_OSG
    if (viewer_)
    {
        mutex.Lock();
        if (mode == false)
        {
            viewer_->ClearNodeMaskBits(roadgeom::NodeMask::NODE_MASK_OBJECT_SENSORS);
        }
        else
        {
            viewer_->SetNodeMaskBits(roadgeom::NodeMask::NODE_MASK_OBJECT_SENSORS);
        }
        mutex.Unlock();
    }
#endif
}

void ScenarioPlayer::PrintUsage()
{
    SE_Env::Inst().GetOptions().PrintUsage();
#ifdef _USE_OSG
    PrintOSGUsage();
#endif
}

int ScenarioPlayer::Init()
{
    std::string arg_str;

    SE_Options& opt = SE_Env::Inst().GetOptions();

    // use an ArgumentParser object to manage the program arguments.
    opt.AddOption("osc", "OpenSCENARIO filename (required) - if path includes spaces, enclose with \"\"", "filename", "", false, true, true);
    opt.AddOption("aa_mode", "Anti-alias mode=number of multisamples (subsamples, 0=off)", "mode", "4");
    opt.AddOption("axis_indicator", "0:off 1:on 2:xray, cycle key 'x'", "mode");
    opt.AddOption("align_routepositions", "Align t-axis of route positions to the direction of the route");
    opt.AddOption("bounding_boxes", "Show entities as bounding boxes. Toggle key ','");
    opt.AddOption("capture_screen", "Continuous screen capture. Warning: Many jpeg files will be created");
    opt.AddOption("camera_mode",
                  "Initial camera mode (\"orbit\", \"fixed\", \"flex\", \"flex-orbit\", \"top\", \"driver\", \"custom\"). Toggle key 'k'",
                  "mode",
                  "orbit",
                  true);
    opt.AddOption("csv_logger", "Log data for each vehicle in ASCII csv format", "csv_filename", "log.csv");
    opt.AddOption("collision", "Enable global collision detection, potentially reducing performance");
    opt.AddOption(CONFIG_FILE_OPTION_NAME, "Configuration file path/filename, e.g. \"../my_config.txt\"", "path", DEFAULT_CONFIG_FILE, false, false);
    opt.AddOption("custom_camera", "Additional custom camera position <x,y,z>[,h,p]", "position", "", false, false);
    opt.AddOption("custom_fixed_camera",
                  "Additional custom fixed camera position <x,y,z>[,h,p]",
                  "position and optional orientation",
                  "",
                  false,
                  false);
    opt.AddOption("custom_fixed_top_camera", "Additional custom top camera <x,y,z,rot>", "position and rotation", "", false, false);
    opt.AddOption("custom_light",
                  "Additional custom light source <x,y,z,intensity> intensity range 0..1",
                  "position and intensity",
                  "",
                  false,
                  false);
    opt.AddOption("disable_controllers", "Disable controllers");
    opt.AddOption("disable_log", "Prevent logfile from being created");
    opt.AddOption("disable_shadows", "Disable shadows");
    opt.AddOption("disable_stdout", "Prevent messages to stdout");
    opt.AddOption("enforce_generate_model", "Generate road 3D model even if SceneGraphFile is specified");
    opt.AddOption("fixed_timestep", "Run simulation decoupled from realtime, with specified timesteps", "timestep");
    opt.AddOption("follow_object",
                  "Set index of initial object for camera to follow (change with Tab/shift-Tab)",
                  "object index (0, 1, 2..., ALL, ROAD)");
    opt.AddOption("generate_no_road_objects", "Do not generate any OpenDRIVE road objects (e.g. when part of referred 3D model)");
    opt.AddOption("generate_without_textures", "Do not apply textures on any generated road model (set colors instead as for missing textures)");
    opt.AddOption("ghost_trail_dt", "Ghost trail sample delta time", "dt", std::to_string(GHOST_TRAIL_SAMPLE_TIME));
    opt.AddOption("ground_plane", "Add a large flat ground surface. Modes: on, off, auto", "mode", "auto", true);
    opt.AddOption("headless", "Run without viewer window");
    opt.AddOption("help", "Show this help message (-h works as well)");
    opt.AddOption("hide_route_waypoints", "Disable route waypoint visualization. Toggle key 'R'");
    opt.AddOption("hide_trajectories", "Hide trajectories from start. Toggle key 'n'");
    opt.AddOption("hide_ghost", "Do not visualize ghost");
    opt.AddOption("hide_obj_outline", "Hide any object 2D shape outlines (toggle key ';')");
    opt.AddOption("ignore_heading_for_traj_motion", "Ignore heading when deciding motion direction along trajectory");
    opt.AddOption("ignore_odr_offset", "Ignore any offset specified in the OpenDRIVE file header");
    opt.AddOption("ignore_z", "Ignore provided z values from OSC file and place vehicle relative to road");
    opt.AddOption("ignore_p", "Ignore provided pitch values from OSC file and place vehicle relative to road");
    opt.AddOption("ignore_r", "Ignore provided roll values from OSC file and place vehicle relative to road");
    opt.AddOption("info_text", "Show on-screen info text. Modes: 0=None 1=current 2=per_object 3=both. Toggle key 'i'", "mode", "1", true);
#ifdef _USE_OSG
    opt.AddOption("light_mode", "Show lights for light state actions. Modes: on, off, auto. Toggle key 'L'", "mode", "auto", true);
#endif
    opt.AddOption("log_append", "Log all scenarios in the same txt file");
    opt.AddOption("logfile_path", "Logfile path/filename, e.g. \"../my_log.txt\"", "path", LOG_FILENAME, true);
    opt.AddOption("log_meta_data", "Log file name, function name and line number");
    opt.AddOption("log_level", "Log level debug, info, warn, error", "mode", "info", true);
    opt.AddOption("log_only_modules", "Log from only these modules. Overrides log_skip_modules. See User guide for more info", "modulename(s)");
    opt.AddOption("log_skip_modules",
                  "Skip log from these modules, all remaining modules will be logged. See User guide for more info",
                  "modulename(s)");
    opt.AddOption("osc_str", "OpenSCENARIO XML string", "string");
#ifdef _USE_OSG
    opt.AddOption("optimize_3d_model", "Optimize generated OSG road model. Do not set when model is to be exported (--save_generated_model* or 'v')");
    opt.AddOption("osg_screenshot_event_handler", "Revert to OSG default jpg images ('c'/'C' keys handler)");
#endif
#ifdef _USE_OSI
    opt.AddOption("osi_compress", "Compress OSI data with gzip");
    opt.AddOption("osi_crop_dynamic", "Crop the dynamic osi data around the given object id with given radius", "id,radius", "", false, false);
    opt.AddOption("osi_exclude_ghost", "Excludes ghost from osi dynamic osi ground truth");
    opt.AddOption("osi_file",
                  "Enable and set OSI ground-truth output filename",
                  "filename",
                  "<time>_gt_<osi-version>_<protobuf-version>_<#frames>[_<suffix>].osi");
    opt.AddOption("osi_file_suffix", "Enable OSI ground-truth output and append a suffix to the filename base", "suffix");
    opt.AddOption("osi_tc_file",
                  "Enable and set OSI traffic-command output filename",
                  "filename",
                  "<time>_tc_<osi-version>_<protobuf-version>_<#frames>[_<suffix>].osi");
    opt.AddOption("osi_tc_file_suffix", "Enable OSI traffic-command output and append a suffix to the filename base", "suffix");
    opt.AddOption("osi_files",
                  "Enable ALL available osi trace files with optional suffix",
                  "suffix",
                  "<time>_<type>_<osi-version>_<protobuf-version>_<#frames>.osi");
    opt.AddOption("osi_freq", "Decrease OSI file entries, e.g. --osi_freq 2 -> OSI written every two simulation steps", "frequency");
    opt.AddOption("osi_lines", "Show OSI road lines. Toggle key 'u'");
    opt.AddOption("osi_pedestrian_bones", "Report skeleton bones of walking pedestrians in OSI (requires OSI 3.8 or later)");
    opt.AddOption("osi_points", "Show OSI road points. Toggle key 'y'");
    opt.AddOption("osi_static_reporting",
                  "Decide how the static data should be reported, 0=Default (first frame), 1=API (expose on API) 2=API_AND_LOG (Always log)",
                  "mode",
                  "0");
    opt.AddOption("osi_receiver_ip", "IP address where to send OSI UDP packages", "IP address", "127.0.0.1");
    opt.AddOption("osi_receiver_port", "Port where to send OSI UDP packages (1025 .. 65535)", "port", std::to_string(DEFAULT_OSI_OUT_PORT));
    opt.AddOption("osi_receiver_udp_data_size",
                  "Maximum bytes for OSI data to send as UDP packets, before fragmentation (1024 .. 65507)",
                  "size",
                  std::to_string(DEFAULT_OSI_UDP_DATA_SIZE));
#endif
    opt.AddOption("param_dist", "Run variations of the scenario according to specified parameter distribution file", "filename");
    opt.AddOption("param_permutation", "Run specific permutation of parameter distribution, index in range (0 .. NumberOfPermutations-1)", "index");
    opt.AddOption("pause", "Pause simulation after initialization");
    opt.AddOption("path", "Search path prefix for assets, e.g. OpenDRIVE files.", "path", "", false, false);
    opt.AddOption("player_server", "Launch UDP server for action/command injection");
#ifdef _USE_IMPLOT
    opt.AddOption("plot", "Show window with line-plots of interesting data. Modes: asynchronous, synchronous", "mode", "asynchronous");
#endif
    opt.AddOption("pline_interpolation", "Interpolate orientation (\"segment\", \"corner\", \"off\")", "mode");
    opt.AddOption("record", "Record position data into a file for later replay", "filename", DAT_FILENAME);
    opt.AddOption("resampling_count", "Maximum retries for parameter constraints and bounded distributions (default 1000)", "count");
    opt.AddOption("road_features", "Show OpenDRIVE road features. Modes: on, off. Toggle key 'o'", "mode", "on");
    opt.AddOption("return_nr_permutations", "Return number of permutations without executing the scenario (-1 = error)");
    opt.AddOption("save_generated_model", "Save generated 3D model (n/a when a scenegraph is loaded)");
    opt.AddOption("save_generated_model_visible", "Save generated 3D model with visible objects only (n/a when a scenegraph is loaded)");
    opt.AddOption("save_xosc",
                  "Save OpenSCENARIO file with any populated parameter values (from distribution). Modes: quit, continue.",
                  "mode",
                  "continue",
                  false);
    opt.AddOption("save_xosc_resolved",
                  "Save OpenSCENARIO file with all parameter and attribute values resolved. Modes: quit, continue.",
                  "mode",
                  "continue",
                  false);
    opt.AddOption("seed", "Specify seed number for random generator", "number");
    opt.AddOption("sensors", "Show sensor frustums. Toggle key 'r'");
    opt.AddOption("server", "Launch server to receive state of external Ego simulator");
    opt.AddOption("text_scale", "Scale screen overlay text", "size factor", "1.0", true);
    opt.AddOption("threads", "Run viewer in a separate thread, parallel to scenario engine");
    opt.AddOption("trail_mode", "Show trail lines and/or dots. Modes: 0=None 1=lines 2=dots 3=both. Toggle key 'j'", "mode", "0");
    opt.AddOption("traj_filter", "Simple filter merging close points. Set 0.0 to disable", "radius", "0.1", true);
    opt.AddOption("tunnel_transparency", "Set level of transparency for generated tunnels [0:1]", "transparency", "0.0");
    opt.AddOption("use_signs_in_external_model", "When external scenegraph 3D model is loaded, skip creating signs from OpenDRIVE");
    opt.AddOption("value_constraint_mode", "Behavior on parameter constraint violation (\"warn\", \"error\", \"snap\")", "mode", "error", true);
    opt.AddOption("vehicle_dynamics", "Visualize simple vehicle dynamics", "<pitch,roll,tension>[,damping]", "2,5,25", false, false);
    opt.AddOption("version", "Show version and quit");
    opt.AddOption("view_mode",
                  "Entity visualization: \"model\"(default)/\"boundingbox\"/\"both\"/\"filled_boundingbox\" toggle key ','",
                  "view_mode");
    opt.AddOption("wheel_angle_filter", "Smooth wheel angle by critically damped spring. 0 = no filter", "tension", "250");
    opt.AddOption("wireframe", "Global wireframe mode, toggle key 'w'");

    if (int ret = OnRequestShowHelpOrVersion(argc_, argv_, opt); ret > 0)
    {
        return ret;
    }

    exe_path_ = SE_Env::Inst().GetEXEFilePath();

    esmini::common::Config config("esmini", argc_, argv_);
    std::tie(argc_, argv_) = config.Load();

    if (opt.ParseArgs(argc_, argv_) != 0)
    {
        PrintUsage();
        return -2;
    }

    unsigned int max_resamples = DEFAULT_RESAMPLING_COUNT;
    if (opt.IsOptionArgumentSet("resampling_count"))
    {
        max_resamples = static_cast<unsigned int>(std::stoull(opt.GetOptionValue("resampling_count")));
    }

    config.LogLoadedConfigFiles();

    std::string strAllSetOptions = opt.GetSetOptionsAsStr();

    std::string logFilePathOptionValue = txtLogger.CreateLogFilePath();
    if (opt.IsOptionArgumentSet("param_dist"))
    {
        // deferring the creation of log file as name of it will be changed afterwards due to permutation distribution
        opt.ClearOption("logfile_path");
    }

    txtLogger.SetMetaDataEnabled(opt.IsOptionArgumentSet("log_meta_data"));
    if (opt.IsOptionArgumentSet("log_only_modules"))
    {
        arg_str             = opt.GetOptionValue("log_only_modules");
        const auto splitted = SplitString(arg_str, ',');
        if (!splitted.empty())
        {
            std::unordered_set<std::string> logOnlyModules(splitted.begin(), splitted.end());
            txtLogger.SetLogOnlyModules(logOnlyModules);
        }
    }
    if (opt.IsOptionArgumentSet("log_skip_modules"))
    {
        arg_str             = opt.GetOptionValue("log_skip_modules");
        const auto splitted = SplitString(arg_str, ',');
        if (!splitted.empty())
        {
            std::unordered_set<std::string> logSkipModules(splitted.begin(), splitted.end());
            txtLogger.SetLogSkipModules(logSkipModules);
        }
    }
    txtLogger.SetLoggerVerbosity();
    OSCParameterDistribution& dist = OSCParameterDistribution::Inst();
    dist.SetMaxResamples(max_resamples);
    bool pending_resample = dist.HasPendingResample();  // Make sure to capture before its cleared in dist.SetIndex()

    if (dist.GetNumPermutations() > 0)
    {
        LOG_INFO("Re-using parameter distribution {}", dist.GetFilename());
    }
    else if (opt.IsOptionArgumentSet("param_dist") || opt.IsOptionArgumentSet("osc") || opt.IsOptionArgumentSet("osc_str"))
    {
        if (dist.GetNumPermutations() == 0)
        {
            if (opt.IsOptionArgumentSet("osc_str"))
            {
                pugi::xml_document doc;
                if (ConvertScenarioStringToXmlDoc(opt.GetOptionValue("osc_str"), &doc) != 0 || LoadParameterDistribution(doc) != 0)
                {
                    return -1;
                }

                // Remove osc_str argument and load scenario instead
                opt.SetOptionValue("osc_str", "");
                opt.SetOptionValue("osc", dist.GetScenarioFileName());
            }
            else
            {
                std::string strParamDist = "";
                if (opt.IsOptionArgumentSet("param_dist"))
                {  // use the param_dist to read the distribution and scenario file
                    strParamDist = opt.GetOptionValue("param_dist");
                }
                else if (opt.IsOptionArgumentSet("osc"))
                {  // use osc to read the distribution and scenario file
                    strParamDist     = opt.GetOptionValue("osc");
                    dist.IsParamDist = false;
                }
                if (LoadParameterDistribution(strParamDist) != 0)
                {
                    return -1;
                }
            }
        }
    }

    if (!dist.GetScenarioFileName().empty() && !(opt.IsOptionArgumentSet("param_dist") && opt.IsOptionArgumentSet("osc")))
    {
        // User provided only param_dist file, as --osc option. Resolve --osc scenario file and --param_dist distribution file

        // move the param dist from --osc to --param_dist option
        opt.SetOptionValue("param_dist", opt.GetOptionValue("osc"));

        // scenario file is resolved from within the param_dist file
        opt.SetOptionValue("osc", dist.GetScenarioFileName());
    }

    if (opt.GetOptionSet("return_nr_permutations"))
    {
        LOG_INFO("Nr permutations: {}", dist.GetNumPermutations());
        // The distribution is loadad and we can abort the initialization here
        // the outer scope will deliver the number of permutations as return value
        return 0;
    }

    if (opt.IsOptionArgumentSet("param_permutation"))  // permutation index set by argument
    {
        int permutation_index = strtoi(opt.GetOptionValue("param_permutation"));

        if (dist.GetNumPermutations() > 0)
        {
            if (permutation_index >= static_cast<int>(dist.GetNumPermutations()) || permutation_index < 0)
            {
                LOG_ERROR("Requested permutation {} out of range [{} .. {}]", permutation_index, 0, dist.GetNumPermutations() - 1);
                return -1;
            }
            else
            {
                dist.SetIndex(static_cast<unsigned int>(permutation_index));
            }
        }
        else if (permutation_index > 0)
        {
            LOG_ERROR("No permutations available, requested permutation {} ignored", permutation_index);
            return -1;
        }
    }
    else if (dist.GetNumPermutations() > 0)
    {
        if (dist.GetRequestedIndex() > -1)  // Requested via lib API
        {
            if (dist.SetIndex(static_cast<unsigned int>(dist.GetRequestedIndex())) != 0)
            {
                LOG_ERROR_AND_QUIT("Failed to set requested index {}", dist.GetRequestedIndex());
            }
        }
        else
        {
            dist.IncrementIndex();
        }
    }

    if (dist.GetNumPermutations() > 0)
    {
        logFilePathOptionValue = dist.AddInfoToFilepath(logFilePathOptionValue);
        opt.SetOptionValue("logfile_path", logFilePathOptionValue);
    }

    // We reset logfile if we need to resample from the distribution
    if (pending_resample && !opt.IsOptionArgumentSet("log_append"))
    {
        txtLogger.StopFileLogging();
    }
    txtLogger.SetLogFilePath(logFilePathOptionValue);
    txtLogger.LogTimeOnly();
    LOG_INFO("Player options: {}", strAllSetOptions);

    if (opt.GetOptionSet("use_signs_in_external_model"))
    {
        LOG_INFO("Use sign models in external scene graph model, skip creating sign models");
    }

    if (dist.GetNumPermutations() > 0)
    {
        LOG_INFO("Using parameter distribution file: {}", dist.GetFilename());
    }

    if (opt.GetOptionSet("threads"))
    {
#ifdef __APPLE__
        LOG_WARN("Separate viewer thread requested. Unfortunately only supported on Windows and Linux.");
        LOG_INFO("See https://www.mail-archive.com/osg-users@lists.openscenegraph.org/msg72698.html for an explanation.");
        return -1;
#else
        threads = true;
        LOG_INFO("Run viewer in separate thread");
#endif
    }

    if (opt.GetOptionSet("server"))
    {
        launch_server = true;
        LOG_INFO("Launch server to receive state of external Ego simulator");
    }

    unsigned int index = 0;
    for (; (arg_str = opt.GetOptionValue("fixed_timestep", index)) != ""; index++)
    {
        double timestep = std::stod(arg_str);
        if (timestep > SMALL_NUMBER)
        {
            SetFixedTimestep(std::stod(arg_str));
            LOG_INFO("Run simulation decoupled from realtime, with fixed timestep: {:.2f}", GetFixedTimestep());
        }
        else
        {
            LOG_INFO("Zero timestep ignored, running in realtime speed");
        }
    }
    if (index == 0)
    {
        LOG_INFO("No fixed timestep specified - running in realtime speed");
    }

    if (opt.GetOptionValue("path") != "")
    {
        unsigned int counter = 0;
        while ((arg_str = opt.GetOptionValue("path", counter)) != "")
        {
            SE_Env::Inst().AddPath(arg_str);
            LOG_INFO("Added path {}", arg_str);
            counter++;
        }
    }

    if (opt.GetOptionSet("disable_controllers"))
    {
        disable_controllers_ = true;
        LOG_INFO("Disable entity controllers");
    }

    if (opt.GetOptionSet("ignore_z"))
    {
        LOG_INFO("Ignoring z values and placing vehicle relative to road");
    }

    if (opt.GetOptionSet("ignore_p"))
    {
        LOG_INFO("Ignoring pitch values and placing vehicle relative to road");
    }

    if (opt.GetOptionSet("ignore_r"))
    {
        LOG_INFO("Ignoring roll values and placing vehicle relative to road");
    }

    // Use specific seed for repeatable scenarios?
    if ((arg_str = opt.GetOptionValue("seed")) != "")
    {
        unsigned int seed = static_cast<unsigned int>(std::stoul(arg_str));
        LOG_INFO("Using specified seed {}", seed);
        SE_Env::Inst().GetRand().SetSeed(seed);
    }
    else
    {
        LOG_INFO("Generated seed {}", SE_Env::Inst().GetRand().GetSeed());
    }

    if (!dist.isDeterministic)
    {
        if (!dist.GetStochastic().random_seed_set)
        {
            dist.SetStochasticSeed(SE_Env::Inst().GetRand().GetSeed());
        }
        LOG_INFO("Using parameter distribution seed {}", dist.GetStochastic().random_seed);
        LOG_INFO("Running simulation after {}/{} resamples", dist.GetResampleCount(), dist.GetMaxResamples());
    }

    if (opt.GetOptionSet("collision"))
    {
        SE_Env::Inst().SetCollisionDetection(true);
    }

    if (opt.GetOptionSet("plot"))
    {
        if (opt.GetOptionValue("plot") != "synchronous")
        {
#ifdef __APPLE__
            LOG_INFO("Plot mode {} not supported on mac systems (OpenGL graphics must run in main thread), applying synchronous mode",
                     opt.GetOptionValue("plot"));
            opt.ChangeOptionArg("plot", "synchronous");
#else
            if (opt.GetOptionValue("plot") != "asynchronous")
            {
                LOG_WARN("Plot mode {} not recognized. applying default asynchronous mode", opt.GetOptionValue("plot"));
                opt.ChangeOptionArg("plot", "asynchronous");
            }
#endif  // __APPLE__
        }
        LOG_INFO("Plot mode: {}", opt.GetOptionValue("plot"));
    }

    // Create scenario engine
    try
    {
        if ((arg_str = opt.GetOptionValue("osc")) != "")
        {
            scenarioEngine = new ScenarioEngine(arg_str, disable_controllers_);
        }
        else if ((arg_str = opt.GetOptionValue("osc_str")) != "")
        {
            // parse XML string as document
            pugi::xml_document doc;
            if (ConvertScenarioStringToXmlDoc(arg_str, &doc) != 0)
            {
                return -1;
            }
            scenarioEngine = new ScenarioEngine(doc, disable_controllers_);
            txtLogger.SetLoggerTime(scenarioEngine->GetSimulationTimePtr());
        }
        else
        {
            LOG_ERROR("Error: Missing required OpenSCENARIO filename argument or XML string or parameter distribution");
            PrintUsage();

            return -1;
        }
    }
    catch (std::exception& e)
    {
        LOG_ERROR(std::string("Exception: ").append(e.what()));
        return -1;
    }

    // register list of injected actions to the scenario engine
    scenarioEngine->SetInjectedActionsPtr(player_server_->GetInjectedActionsPtr());

    const int status = scenarioEngine->GetInitStatus();
    if (status == CONSTRAINT_VIOLATION)
    {
        return status;
    }
    else if (status != 0)
    {
        return -1;
    }

    // Save xml
    if (opt.GetOptionSetByEnum(esmini_options::CONFIG_ENUM::SAVE_XOSC_RESOLVED))
    {
        if (!opt.GetOptionSetByEnum(esmini_options::CONFIG_ENUM::SAVE_XOSC))
        {
            LOG_DEBUG("SAVE_XOSC_RESOLVED implies SAVE_XOSC");
            opt.SetOptionValue("save_xosc", opt.GetOptionValueByEnum(esmini_options::CONFIG_ENUM::SAVE_XOSC_RESOLVED));
        }
    }

    if (opt.GetOptionSetByEnum(esmini_options::CONFIG_ENUM::SAVE_XOSC))
    {
        std::string         filename = FileNameOf(scenarioEngine->getScenarioFilename());
        pugi::xml_document* xml_doc  = scenarioEngine->scenarioReader->GetDXMLDocument();

        if (xml_doc)
        {
            filename = dist.AddInfoToFilepath(filename);
            xml_doc->save_file(filename.c_str());
        }

        if (opt.GetOptionValue("save_xosc") == "quit")
        {
            SetQuitRequest(true);
            return 0;
        }
    }

    // Fetch OpenDRIVE manager objects
    odr_manager = scenarioEngine->getRoadManager();

#ifdef _USE_OSI
    unsigned int osi_port            = DEFAULT_OSI_OUT_PORT;
    unsigned int osi_udp_packet_size = DEFAULT_OSI_UDP_DATA_SIZE;

    osiReporter = new OSIReporter(scenarioEngine);
    osiReporter->SetCounterPtr(&frame_counter_);
    osiReporter->SetStationaryModelReference(scenarioEngine->getSceneGraphFilename());
    scenarioEngine->storyBoard.SetOSIReporter(osiReporter);

    if (opt.GetOptionSet("osi_receiver_port"))
    {
        // Note: Validation performed in osiReporter->OpenSocket()
        osi_port = static_cast<unsigned int>(strtoi(opt.GetOptionValue("osi_receiver_port")));
    }
    if (opt.GetOptionSet("osi_receiver_udp_data_size"))
    {
        // Note: Validation performed in osiReporter->OpenSocket()
        osi_udp_packet_size = static_cast<unsigned int>(strtoi(opt.GetOptionValue("osi_receiver_udp_data_size")));
    }

    if (opt.GetOptionSet("osi_receiver_ip"))
    {
        osiReporter->OpenSocket(opt.GetOptionValue("osi_receiver_ip"), osi_port, osi_udp_packet_size);
        if (osiReporter->GetOSIFrequency() == 0)
        {
            osiReporter->SetOSIFrequency(1);
        }
    }

    if (opt.GetOptionSet("osi_crop_dynamic") == true)
    {
        unsigned int counter = 0;

        while ((arg_str = opt.GetOptionValue("osi_crop_dynamic", counter)) != "")
        {
            const auto splitted = SplitString(arg_str, ',');
            if (splitted.size() == 2)
            {
                osiReporter->CropOSIDynamicGroundTruth(strtoi(splitted[0]), strtod(splitted[1]));
            }
            else
            {
                LOG_ERROR("Expected osi_crop <id,radius>. Got {} values instead of 2.", splitted.size());
            }

            counter++;
        }
    }

    if (opt.GetOptionSet("osi_exclude_ghost"))
    {
        osiReporter->ExcludeGhost();
    }

    if (opt.GetOptionSet("osi_files"))
    {
        // If no value provided, so we have default value as argument, clear it before creating the files
        std::string arg = opt.GetOptionValue("osi_files");
        if (arg == opt.GetOption("osi_files")->default_value_)
        {
            arg.clear();
        }
        opt.SetOptionValue("osi_file_suffix", arg);
        opt.SetOptionValue("osi_tc_file_suffix", arg);
    }

    for (size_t i = 0; i < static_cast<size_t>(OSIReporter::OSITraceMessage::COUNT); i++)
    {
        const auto  message = static_cast<OSIReporter::OSITraceMessage>(i);
        std::string option  = osi_message_to_arg.at(message);

        if (opt.GetOptionSet(option) || opt.GetOptionSet(option + "_suffix"))
        {
            if (!OpenOSIFile(opt.GetOptionValue(option).c_str(), message))
            {
                return -1;
            }
            if (osiReporter->GetOSIFrequency() == 0)
            {
                osiReporter->SetOSIFrequency(1);
            }
        }
    }

    if ((arg_str = opt.GetOptionValue("osi_freq")) != "")
    {
        osiReporter->SetOSIFrequency(atoi(arg_str.c_str()));
        LOG_INFO("Run simulation decoupled from realtime, with fixed timestep: {:.2f}", GetFixedTimestep());
    }

    if ((arg_str = opt.GetOptionValue("osi_static_reporting")) != "")
    {
        osiReporter->SetOSIStaticReportMode(static_cast<OSIReporter::OSIStaticReportMode>(atoi(arg_str.c_str())));
        LOG_INFO("OSI static data reporting mode: {}", arg_str);
    }
#endif  // _USE_OSI
    if (opt.GetOptionSet("vehicle_dynamics") == true)
    {
        EnableVehicleDynamics();
        unsigned int counter = 0;

        while ((arg_str = opt.GetOptionValue("vehicle_dynamics", counter)) != "")
        {
            const auto splitted = SplitString(arg_str, ',');
            if (splitted.size() > 2 && splitted.size() < 5)
            {
                SetPitchLimit(strtod(splitted[0]));
                SetRollLimit(strtod(splitted[1]));
                SetTension(strtod(splitted[2]));
                if (splitted.size() > 3)
                {
                    SetDamping(strtod(splitted[3]));
                }
                else
                {
                    LOG_INFO("vehicle_dynamics: Applying critical, optimal damping");
                    SetOptimalDamping();
                }
            }
            else
            {
                LOG_ERROR_AND_QUIT("vehicle_dynamics needs 0, 3 or 4 values <pitch,roll,tension>[,damping]. Got {} values.", splitted.size());
            }

            counter++;
        }
    }
    // Initialize CSV logger for recording vehicle data
    if (opt.GetOptionSet("csv_logger"))
    {
        CSV_Log = &CSV_Logger::Inst();
        if (CSV_Log)
        {
            std::string filename = opt.GetOptionValue("csv_logger");

            if (dist.GetNumPermutations() > 0)
            {
                filename = dist.AddInfoToFilepath(filename);
            }

            CSV_Log->Open(scenarioEngine->getScenarioFilename(), static_cast<int>(scenarioEngine->entities_.object_.size()), filename);
            LOG_INFO("Log all vehicle data in csv file");
        }
        else
        {
            LOG_ERROR("Failed to open CSV log");
        }
    }

    if ((arg_str = opt.GetOptionValue("record")) != "")
    {
        // Create a data file for later replay
        std::string filename;

        if (!arg_str.empty())
        {
            if (IsDirectoryName(arg_str))
            {
                filename = arg_str + FileNameWithoutExtOf(scenarioEngine->getScenarioFilename()) + ".dat";
            }
            else
            {
                filename = arg_str;
            }
        }
        else
        {
            filename = SE_Env::Inst().GetDatFilePath();
        }
        filename = esmini::common::ValidateAndCreateFilePath(filename, DAT_FILENAME, ".dat");
        if (dist.GetNumPermutations() > 0)
        {
            filename = dist.AddInfoToFilepath(filename);
        }

        LOG_INFO("Recording data to file {}", filename);
        RecordToFile(filename, scenarioEngine->getOdrFilename(), scenarioEngine->getSceneGraphFilename(), std::string(esmini_git_rev()));
    }

    if (launch_server)
    {
        // Launch UDP server to receive external Ego state
        StartServer(scenarioEngine);
    }

    if (opt.GetOptionSet("player_server"))
    {
        LOG_INFO("Launch server to receive actions to inject");

        // Launch UDP server to receive actions from external process
        player_server_->Start();
    }

    player_init_semaphore.Set();

    if (opt.IsInOriginalArgs("--window") || opt.IsInOriginalArgs("--borderless-window"))
    {
#ifdef _USE_OSG

        if (threads)
        {
            viewer_init_semaphore.Set();

            // Launch Viewer in a separate thread
            thread.Start(viewer_thread, static_cast<void*>(this));

            viewer_init_semaphore.Wait();

            if (viewerState_ == ViewerState::VIEWER_STATE_NOT_STARTED)
            {
                LOG_WARN("Viewer still not ready. Start scenario anyway. Viewer will launch when ready.");
            }
            else if (viewerState_ == ViewerState::VIEWER_STATE_DONE)
            {
                LOG_ERROR("Viewer already signaled done - something went wrong");
                return -1;
            }
            else if (viewerState_ == ViewerState::VIEWER_STATE_FAILED)
            {
                LOG_ERROR("Viewer initialization failed");
                return -1;
            }
        }
        else
        {
            if (InitViewer() != 0)
            {
                LOG_ERROR("Viewer initialization failed");
                return -1;
            }
        }

#else
        LOG_WARN("window requested, but esmini compiled without OSG capabilities");
#endif
    }
    else if (opt.GetOptionSet("capture_screen"))
    {
        PrintUsage();
        LOG_ERROR_AND_QUIT("Capture screen requires a window to be specified!");
    }

    InitControllersPostPlayer();

    if (opt.HasUnknownArgs())
    {
        opt.PrintUnknownArgs("Unrecognized arguments:");
        PrintUsage();
        return -1;  // we harmonize all applications to quit on unknown arguments
    }

    Frame(0.0);

    if (opt.GetOptionSet("pause"))
    {
        SetState(PlayerState::PLAYER_STATE_PAUSE);
    }

    player_init_semaphore.Release();

    return 0;
}

void ScenarioPlayer::RegisterObjCallback(int id, ObjCallbackFunc func, void* data)
{
    ObjCallback cb;
    cb.id   = id;
    cb.func = func;
    cb.data = data;
    objCallback.push_back(cb);
}

void ScenarioPlayer::UpdateCSV_Log()
{
    // Flag for signalling end of data line, all vehicles reported
    bool isendline = false;

    CSV_Log->LogEntryHeader(scenarioEngine->getSimulationTime());

    // For each vehicle (entitity) stored in the ScenarioPlayer
    for (size_t i = 0; i < scenarioEngine->entities_.object_.size(); i++)
    {
        // Create a pointer to the object at position i in the entities vector
        Object* obj = scenarioEngine->entities_.object_[i];

        // Create a Position object for extracting this vehicles XYZ coordinates
        roadmanager::Position pos = obj->pos_;

        // Extract the String name of the object and store in a compatable const char array
        const char* name_ = &(*obj->name_.c_str());

        if ((i + 1) == scenarioEngine->entities_.object_.size())
        {
            isendline = true;
        }

        // Log the extracted data of ego vehicle and additonal scenario vehicles
        std::string collision_ids;
        if (SE_Env::Inst().GetCollisionDetection())
        {
            for (size_t j = 0; j < obj->collisions_.size(); j++)
            {
                collision_ids += std::to_string(obj->collisions_[j]->GetId()) + " ";
            }
        }
        CSV_Log->LogVehicleData(isendline,
                                name_,
                                obj->id_,
                                obj->speed_,
                                obj->wheel_angle_,
                                obj->wheel_rot_,
                                obj->boundingbox_.center_.x_,
                                obj->boundingbox_.center_.y_,
                                obj->boundingbox_.center_.z_,
                                obj->boundingbox_.dimensions_.length_,
                                obj->boundingbox_.dimensions_.width_,
                                obj->boundingbox_.dimensions_.height_,
                                pos.GetX(),
                                pos.GetY(),
                                pos.GetZ(),
                                pos.GetVelX(),
                                pos.GetVelY(),
                                pos.GetVelZ(),
                                pos.GetAccX(),
                                pos.GetAccY(),
                                pos.GetAccZ(),
                                pos.GetS(),
                                pos.GetT(),
                                pos.GetLaneId(),
                                pos.GetOffset(),
                                pos.GetH(),
                                pos.GetHRate(),
                                pos.GetHRelative(),
                                pos.GetHRelativeDrivingDirection(),
                                pos.GetP(),
                                pos.GetCurvature(),
                                collision_ids.c_str());
    }
}

int ScenarioPlayer::GetNumberOfParameters()
{
    return scenarioEngine->scenarioReader->parameters.GetNumberOfParameters();
}

const char* ScenarioPlayer::GetParameterName(int index, OSCParameterDeclarations::ParameterType* type)
{
    return scenarioEngine->scenarioReader->parameters.GetParameterName(index, type);
}

int ScenarioPlayer::SetParameterValueFromPointer(Parameters& parameters, const char* name, const void* value)
{
    if (!name || !value)
    {
        return -1;
    }

    OSCParameterDeclarations::ParameterStruct* ps = parameters.getParameterEntry(name);
    if (!ps)
    {
        return -1;
    }

    switch (ps->type)
    {
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_INTEGER:
            return parameters.setParameterValue(name, *static_cast<const int*>(value));
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_DOUBLE:
            return parameters.setParameterValue(name, *static_cast<const double*>(value));
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_STRING:
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_DATETIME:
            return parameters.setParameterValue(name, *static_cast<const char* const*>(value));
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_BOOL:
            return parameters.setParameterValue(name, *static_cast<const bool*>(value));
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_UNSIGNED_INT:
            return parameters.setParameterValue(name, *static_cast<const unsigned int*>(value));
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_UNSIGNED_SHORT:
            return parameters.setParameterValue(name, *static_cast<const unsigned short*>(value));
        default:
            LOG_ERROR("Unexpected type: {}", ps->type);
            return -1;
    }
}

int ScenarioPlayer::GetParameterValueToPointer(Parameters& parameters, const char* name, void* value)
{
    if (!name || !value)
    {
        return -1;
    }

    OSCParameterDeclarations::ParameterStruct* ps = parameters.getParameterEntry(name);
    if (!ps)
    {
        return -1;
    }

    switch (ps->type)
    {
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_INTEGER:
            return parameters.getParameterValue(name, *static_cast<int*>(value));
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_DOUBLE:
            return parameters.getParameterValue(name, *static_cast<double*>(value));
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_STRING:
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_DATETIME:
            return parameters.getParameterValue(name, *static_cast<const char**>(value));
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_BOOL:
            return parameters.getParameterValue(name, *static_cast<bool*>(value));
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_UNSIGNED_INT:
            return parameters.getParameterValue(name, *static_cast<unsigned int*>(value));
        case OSCParameterDeclarations::ParameterType::PARAM_TYPE_UNSIGNED_SHORT:
            return parameters.getParameterValue(name, *static_cast<unsigned short*>(value));
        default:
            LOG_ERROR("Unexpected type: {}", ps->type);
            return -1;
    }
}

int ScenarioPlayer::ConvertScenarioStringToXmlDoc(const std::string& scenario, pugi::xml_document* doc)
{
    std::string xml_str(scenario);
    if (!doc->load_buffer(xml_str.c_str(), xml_str.length()))
    {
        return -1;
    }

    return 0;
}

int ScenarioPlayer::LoadParameterDistribution(pugi::xml_document& doc)
{
    OSCParameterDistribution& dist = OSCParameterDistribution::Inst();

    if (dist.GetNumPermutations() > 0)
    {
        LOG_INFO("Parameter distribution already loaded, reusing it");
        return -2;
    }
    else
    {
        if (dist.Load(doc) != 0)
        {
            return -1;
        }
    }

    return 0;
}

int ScenarioPlayer::LoadParameterDistribution(std::string filename)
{
    OSCParameterDistribution& dist = OSCParameterDistribution::Inst();

    if (dist.GetNumPermutations() > 0)
    {
        LOG_INFO("Parameter distribution already loaded, reusing it");
        return -2;
    }
    else
    {
        if (dist.Load(filename) != 0)
        {
            return -1;
        }
    }

    return 0;
}

int ScenarioPlayer::GetNumberOfVariables()
{
    return scenarioEngine->scenarioReader->variables.GetNumberOfParameters();
}

const char* ScenarioPlayer::GetVariableName(int index, OSCParameterDeclarations::ParameterType* type)
{
    return scenarioEngine->scenarioReader->variables.GetParameterName(index, type);
}

int ScenarioPlayer::GetNumberOfProperties(int index)
{
    if (index >= 0 && index < static_cast<int>(scenarioEngine->entities_.object_.size()))
    {
        return static_cast<int>(scenarioEngine->entities_.object_[static_cast<unsigned int>(index)]->properties_.property_.size());
    }

    return -1;
}

const char* ScenarioPlayer::GetPropertyName(int index, int propertyIndex)
{
    if (index >= 0 && index < static_cast<int>(scenarioEngine->entities_.object_.size()))
    {
        Object* obj = scenarioEngine->entities_.object_[static_cast<unsigned int>(index)];

        if (propertyIndex >= 0 && propertyIndex < static_cast<int>(obj->properties_.property_.size()))
        {
            return obj->properties_.property_[static_cast<unsigned int>(propertyIndex)].name_.c_str();
        }
    }

    return "";
}

const char* ScenarioPlayer::GetPropertyValue(int index, int propertyIndex)
{
    if (index >= 0 && index < static_cast<int>(scenarioEngine->entities_.object_.size()))
    {
        Object* obj = scenarioEngine->entities_.object_[static_cast<unsigned int>(index)];

        if (propertyIndex >= 0 && propertyIndex < static_cast<int>(obj->properties_.property_.size()))
        {
            return obj->properties_.property_[static_cast<unsigned int>(propertyIndex)].value_.c_str();
        }
    }

    return "";
}

#ifdef _USE_OSG
void ReportKeyEvent(viewer::KeyEvent* keyEvent, void* data)
{
    ScenarioPlayer* player = static_cast<ScenarioPlayer*>(data);
    for (size_t i = 0; i < player->scenarioEngine->GetScenarioReader()->controller_.size(); i++)
    {
        player->scenarioEngine->GetScenarioReader()->controller_[i]->ReportKeyEvent(keyEvent->key_, keyEvent->down_);
    }

    if (keyEvent->down_)
    {
        if (keyEvent->key_ == 'H')
        {
            puts(helpText);
        }
        else if (keyEvent->key_ == static_cast<int>(KeyType::KEY_Space))
        {
            if (player->GetState() == ScenarioPlayer::PlayerState::PLAYER_STATE_PLAYING)
            {
                player->SetState(ScenarioPlayer::PlayerState::PLAYER_STATE_PAUSE);
            }
            else if (player->GetState() == ScenarioPlayer::PlayerState::PLAYER_STATE_PAUSE ||
                     player->GetState() == ScenarioPlayer::PlayerState::PLAYER_STATE_STEP)
            {
                player->SetState(ScenarioPlayer::PlayerState::PLAYER_STATE_PLAYING);
            }
        }
        else if (keyEvent->key_ == static_cast<int>(KeyType::KEY_Return))
        {
            player->SetState(ScenarioPlayer::PlayerState::PLAYER_STATE_STEP);
        }
    }
}
#endif
