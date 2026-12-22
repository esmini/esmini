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

#include <random>
#include "Entities.hpp"
#include "Controller.hpp"
#include "Storyboard.hpp"
#include "PedestrianSkeleton.hpp"

using namespace scenarioengine;
using namespace roadmanager;

#define ELEVATION_DIFF_THRESHOLD 2.5

Object::Object(Type type)
    : type_(type),
      id_(0),
      g_id_(ID_UNDEFINED),
      speed_(0),
      wheel_angle_(0),
      wheel_angle_filter_(0.0,
                          0.0,
                          SE_Env::Inst().GetOptions().GetOptionSetByEnum(esmini_options::WHEEL_ANGLE_FILTER)
                              ? MAX(0.0, strtod(SE_Env::Inst().GetOptions().GetOptionValueByEnum(esmini_options::WHEEL_ANGLE_FILTER)))
                              : 0.0),
      wheel_rot_(0),
      ghost_trail_s_(0),
      trail_follow_index_(0),
      odometer_(0),
      end_of_road_timestamp_(0.0),
      off_road_timestamp_(0.0),
      stand_still_timestamp_(0),
      headstart_time_(0),
      ghost_(0),
      ghost_Ego_(0),
      visibilityMask_(0xff),
      isGhost_(false),
      junctionSelectorStrategy_(Junction::JunctionStrategyType::SELECTOR_ANGLE),
      nextJunctionSelectorAngle_(0.0),
      scaleMode_(EntityScaleMode::NONE),
      lane_layer_preference_(roadmanager::LAYER_TEMPORARY),  // Default to temporary lane layer; falls back to permanent during resolution
      current_lane_layer_(roadmanager::LAYER_TEMPORARY),     // Start on temporary lane layer by default
      explicit_lane_layer_set_(false),                       // Lane layer not explicitly set initially
      is_active_(false),
      model3d_full_path_(""),
      color_(""),
      source_reference_({}),
      source_reference_set_(false)
{
    lookahead_sensor_pos_[0] = 0;
    lookahead_sensor_pos_[1] = 0;
    lookahead_sensor_pos_[2] = 0;

    state_old.pos_x  = 0;
    state_old.pos_y  = 0;
    state_old.vel_x  = 0;
    state_old.vel_y  = 0;
    state_old.h      = 0;
    state_old.h_rate = 0;

    trail_closest_pos_ = {0, 0, 0, 0, 0, 0, false};
    trail_.SetInterpolationMode(PolyLineBase::InterpolationMode::INTERPOLATE_SEGMENT);

    // initialize override vector
    for (int i = 0; i < OVERRIDE_NR_TYPES; i++)
    {
        overrideActionList[i].type   = static_cast<OverrideType>(i);
        overrideActionList[i].value  = 0.0;
        overrideActionList[i].active = false;
    }

    boundingbox_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

    if (junctionSelectorStrategy_ == Junction::JunctionStrategyType::RANDOM)
    {
        SetJunctionSelectorAngleRandom();
    }

    front_axle_       = {0.0, 0.0, 0.0, 0.0, 0.0};
    rear_axle_        = {0.0, 0.0, 0.0, 0.0, 0.0};
    model3d_x_offset_ = 0.0;
    outline_2d_.reserve(24);  // default for cars in NCAP programs
}

void Object::SetEndOfRoad(bool state, double time)
{
    if (state == true)
    {
        end_of_road_timestamp_ = time;
    }
    else
    {
        end_of_road_timestamp_ = 0.0;
    }
}

void Object::SetOffRoad(bool state, double time)
{
    if (state == true)
    {
        off_road_timestamp_ = time;
    }
    else
    {
        off_road_timestamp_ = 0.0;
    }
}

void Object::SetStandStill(bool state, double time)
{
    if (state == true)
    {
        stand_still_timestamp_ = time;
    }
    else
    {
        stand_still_timestamp_ = 0.0;
    }
}

Position::ReturnCode Object::MoveAlongS(double ds, bool actualDistance)
{
    roadmanager::Layer old_lane_layer = current_lane_layer_;

    // Decide which lane layer to use for positioning:
    // - If lane layer was explicitly set (via LaneChangeAction), try to maintain it
    // - Otherwise, use lane_layer_preference_ to allow natural transitions via lane links
    roadmanager::Layer positioning_lane_layer = explicit_lane_layer_set_ ? current_lane_layer_ : lane_layer_preference_;

    Position::ReturnCode ret = pos_.MoveAlongS(ds,
                                               0.0,
                                               GetJunctionSelectorAngle(),
                                               actualDistance,
                                               Position::MoveDirectionMode::HEADING_DIRECTION,
                                               true,
                                               positioning_lane_layer);

    // Check what lane layer we actually ended up on after the move
    roadmanager::Layer new_lane_layer = pos_.GetCurrentLaneLayer();

    // If we were on an explicitly set lane layer but ended up on a different one,
    // it means the explicit lane layer ended and we transitioned via lane links (or it doesn't exist)
    // In this case, clear the explicit flag and adopt the new lane layer as current
    if (explicit_lane_layer_set_ && new_lane_layer != current_lane_layer_)
    {
        explicit_lane_layer_set_ = false;
    }

    // Update current_lane_layer_ if it changed
    if (new_lane_layer != old_lane_layer)
    {
        current_lane_layer_ = new_lane_layer;
    }

    return ret;
}

void Object::AssignController(Controller* controller)
{
    // if already assigned, first remove it from list of assigned controllers
    controllers_.erase(std::remove(controllers_.begin(), controllers_.end(), controller), controllers_.end());

    // add assigned controller to the end of list, which indicates the last assigned controller
    controllers_.push_back(controller);
}

void Object::UnassignController(Controller* controller)
{
    std::vector<Controller*>::iterator itr =
        std::find_if(controllers_.begin(), controllers_.end(), [&controller](const Controller* ctrl) { return ctrl == controller; });
    if (itr != controllers_.end())
    {
        controller->UnlinkObject();
        controller->Deactivate();
    }
    controllers_.erase(std::remove(controllers_.begin(), controllers_.end(), controller), controllers_.end());
}

void Object::UnassignControllers()
{
    for (auto ctrl : controllers_)
    {
        ctrl->Deactivate();
    }
    controllers_.clear();
}

bool Object::IsControllerActiveOnDomains(unsigned int domainMask, Controller::Type type)
{
    for (auto ctrl : controllers_)
    {
        if (ctrl->IsActiveOnDomains(domainMask))
        {
            if (type == Controller::Type::CONTROLLER_TYPE_UNDEFINED || ctrl->GetType() == ctrl->GetType())
            {
                return true;
            }
        }
    }

    return false;
}

bool Object::IsControllerActiveOnAnyOfDomains(unsigned int domainMask, Controller::Type type)
{
    for (auto ctrl : controllers_)
    {
        if (ctrl->IsActiveOnAnyOfDomains(domainMask))
        {
            if (type == Controller::Type::CONTROLLER_TYPE_UNDEFINED || ctrl->GetType() == ctrl->GetType())
            {
                return true;
            }
        }
    }

    return false;
}

bool Object::IsControllerModeOnDomains(ControlOperationMode mode, unsigned int domainMask, Controller::Type type)
{
    for (auto ctrl : controllers_)
    {
        if (ctrl->IsActiveOnDomains(domainMask))
        {
            if (ctrl->GetMode() == mode && (type == Controller::Type::CONTROLLER_TYPE_UNDEFINED || ctrl->GetType() == ctrl->GetType()))
            {
                return true;
            }
            else
            {
                return false;
            }
        }
    }

    return false;
}

bool Object::IsControllerModeOnAnyOfDomains(ControlOperationMode mode, unsigned int domainMask, Controller::Type type)
{
    for (auto ctrl : controllers_)
    {
        if (ctrl->IsActiveOnAnyOfDomains(domainMask))
        {
            if (ctrl->GetMode() == mode && (type == Controller::Type::CONTROLLER_TYPE_UNDEFINED || ctrl->GetType() == ctrl->GetType()))
            {
                return true;
            }
            else
            {
                return false;
            }
        }
    }

    return false;
}

scenarioengine::Controller* scenarioengine::Object::GetAssignedControllerOftype(Controller::Type type) const
{
    auto itr = std::find_if(controllers_.begin(), controllers_.end(), [&type](Controller* ctrl) { return ctrl->GetType() == type; });
    if (itr != controllers_.end())
    {
        return *itr;
    }
    return nullptr;
}

bool scenarioengine::Object::IsAnyAssignedControllerOfType(Controller::Type type) const
{
    auto itr = std::find_if(controllers_.begin(), controllers_.end(), [&type](Controller* ctrl) { return ctrl->GetType() == type; });
    if (itr != controllers_.end())
    {
        return true;
    }
    return false;
}

bool Object::IsAnyActiveControllerOfType(Controller::Type type) const
{
    auto itr =
        std::find_if(controllers_.begin(), controllers_.end(), [&type](Controller* ctrl) { return ctrl->IsActive() && ctrl->GetType() == type; });
    if (itr != controllers_.end())
    {
        return true;
    }
    return false;
}

scenarioengine::Controller* Object::GetControllerActiveOnDomainMask(ControlDomainMasks domain_mask) const
{
    auto itr = std::find_if(controllers_.begin(),
                            controllers_.end(),
                            [&domain_mask](Controller* ctrl) { return ctrl->IsActiveOnDomains(static_cast<unsigned int>(domain_mask)); });
    if (itr != controllers_.end())
    {
        return *itr;
    }
    return nullptr;
}

scenarioengine::Controller* Object::GetControllerActiveOnDomain(ControlDomains domain) const
{
    return GetControllerActiveOnDomainMask(ControlDomain2DomainMask(domain));
}

scenarioengine::Controller::Type Object::GetControllerTypeActiveOnDomain(ControlDomains domain) const
{
    const scenarioengine::Controller* ctrl = GetControllerActiveOnDomain(domain);

    if (ctrl != nullptr)
    {
        return ctrl->GetType();
    }
    else if (IsGhost())
    {
        return Controller::Type::GHOST_RESERVED_TYPE;
    }

    return Controller::Type::CONTROLLER_TYPE_DEFAULT;
}

scenarioengine::Controller* Object::GetController(std::string name) const
{
    auto itr = std::find_if(controllers_.begin(), controllers_.end(), [&name](Controller* ctrl) { return ctrl->GetName() == name; });
    if (itr != controllers_.end())
    {
        return *itr;
    }
    return nullptr;
}

std::string Object::VehicleLightStatus::LightType2Str(VehicleLightType lightType)
{
    switch (lightType)
    {
        case Object::VehicleLightType::DAYTIME_RUNNING_LIGHTS:
            return "light_daytime_running";
        case Object::VehicleLightType::LOW_BEAM:
            return "light_low_beam";
        case Object::VehicleLightType::HIGH_BEAM:
            return "light_high_beam";
        case Object::VehicleLightType::FOG_LIGHTS:
            return "fog_light";
        case Object::VehicleLightType::FOG_LIGHTS_FRONT:
            return "light_fog_front";
        case Object::VehicleLightType::FOG_LIGHTS_REAR:
            return "light_fog_rear";
        case Object::VehicleLightType::BRAKE_LIGHTS:
            return "light_brake";
        case Object::VehicleLightType::WARNING_LIGHTS:
            return "warning_lights";
        case Object::VehicleLightType::INDICATOR_LEFT:
            return "light_indicator_left";
        case Object::VehicleLightType::INDICATOR_RIGHT:
            return "light_indicator_right";
        case Object::VehicleLightType::REVERSING_LIGHTS:
            return "light_reversing";
        case Object::VehicleLightType::TAIL_LIGHTS:
            return "light_tail";
        case Object::VehicleLightType::LICENSE_PLATE_ILLUMINATION:
            return "light_license_plate";
        case Object::VehicleLightType::SPECIAL_PURPOSE_LIGHTS:
            return "light_special_purpose";
        case Object::VehicleLightType::VEHICLE_LIGHT_SIZE:
            return "Unknown_light";
        default:
            return "none";
    }
}

void Object::SetVisibilityMask(int mask)
{
    visibilityMask_ = mask;
    dirty_.SetBits(DirtyBit::VISIBILITY);
}

void Object::SetVel(double x_vel, double y_vel, double z_vel)
{
    pos_.SetVel(x_vel, y_vel, z_vel);
    dirty_.SetBits(DirtyBit::VELOCITY);
}

void Object::SetAcc(double x_acc, double y_acc, double z_acc)
{
    pos_.SetAcc(x_acc, y_acc, z_acc);
    dirty_.SetBits(DirtyBit::ACCELERATION);
}

void Object::SetAngularVel(double h_vel, double p_vel, double r_vel)
{
    pos_.SetAngularVel(h_vel, p_vel, r_vel);
    dirty_.SetBits(DirtyBit::ANGULAR_RATE);
}

void Object::SetAngularAcc(double h_acc, double p_acc, double r_acc)
{
    pos_.SetAngularAcc(h_acc, p_acc, r_acc);
    dirty_.SetBits(DirtyBit::ANGULAR_ACC);
}

idx_t Object::AddCustomSensor(const float (&color)[3], const double (&pos)[3], double radius)
{
    idx_t index = static_cast<idx_t>(custom_sensor_.size());
    custom_sensor_.push_back({color[0], color[1], color[2], pos[0], pos[1], pos[2], radius});
    return index;
}

int Object::SetCustomSensorPosition(idx_t index, double x, double y, double z)
{
    if (index >= custom_sensor_.size())
    {
        LOG_ERROR("Invalid sensor index {}, only {} are available", index, custom_sensor_.size());
        return -1;
    }

    custom_sensor_[index].x = x;
    custom_sensor_[index].y = y;
    custom_sensor_[index].z = z;

    return 0;
}

void Object::SetJunctionSelectorAngle(double angle)
{
    if (std::isnan(angle))
    {
        nextJunctionSelectorAngle_ = angle;
    }
    else
    {
        nextJunctionSelectorAngle_ = GetAngleInInterval2PI(angle);
    }
}

void Object::SetJunctionSelectorAngleRandom()
{
    nextJunctionSelectorAngle_ = 2 * M_PI * SE_Env::Inst().GetRand().GetReal();
}

bool Object::CollisionAndRelativeDistLatLong(Object* target, double* distLat, double* distLong)
{
    // Apply method Separating Axis Theorem (SAT)
    // http://www.euclideanspace.com/threed/games/examples/cars/collisions/
    // https://www.sevenson.com.au/actionscript/sat/

    // Idea:
    // For each side of the bounding boxes:
    //   The normal of that edge will be the projection axis
    //   Project all points of the two bounding boxes onto that axis
    //   If we find ONE side with a gap between point clusters from BB1 and BB2,
    //   it's enough to conclude they are not overlapping/colliding
    //
    // Optimization: Since the bounding boxes are boxes with parallel
    // sides, we only need to check half of the sides

    if (target == 0)
    {
        return false;
    }

    Object* obj0 = this;
    Object* obj1 = target;
    bool    gap  = false;
    if (distLong != nullptr)
    {
        *distLong = 0.0;
    }
    if (distLat != nullptr)
    {
        *distLat = 0.0;
    }

    // First do a rough check to rule out potential overlap/collision
    // Compare radial/euclidean distance with sum of the diagonal dimension of the bounding boxes
    double x = 0, y = 0;
    double dist           = fabs(this->pos_.getRelativeDistance(target->pos_.GetX(), target->pos_.GetY(), x, y));
    double max_length     = this->boundingbox_.dimensions_.length_ + target->boundingbox_.dimensions_.length_;
    double max_width      = this->boundingbox_.dimensions_.width_ + target->boundingbox_.dimensions_.width_;
    double dist_threshold = sqrt(max_length * max_length + max_width * max_width);

    if (dist > dist_threshold && distLong == nullptr && distLat == nullptr)
    {
        return false;
    }

    // Also do a Z sanity check, to rule out on different road elevations
    if (fabs(obj0->pos_.GetZ() - obj1->pos_.GetZ()) > ELEVATION_DIFF_THRESHOLD && distLong == nullptr && distLat == nullptr)
    {
        return false;
    }

    for (int i = 0; i < 2; i++)  // for each of the two BBs
    {
        if (i == 1)
        {
            // swap order, now check all edges of target object
            obj0 = target;
            obj1 = this;
        }

        double n0[2] = {0.0, 0.0};
        for (int j = 0; j < 2; j++)  // for longitudinal and lateral sides
        {
            if (j == 0)
            {
                // Normal for longitudinal side (sides) points along lateral direction
                n0[0] = 0.0;
                n0[1] = 1.0;
            }
            else
            {
                // Normal for lateral side (front/rear) points along lateral direction
                n0[0] = 1.0;
                n0[1] = 0.0;
            }

            // Rotate the normal/projection axis to align with bounding box/vehicle
            double n1[2] = {0.0, 0.0};
            RotateVec2D(n0[0], n0[1], obj0->pos_.GetH(), n1[0], n1[1]);

            // Now, project each point of each BB onto the rotated normal
            // And register min and max for point cluster of each BB
            double min[2] = {0.0, 0.0}, max[2] = {0.0, 0.0};
            for (int k = 0; k < 2; k++)
            {
                Object* obj = (k == 0 ? obj0 : obj1);

                // Specify bounding box corner vertices, starting at first quadrant
                double vertices[4][2] = {{obj->boundingbox_.center_.x_ + obj->boundingbox_.dimensions_.length_ / 2.0,
                                          obj->boundingbox_.center_.y_ + obj->boundingbox_.dimensions_.width_ / 2.0},
                                         {obj->boundingbox_.center_.x_ - obj->boundingbox_.dimensions_.length_ / 2.0,
                                          obj->boundingbox_.center_.y_ + obj->boundingbox_.dimensions_.width_ / 2.0},
                                         {obj->boundingbox_.center_.x_ - obj->boundingbox_.dimensions_.length_ / 2.0,
                                          obj->boundingbox_.center_.y_ - obj->boundingbox_.dimensions_.width_ / 2.0},
                                         {obj->boundingbox_.center_.x_ + obj->boundingbox_.dimensions_.length_ / 2.0,
                                          obj->boundingbox_.center_.y_ - obj->boundingbox_.dimensions_.width_ / 2.0}};

                for (int l = 0; l < 4; l++)
                {
                    double point_to_project[2];

                    // Align projection points to object heading
                    RotateVec2D(vertices[l][0], vertices[l][1], obj->pos_.GetH(), point_to_project[0], point_to_project[1]);

                    double dot_p = GetDotProduct2D(obj->pos_.GetX() + point_to_project[0], obj->pos_.GetY() + point_to_project[1], n1[0], n1[1]);

                    if (l == 0)
                    {
                        min[k] = max[k] = dot_p;
                    }
                    else
                    {
                        min[k] = MIN(dot_p, min[k]);
                        max[k] = MAX(dot_p, max[k]);
                    }
                }
            }

            if (((min[0] < min[1] - SMALL_NUMBER) && (max[0] < min[1] - SMALL_NUMBER)) ||
                ((max[0] > max[1] + SMALL_NUMBER) && (min[0] > max[1] + SMALL_NUMBER)))
            {
                // gap found
                gap = true;
                if (distLong == nullptr && distLat == nullptr)
                {
                    return false;
                }
                else
                {
                    // measure gap relative pivot vehicle
                    if (i == 0)
                    {
                        if (min[0] < min[1] - SMALL_NUMBER && max[0] < min[1] - SMALL_NUMBER)
                        {
                            if (j == 0)
                            {
                                if (distLat)
                                    *distLat = min[1] - max[0];
                            }
                            else
                            {
                                if (distLong)
                                    *distLong = min[1] - max[0];
                            }
                        }
                        else
                        {
                            if (j == 0)
                            {
                                if (distLat)
                                    *distLat = -(min[0] - max[1]);
                            }
                            else
                            {
                                if (distLong)
                                    *distLong = -(min[0] - max[1]);
                            }
                        }
                    }
                }
            }
        }
    }

    return !gap;
}

double Object::PointCollision(double x, double y)
{
    // Apply method Separating Axis Theorem (SAT)
    // http://www.euclideanspace.com/threed/games/examples/cars/collisions/
    // https://www.sevenson.com.au/actionscript/sat/

    // Idea:
    // For each side of the bounding box:
    //   The normal of that edge will be the projection axis
    //   Project the point and all axis of the bounding boxe onto that axis
    //   If we find ONE side with a gap between point clusters from BB1 and BB2,
    //   it's enough to conclude they are not overlapping/colliding
    //
    // Optimization: Since the bounding boxes are boxes with parallel
    // sides, we only need to check half of the sides

    Object* obj0 = this;

    double n0[2] = {0.0, 0.0};
    for (int j = 0; j < 2; j++)  // for longitudinal and lateral sides
    {
        if (j == 0)
        {
            // Normal for longitudinal side (sides) points along lateral side
            n0[0] = 0.0;
            n0[1] = 1.0;
        }
        else
        {
            // Normal for lateral side (front/rear) points along lateral side
            n0[0] = 1.0;
            n0[1] = 0.0;
        }

        // Rotate the normal/projection axis to align with bounding box/vehicle
        double n1[2] = {0.0, 0.0};
        RotateVec2D(n0[0], n0[1], obj0->pos_.GetH(), n1[0], n1[1]);

        // Now, project each point of each BB onto the rotated normal
        // And register min and max for point cluster of each BB
        double min[2] = {0.0, 0.0}, max[2] = {0.0, 0.0};

        // Specify bounding box corner vertices, starting at first quadrant
        double vertices[4][2] = {{obj0->boundingbox_.center_.x_ + obj0->boundingbox_.dimensions_.length_ / 2.0,
                                  obj0->boundingbox_.center_.y_ + obj0->boundingbox_.dimensions_.width_ / 2.0},
                                 {obj0->boundingbox_.center_.x_ - obj0->boundingbox_.dimensions_.length_ / 2.0,
                                  obj0->boundingbox_.center_.y_ + obj0->boundingbox_.dimensions_.width_ / 2.0},
                                 {obj0->boundingbox_.center_.x_ - obj0->boundingbox_.dimensions_.length_ / 2.0,
                                  obj0->boundingbox_.center_.y_ - obj0->boundingbox_.dimensions_.width_ / 2.0},
                                 {obj0->boundingbox_.center_.x_ + obj0->boundingbox_.dimensions_.length_ / 2.0,
                                  obj0->boundingbox_.center_.y_ - obj0->boundingbox_.dimensions_.width_ / 2.0}};

        for (int l = 0; l < 4; l++)
        {
            double point_to_project[2];

            // Align projection points to object heading
            RotateVec2D(vertices[l][0], vertices[l][1], obj0->pos_.GetH(), point_to_project[0], point_to_project[1]);

            double dot_p = GetDotProduct2D(obj0->pos_.GetX() + point_to_project[0], obj0->pos_.GetY() + point_to_project[1], n1[0], n1[1]);

            if (l == 0)
            {
                min[0] = max[0] = dot_p;
            }
            else
            {
                min[0] = MIN(dot_p, min[0]);
                max[0] = MAX(dot_p, max[0]);
            }
        }

        double dot_p = GetDotProduct2D(x, y, n1[0], n1[1]);

        if (((min[0] < dot_p - SMALL_NUMBER) && (max[0] < dot_p - SMALL_NUMBER)) ||
            ((max[0] > dot_p + SMALL_NUMBER) && (min[0] > dot_p + SMALL_NUMBER)))
        {
            // gap found - no collision
            return false;
        }
    }

    return true;
}

double Object::FreeSpaceDistance(Object* target, double* latDist, double* longDist)
{
    double minDist = LARGE_NUMBER;

    if (longDist != nullptr)
    {
        *longDist = LARGE_NUMBER;
    }
    if (latDist != nullptr)
    {
        *latDist = LARGE_NUMBER;
    }

    if (target == 0)
    {
        return minDist;
    }

    if (CollisionAndRelativeDistLatLong(target, latDist, longDist))
    {
        return 0.0;
    }

    // OK, they are not overlapping. Now find the distance.
    // Strategy: Brute force check all vertices of one bounding box
    // against all sides of the other bounding box - then switch to
    // check vertices of the other bounding box against the sides
    // of the first bounding box.

    double vertices[2][4][2];

    for (int i = 0; i < 2; i++)  // for each of the two BBs
    {
        Object* obj = (i == 0 ? this : target);

        // Specify bounding box corner vertices, starting at first quadrant
        double vtmp[4][2] = {{obj->boundingbox_.center_.x_ + obj->boundingbox_.dimensions_.length_ / 2.0,
                              obj->boundingbox_.center_.y_ + obj->boundingbox_.dimensions_.width_ / 2.0},
                             {obj->boundingbox_.center_.x_ - obj->boundingbox_.dimensions_.length_ / 2.0,
                              obj->boundingbox_.center_.y_ + obj->boundingbox_.dimensions_.width_ / 2.0},
                             {obj->boundingbox_.center_.x_ - obj->boundingbox_.dimensions_.length_ / 2.0,
                              obj->boundingbox_.center_.y_ - obj->boundingbox_.dimensions_.width_ / 2.0},
                             {obj->boundingbox_.center_.x_ + obj->boundingbox_.dimensions_.length_ / 2.0,
                              obj->boundingbox_.center_.y_ - obj->boundingbox_.dimensions_.width_ / 2.0}};

        for (int j = 0; j < 4; j++)  // for all vertices
        {
            // Align points to object heading and position
            RotateVec2D(vtmp[j][0], vtmp[j][1], obj->pos_.GetH(), vertices[i][j][0], vertices[i][j][1]);
            vertices[i][j][0] += obj->pos_.GetX();
            vertices[i][j][1] += obj->pos_.GetY();
        }
    }

    for (int i = 0; i < 2; i++)  // for each of the two BBs
    {
        int vindex = (i == 0 ? 0 : 1);

        for (int j = 0; j < 4; j++)  // for all vertices
        {
            double point[2] = {vertices[vindex][j][0], vertices[vindex][j][1]};

            for (int k = 0; k < 4; k++)  // for all sides/edges in the other bounding box
            {
                double edge[2][2];
                edge[0][0] = vertices[(vindex + 1) % 2][k][0];
                edge[0][1] = vertices[(vindex + 1) % 2][k][1];
                edge[1][0] = vertices[(vindex + 1) % 2][(k + 1) % 4][0];
                edge[1][1] = vertices[(vindex + 1) % 2][(k + 1) % 4][1];

                double xProj   = 0;
                double yProj   = 0;
                double tmpDist = DistanceFromPointToEdge2D(point[0], point[1], edge[0][0], edge[0][1], edge[1][0], edge[1][1], &xProj, &yProj);

                if (tmpDist < minDist)
                {
                    minDist = tmpDist;
                }
            }
        }
    }

    return minDist;
}

double Object::FreeSpaceDistancePoint(double x, double y, double* latDist, double* longDist)
{
    double minDist = LARGE_NUMBER;
    *latDist       = LARGE_NUMBER;
    *longDist      = LARGE_NUMBER;

    if (PointCollision(x, y))
    {
        *latDist  = 0.0;
        *longDist = 0.0;
        return 0.0;
    }

    // OK, they are not overlapping. Now find the distance.
    // Strategy: Brute force check point against all sides
    // of the bounding box

    Object* obj = this;

    double vertices[4][2];

    // Specify bounding box corner vertices, starting at first quadrant
    double vtmp[4][2] = {{obj->boundingbox_.center_.x_ + obj->boundingbox_.dimensions_.length_ / 2.0,
                          obj->boundingbox_.center_.y_ + obj->boundingbox_.dimensions_.width_ / 2.0},
                         {obj->boundingbox_.center_.x_ - obj->boundingbox_.dimensions_.length_ / 2.0,
                          obj->boundingbox_.center_.y_ + obj->boundingbox_.dimensions_.width_ / 2.0},
                         {obj->boundingbox_.center_.x_ - obj->boundingbox_.dimensions_.length_ / 2.0,
                          obj->boundingbox_.center_.y_ - obj->boundingbox_.dimensions_.width_ / 2.0},
                         {obj->boundingbox_.center_.x_ + obj->boundingbox_.dimensions_.length_ / 2.0,
                          obj->boundingbox_.center_.y_ - obj->boundingbox_.dimensions_.width_ / 2.0}};

    for (int j = 0; j < 4; j++)  // for all vertices
    {
        // Align points to object heading and position
        RotateVec2D(vtmp[j][0], vtmp[j][1], obj->pos_.GetH(), vertices[j][0], vertices[j][1]);
        vertices[j][0] += obj->pos_.GetX();
        vertices[j][1] += obj->pos_.GetY();
    }

    double point[2] = {x, y};

    for (int k = 0; k < 4; k++)  // for all sides/edges of the bounding box
    {
        double edge[2][2];
        edge[0][0] = vertices[k][0];
        edge[0][1] = vertices[k][1];
        edge[1][0] = vertices[(k + 1) % 4][0];
        edge[1][1] = vertices[(k + 1) % 4][1];

        double xProj   = 0;
        double yProj   = 0;
        double tmpDist = DistanceFromPointToEdge2D(point[0], point[1], edge[0][0], edge[0][1], edge[1][0], edge[1][1], &xProj, &yProj);

        if (tmpDist < minDist)
        {
            minDist = tmpDist;

            if (latDist && longDist)
            {
                // Calculate x, y components of the distance in vehicle reference system
                // y points left in vehicle ref system, x forward
                RotateVec2D(point[0] - xProj, point[1] - yProj, -this->pos_.GetH(), *longDist, *latDist);
            }
        }
    }

    return minDist;
}

int Object::FreeSpaceDistancePointRoadLane(const Position& target, double* latDist, double* longDist, CoordinateSystem cs)
{
    *latDist  = LARGE_NUMBER;
    *longDist = LARGE_NUMBER;

    if (cs != CoordinateSystem::CS_LANE && cs != CoordinateSystem::CS_ROAD)
    {
        LOG_ERROR("Unexpected coordinateSystem ({}). {} or {} expected.", CoordinateSystem::CS_LANE, CoordinateSystem::CS_ROAD);
        return -1;
    }

    if (cs == CoordinateSystem::CS_LANE)
    {
        LOG_WARN("freespace LANE coordinateSystem not supported yet, falling back to freespace ROAD");
    }

    // Specify bounding box corner vertices, starting at first quadrant
    double vtmp[4][2] = {
        {boundingbox_.center_.x_ + boundingbox_.dimensions_.length_ / 2.0, boundingbox_.center_.y_ + boundingbox_.dimensions_.width_ / 2.0},
        {boundingbox_.center_.x_ - boundingbox_.dimensions_.length_ / 2.0, boundingbox_.center_.y_ + boundingbox_.dimensions_.width_ / 2.0},
        {boundingbox_.center_.x_ - boundingbox_.dimensions_.length_ / 2.0, boundingbox_.center_.y_ - boundingbox_.dimensions_.width_ / 2.0},
        {boundingbox_.center_.x_ + boundingbox_.dimensions_.length_ / 2.0, boundingbox_.center_.y_ - boundingbox_.dimensions_.width_ / 2.0}};

    // Align points to object heading and position
    double vertices[4][3];
    for (int i = 0; i < 4; i++)
    {
        RotateVec2D(vtmp[i][0], vtmp[i][1], pos_.GetH(), vertices[i][0], vertices[i][1]);
        vertices[i][0] += pos_.GetX();
        vertices[i][1] += pos_.GetY();
        vertices[i][2] = pos_.GetH();
    }

    Position pointPos = target;
    pointPos.SetRoute(0);  // don't mess with the route of the original position object

    // Find long and lat max values
    Position     pos[4];
    double       maxDS = 0.0;
    double       minDS = LARGE_NUMBER;
    double       maxDT = 0.0;
    double       minDT = LARGE_NUMBER;
    PositionDiff posDiff;
    for (int j = 0; j < 4; j++)
    {
        pos[j] = pos_;
        pos[j].SetRoute(0);  // don't mess with the route of the original position object
        // Map bounding box points to road coordinates, consider only roads reachable from current position
        if (static_cast<int>(pos[j].XYZ2TrackPos(vertices[j][0], vertices[j][1], 0, roadmanager::Position::PosMode::UNDEFINED, true)) < 0)
        {
            return -1;
        }

        if (pos[j].Delta(&pointPos, posDiff) == false)
        {
            return -1;
        }

        if (j == 0 || fabs(posDiff.ds) < fabs(minDS))
        {
            minDS = posDiff.ds;
        }

        if (j == 0 || fabs(posDiff.dt) < fabs(minDT))
        {
            minDT = posDiff.dt;
        }

        if (j == 0 || fabs(posDiff.ds) > fabs(maxDS))
        {
            maxDS = posDiff.ds;
        }

        if (j == 0 || fabs(posDiff.dt) > fabs(maxDT))
        {
            maxDT = posDiff.dt;
        }
    }

    *longDist = minDS;
    *latDist  = minDT;

    // Check for overlap
    if (SIGN(minDS) != SIGN(maxDS))
    {
        // Overlap
        *longDist = 0.0;
    }
    if (SIGN(minDT) != SIGN(maxDT))
    {
        // Overlap
        *latDist = 0.0;
    }

    return 0;
}

int Object::FreeSpaceDistanceObjectRoadLane(Object* target, PositionDiff* posDiff, CoordinateSystem cs)
{
    if (posDiff == nullptr)
    {
        LOG_ERROR("FreeSpaceDistanceObjectRoadLane: PositionDiff is NULL");
        return -1;
    }

    posDiff->dLaneId  = LARGE_NUMBER_INT;
    posDiff->dt       = LARGE_NUMBER;
    posDiff->ds       = LARGE_NUMBER;
    posDiff->dx       = LARGE_NUMBER;
    posDiff->dy       = LARGE_NUMBER;
    posDiff->dOppLane = false;

    // First some checks
    if (target == 0)
    {
        return -1;
    }

    if (cs != CoordinateSystem::CS_LANE && cs != CoordinateSystem::CS_ROAD)
    {
        LOG_ERROR("Unexpected coordinateSystem ({}). {} or {} expected.", CoordinateSystem::CS_LANE, CoordinateSystem::CS_ROAD);
        return -1;
    }

    if (cs == CoordinateSystem::CS_LANE)
    {
        LOG_WARN("freespace LANE coordinateSystem not supported yet, falling back to freespace ROAD");
        cs = CoordinateSystem::CS_ROAD;
    }

    if (Collision(target))
    {
        posDiff->dLaneId = 0;
        posDiff->dt      = 0;
        posDiff->ds      = 0;
        posDiff->dx      = 0;
        posDiff->dy      = 0;
        return 0;
    }

    // OK, they are not overlapping (colliding). Now find the distance.
    // Strategy: Brute force check all vertices of one bounding box
    // against all sides of the other bounding box - then switch to
    // check vertices of the other bounding box against the sides
    // of the first bounding box.

    double   vertices[2][4][3] = {{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}}};
    Position pos[2][4];

    for (int i = 0; i < 2; i++)  // for each of the two BBs
    {
        Object* obj = (i == 0 ? this : target);

        // Specify bounding box corner vertices, starting at first quadrant
        double vtmp[4][2] = {{obj->boundingbox_.center_.x_ + obj->boundingbox_.dimensions_.length_ / 2.0,
                              obj->boundingbox_.center_.y_ + obj->boundingbox_.dimensions_.width_ / 2.0},
                             {obj->boundingbox_.center_.x_ - obj->boundingbox_.dimensions_.length_ / 2.0,
                              obj->boundingbox_.center_.y_ + obj->boundingbox_.dimensions_.width_ / 2.0},
                             {obj->boundingbox_.center_.x_ - obj->boundingbox_.dimensions_.length_ / 2.0,
                              obj->boundingbox_.center_.y_ - obj->boundingbox_.dimensions_.width_ / 2.0},
                             {obj->boundingbox_.center_.x_ + obj->boundingbox_.dimensions_.length_ / 2.0,
                              obj->boundingbox_.center_.y_ - obj->boundingbox_.dimensions_.width_ / 2.0}};

        for (int j = 0; j < 4; j++)  // for all vertices
        {
            // Align points to object heading and position
            RotateVec2D(vtmp[j][0], vtmp[j][1], obj->pos_.GetH(), vertices[i][j][0], vertices[i][j][1]);
            vertices[i][j][0] += obj->pos_.GetX();
            vertices[i][j][1] += obj->pos_.GetY();
            vertices[i][j][2] = obj->pos_.GetH();

            // Map XY points to road coordinates, but consider only roads reachable from point
            pos[i][j] = pos_;
            if (static_cast<int>(pos[i][j].XYZ2TrackPos(vertices[i][j][0], vertices[i][j][1], 0, roadmanager::Position::PosMode::UNDEFINED, true)) <
                0)
            {
                return -1;
            }
        }
    }

    // Find long and lat max values
    double maxDS = 0.0;
    double minDS = LARGE_NUMBER;
    double maxDT = 0.0;
    double minDT = LARGE_NUMBER;

    double ds[4][4];  // delta s between every vertex on first bb to every vertex on second bb
    double dt[4][4];  // delta t between every vertex on first bb to every vertex on second bb

    for (int i = 0; i < 4; i++)  // for each vertex of first BBs
    {
        for (int j = 0; j < 4; j++)  // for each vertex of second BBs
        {
            if (pos[0][i].Delta(&pos[1][j], *posDiff) == false)
            {
                return -1;
            }
            ds[i][j] = posDiff->ds;
            dt[i][j] = posDiff->dt;

            if ((i == 0 && j == 0) || fabs(posDiff->ds) < fabs(minDS))
            {
                minDS = posDiff->ds;
            }

            if ((i == 0 && j == 0) || fabs(posDiff->dt) < fabs(minDT))
            {
                minDT = posDiff->dt;
            }

            if ((i == 0 && j == 0) || fabs(posDiff->ds) > fabs(maxDS))
            {
                maxDS = posDiff->ds;
            }

            if ((i == 0 && j == 0) || fabs(posDiff->dt) > fabs(maxDT))
            {
                maxDT = posDiff->dt;
            }
        }
    }

    posDiff->ds = minDS;
    posDiff->dt = minDT;

    // Check for overlap
    for (int i = 0; i < 4; i++)  // for each ds
    {
        if (!((SIGN(ds[i][0]) == SIGN(ds[i][1])) && (SIGN(ds[i][0]) == SIGN(ds[i][2])) && (SIGN(ds[i][0]) == SIGN(ds[i][3]))))
        {
            // Overlap
            posDiff->ds = 0.0;
        }
        if (!((SIGN(dt[i][0]) == SIGN(dt[i][1])) && (SIGN(dt[i][0]) == SIGN(dt[i][2])) && (SIGN(dt[i][0]) == SIGN(dt[i][3]))))
        {
            // Overlap
            posDiff->dt = 0.0;
        }
    }

    return 0;
}

int Object::Distance(Object*                           target,
                     roadmanager::CoordinateSystem     cs,
                     roadmanager::RelativeDistanceType relDistType,
                     bool                              freeSpace,
                     double&                           dist,
                     double                            maxDist)
{
    (void)maxDist;
    if (freeSpace)
    {
        double latDist, longDist;

        if (cs == roadmanager::CoordinateSystem::CS_ENTITY || relDistType == RelativeDistanceType::REL_DIST_EUCLIDIAN ||
            relDistType == RelativeDistanceType::REL_DIST_CARTESIAN)
        {
            // Get Cartesian/Euclidian distance

            // check objects and any trailers for minimum distance
            int     iterations       = 0;
            Object* pivot_obj        = this;
            Object* target_obj       = target;
            Object* target_front_obj = target_obj;
            struct
            {
                double dist;
                double lat_dist;
                double long_dist;
            } candidate_info = {LARGE_NUMBER, LARGE_NUMBER, LARGE_NUMBER};

            // start measuring from frontmost towing vehicle
            while (pivot_obj->TowVehicle())
            {
                pivot_obj = pivot_obj->TowVehicle();
            }
            while (target_front_obj->TowVehicle())
            {
                target_front_obj = target_front_obj->TowVehicle();
            }

            while (pivot_obj && iterations < 100 && candidate_info.dist > 0.0)
            {
                target_obj = target_front_obj;
                while (target_obj && iterations++ < 100 && fabs(candidate_info.dist) > 0.0)
                {
                    dist = pivot_obj->FreeSpaceDistance(target_obj, &latDist, &longDist);
                    if (fabs(dist) < fabs(candidate_info.dist))
                    {
                        candidate_info.dist      = dist;
                        candidate_info.lat_dist  = latDist;
                        candidate_info.long_dist = longDist;
                    }
                    target_obj = target_obj->TrailerVehicle();
                }
                pivot_obj = pivot_obj->TrailerVehicle();
            }

            // sign indicates target being in front (+) or behind (-)
            dist = candidate_info.dist * SIGN(candidate_info.long_dist);

            if (cs == roadmanager::CoordinateSystem::CS_ENTITY)
            {
                if (relDistType == roadmanager::RelativeDistanceType::REL_DIST_LATERAL)
                {
                    dist = candidate_info.lat_dist;
                }
                else if (relDistType == roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL)
                {
                    dist = candidate_info.long_dist;
                }
            }
        }
        else if (cs == CoordinateSystem::CS_ROAD || cs == CoordinateSystem::CS_LANE)
        {
            roadmanager::PositionDiff pos_diff;

            // check objects and any trailers for minimum distance
            int     iterations       = 0;
            Object* pivot_obj        = this;
            Object* target_obj       = target;
            Object* target_front_obj = target_obj;
            struct
            {
                int                       return_value = -1;
                roadmanager::PositionDiff pos_diff     = {LARGE_NUMBER, LARGE_NUMBER, 0, 0.0, 0.0, false, false, false};
            } candidate_info;

            // start measuring from frontmost towing vehicle
            while (pivot_obj->TowVehicle())
            {
                pivot_obj = pivot_obj->TowVehicle();
            }
            while (target_front_obj->TowVehicle())
            {
                target_front_obj = target_front_obj->TowVehicle();
            }

            while (pivot_obj && iterations < 100 &&
                   ((relDistType == RelativeDistanceType::REL_DIST_LATERAL && fabs(candidate_info.pos_diff.dt) > 0.0) ||
                    (relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL && fabs(candidate_info.pos_diff.ds) > 0.0)))
            {
                target_obj = target_front_obj;

                while (target_obj && ++iterations < 100 &&
                       ((relDistType == RelativeDistanceType::REL_DIST_LATERAL && fabs(candidate_info.pos_diff.dt) > 0.0) ||
                        (relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL && fabs(candidate_info.pos_diff.ds) > 0.0)))
                {
                    int return_value = pivot_obj->FreeSpaceDistanceObjectRoadLane(target, &pos_diff, cs);
                    if (return_value == 0)
                    {
                        if ((relDistType == RelativeDistanceType::REL_DIST_LATERAL && fabs(pos_diff.dt) < fabs(candidate_info.pos_diff.dt)) ||
                            (relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL && fabs(pos_diff.ds) < fabs(candidate_info.pos_diff.ds)))
                        {
                            candidate_info.return_value = return_value;
                            candidate_info.pos_diff     = pos_diff;
                        }
                    }
                    target_obj = target_obj->TrailerVehicle();
                }
                pivot_obj = pivot_obj->TrailerVehicle();
            }

            if (candidate_info.return_value != 0)
            {
                return -1;
            }
            else
            {
                if (relDistType == RelativeDistanceType::REL_DIST_LATERAL)
                {
                    dist = candidate_info.pos_diff.dt;
                }
                else if (relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL)
                {
                    dist = candidate_info.pos_diff.ds;
                }
                else
                {
                    LOG_ERROR("Unexpected relativeDistanceType: {}", relDistType);
                    return -1;
                }
            }
        }
        else
        {
            LOG_ERROR("Unhandled case: cs {} reDistType {} freeSpace {}\n", cs, relDistType, freeSpace);
            return -1;
        }
    }
    else  // not freeSpace
    {
        return pos_.Distance(&target->pos_, cs, relDistType, dist);
    }

    return 0;
}

int Object::Distance(const Position&                   target,
                     roadmanager::CoordinateSystem     cs,
                     roadmanager::RelativeDistanceType relDistType,
                     bool                              freeSpace,
                     double&                           dist,
                     double                            maxDist)
{
    if (freeSpace)
    {
        double latDist, longDist;

        if (cs == roadmanager::CoordinateSystem::CS_ENTITY || relDistType == RelativeDistanceType::REL_DIST_EUCLIDIAN ||
            relDistType == RelativeDistanceType::REL_DIST_CARTESIAN)
        {
            // Get Cartesian/Euclidian distance

            // check objects and any trailers for minimum distance
            int     iterations = 0;
            Object* pivot_obj  = this;
            struct
            {
                double dist      = LARGE_NUMBER;
                double lat_dist  = LARGE_NUMBER;
                double long_dist = LARGE_NUMBER;
            } candidate_info;

            // start measuring from frontmost towing vehicle
            while (pivot_obj->TowVehicle())
            {
                pivot_obj = pivot_obj->TowVehicle();
            }

            while (pivot_obj && iterations++ < 100 && fabs(candidate_info.dist) > 0.0)
            {
                double tmp_dist = pivot_obj->FreeSpaceDistancePoint(target.GetX(), target.GetY(), &latDist, &longDist);
                if (fabs(tmp_dist) < fabs(candidate_info.dist))
                {
                    candidate_info.dist      = tmp_dist;
                    candidate_info.lat_dist  = latDist;
                    candidate_info.long_dist = longDist;
                }
                pivot_obj = pivot_obj->TrailerVehicle();
            }

            // sign indicates target being in front (+) or behind (-)
            dist = candidate_info.dist * SIGN(candidate_info.long_dist);

            if (cs == roadmanager::CoordinateSystem::CS_ENTITY)
            {
                if (relDistType == roadmanager::RelativeDistanceType::REL_DIST_LATERAL)
                {
                    dist = candidate_info.lat_dist;
                }
                else if (relDistType == roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL)
                {
                    dist = candidate_info.long_dist;
                }
            }
        }
        else if (cs == CoordinateSystem::CS_ROAD || cs == CoordinateSystem::CS_LANE)
        {
            // check objects and any trailers for minimum distance
            int     iterations = 0;
            Object* pivot_obj  = this;
            struct
            {
                int    return_value = -1;
                double lat_dist     = LARGE_NUMBER;
                double long_dist    = LARGE_NUMBER;
            } candidate_info;

            // start measuring from frontmost towing vehicle
            while (pivot_obj->TowVehicle())
            {
                pivot_obj = pivot_obj->TowVehicle();
            }

            while (pivot_obj && iterations++ < 100 &&
                   ((relDistType == RelativeDistanceType::REL_DIST_LATERAL && fabs(candidate_info.lat_dist) > 0.0) ||
                    (relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL && fabs(candidate_info.long_dist) > 0.0)))
            {
                int return_value = pivot_obj->FreeSpaceDistancePointRoadLane(target, &latDist, &longDist, cs);
                if (return_value == 0)
                {
                    if ((relDistType == RelativeDistanceType::REL_DIST_LATERAL && fabs(latDist) < fabs(candidate_info.lat_dist)) ||
                        (relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL && fabs(longDist) < fabs(candidate_info.long_dist)))
                    {
                        candidate_info.return_value = return_value;
                        candidate_info.lat_dist     = latDist;
                        candidate_info.long_dist    = longDist;
                    }
                }
                pivot_obj = pivot_obj->TrailerVehicle();
            }

            if (candidate_info.return_value != 0)
            {
                return -1;
            }
            else
            {
                if (relDistType == RelativeDistanceType::REL_DIST_LATERAL)
                {
                    dist = candidate_info.lat_dist;
                }
                else if (relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL)
                {
                    dist = candidate_info.long_dist;
                }
                else
                {
                    LOG_ERROR("Unexpected relativeDistanceType: {}", relDistType);
                    return -1;
                }
            }
        }
        else
        {
            LOG_ERROR("Unhandled case: cs {} reDistType {} freeSpace {}\n", cs, relDistType, freeSpace);
            return -1;
        }
    }
    else  // not freeSpace
    {
        Position target_pos = target;
        return pos_.Distance(&target_pos, cs, relDistType, dist, maxDist);
    }

    return 0;
}

int Object::RelativeSpeed(Object*                           target,
                          roadmanager::CoordinateSystem     cs,
                          roadmanager::RelativeDistanceType relDistType,
                          double&                           speed,
                          double                            maxDist)
{
    if (target == nullptr)
    {
        return -1;
    }

    // Handle/convert depricated value
    if (relDistType == RelativeDistanceType::REL_DIST_CARTESIAN)
    {
        relDistType = RelativeDistanceType::REL_DIST_EUCLIDIAN;
    }

    roadmanager::Position& pos_a = pos_;
    roadmanager::Position& pos_b = target->pos_;

    // relative velocity in world coordinates
    double dvx = pos_b.GetVelX() - pos_a.GetVelX();
    double dvy = pos_b.GetVelY() - pos_a.GetVelY();

    // rate of change of Euclidean distance, signed according to Position::getRelativeDistance()
    auto euclidean_rate = [&]() -> double
    {
        double dx   = pos_b.GetX() - pos_a.GetX();
        double dy   = pos_b.GetY() - pos_a.GetY();
        double len  = sqrt(dx * dx + dy * dy);
        double rate = 0.0;

        if (len < SMALL_NUMBER)
        {
            // coinciding positions, distance can only increase
            rate = sqrt(dvx * dvx + dvy * dvy);
        }
        else
        {
            rate = (dx * dvx + dy * dvy) / len;
        }

        double x_local = 0.0;
        double y_local = 0.0;
        RotateVec2D(dx, dy, -pos_a.GetH(), x_local, y_local);
        rate *= (x_local > 0) ? 1.0 : -1.0;

        return rate;
    };

    if (relDistType == RelativeDistanceType::REL_DIST_EUCLIDIAN)
    {
        speed = euclidean_rate();
    }
    else if (relDistType == RelativeDistanceType::REL_DIST_LATERAL || relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL)
    {
        if (cs == CoordinateSystem::CS_LANE)
        {
            LOG_WARN_ONCE("Lane coordinateSystem not supported yet. Falling back to Road coordinate system.");
            cs = CoordinateSystem::CS_ROAD;
        }

        if (cs == CoordinateSystem::CS_ENTITY)
        {
            double v_long = 0.0;
            double v_lat  = 0.0;
            RotateVec2D(dvx, dvy, -pos_a.GetH(), v_long, v_lat);
            speed = (relDistType == RelativeDistanceType::REL_DIST_LATERAL) ? v_lat : v_long;
        }
        else if (cs == CoordinateSystem::CS_ROAD)
        {
            roadmanager::PositionDiff diff;
            if (pos_a.Delta(&pos_b, diff, true, maxDist) == false)
            {
                return -1;
            }

            double vt_a = 0.0;
            double vs_a = 0.0;
            double vt_b = 0.0;
            double vs_b = 0.0;
            pos_a.GetVelTS(vt_a, vs_a);
            pos_b.GetVelTS(vt_b, vs_b);

            // align target road s/t axes with the road of this object
            double road_sign = diff.dRoadAligned ? 1.0 : -1.0;

            if (relDistType == RelativeDistanceType::REL_DIST_LATERAL)
            {
                // delta t is expressed along t-axis of the target road, see Position::Delta()
                speed = vt_b - road_sign * vt_a;
            }
            else
            {
                // delta s is positive in the direction this object is facing along the road
                // (note: in some cases across multiple roads, Distance() sign differs, see RoadPath::Calculate())
                double dir_a = IsAngleForward(pos_a.GetHRelative()) ? 1.0 : -1.0;
                speed        = dir_a * (road_sign * vs_b - vs_a);
            }
        }
        else if (cs == CoordinateSystem::CS_TRAJECTORY)
        {
            roadmanager::RMTrajectory* traj = pos_a.GetTrajectory();

            if (traj == nullptr || traj->shape_ == nullptr)
            {
                LOG_INFO("RelativeSpeed warning: No trajectory for pos_a. Measuring Euclidian relative speed.");
                speed = euclidean_rate();
            }
            else
            {
                roadmanager::TrajVertex v_a;
                double                  h_a = pos_a.GetH();
                if (traj->shape_->pline_.Evaluate(pos_a.GetTrajectoryS(), v_a, 0) != IDX_UNDEFINED)
                {
                    h_a = v_a.h_true;
                }

                double vs_a = 0.0;
                double vt_a = 0.0;
                RotateVec2D(pos_a.GetVelX(), pos_a.GetVelY(), -h_a, vs_a, vt_a);

                if (pos_b.GetTrajectory() != nullptr && traj->name_ == pos_b.GetTrajectory()->name_)
                {
                    // assume same trajectory for both positions
                    roadmanager::TrajVertex v_b;
                    double                  h_b = pos_b.GetH();
                    if (traj->shape_->pline_.Evaluate(pos_b.GetTrajectoryS(), v_b, 0) != IDX_UNDEFINED)
                    {
                        h_b = v_b.h_true;
                    }

                    double vs_b = 0.0;
                    double vt_b = 0.0;
                    RotateVec2D(pos_b.GetVelX(), pos_b.GetVelY(), -h_b, vs_b, vt_b);

                    speed = relDistType == RelativeDistanceType::REL_DIST_LATERAL ? vt_b - vt_a : vs_b - vs_a;
                }
                else
                {
                    // treat pos_b as a position outside trajectory, project it's velocity at closest point on trajectory
                    roadmanager::TrajVertex v_b;
                    idx_t                   index = 0;
                    if (traj->shape_->FindClosestPoint(pos_b.GetX(), pos_b.GetY(), v_b, index) == 0)
                    {
                        if (relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL)
                        {
                            double vs_b = 0.0;
                            double vt_b = 0.0;
                            RotateVec2D(pos_b.GetVelX(), pos_b.GetVelY(), -v_b.h_true, vs_b, vt_b);
                            speed = vs_b - vs_a;
                        }
                        else
                        {
                            // lateral distance is measured as Euclidean distance, see Position::Distance()
                            speed = euclidean_rate();
                        }
                    }
                    else
                    {
                        LOG_WARN("RelativeSpeed warning: No closest point found on trajectory. Measuring Euclidian relative speed.");
                        speed = euclidean_rate();
                    }
                }
            }
        }
        else
        {
            LOG_ERROR("RelativeSpeed: Unhandled case: cs {} relDistType {}", cs, relDistType);
            return -1;
        }
    }
    else
    {
        LOG_ERROR("RelativeSpeed: Unhandled case: cs {} relDistType {}", cs, relDistType);
        return -1;
    }

    return 0;
}

int Object::TimeHeadway(Object*                           target,
                        roadmanager::CoordinateSystem     cs,
                        roadmanager::RelativeDistanceType relDistType,
                        bool                              freeSpace,
                        double&                           thw,
                        double                            maxDist)
{
    double rel_dist;
    if (this->Distance(target, cs, relDistType, freeSpace, rel_dist, maxDist) != 0)
    {
        rel_dist = LARGE_NUMBER;
    }

    // Headway time not defined for cases:
    //  - when target object is behind
    //  - when object is still or going reverse
    (rel_dist < 0 || this->GetSpeed() < SMALL_NUMBER) ? thw = -1 : thw = fabs(rel_dist / this->GetSpeed());

    return 0;
}

int Object::TimeToCollision(Object*                           target,
                            roadmanager::CoordinateSystem     cs,
                            roadmanager::RelativeDistanceType relDistType,
                            bool                              freeSpace,
                            double&                           ttc,
                            double                            maxDist)
{
    ttc = -1;

    if (target == nullptr)
    {
        return -1;
    }

    double rel_dist  = LARGE_NUMBER;
    double rel_speed = 0.0;

    if (this->Distance(target, cs, relDistType, freeSpace, rel_dist, maxDist) != 0)
    {
        return -1;
    }

    if (this->RelativeSpeed(target, cs, relDistType, rel_speed, maxDist) != 0)
    {
        return -1;
    }

    // TTC not defined for cases:
    //  - no distance between entities
    //  - moving away from each other
    if (fabs(rel_dist) < SMALL_NUMBER || fabs(rel_speed) < SMALL_NUMBER)
    {
        ttc = -1;
    }
    else
    {
        // RelativeSpeed is the distance rate, negative when a positive distance is closing.
        ttc = -rel_dist / rel_speed;
        if (ttc < 0.0)
        {
            ttc = -1.0;
        }
    }

    return 0;
}

Object::OverlapType Object::OverlappingFront(Object* target, double tolerance)
{
    // Strategy:
    // Project vertices of target objects' bounding box
    // on the front line of own bounding box
    // All vertices inside: OVERLAP_INSIDE
    // Some vertices inside: OVERLAP_PARTLY
    // At least one vertex on each side of front line: OVERLAP_FULL

    // Own object front side of bounding box
    SE_Vector front_left(boundingbox_.center_.x_ + boundingbox_.dimensions_.length_ / 2.0, boundingbox_.dimensions_.width_ / 2.0);
    SE_Vector front_right(boundingbox_.center_.x_ + boundingbox_.dimensions_.length_ / 2.0, -boundingbox_.dimensions_.width_ / 2.0);

    // Rotate and translate front line
    front_left  = front_left.Rotate(pos_.GetH());
    front_right = front_right.Rotate(pos_.GetH());
    front_left += SE_Vector(pos_.GetX(), pos_.GetY());
    front_right += SE_Vector(pos_.GetX(), pos_.GetY());

    // Specify target object bounding box corner vertices, starting at first quadrant going clock wise
    SE_Vector vertex[4] = {{target->boundingbox_.center_.x_ + target->boundingbox_.dimensions_.length_ / 2.0,
                            target->boundingbox_.center_.y_ + target->boundingbox_.dimensions_.width_ / 2.0},
                           {target->boundingbox_.center_.x_ - target->boundingbox_.dimensions_.length_ / 2.0,
                            target->boundingbox_.center_.y_ + target->boundingbox_.dimensions_.width_ / 2.0},
                           {target->boundingbox_.center_.x_ - target->boundingbox_.dimensions_.length_ / 2.0,
                            target->boundingbox_.center_.y_ - target->boundingbox_.dimensions_.width_ / 2.0},
                           {target->boundingbox_.center_.x_ + target->boundingbox_.dimensions_.length_ / 2.0,
                            target->boundingbox_.center_.y_ - target->boundingbox_.dimensions_.width_ / 2.0}};

    for (int i = 0; i < 4; i++)  // for all vertices
    {
        // Align points to targetect heading and position
        vertex[i] = vertex[i].Rotate(target->pos_.GetH());
        vertex[i] += SE_Vector(target->pos_.GetX(), target->pos_.GetY());
    }

    int outside_left_count  = 0;
    int outside_right_count = 0;
    int inside_count        = 0;
    for (int i = 0; i < 4; i++)
    {
        double projected_point[2];
        double s_norm = 0.0;

        ProjectPointOnLine2D(vertex[i].x(),
                             vertex[i].y(),
                             front_left.x(),
                             front_left.y(),
                             front_right.x(),
                             front_right.y(),
                             projected_point[0],
                             projected_point[1]);

        bool is_within = PointInBetweenVectorEndpoints(projected_point[0],
                                                       projected_point[1],
                                                       front_left.x(),
                                                       front_left.y(),
                                                       front_right.x(),
                                                       front_right.y(),
                                                       s_norm);

        if (is_within)
        {
            inside_count++;

            if (s_norm * boundingbox_.dimensions_.width_ < tolerance)  // s_norm is factor (0..1) along front line
            {
                outside_left_count++;
            }
            else if ((1 - s_norm) * boundingbox_.dimensions_.width_ < tolerance)
            {
                outside_right_count++;
            }
        }
        else
        {
            if (abs(s_norm) < tolerance)  // s_norm is actual distance from front line
            {
                inside_count++;
            }

            if (s_norm < 0)
            {
                outside_left_count++;
            }
            else
            {
                outside_right_count++;
            }
        }
    }

    if (inside_count == 4 && outside_left_count > 0 && outside_right_count > 0)
    {
        return OverlapType::INSIDE_AND_FULL;
    }
    else if (inside_count == 4)
    {
        return OverlapType::INSIDE;
    }
    else if (outside_left_count > 0 && outside_right_count > 0)
    {
        return OverlapType::FULL;
    }
    else if (inside_count > 0)
    {
        return OverlapType::PART;
    }

    return OverlapType::NONE;
}

int Entities::addObject(Object* obj, bool activate, int call_index)
{
    const int max_trailers = 100;
    if (call_index >= max_trailers)
    {
        LOG_ERROR_AND_QUIT("Error: addObject max recursion reached ({}). Check scenario trailer config", max_trailers);
    }

    obj->id_   = getNewId();
    obj->g_id_ = GetNewGlobalId();

    if (activate)
    {
        object_.push_back(obj);
    }
    else
    {
        object_pool_.push_back(obj);
    }

    obj->SetActive(activate);
    obj->dirty_.SetBits(Object::DirtyBit::TELEPORT);  // indicate object is new and has a virgin location

    LOG_INFO("Add and {}activate new object \"{}\" (id {})", activate ? "" : "de", obj->GetName(), obj->GetId());

    Vehicle* trailer_vehicle = static_cast<Vehicle*>(obj->TrailerVehicle());
    if (trailer_vehicle && trailer_vehicle != obj)
    {
        if (trailer_vehicle->name_.empty())
        {
            trailer_vehicle->name_ = obj->GetName() + "+";
        }

        // avoid adding trailers twice
        bool in_active_list  = std::find(object_.begin(), object_.end(), trailer_vehicle) != object_.end();
        bool in_passive_list = std::find(object_pool_.begin(), object_pool_.end(), trailer_vehicle) != object_pool_.end();

        if (in_active_list && !activate)
        {
            deactivateObject(trailer_vehicle, call_index);
        }
        else if (in_passive_list && activate)
        {
            activateObject(trailer_vehicle, call_index);
        }
        else if (!in_active_list && !in_passive_list)
        {
            addObject(trailer_vehicle, activate, call_index + 1);
        }
    }

    if ((obj->GetType() == Object::Type::VEHICLE || obj->GetType() == Object::Type::PEDESTRIAN) && !obj->source_reference_set_)
    {
        obj->AddSourceReference();
        obj->source_reference_set_ = true;
    }

    return obj->id_;
}

int Entities::activateObject(Object* obj, int call_index)
{
    const int max_trailers = 100;
    if (call_index >= max_trailers)
    {
        LOG_ERROR_AND_QUIT("Error: activateObject max recursion reached ({}). Check scenario trailer config", max_trailers);
    }

    int n_active_objs = static_cast<int>(std::count(object_.begin(), object_.end(), obj));

    if (n_active_objs == 0)
    {
        object_.push_back(obj);
        obj->SetActive(true);

        int n_objs = static_cast<int>(std::count(object_pool_.begin(), object_pool_.end(), obj));
        if (n_objs == 1)
        {
            object_pool_.erase(std::remove(object_pool_.begin(), object_pool_.end(), obj), object_pool_.end());
        }
        else if (n_objs > 1)
        {
            LOG_ERROR("Unexpected: {} object instances in pool when activating obj {}. Duplicate names? not supported", n_objs, obj->GetName());
            return -1;
        }
        else
        {
            LOG_ERROR("Unexpected finding: Object {} missing in pool empty when activating.", obj->GetName());
        }

        Vehicle* trailer_vehicle = static_cast<Vehicle*>(obj->TrailerVehicle());
        if (trailer_vehicle && trailer_vehicle != obj)
        {
            activateObject(trailer_vehicle, call_index + 1);
        }
    }
    else
    {
        LOG_ERROR("Failed to activate obj {}. Already active ({} instances in active list) or duplicate name?", obj->GetName(), n_active_objs);
        return -1;
    }

    return 0;
}

int Entities::deactivateObject(Object* obj, int call_index)
{
    const int max_trailers = 100;
    if (call_index >= max_trailers)
    {
        LOG_ERROR_AND_QUIT("Error: deactivateObject max recursion reached ({}). Check scenario trailer config", max_trailers);
    }

    int n_active_objs = static_cast<int>(std::count(object_.begin(), object_.end(), obj));

    if (n_active_objs == 1)
    {
        object_.erase(std::remove(object_.begin(), object_.end(), obj), object_.end());
        obj->SetActive(false);

        int n_objs = static_cast<int>(std::count(object_pool_.begin(), object_pool_.end(), obj));
        if (n_objs == 0)
        {
            object_pool_.push_back(obj);
        }
        else
        {
            LOG_ERROR("Unexpected: Object {} already in pool ({} instances) when deactivating it.", obj->GetName(), n_objs);
        }

        Vehicle* trailer_vehicle = static_cast<Vehicle*>(obj->TrailerVehicle());
        if (trailer_vehicle && trailer_vehicle != obj)
        {
            deactivateObject(trailer_vehicle, call_index + 1);
        }
    }
    else if (n_active_objs > 1)
    {
        LOG_ERROR("Unexpected: {} object instances found when deactivating obj {}. Duplicate names? not supported", n_active_objs, obj->GetName());
        return -1;
    }
    else
    {
        LOG_ERROR("Failed to deactivate obj {}. Already inactive (0 in active list).", obj->GetName());
        return -1;
    }

    return 0;
}

void Entities::removeObject(int id, bool recursive)
{
    for (size_t i = 0; i < object_.size(); i++)
    {
        if (object_[i]->id_ == id)
        {
            removeObject(object_[i], recursive);
            return;
        }
    }
}

void Entities::removeObject(std::string name, bool recursive)
{
    for (size_t i = 0; i < object_.size(); i++)
    {
        if (object_[i]->name_ == name)
        {
            removeObject(object_[i], recursive);
            return;
        }
    }
}

void Entities::removeObject(Object* object, bool recursive)
{
    if (recursive)
    {
        for (size_t i = 0; i < object_.size(); i++)
        {
            if (object_[i] == object)
            {
                if (object->type_ == Object::Type::VEHICLE)
                {
                    Vehicle* v = static_cast<Vehicle*>(object);
                    if (v->trailer_hitch_ && v->trailer_hitch_->trailer_vehicle_)
                    {
                        removeObject(v->trailer_hitch_->trailer_vehicle_, recursive);
                        break;
                    }
                }
            }
        }
    }

    object_.erase(std::remove(object_.begin(), object_.end(), object), object_.end());
    delete object;

    return;
}

bool Entities::nameExists(std::string name) const
{
    for (size_t i = 0; i < object_.size(); i++)
    {
        if (object_[i]->name_ == name)
        {
            return true;
        }
    }
    return false;
}

bool Entities::indexExists(int id) const
{
    for (size_t i = 0; i < object_.size(); i++)
    {
        if (object_[i]->id_ == id)
        {
            return false;
        }
    }
    return true;
}

int Entities::getNewId()
{
    return nextId_++;
}

Vehicle::Vehicle() : Object(Object::Type::VEHICLE), trailer_coupler_(nullptr), trailer_hitch_(nullptr)
{
    category_                    = static_cast<int>(Category::CAR);
    performance_.maxAcceleration = 10.0;
    performance_.maxDeceleration = 10.0;
    performance_.maxSpeed        = 100.0;
}

Vehicle::Vehicle(const Vehicle& v) : Object(Object::Type::VEHICLE), trailer_coupler_(nullptr), trailer_hitch_(nullptr)
{
    *this = v;
}

Vehicle& Vehicle::operator=(const Vehicle& v)
{
    if (this == &v)
    {
        return *this;
    }

    TrailerCoupler* coupler = v.trailer_coupler_ ? new TrailerCoupler(*v.trailer_coupler_) : nullptr;
    TrailerHitch*   hitch   = v.trailer_hitch_ ? new TrailerHitch(*v.trailer_hitch_) : nullptr;
    Vehicle*        trailer = nullptr;

    if (coupler)
    {
        coupler->tow_vehicle_ = nullptr;
    }

    if (hitch)
    {
        hitch->trailer_vehicle_ = nullptr;
        if (v.trailer_hitch_->trailer_vehicle_)
        {
            trailer = new Vehicle(*static_cast<Vehicle*>(v.trailer_hitch_->trailer_vehicle_));
        }
    }

    delete trailer_coupler_;
    delete trailer_hitch_;
    Object::operator=(v);
    trailer_coupler_ = coupler;
    trailer_hitch_   = hitch;
    wheel_data       = v.wheel_data;
    max_pitch_angle_ = v.max_pitch_angle_;
    rear_axle_pos_   = v.rear_axle_pos_;
    rear_axle_vel_   = v.rear_axle_vel_;
    rear_axle_speed_ = v.rear_axle_speed_;

    if (trailer)
    {
        ConnectTrailer(trailer);
    }

    return *this;
}

Vehicle::~Vehicle()
{
    delete trailer_coupler_;
    delete trailer_hitch_;
}

void Vehicle::SetAllowedPitch()
{
    // Cap pitching to 35% (tuned for esmini models) of front wheel diameter to avoid hitting the ground
    max_pitch_angle_ = atan((front_axle_.wheelDiameter * 0.25) / (front_axle_.positionX - rear_axle_.positionX));
}

int Vehicle::ConnectTrailer(Vehicle* trailer)
{
    if (trailer && trailer->trailer_coupler_)
    {
        trailer->trailer_coupler_->tow_vehicle_ = this;
        if (trailer_hitch_)
        {
            trailer_hitch_->trailer_vehicle_ = trailer;
            return 0;
        }
    }

    return -1;
}

int Vehicle::DisconnectTrailer()
{
    if (trailer_hitch_ && trailer_hitch_->trailer_vehicle_)
    {
        reinterpret_cast<Vehicle*>(trailer_hitch_->trailer_vehicle_)->trailer_coupler_->tow_vehicle_ = nullptr;
        trailer_hitch_->trailer_vehicle_                                                             = nullptr;
    }

    return 0;
}

void Vehicle::AlignTrailers()
{
    // Calculate neutral trailer position and orientation
    Vehicle* v       = this;
    Vehicle* trailer = nullptr;
    int      counter = 0;
    while (v && counter++ < 100)
    {
        trailer = static_cast<Vehicle*>(v->TrailerVehicle());
        if (trailer)
        {
            SE_Vector v0(v->trailer_hitch_->dx_, 0.0);
            v0 = v0.Rotate(pos_.GetH()) + SE_Vector(v->pos_.GetX(), v->pos_.GetY());

            SE_Vector v1(-trailer->trailer_coupler_->dx_, 0.0);
            v1 = v1.Rotate(pos_.GetH()) + v0;

            trailer->pos_.SetInertiaPos(v1.x(), v1.y(), pos_.GetH());
            trailer->SetSpeed(GetSpeed());
        }
        v = trailer;
    }
}

void Vehicle::AlignRearAxlePosition()
{
    // Calculate rear axle position given reference point position and heading
    if (!NEAR_ZERO(GetRefpointXOffset()))
    {
        // rear axle position offset from reference point
        rear_axle_pos_ = SE_Vector(pos_.GetX(), pos_.GetY()) + SE_Vector(-GetRefpointXOffset(), 0.0).Rotate(pos_.GetH());
        rear_axle_vel_ = SE_Vector(pos_.GetVelX(), pos_.GetVelY());
    }
    else
    {
        // no offset, rear axle coincides with reference position
        rear_axle_pos_.Set(pos_.GetX(), pos_.GetY());
        rear_axle_vel_.Set(pos_.GetVelX(), pos_.GetVelY());
    }

    // velocity is aligned with heading at this point, hence rear axle speed equals reference point speed
    rear_axle_speed_ = GetSpeed();
}

std::string Vehicle::Category2String(int category)
{
    switch (category)
    {
        case Category::BICYCLE:
            return "bicycle";
        case Category::BUS:
            return "bus";
        case Category::CAR:
            return "car";
        case Category::MOTORBIKE:
            return "motorbike";
        case Category::SEMITRAILER:
            return "semitrailer";
        case Category::TRAILER:
            return "trailer";
        case Category::TRAIN:
            return "train";
        case Category::TRAM:
            return "tram";
        case Category::TRUCK:
            return "truck";
        case Category::VAN:
            return "van";
        default:
            return "Unknown";
    }
}

std::string Object::Role2String(Role role)
{
    switch (role)
    {
        case Role::AMBULANCE:
            return "ambulance";
        case Role::CIVIL:
            return "civil";
        case Role::FIRE:
            return "fire";
        case Role::MILITARY:
            return "military";
        case Role::NONE:
            return "none";
        case Role::POLICE:
            return "police";
        case Role::PUBLIC_TRANSPORT:
            return "public_transport";
        case Role::ROAD_ASSISTANCE:
            return "road_assistance";
        default:
            return "Unknown";
    }
}

int Object::SetModel3DFullPath(const std::string& file_path, const std::string& add_path)
{
    bool                     found        = false;
    std::vector<std::string> search_paths = {DirNameOf(SE_Env::Inst().GetOSCFilePath()),
                                             DirNameOf(SE_Env::Inst().GetEXEFilePath()) + "/../resources/models/"};

    if (!add_path.empty())
    {
        search_paths.push_back(add_path);
    }

    // add search paths to scenario file location and default model directory
    model3d_full_path_ = LocateFile(file_path, search_paths, "3D model", found);

    return found ? 0 : -1;
}

Object* Entities::GetObjectByName(std::string name)
{
    for (size_t i = 0; i < object_.size(); i++)
    {
        if (name == object_[i]->name_)
        {
            return object_[i];
        }
    }

    for (size_t i = 0; i < object_pool_.size(); i++)
    {
        if (name == object_pool_[i]->name_)
        {
            return object_pool_[i];
        }
    }

    LOG_ERROR("Failed to find object {}", name);

    return 0;
}

Object* Entities::GetObjectById(int id)
{
    for (size_t i = 0; i < object_.size(); i++)
    {
        if (id == object_[i]->id_)
        {
            return object_[i];
        }
    }

    for (size_t i = 0; i < object_pool_.size(); i++)
    {
        if (id == object_pool_[i]->id_)
        {
            return object_pool_[i];
        }
    }

    LOG_ERROR("Failed to find object with id {}", id);

    return 0;
}

int Entities::GetObjectIdxById(int id)
{
    for (size_t i = 0; i < object_.size(); i++)
    {
        if (object_[i]->GetId() == id)
        {
            return static_cast<int>(i);
        }
    }

    return -1;
}

void Object::removeEvent(Event* event)
{
    auto it = std::find(objectEvents_.begin(), objectEvents_.end(), event);
    if (it != objectEvents_.end())
        objectEvents_.erase(it);
}

std::vector<OSCPrivateAction*> Object::getPrivateActions()
{
    std::vector<OSCPrivateAction*> actions;
    for (unsigned int i = 0; i < objectEvents_.size(); i++)
    {
        Event* event = objectEvents_[i];
        for (size_t n = 0; n < event->action_.size(); n++)
        {
            OSCAction* action = event->action_[n];
            if (action->GetBaseType() == OSCAction::BaseType::PRIVATE)
            {
                OSCPrivateAction* pa = static_cast<OSCPrivateAction*>(action);
                if (pa->GetCurrentState() == StoryBoardElement::State::RUNNING || pa->GetCurrentState() == StoryBoardElement::State::STANDBY)
                {
                    actions.push_back(pa);
                }
            }
        }
    }
    return actions;
}

Object* Object::TowVehicle()
{
    Vehicle* tow_vehicle = nullptr;

    if (type_ == Object::Type::VEHICLE)
    {
        Vehicle* vehicle = static_cast<Vehicle*>(this);
        if (vehicle->trailer_coupler_ != nullptr)
        {
            if (vehicle->trailer_coupler_->tow_vehicle_)
            {
                if (vehicle->trailer_coupler_->tow_vehicle_->type_ == Object::Type::VEHICLE)
                {
                    tow_vehicle = static_cast<Vehicle*>(vehicle->trailer_coupler_->tow_vehicle_);
                    if (tow_vehicle->trailer_hitch_ == nullptr)
                    {
                        LOG_WARN_ONCE("Tow vehicle {} lacks hitch", tow_vehicle->GetName());
                        tow_vehicle = nullptr;
                    }
                }
            }
        }
    }

    return tow_vehicle;
}

Object* Object::TrailerVehicle()
{
    Vehicle* trailer_vehicle = nullptr;

    if (type_ == Object::Type::VEHICLE)
    {
        Vehicle* vehicle = static_cast<Vehicle*>(this);
        if (vehicle->trailer_hitch_ != nullptr)
        {
            if (vehicle->trailer_hitch_->trailer_vehicle_)
            {
                if (vehicle->trailer_hitch_->trailer_vehicle_->type_ == Object::Type::VEHICLE)
                {
                    trailer_vehicle = static_cast<Vehicle*>(vehicle->trailer_hitch_->trailer_vehicle_);
                    if (trailer_vehicle->trailer_coupler_ == nullptr)
                    {
                        LOG_WARN_ONCE("Trailer vehicle {} lacks coupler", trailer_vehicle->GetName());
                        trailer_vehicle = nullptr;
                    }
                }
            }
        }
    }

    return trailer_vehicle;
}

std::string Object::Type2String(Type type)
{
    switch (type)
    {
        case Type::MISC_OBJECT:
            return "misc_objec";
        case Type::PEDESTRIAN:
            return "pedestrian";
        case Type::VEHICLE:
            return "vehicle";
        case Type::TYPE_NONE:
            return "none";
        default:
            return "Unknown";
    }
}

void Pedestrian::UpdateGait(double dt)
{
    if (!gait_initialized_)
    {
        // golden ratio based offset spreads the start phases of consecutive ids evenly
        constexpr double phase_offset_per_id = 0.6180339887498949;
        gait_phase_                          = pedestrian_skeleton::WrapPhase(phase_offset_per_id * static_cast<double>(id_));
        gait_initialized_                    = true;
    }

    gait_phase_rate_ = pedestrian_skeleton::PhaseRate(GetSpeed(), boundingbox_.dimensions_.height_);
    gait_phase_      = pedestrian_skeleton::WrapPhase(gait_phase_ + gait_phase_rate_ * dt);
}

std::string Pedestrian::Category2String(int category)
{
    switch (category)
    {
        case Category::ANIMAL:
            return "animal";
        case Category::PEDESTRIAN:
            return "pedestrian";
        case Category::WHEELCHAIR:
            return "wheelchair";
        default:
            return "Unknown";
    }
}

std::string MiscObject::Category2String(int category)
{
    switch (category)
    {
        case Category::BARRIER:
            return "barrier";
        case Category::BUILDING:
            return "building";
        case Category::CROSSWALK:
            return "crosswalk";
        case Category::GANTRY:
            return "gantry";
        case Category::NONE:
            return "none";
        case Category::OBSTACLE:
            return "obstacle";
        case Category::PARKINGSPACE:
            return "parkingspace";
        case Category::PATCH:
            return "patch";
        case Category::POLE:
            return "pole";
        case Category::RAILING:
            return "railing";
        case Category::ROADMARK:
            return "roadmark";
        case Category::SOUNDBARRIER:
            return "soundbarrier";
        case Category::STREETLAMP:
            return "streetlamp";
        case Category::TRAFFICISLAND:
            return "trafficisland";
        case Category::TREE:
            return "tree";
        case Category::VEGETATION:
            return "vegetation";
        case Category::WIND:
            return "wind";
        default:
            return "Unknown";
    }
}
