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

#include <iostream>
#include <string>
#include <vector>
#include "RoadManager.hpp"
#include "CommonMini.hpp"
#include "OSCBoundingBox.hpp"
#include "OSCProperties.hpp"
#include "Controller.hpp"
#include <algorithm>

namespace scenarioengine
{

    struct WheelData
    {
        double x = 0.0;  // x coordinate in vehicle coordinate system
        double y = 0.0;  // y coordinate in vehicle coordinate system
        double z = 0.0;  // z coordinate in vehicle coordinate system
        double h = 0.0;  // heading/yaw in global coordinate system
        double p = 0.0;  // pitch in global coordinate system
        // double r;                     // roll in global coordinate system
        // double width;                 // median width of the tire
        double wheel_radius;                // median radius of the wheel measured from the center of the wheel to the outer part of the tire
        double friction_coefficient = 0.0;  // the value describes the kinetic friction of the tyre's contact point
        double rotation_rate        = 0.0;  // rotation rate of the wheel
        // double rim_radius;  // 	median radius of the rim measured from the center to the outer, visible part of the rim
        int axle  = -1;  // 0=front, 1=next axle from front and so on. -1 indicates wheel is not existing.
        int index = -1;  // The index of the wheel on the axle, counting in the direction of positive-y, that is, right-to-left. -1 indicates wheel
                         // not existing.
        // std::string model_reference; // Opaque reference of an associated 3D model of the wheel
    };

    class Controller;  // Forward declaration
    class OSCPrivateAction;
    class Event;

    class Object
    {
        friend class Entities;

    public:
        typedef enum
        {
            TYPE_NONE      = 0,
            VEHICLE        = 1,
            PEDESTRIAN     = 2,
            MISC_OBJECT    = 3,
            N_OBJECT_TYPES = 4
        } Type;

        typedef enum
        {
            NONE                = 0,
            LONGITUDINAL        = (1 << 0),
            LATERAL             = (1 << 1),
            SPEED               = (1 << 2),
            WHEEL_ANGLE         = (1 << 3),
            WHEEL_ROTATION      = (1 << 4),
            VISIBILITY          = (1 << 5),
            FRICTION            = (1 << 6),
            VELOCITY            = (1 << 7),
            ANGULAR_RATE        = (1 << 8),
            ACCELERATION        = (1 << 9),
            ANGULAR_ACC         = (1 << 10),
            TELEPORT            = (1 << 11),
            ROUTE               = (1 << 12),
            ALIGN_MODE_Z_SET    = (1 << 13),
            ALIGN_MODE_H_SET    = (1 << 14),
            ALIGN_MODE_P_SET    = (1 << 15),
            ALIGN_MODE_R_SET    = (1 << 16),
            ALIGN_MODE_Z_UPDATE = (1 << 17),
            ALIGN_MODE_H_UPDATE = (1 << 18),
            ALIGN_MODE_P_UPDATE = (1 << 19),
            ALIGN_MODE_R_UPDATE = (1 << 20),
            CONTROLLER          = (1 << 21),
            BOUNDING_BOX        = (1 << 22),
            LANE_TYPE_SNAP_MASK = (1 << 23),
            LIGHT_STATE         = (1 << 24)
        } DirtyBit;

        typedef enum
        {
            GRAPHICS = (1 << 0),
            TRAFFIC  = (1 << 1),
            SENSORS  = (1 << 2),
        } Visibility;

        OSCProperties properties_;

        typedef enum
        {
            OVERRIDE_THROTTLE       = 0,  // Value range: [0..1]. 0 represents 0%, 1 represents 100% of pressing the throttle pedal.
            OVERRIDE_BRAKE          = 1,  // Value range: [0..1]
            OVERRIDE_CLUTCH         = 2,  // Value range: [0..1]. 0 represents 0%, 1 represents 100% of pressing the clutch pedal.
            OVERRIDE_PARKING_BRAKE  = 3,  // Value range: [0..1]
            OVERRIDE_STEERING_WHEEL = 4,  // Steering wheel angle. Unit: rad. (0: Neutral position, positive: Left, negative: Right)
            OVERRIDE_GEAR           = 5,  // Gear number. Depends on type (manual, automatic)
            OVERRIDE_NR_TYPES       = 6,
            OVERRIDE_UNDEFINED      = 7
        } OverrideType;

        enum class Role
        {
            NONE             = 0,
            AMBULANCE        = 1,
            CIVIL            = 2,
            FIRE             = 3,
            MILITARY         = 4,
            POLICE           = 5,
            PUBLIC_TRANSPORT = 6,
            ROAD_ASSISTANCE  = 7
        };

        enum class OverrideGearType
        {
            Manual    = 0,
            Automatic = 1
        };

        enum class OverrideBrakeType
        {
            Percent = 0,
            Force   = 1
        };

        enum class VehicleLightType
        {
            UNDEFINED = -1,
            DAYTIME_RUNNING_LIGHTS,
            LOW_BEAM,
            HIGH_BEAM,
            FOG_LIGHTS,  // Activates front/rear fog lights, maintain fog_lights order
            FOG_LIGHTS_FRONT,
            FOG_LIGHTS_REAR,
            BRAKE_LIGHTS,
            WARNING_LIGHTS,  // Activates left/right indicators, maintain warning_lights / indicator order
            INDICATOR_LEFT,
            INDICATOR_RIGHT,
            REVERSING_LIGHTS,
            TAIL_LIGHTS,
            LICENSE_PLATE_ILLUMINATION,
            SPECIAL_PURPOSE_LIGHTS,
            VEHICLE_LIGHT_SIZE
        };

        enum class VehicleLightMode
        {
            OFF = 0,
            ON,
            FLASHING,
            UNKNOWN
        };

        enum class VehicleLightColor
        {
            OTHER = 0,
            RED,
            YELLOW,
            GREEN,
            BLUE,
            VIOLET,
            ORANGE,
            BROWN,
            BLACK,
            GREY,
            WHITE,
            UNKNOWN  // Denotes color node itself missing
        };

        struct VehicleLightStatus
        {
            VehicleLightType  type              = VehicleLightType::UNDEFINED;
            VehicleLightMode  mode              = VehicleLightMode::UNKNOWN;
            VehicleLightColor color             = VehicleLightColor::UNKNOWN;
            double            luminousIntensity = 0.0;                 // denotes missing from scenario
            double            emission[3]       = {-1.0, -1.0, -1.0};  // current diffuseRbg
            double            rgb[3]            = {0.0, 0.0, 0.0};     // current emissionRbg
            double            baseRgb[3]        = {0.0, 0.0, 0.0};
            double            maxRgb[3]         = {0.0, 0.0, 0.0};  // Init as the base materials max
            bool              emitting          = false;

            std::string LightType2Str(VehicleLightType lightType);
        };

        VehicleLightStatus vehLghtStsList[static_cast<size_t>(VehicleLightType::VEHICLE_LIGHT_SIZE)];

        struct OverrideActionStatus
        {
            int    type       = static_cast<int>(OVERRIDE_UNDEFINED);  // according to OverrideType
            bool   active     = false;                                 // True: override; false: stop overriding
            double value      = 0.0;                                   // Depends on action, see SE_OverrideActionList
            double maxRate    = -1.0;                                  // Depends on action, see SE_OverrideActionList
            double maxTorque  = -1.0;                                  // Depends on action, see SE_OverrideActionList
            int    number     = 0;                                     // Currently (OSC 1.2) only used for Gear
            int    value_type = 0;                                     // depends on override action type, e.g. OverrideBrakeType, OverrideGearType
        };

        typedef struct
        {
            double maxAcceleration;
            double maxDeceleration;
            double maxSpeed;
        } Performance;

        typedef struct
        {
            double maxSteering;
            double positionX;
            double positionZ;
            double trackWidth;
            double wheelDiameter;
        } Axle;

        // Allocate vector for all possible override status
        OverrideActionStatus overrideActionList[OverrideType::OVERRIDE_NR_TYPES];

        static std::string OverrideType2Str(OverrideType type)
        {
            switch (type)
            {
                case OVERRIDE_THROTTLE:
                    return "OVERRIDE_THROTTLE";
                case OVERRIDE_BRAKE:
                    return "OVERRIDE_BRAKE";
                case OVERRIDE_CLUTCH:
                    return "OVERRIDE_CLUTCH";
                case OVERRIDE_PARKING_BRAKE:
                    return "OVERRIDE_PARKING_BRAKE";
                case OVERRIDE_STEERING_WHEEL:
                    return "OVERRIDE_STEERING_WHEEL";
                case OVERRIDE_GEAR:
                    return "OVERRIDE_GEAR";
                case OVERRIDE_UNDEFINED:
                    return "OVERRIDE_UNDEFINED";
                default:
                    break;
            }
            return "UNKNOWN_TYPE";
        }

        Type         type_;
        int          id_;
        id_t         g_id_;
        double       speed_;
        double       wheel_angle_;
        DampedSpring wheel_angle_filter_;
        double       wheel_rot_;
        int          ghost_trail_s_;       // closest point on ghost trail
        idx_t        trail_follow_index_;  // Index of closest segment
        double       odometer_;
        double       end_of_road_timestamp_;
        double       off_road_timestamp_;
        double       stand_still_timestamp_;

        std::vector<Controller*>                    controllers_;  // reference to all assigned controller objects
        double                                      headstart_time_;
        Object*                                     ghost_;
        Object*                                     ghost_Ego_;
        int                                         visibilityMask_;
        bool                                        isGhost_;
        roadmanager::Junction::JunctionStrategyType junctionSelectorStrategy_;
        double          nextJunctionSelectorAngle_;  // number between 0:2pi (circle). E.g. if 1.57 choose the leftmost road
        EntityScaleMode scaleMode_;

        int         category_;  // specific object category in vehicle, pedestrian or misobject
        Role        role_;      // Specific roles for entity objects of type Vehicle or Pedestrian
        std::string typeName_;  // Name of the vehicle-, pedestrian- or misc object type
        std::string name_;

        // Ghost following stuff
        roadmanager::TrajVertex trail_closest_pos_;

        double lookahead_sensor_pos_[3];

        struct CustomSensor
        {
            float  r;       // Red color component
            float  g;       // Green color component
            float  b;       // Blue color component
            double x;       // X position
            double y;       // Y position
            double z;       // Z position
            double radius;  // Radius of the sensor ball
        };
        std::vector<CustomSensor> custom_sensor_;

        roadmanager::Position     pos_;
        roadmanager::Layer        lane_layer_preference_;    // Preferred lane layer for positioning (permanent vs temporary)
        roadmanager::Layer        current_lane_layer_;       // Current lane layer the entity is driving on
        bool                      explicit_lane_layer_set_;  // True if current lane layer was explicitly set by LaneChangeAction
        int                       model_id_ = -1;
        roadmanager::PolyLineBase trail_;
        OSCBoundingBox            boundingbox_;
        Performance               performance_;
        Axle                      front_axle_;
        Axle                      rear_axle_;
        double                    model3d_x_offset_  = 0.0;
        double                    refpoint_x_offset_ = 0.0;

        // Rel2abs Controller addition
        std::vector<Event*>            objectEvents_;  // Events that contains privateactions applied to this object
        std::vector<OSCPrivateAction*> initActions_;   // initActions that is being or has been applied to this object

        DampedSpring pitch_spring_;
        DampedSpring roll_spring_;

        struct
        {
            double pos_x;
            double pos_y;
            double pos_z;
            double vel_x;
            double vel_y;
            double vel_z;
            double h;
            double h_rate;
        } state_old;

        std::vector<SE_Point2D> outline_2d_;

        std::vector<Object*> collisions_;

        Object(Type type);
        Object(const Object& o) = default;
        virtual ~Object()
        {
        }
        void SetEndOfRoad(bool state, double time = 0.0);
        bool IsEndOfRoad() const
        {
            return end_of_road_timestamp_ > SMALL_NUMBER;
        }
        double GetEndOfRoadTimestamp() const
        {
            return end_of_road_timestamp_;
        }
        void SetOffRoad(bool state, double time = 0.0);
        bool IsOffRoad() const
        {
            return off_road_timestamp_ > SMALL_NUMBER;
        }
        double GetOffRoadTimestamp() const
        {
            return off_road_timestamp_;
        }
        void SetStandStill(bool state, double time = 0.0);
        bool IsStandStill() const
        {
            return stand_still_timestamp_ > SMALL_NUMBER;
        }
        bool IsActive() const
        {
            return is_active_;
        }
        Type GetType() const
        {
            return type_;
        }

        /**
                Move current position along the road or route (if assigned)
                @param ds Distance to move, negative will move backwards
                @param actualDistance if true ds will adjusted for curvature and lat offset
                @return Non zero return value indicates error of some kind
        */
        roadmanager::Position::ReturnCode MoveAlongS(double ds, bool actualDistance = true);

        /**
            Returns the timestamp from which the entity has not moved.
                @return The timestamp in seconds.
        */
        double GetStandStillTimestamp() const
        {
            return stand_still_timestamp_;
        }

        /**
                Check if object is colliding/overlapping with specified target object
                Definition of collision is overlapping bounding boxes
                @param target The object to check
                @return true if bounding boxes overlap else false
        */
        bool CollisionAndRelativeDistLatLong(Object* target, double* distLat, double* distLong);

        bool Collision(Object* target)
        {
            return CollisionAndRelativeDistLatLong(target, nullptr, nullptr);
        }

        /**
                Check if point is colliding/overlapping with specified target object
                @param x X coordinate of target point
                @param y Y coordinate of target point
                @return true if bounding boxes overlap else false
        */
        double PointCollision(double x, double y);

        /**
                Measure the free-space distance to provided target object
                based on closest distance between the bounding boxes
                @param target The object to check
                @param latDist Returns lateral distance to target object
                @param longDist Returns longitudinal distance to target object
                @return distance The free-space Euclidean distance between objects (0 if collision)
        */
        double FreeSpaceDistance(Object* target, double* latDist, double* longDist);

        /**
                Measure the free-space distance to provided target 2D position
                based on closest point on object's bounding box
                @param x X coordinate of target point
                @param y Y coordinate of target point
                @param latDist Returns lateral distance
                @param longDist Returns longitudinal distance
                @return distance The free-space Euclidean distance between objects (0 if collision)
        */
        double FreeSpaceDistancePoint(double x, double y, double* latDist, double* longDist);

        int FreeSpaceDistancePointRoadLane(const roadmanager::Position& target, double* latDist, double* longDist, roadmanager::CoordinateSystem cs);
        int FreeSpaceDistanceObjectRoadLane(Object* target, roadmanager::PositionDiff* posDiff, roadmanager::CoordinateSystem cs);

        /**
        Measure the distance to provided target object
        @param target The object to check
        @param cs CoordinateSystem, see roadmanager::CoordinateSystem
        @param relDistType, see roadmanager::RelativeDistanceType
        @param freeSpace, measure free distance between bounding boxes or just refpoint to refpoint
        @param dist Distance (output parameter)
        @return 0 if position found and parameter values are valid, else -1
        */
        int Distance(Object*                           target,
                     roadmanager::CoordinateSystem     cs,
                     roadmanager::RelativeDistanceType relDistType,
                     bool                              freeSpace,
                     double&                           dist,
                     double                            maxDist = LARGE_NUMBER);

        /**
        Measure the distance to provided target position, preserving its road coordinates
        @param target The target position
        Road/lane distances require resolved road coordinates in target; its world coordinates are not remapped.
        @param cs CoordinateSystem, see roadmanager::CoordinateSystem
        @param relDistType, see roadmanager::RelativeDistanceType
        @param freeSpace, measure free distance between bounding boxes or just refpoint to refpoint
        @param dist Distance (output parameter)
        @return 0 if position found and parameter values are valid, else -1
        */
        int Distance(const roadmanager::Position&      target,
                     roadmanager::CoordinateSystem     cs,
                     roadmanager::RelativeDistanceType relDistType,
                     bool                              freeSpace,
                     double&                           dist,
                     double                            maxDist = LARGE_NUMBER);

        /**
        Relative speed of target with respect to this object, expressed as signed-distance rate (positive when distance increases).
        Velocities are projected onto axes fixed to this object's frame; frame rotation is ignored.
         - CS_ENTITY: this object's local axes
         - CS_ROAD/CS_LANE: road axes, longitudinal sign according to this object's heading
         - CS_TRAJECTORY: this object's trajectory axes (Euclidean if no trajectory)
         - Euclidean: signed Euclidean distance rate
        @param target The object to check
        @param cs CoordinateSystem, see roadmanager::CoordinateSystem
        @param relDistType, see roadmanager::RelativeDistanceType
        @param speed Relative speed (output parameter)
        @param maxDist Max distance to search for road path (CS_ROAD/CS_LANE)
        @return 0 if successful and speed is valid, else -1
        */
        int RelativeSpeed(Object*                           target,
                          roadmanager::CoordinateSystem     cs,
                          roadmanager::RelativeDistanceType relDistType,
                          double&                           speed,
                          double                            maxDist = LARGE_NUMBER);

        int TimeHeadway(Object*                           target,
                        roadmanager::CoordinateSystem     cs,
                        roadmanager::RelativeDistanceType relDistType,
                        bool                              freeSpace,
                        double&                           thw,
                        double                            maxDist = LARGE_NUMBER);

        int TimeToCollision(Object*                           target,
                            roadmanager::CoordinateSystem     cs,
                            roadmanager::RelativeDistanceType relDistType,
                            bool                              freeSpace,
                            double&                           ttc,
                            double                            maxDist = LARGE_NUMBER);

        enum class OverlapType
        {
            NONE            = 0,             // object is not overlapping Ego front projection
            PART            = 1 << 0,        // object is partly overlapping Ego front projection
            INSIDE          = 1 << 1,        // object is completely inside Ego front projection
            FULL            = 1 << 2,        // object is completely and beyond overlapping Ego front projection
            INSIDE_AND_FULL = INSIDE | FULL  // object is perfectly overlapping (not inside, not outside)
        };

        /**
        Check whether object is overlapping Ego front forward projection.
        Measurements are performed on objects bounding boxes.
        @param tolerance Tolerance for measurements, e.g. handle case of equal sized entities
        @return Overlap found accoring to OverlapType
        */
        OverlapType OverlappingFront(Object* target, double tolerance);

        void SetSpeed(double speed)
        {
            speed_ = speed;
            dirty_.SetBits(Object::DirtyBit::SPEED);
        }
        double GetSpeed() const
        {
            return speed_;
        }

        void AssignController(Controller* controller);
        void UnassignController(Controller* controller);
        void UnassignControllers();

        bool IsControllerActiveOnDomains(unsigned int domainMask, Controller::Type type = Controller::Type::CONTROLLER_TYPE_UNDEFINED);
        bool IsControllerActiveOnAnyOfDomains(unsigned int domainMask, Controller::Type type = Controller::Type::CONTROLLER_TYPE_UNDEFINED);
        bool IsControllerModeOnDomains(ControlOperationMode mode,
                                       unsigned int         domainMask,
                                       Controller::Type     type = Controller::Type::CONTROLLER_TYPE_UNDEFINED);
        bool IsControllerModeOnAnyOfDomains(ControlOperationMode mode,
                                            unsigned int         domainMask,
                                            Controller::Type     type = Controller::Type::CONTROLLER_TYPE_UNDEFINED);

        Controller*      GetAssignedControllerOftype(Controller::Type type) const;
        bool             IsAnyAssignedControllerOfType(Controller::Type type) const;
        bool             IsAnyActiveControllerOfType(Controller::Type type) const;
        Controller*      GetControllerActiveOnDomainMask(ControlDomainMasks domain_mask) const;
        Controller*      GetControllerActiveOnDomain(ControlDomains domain) const;
        Controller::Type GetControllerTypeActiveOnDomain(ControlDomains domain) const;
        unsigned int     GetNrOfAssignedControllers() const
        {
            return static_cast<unsigned int>(controllers_.size());
        }

        Controller* GetController(std::string name) const;

        int GetId() const
        {
            return id_;
        }
        void SetHeadstartTime(double headstartTime)
        {
            headstart_time_ = headstartTime;
        }
        double GetHeadstartTime() const
        {
            return headstart_time_;
        }
        void SetGhost(Object* ghost)
        {
            ghost_ = ghost;
        }
        Object* GetGhost()
        {
            return ghost_;
        }
        void SetVisibilityMask(int mask);
        bool IsGhost() const
        {
            return isGhost_;
        }

        double GetWheelAngle() const
        {
            return wheel_angle_;
        }

        double GetWheelRotation() const
        {
            return wheel_rot_;
        }

        void SetVel(double x_vel, double y_vel, double z_vel);
        void SetAcc(double x_acc, double y_acc, double z_acc);
        void SetAngularVel(double h_vel, double p_vel, double r_vel);
        void SetAngularAcc(double h_acc, double p_acc, double r_acc);

        void SetLookaheadSensorPosition(double x, double y, double z)
        {
            lookahead_sensor_pos_[0] = x;
            lookahead_sensor_pos_[1] = y;
            lookahead_sensor_pos_[2] = z;
        }

        // Add lookahead sensor, return its index
        idx_t AddCustomSensor(const float (&color)[3], const double (&pos)[3], double radius);

        // Set position of lookahead sensor, return 0 if index is valid, else -1
        int SetCustomSensorPosition(idx_t index, double x, double y, double z);

        void SetMaxAcceleration(double maxAcceleration)
        {
            performance_.maxAcceleration = maxAcceleration;
        }
        double GetMaxAcceleration() const
        {
            return performance_.maxAcceleration;
        }
        void SetMaxDeceleration(double maxDeceleration)
        {
            performance_.maxDeceleration = maxDeceleration;
        }
        double GetMaxDeceleration() const
        {
            return performance_.maxDeceleration;
        }
        void SetMaxSpeed(double maxSpeed)
        {
            performance_.maxSpeed = maxSpeed;
        }
        double GetMaxSpeed() const
        {
            return performance_.maxSpeed;
        }
        std::string GetName() const
        {
            return name_;
        }
        std::string GetTypeName() const
        {
            return typeName_;
        }
        std::string GetModelFileName()
        {
            return FileNameOf(model3d_full_path_);
        }
        std::string GetModelFilePath() const
        {
            return model3d_full_path_;
        }

        /**
        Specify strategy how to choose way in next junction
        @param type Use specified angle (SetJunctionSelectorAngle*) or randomize. See roadmanager::Junction::JunctionStrategyType.
        */
        void SetJunctionSelectorStrategy(roadmanager::Junction::JunctionStrategyType type)
        {
            junctionSelectorStrategy_ = type;
        }

        /**
        Get current strategy how to choose way in next junction
        @return JunctionStrategyType: Use specified angle (SetJunctionSelectorAngle*) or randomize. See roadmanager::Junction::JunctionStrategyType.
        */
        roadmanager::Junction::JunctionStrategyType GetJunctionSelectorStrategy() const
        {
            return junctionSelectorStrategy_;
        }

        /**
        Specify how to choose way in next junction
        @param angle Specify desired direction [0:2pi] from incoming road direction (angle = 0)
        */
        void SetJunctionSelectorAngle(double angle);

        /**
        Choose a random angle for junction selector, in effect random choice in next junction
        */
        void SetJunctionSelectorAngleRandom();

        double GetJunctionSelectorAngle() const
        {
            return nextJunctionSelectorAngle_;
        }

        // Rel2abs Controller addition
        void addEvent(Event* event)
        {
            objectEvents_.push_back(event);
        }
        void removeEvent(Event* event);
        bool containsEvent(Event* event)
        {
            return (std::find(objectEvents_.begin(), objectEvents_.end(), event) != objectEvents_.end());
        }
        // Will not get completed actions - only running/standby
        std::vector<OSCPrivateAction*> getPrivateActions();
        std::vector<Event*>            getEvents()
        {
            return objectEvents_;
        }

        DirtyBits dirty_;

        void SetRole(std::string role)
        {
            if (role == "ambulance")
            {
                role_ = Object::Role::AMBULANCE;
            }
            else if (role == "civil")
            {
                role_ = Object::Role::CIVIL;
            }
            else if (role == "fire")
            {
                role_ = Object::Role::FIRE;
            }
            else if (role == "military")
            {
                role_ = Object::Role::MILITARY;
            }
            else if (role == "police")
            {
                role_ = Object::Role::POLICE;
            }
            else if (role == "publicTransport" || role == "public_transport")
            {
                role_ = Object::Role::PUBLIC_TRANSPORT;
            }
            else if (role == "roadAssistance" || role == "road_assistance")
            {
                role_ = Object::Role::ROAD_ASSISTANCE;
            }
            else
            {
                role_ = Object::Role::NONE;
            }
        }

        void SetActive(bool active)
        {
            is_active_ = active;
        }

        Object*            TowVehicle();
        Object*            TrailerVehicle();
        static std::string Type2String(Type type);
        static std::string Role2String(Role role);

        // Resolve and set path to 3D model file
        // Return 0 if file exists, else -1
        int SetModel3DFullPath(const std::string& file_path, const std::string& add_path = "");

        const std::string& GetModel3DFullPath() const
        {
            return model3d_full_path_;
        }

        std::string GetModel3DFilename() const
        {
            return FileNameOf(model3d_full_path_);
        }

        void ClearSourceReference()
        {
            source_reference_.clear();
        }

        void AddSourceReference()
        {
            std::string type_str = (this->GetType() == Object::Type::VEHICLE) ? "Vehicle" : "Pedestrian";
            source_reference_.push_back("entity_id:" + std::to_string(this->GetId()));
            source_reference_.push_back("entity_type:" + type_str);
            source_reference_.push_back("entity_name:" + this->GetName());
        }

        void SetSourceReference(std::vector<std::string> source_reference)
        {
            source_reference_ = std::move(source_reference);
        }

        const std::vector<std::string>& GetSourceReference() const
        {
            return source_reference_;
        }

        void SetRefpointXOffset(double x_offset)
        {
            refpoint_x_offset_ = x_offset;
        }
        double GetRefpointXOffset() const
        {
            return refpoint_x_offset_;
        }

        void SetOSIIndex(id_t osi_index)
        {
            osi_index_ = osi_index;
        }

        id_t GetOSIIndex() const
        {
            return osi_index_;
        }

        void SetColor(std::string color)
        {
            color_     = color;
            color_rgb_ = HexToDouble(color);
        }

        std::string GetColorStr() const
        {
            return color_;
        }

        Rgb GetColorRgb() const
        {
            return color_rgb_;
        }

        void SetLaneLayerPreference(roadmanager::Layer layer)
        {
            lane_layer_preference_ = layer;
        }

        roadmanager::Layer GetLaneLayerPreference() const
        {
            return lane_layer_preference_;
        }

        void SetCurrentLaneLayer(roadmanager::Layer layer)
        {
            current_lane_layer_      = layer;
            explicit_lane_layer_set_ = true;  // Mark that lane layer was explicitly set
        }

        roadmanager::Layer GetCurrentLaneLayer() const
        {
            return current_lane_layer_;
        }

    private:
        bool                     is_active_;
        std::string              model3d_full_path_;
        std::string              color_;
        Rgb                      color_rgb_;
        std::vector<std::string> source_reference_;
        bool                     source_reference_set_;
        id_t                     osi_index_ = ID_UNDEFINED;  // global OSI index
    };

    class Vehicle : public Object
    {
    public:
        class TrailerHitch
        {
        public:
            double dx_;
            TrailerHitch(double dx) : dx_(dx)
            {
            }
            TrailerHitch(const TrailerHitch&) = default;
            TrailerHitch() : dx_(0.0), trailer_vehicle_(nullptr)
            {
            }
            Object* trailer_vehicle_;  // reference to trailer vehicle
        };

        class TrailerCoupler
        {
        public:
            double dx_;
            TrailerCoupler(double dx, Object* tow_vehicle) : dx_(dx), tow_vehicle_(tow_vehicle)
            {
            }
            TrailerCoupler() : dx_(0.0), tow_vehicle_(nullptr)
            {
            }
            TrailerCoupler(const TrailerCoupler&) = default;
            Object* tow_vehicle_;  // reference to tow vehicle
        };

        typedef enum
        {
            CAR         = 0,
            VAN         = 1,
            TRUCK       = 2,
            SEMITRAILER = 3,
            TRAILER     = 4,
            BUS         = 5,
            MOTORBIKE   = 6,
            BICYCLE     = 7,
            TRAIN       = 8,
            TRAM        = 9
        } Category;

        Vehicle();
        Vehicle(const Vehicle& v);
        Vehicle& operator=(const Vehicle& v);
        ~Vehicle();

        void SetCategory(std::string category)
        {
            if (category == "car")
            {
                category_ = static_cast<int>(Vehicle::Category::CAR);
            }
            else if (category == "truck")
            {
                category_ = static_cast<int>(Vehicle::Category::TRUCK);
            }
            else if (category == "bus")
            {
                category_ = static_cast<int>(Vehicle::Category::BUS);
            }
            else if (category == "bicycle")
            {
                category_ = static_cast<int>(Vehicle::Category::BICYCLE);
            }
            else if (category == "motorbike")
            {
                category_ = static_cast<int>(Vehicle::Category::MOTORBIKE);
            }
            else if (category == "semitrailer")
            {
                category_ = static_cast<int>(Vehicle::Category::SEMITRAILER);
            }
            else if (category == "trailer")
            {
                category_ = static_cast<int>(Vehicle::Category::TRAILER);
            }
            else if (category == "tram")
            {
                category_ = static_cast<int>(Vehicle::Category::TRAM);
            }
            else if (category == "train")
            {
                category_ = static_cast<int>(Vehicle::Category::TRAIN);
            }
            else if (category == "van")
            {
                category_ = static_cast<int>(Vehicle::Category::VAN);
            }
            else
            {
                LOG_ERROR("Vehicle category {} not supported yet", category);
            }

            SetWheelData();

            return;
        }

        void SetWheelData()
        {
            if (category_ == Category::CAR || category_ == Category::VAN || category_ == Category::TRUCK || category_ == Category::SEMITRAILER ||
                category_ == Category::BUS || category_ == Category::TRAIN || category_ == Category::TRAM)
            {
                WheelData frontrightwheel{front_axle_.positionX, -front_axle_.trackWidth / 2.0, front_axle_.positionZ, 0.0, 0.0, 0.0, 1.0, 0.0, 0, 0};
                WheelData frontleftwheel{front_axle_.positionX, front_axle_.trackWidth / 2.0, front_axle_.positionZ, 0.0, 0.0, 0.0, 1.0, 0.0, 0, 1};
                WheelData rearrightwheel{0.0, -rear_axle_.trackWidth / 2.0, rear_axle_.positionZ, 0.0, 0.0, 0.0, 1.0, 0.0, 1, 0};
                WheelData rearleftwheel{0.0, rear_axle_.trackWidth / 2.0, rear_axle_.positionZ, 0.0, 0.0, 0.0, 1.0, 0.0, 1, 1};

                // order according to OSI, front-to-rear and right-to-left
                wheel_data = {frontrightwheel, frontleftwheel, rearrightwheel, rearleftwheel};
            }
            else if (category_ == Category::MOTORBIKE || category_ == Category::BICYCLE)
            {
                WheelData frontwheel{front_axle_.positionX, 0.0, front_axle_.positionZ, 0.0, 0.0, 0.0, 1.0, 0.0, 0, 0};
                WheelData rearwheel{0.0, 0.0, rear_axle_.positionZ, 0.0, 0.0, 0.0, 1.0, 0.0, 1, 0};
                wheel_data = {frontwheel, rearwheel};
            }
            else if (category_ == Category::TRAILER)
            {
                WheelData leftwheel{rear_axle_.positionX, -rear_axle_.trackWidth / 2.0, rear_axle_.positionZ, 0.0, 0.0, 0.0, 1.0, 0.0, 0, 1};
                WheelData rightwheel{rear_axle_.positionX, rear_axle_.trackWidth / 2.0, rear_axle_.positionZ, 0.0, 0.0, 0.0, 1.0, 0.0, 0, 0};
                wheel_data = {leftwheel, rightwheel};
            }
        }

        std::vector<WheelData>& GetWheelData()
        {
            return wheel_data;
        }

        const std::vector<WheelData>& GetWheelData() const
        {
            return wheel_data;
        }

        void   SetAllowedPitch();
        double GetAllowedPitch() const
        {
            return max_pitch_angle_;
        }

        int                    ConnectTrailer(Vehicle* trailer);
        int                    DisconnectTrailer();
        void                   AlignTrailers();
        void                   AlignRearAxlePosition();
        static std::string     Category2String(int category);
        TrailerCoupler*        trailer_coupler_;  // mounting point to any tow vehicle
        TrailerHitch*          trailer_hitch_;    // mounting point to any tow vehicle
        std::vector<WheelData> wheel_data;
        double                 max_pitch_angle_ = 0.0;
        SE_Vector              rear_axle_pos_;          // rear axle position in world coordinates
        SE_Vector              rear_axle_vel_;          // rear axle velocity in world coordinates
        double                 rear_axle_speed_ = 0.0;  // rear axle speed
    };

    class Pedestrian : public Object
    {
    public:
        typedef enum
        {
            PEDESTRIAN = 0,
            WHEELCHAIR = 1,
            ANIMAL     = 2
        } Category;

        double mass_; /**< The mass of a pedestrian in kg. */

        Pedestrian() : Object(Object::Type::PEDESTRIAN), mass_(0.0)
        {
            category_                    = static_cast<int>(Category::PEDESTRIAN);
            performance_.maxAcceleration = LARGE_NUMBER;
            performance_.maxDeceleration = LARGE_NUMBER;
            performance_.maxSpeed        = LARGE_NUMBER;

            // Enable snap to sidewalks
            pos_.SetSnapLaneTypes(pos_.GetSnapLaneTypes() | static_cast<int>(roadmanager::Lane::LaneType::LANE_TYPE_SIDEWALK));
        }

        void SetCategory(std::string category)
        {
            if (category == "pedestrian")
            {
                category_ = static_cast<int>(Pedestrian::Category::PEDESTRIAN);
            }
            else if (category == "wheelchair")
            {
                category_ = static_cast<int>(Pedestrian::Category::WHEELCHAIR);
            }
            else if (category == "animal")
            {
                category_ = static_cast<int>(Pedestrian::Category::ANIMAL);
            }
            else
            {
                LOG_ERROR("Pedestrian category {} not supported yet", category);
            }

            return;
        }

        static std::string Category2String(int category);

        /**
        Advance the gait phase of the walk cycle according to the current speed, so that the animation speed fits the
        walking velocity. The phase starts at a per-object offset, so that pedestrians do not walk in lockstep.
        @param dt Time step in s
        */
        void UpdateGait(double dt);

        double GetGaitPhase() const
        {
            return gait_phase_;
        }
        double GetGaitPhaseRate() const
        {
            return gait_phase_rate_;
        }

    private:
        bool   gait_initialized_ = false;
        double gait_phase_       = 0.0;  // walk cycle phase, [0, 1)
        double gait_phase_rate_  = 0.0;  // walk cycles per second
    };

    class MiscObject : public Object
    {
    public:
        typedef enum
        {
            NONE          = 0,
            OBSTACLE      = 1,
            POLE          = 2,
            TREE          = 3,
            VEGETATION    = 4,
            BARRIER       = 5,
            BUILDING      = 6,
            PARKINGSPACE  = 7,
            PATCH         = 8,
            RAILING       = 9,
            TRAFFICISLAND = 10,
            CROSSWALK     = 11,
            STREETLAMP    = 12,
            GANTRY        = 13,
            SOUNDBARRIER  = 14,
            WIND          = 15,
            ROADMARK      = 16
        } Category;

        double mass_;
        // std::string name_;

        MiscObject() : Object(Object::Type::MISC_OBJECT), mass_(0.0)
        {
            name_                        = "";
            performance_.maxAcceleration = 0.0;
            performance_.maxDeceleration = 0.0;
            performance_.maxSpeed        = 0.0;
        }

        void SetCategory(std::string category)
        {
            if (category == "none")
            {
                category_ = static_cast<int>(MiscObject::Category::NONE);
            }
            else if (category == "obstacle")
            {
                category_ = static_cast<int>(MiscObject::Category::OBSTACLE);
            }
            else if (category == "pole")
            {
                category_ = static_cast<int>(MiscObject::Category::POLE);
            }
            else if (category == "tree")
            {
                category_ = static_cast<int>(MiscObject::Category::TREE);
            }
            else if (category == "vegetation")
            {
                category_ = static_cast<int>(MiscObject::Category::VEGETATION);
            }
            else if (category == "barrier")
            {
                category_ = static_cast<int>(MiscObject::Category::BARRIER);
            }
            else if (category == "building")
            {
                category_ = static_cast<int>(MiscObject::Category::BUILDING);
            }
            else if (category == "parkingSpace")
            {
                category_ = static_cast<int>(MiscObject::Category::PARKINGSPACE);
            }
            else if (category == "patch")
            {
                category_ = static_cast<int>(MiscObject::Category::PATCH);
            }
            else if (category == "railing")
            {
                category_ = static_cast<int>(MiscObject::Category::RAILING);
            }
            else if (category == "trafficIsland")
            {
                category_ = static_cast<int>(MiscObject::Category::TRAFFICISLAND);
            }
            else if (category == "crosswalk")
            {
                category_ = static_cast<int>(MiscObject::Category::CROSSWALK);
            }
            else if (category == "streetLamp")
            {
                category_ = static_cast<int>(MiscObject::Category::STREETLAMP);
            }
            else if (category == "gantry")
            {
                category_ = static_cast<int>(MiscObject::Category::GANTRY);
            }
            else if (category == "soundBarrier")
            {
                category_ = static_cast<int>(MiscObject::Category::SOUNDBARRIER);
            }
            else if (category == "wind")
            {
                category_ = static_cast<int>(MiscObject::Category::WIND);
            }
            else if (category == "roadMark")
            {
                category_ = static_cast<int>(MiscObject::Category::ROADMARK);
            }
            else
            {
                LOG_ERROR("MiscObject category {} not supported yet", category);
            }

            return;
        }

        static std::string Category2String(int category);
    };

    class Entities
    {
    public:
        Entities() : nextId_(0)
        {
        }
        ~Entities()
        {
            for (auto* entry : object_)
            {
                delete entry;
            }

            for (auto* entry : object_pool_)
            {
                delete entry;
            }
        }

        std::vector<Object*> object_;
        std::vector<Object*> object_pool_;

        int     addObject(Object* obj, bool activate, int call_index = 0);
        int     activateObject(Object* obj, int call_index = 0);
        int     deactivateObject(Object* obj, int call_index = 0);
        void    removeObject(int id, bool recursive = true);
        void    removeObject(std::string name, bool recursive = true);
        void    removeObject(Object* object, bool recursive = true);
        int     getNewId();
        bool    indexExists(int id) const;
        bool    nameExists(std::string name) const;
        Object* GetObjectByName(std::string name);
        Object* GetObjectById(int id);
        int     GetObjectIdxById(int id);

    private:
        int nextId_;  // Is incremented for each new object created
    };

}  // namespace scenarioengine
