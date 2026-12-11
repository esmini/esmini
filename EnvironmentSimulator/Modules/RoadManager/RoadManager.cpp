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

/*
 * This module provides an limited interface to OpenDRIVE files.
 * It supports all geometry types (as of ODR 1.4), junctions and some properties such as lane offset
 * but lacks many features as road markings, signals, road signs, speed and road banking
 *
 * It converts between world (cartesian) and road coordinates (both Track and Lane)
 *
 * When used standalone (outside ScenarioEngine) the road manager is initialized via the Position class like this:
 *   roadmanager::Position::LoadOpenDrive("example.xodr");
 *
 * Simplest use case is to put a vehicle on the road and simply move it forward along the road, e.g:
 *
 *   car->pos = new roadmanager::Position(3, -2, 10, 0);
 *   while(true)
 *   {
 *	    car->pos->MoveAlongS(0.1);
 *   }
 *
 * The first line will create a Position object initialized at road with ID = 3, in lane = -2 and at lane offset = 0
 * Then the position is updated along that road and lane, moving 10 cm at a time.
 *
 * A bit more realistic example:
 *
 *   car->pos = new roadmanager::Position(odrManager->GetRoadByIdx(0)->GetId(), -2, 10, 0);
 *   while(true)
 *   {
 *	    car->pos->MoveAlongS(speed * dt);
 *   }
 *
 * Here we refer to the ID of the first road in the network. And instead of static delta movement, the distance
 * is a function of speed and delta time since last update.
 *
 */

#include <iostream>
#include <cstring>
#include <random>
#include <time.h>
#include <limits>
#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <string>

#include "RoadManager.hpp"
#include "odrSpiral.h"
#include "pugixml.hpp"
#include "CommonMini.hpp"
#ifdef _USE_PROJ
#include "proj.h"
#endif

using namespace std;
using namespace roadmanager;

#define CURV_ZERO                  0.00001
#define MAX_TRACK_DIST             10
#define OSI_POINT_CALC_STEPSIZE    1     // [m]
#define OSI_TANGENT_LINE_TOLERANCE 0.01  // [m]
#define OSI_POINT_DIST_SCALE       1.0
#define ROADMARK_WIDTH_STANDARD    0.15

#ifdef _USE_PROJ
static std::string GeoReference2D(const std::string& geo_reference)
{
    std::stringstream input(geo_reference);
    std::string       token;
    std::string       result;

    while (input >> token)
    {
        if (token.rfind("+geoidgrids=", 0) == 0 || token.rfind("+vunits=", 0) == 0)
        {
            continue;
        }

        if (!result.empty())
        {
            result += " ";
        }
        result += token;
    }

    return result;
}
#endif

#define ROADMARK_WIDTH_BOLD   0.20
#define NURBS_STEPLENGTH      1.0
#define TUNNEL_WALL_THICKNESS 2.0
#define TUNNEL_ROOF_THICKNESS 2.0
#define TUNNEL_HEIGHT         4.5
#define MAX_ROAD_LEN_ERROR    0.1

const char* object_type_str[] = {"barrier",   "bike",     "building",     "bus",          "car",           "crosswalk",  "gantry",
                                 "motorbike", "none",     "obstacle",     "parkingSpace", "patch",         "pedestrian", "pole",
                                 "railing",   "roadMark", "soundBarrier", "streetLamp",   "trafficIsland", "trailer",    "train",
                                 "tram",      "tree",     "van",          "vegetation",   "wind"};

const std::map<std::string, Signal::OSIType> Signal::types_mapping_ = {
    {"TYPE_UNKNOWN", Signal::TYPE_UNKNOWN},
    {"TYPE_OTHER", Signal::TYPE_OTHER},
    {"TYPE_DANGER_SPOT", Signal::TYPE_DANGER_SPOT},
    {"TYPE_ZEBRA_CROSSING", Signal::TYPE_ZEBRA_CROSSING},
    {"TYPE_FLIGHT", Signal::TYPE_FLIGHT},
    {"TYPE_CATTLE", Signal::TYPE_CATTLE},
    {"TYPE_HORSE_RIDERS", Signal::TYPE_HORSE_RIDERS},
    {"TYPE_AMPHIBIANS", Signal::TYPE_AMPHIBIANS},
    {"TYPE_FALLING_ROCKS", Signal::TYPE_FALLING_ROCKS},
    {"TYPE_SNOW_OR_ICE", Signal::TYPE_SNOW_OR_ICE},
    {"TYPE_LOOSE_GRAVEL", Signal::TYPE_LOOSE_GRAVEL},
    {"TYPE_WATERSIDE", Signal::TYPE_WATERSIDE},
    {"TYPE_CLEARANCE", Signal::TYPE_CLEARANCE},
    {"TYPE_MOVABLE_BRIDGE", Signal::TYPE_MOVABLE_BRIDGE},
    {"TYPE_RIGHT_BEFORE_LEFT_NEXT_INTERSECTION", Signal::TYPE_RIGHT_BEFORE_LEFT_NEXT_INTERSECTION},
    {"TYPE_TURN_LEFT", Signal::TYPE_TURN_LEFT},
    {"TYPE_TURN_RIGHT", Signal::TYPE_TURN_RIGHT},
    {"TYPE_DOUBLE_TURN_LEFT", Signal::TYPE_DOUBLE_TURN_LEFT},
    {"TYPE_DOUBLE_TURN_RIGHT", Signal::TYPE_DOUBLE_TURN_RIGHT},
    {"TYPE_HILL_DOWNWARDS", Signal::TYPE_HILL_DOWNWARDS},
    {"TYPE_HILL_UPWARDS", Signal::TYPE_HILL_UPWARDS},
    {"TYPE_UNEVEN_ROAD", Signal::TYPE_UNEVEN_ROAD},
    {"TYPE_ROAD_SLIPPERY_WET_OR_DIRTY", Signal::TYPE_ROAD_SLIPPERY_WET_OR_DIRTY},
    {"TYPE_SIDE_WINDS", Signal::TYPE_SIDE_WINDS},
    {"TYPE_ROAD_NARROWING", Signal::TYPE_ROAD_NARROWING},
    {"TYPE_ROAD_NARROWING_RIGHT", Signal::TYPE_ROAD_NARROWING_RIGHT},
    {"TYPE_ROAD_NARROWING_LEFT", Signal::TYPE_ROAD_NARROWING_LEFT},
    {"TYPE_ROAD_WORKS", Signal::TYPE_ROAD_WORKS},
    {"TYPE_TRAFFIC_QUEUES", Signal::TYPE_TRAFFIC_QUEUES},
    {"TYPE_TWO_WAY_TRAFFIC", Signal::TYPE_TWO_WAY_TRAFFIC},
    {"TYPE_ATTENTION_TRAFFIC_LIGHT", Signal::TYPE_ATTENTION_TRAFFIC_LIGHT},
    {"TYPE_PEDESTRIANS", Signal::TYPE_PEDESTRIANS},
    {"TYPE_CHILDREN_CROSSING", Signal::TYPE_CHILDREN_CROSSING},
    {"TYPE_CYCLE_ROUTE", Signal::TYPE_CYCLE_ROUTE},
    {"TYPE_DEER_CROSSING", Signal::TYPE_DEER_CROSSING},
    {"TYPE_UNGATED_LEVEL_CROSSING", Signal::TYPE_UNGATED_LEVEL_CROSSING},
    {"TYPE_LEVEL_CROSSING_MARKER", Signal::TYPE_LEVEL_CROSSING_MARKER},
    {"TYPE_RAILWAY_TRAFFIC_PRIORITY", Signal::TYPE_RAILWAY_TRAFFIC_PRIORITY},
    {"TYPE_GIVE_WAY", Signal::TYPE_GIVE_WAY},
    {"TYPE_STOP", Signal::TYPE_STOP},
    {"TYPE_PRIORITY_TO_OPPOSITE_DIRECTION", Signal::TYPE_PRIORITY_TO_OPPOSITE_DIRECTION},
    {"TYPE_PRIORITY_TO_OPPOSITE_DIRECTION_UPSIDE_DOWN", Signal::TYPE_PRIORITY_TO_OPPOSITE_DIRECTION_UPSIDE_DOWN},
    {"TYPE_PRESCRIBED_LEFT_TURN", Signal::TYPE_PRESCRIBED_LEFT_TURN},
    {"TYPE_PRESCRIBED_RIGHT_TURN", Signal::TYPE_PRESCRIBED_RIGHT_TURN},
    {"TYPE_PRESCRIBED_STRAIGHT", Signal::TYPE_PRESCRIBED_STRAIGHT},
    {"TYPE_PRESCRIBED_RIGHT_WAY", Signal::TYPE_PRESCRIBED_RIGHT_WAY},
    {"TYPE_PRESCRIBED_LEFT_WAY", Signal::TYPE_PRESCRIBED_LEFT_WAY},
    {"TYPE_PRESCRIBED_RIGHT_TURN_AND_STRAIGHT", Signal::TYPE_PRESCRIBED_RIGHT_TURN_AND_STRAIGHT},
    {"TYPE_PRESCRIBED_LEFT_TURN_AND_STRAIGHT", Signal::TYPE_PRESCRIBED_LEFT_TURN_AND_STRAIGHT},
    {"TYPE_PRESCRIBED_LEFT_TURN_AND_RIGHT_TURN", Signal::TYPE_PRESCRIBED_LEFT_TURN_AND_RIGHT_TURN},
    {"TYPE_PRESCRIBED_LEFT_TURN_RIGHT_TURN_AND_STRAIGHT", Signal::TYPE_PRESCRIBED_LEFT_TURN_RIGHT_TURN_AND_STRAIGHT},
    {"TYPE_ROUNDABOUT", Signal::TYPE_ROUNDABOUT},
    {"TYPE_ONEWAY_LEFT", Signal::TYPE_ONEWAY_LEFT},
    {"TYPE_ONEWAY_RIGHT", Signal::TYPE_ONEWAY_RIGHT},
    {"TYPE_PASS_LEFT", Signal::TYPE_PASS_LEFT},
    {"TYPE_PASS_RIGHT", Signal::TYPE_PASS_RIGHT},
    {"TYPE_SIDE_LANE_OPEN_FOR_TRAFFIC", Signal::TYPE_SIDE_LANE_OPEN_FOR_TRAFFIC},
    {"TYPE_SIDE_LANE_CLOSED_FOR_TRAFFIC", Signal::TYPE_SIDE_LANE_CLOSED_FOR_TRAFFIC},
    {"TYPE_SIDE_LANE_CLOSING_FOR_TRAFFIC", Signal::TYPE_SIDE_LANE_CLOSING_FOR_TRAFFIC},
    {"TYPE_BUS_STOP", Signal::TYPE_BUS_STOP},
    {"TYPE_TAXI_STAND", Signal::TYPE_TAXI_STAND},
    {"TYPE_BICYCLES_ONLY", Signal::TYPE_BICYCLES_ONLY},
    {"TYPE_HORSE_RIDERS_ONLY", Signal::TYPE_HORSE_RIDERS_ONLY},
    {"TYPE_PEDESTRIANS_ONLY", Signal::TYPE_PEDESTRIANS_ONLY},
    {"TYPE_BICYCLES_PEDESTRIANS_SHARED_ONLY", Signal::TYPE_BICYCLES_PEDESTRIANS_SHARED_ONLY},
    {"TYPE_BICYCLES_PEDESTRIANS_SEPARATED_LEFT_ONLY", Signal::TYPE_BICYCLES_PEDESTRIANS_SEPARATED_LEFT_ONLY},
    {"TYPE_BICYCLES_PEDESTRIANS_SEPARATED_RIGHT_ONLY", Signal::TYPE_BICYCLES_PEDESTRIANS_SEPARATED_RIGHT_ONLY},
    {"TYPE_PEDESTRIAN_ZONE_BEGIN", Signal::TYPE_PEDESTRIAN_ZONE_BEGIN},
    {"TYPE_PEDESTRIAN_ZONE_END", Signal::TYPE_PEDESTRIAN_ZONE_END},
    {"TYPE_BICYCLE_ROAD_BEGIN", Signal::TYPE_BICYCLE_ROAD_BEGIN},
    {"TYPE_BICYCLE_ROAD_END", Signal::TYPE_BICYCLE_ROAD_END},
    {"TYPE_BUS_LANE", Signal::TYPE_BUS_LANE},
    {"TYPE_BUS_LANE_BEGIN", Signal::TYPE_BUS_LANE_BEGIN},
    {"TYPE_BUS_LANE_END", Signal::TYPE_BUS_LANE_END},
    {"TYPE_ALL_PROHIBITED", Signal::TYPE_ALL_PROHIBITED},
    {"TYPE_MOTORIZED_MULTITRACK_PROHIBITED", Signal::TYPE_MOTORIZED_MULTITRACK_PROHIBITED},
    {"TYPE_TRUCKS_PROHIBITED", Signal::TYPE_TRUCKS_PROHIBITED},
    {"TYPE_BICYCLES_PROHIBITED", Signal::TYPE_BICYCLES_PROHIBITED},
    {"TYPE_MOTORCYCLES_PROHIBITED", Signal::TYPE_MOTORCYCLES_PROHIBITED},
    {"TYPE_MOPEDS_PROHIBITED", Signal::TYPE_MOPEDS_PROHIBITED},
    {"TYPE_HORSE_RIDERS_PROHIBITED", Signal::TYPE_HORSE_RIDERS_PROHIBITED},
    {"TYPE_HORSE_CARRIAGES_PROHIBITED", Signal::TYPE_HORSE_CARRIAGES_PROHIBITED},
    {"TYPE_CATTLE_PROHIBITED", Signal::TYPE_CATTLE_PROHIBITED},
    {"TYPE_BUSES_PROHIBITED", Signal::TYPE_BUSES_PROHIBITED},
    {"TYPE_CARS_PROHIBITED", Signal::TYPE_CARS_PROHIBITED},
    {"TYPE_CARS_TRAILERS_PROHIBITED", Signal::TYPE_CARS_TRAILERS_PROHIBITED},
    {"TYPE_TRUCKS_TRAILERS_PROHIBITED", Signal::TYPE_TRUCKS_TRAILERS_PROHIBITED},
    {"TYPE_TRACTORS_PROHIBITED", Signal::TYPE_TRACTORS_PROHIBITED},
    {"TYPE_PEDESTRIANS_PROHIBITED", Signal::TYPE_PEDESTRIANS_PROHIBITED},
    {"TYPE_MOTOR_VEHICLES_PROHIBITED", Signal::TYPE_MOTOR_VEHICLES_PROHIBITED},
    {"TYPE_HAZARDOUS_GOODS_VEHICLES_PROHIBITED", Signal::TYPE_HAZARDOUS_GOODS_VEHICLES_PROHIBITED},
    {"TYPE_OVER_WEIGHT_VEHICLES_PROHIBITED", Signal::TYPE_OVER_WEIGHT_VEHICLES_PROHIBITED},
    {"TYPE_VEHICLES_AXLE_OVER_WEIGHT_PROHIBITED", Signal::TYPE_VEHICLES_AXLE_OVER_WEIGHT_PROHIBITED},
    {"TYPE_VEHICLES_EXCESS_WIDTH_PROHIBITED", Signal::TYPE_VEHICLES_EXCESS_WIDTH_PROHIBITED},
    {"TYPE_VEHICLES_EXCESS_HEIGHT_PROHIBITED", Signal::TYPE_VEHICLES_EXCESS_HEIGHT_PROHIBITED},
    {"TYPE_VEHICLES_EXCESS_LENGTH_PROHIBITED", Signal::TYPE_VEHICLES_EXCESS_LENGTH_PROHIBITED},
    {"TYPE_DO_NOT_ENTER", Signal::TYPE_DO_NOT_ENTER},
    {"TYPE_SNOW_CHAINS_REQUIRED", Signal::TYPE_SNOW_CHAINS_REQUIRED},
    {"TYPE_WATER_POLLUTANT_VEHICLES_PROHIBITED", Signal::TYPE_WATER_POLLUTANT_VEHICLES_PROHIBITED},
    {"TYPE_ENVIRONMENTAL_ZONE_BEGIN", Signal::TYPE_ENVIRONMENTAL_ZONE_BEGIN},
    {"TYPE_ENVIRONMENTAL_ZONE_END", Signal::TYPE_ENVIRONMENTAL_ZONE_END},
    {"TYPE_NO_U_TURN_LEFT", Signal::TYPE_NO_U_TURN_LEFT},
    {"TYPE_NO_U_TURN_RIGHT", Signal::TYPE_NO_U_TURN_RIGHT},
    {"TYPE_PRESCRIBED_U_TURN_LEFT", Signal::TYPE_PRESCRIBED_U_TURN_LEFT},
    {"TYPE_PRESCRIBED_U_TURN_RIGHT", Signal::TYPE_PRESCRIBED_U_TURN_RIGHT},
    {"TYPE_MINIMUM_DISTANCE_FOR_TRUCKS", Signal::TYPE_MINIMUM_DISTANCE_FOR_TRUCKS},
    {"TYPE_SPEED_LIMIT_BEGIN", Signal::TYPE_SPEED_LIMIT_BEGIN},
    {"TYPE_SPEED_LIMIT_ZONE_BEGIN", Signal::TYPE_SPEED_LIMIT_ZONE_BEGIN},
    {"TYPE_SPEED_LIMIT_ZONE_END", Signal::TYPE_SPEED_LIMIT_ZONE_END},
    {"TYPE_MINIMUM_SPEED_BEGIN", Signal::TYPE_MINIMUM_SPEED_BEGIN},
    {"TYPE_OVERTAKING_BAN_BEGIN", Signal::TYPE_OVERTAKING_BAN_BEGIN},
    {"TYPE_OVERTAKING_BAN_FOR_TRUCKS_BEGIN", Signal::TYPE_OVERTAKING_BAN_FOR_TRUCKS_BEGIN},
    {"TYPE_SPEED_LIMIT_END", Signal::TYPE_SPEED_LIMIT_END},
    {"TYPE_MINIMUM_SPEED_END", Signal::TYPE_MINIMUM_SPEED_END},
    {"TYPE_OVERTAKING_BAN_END", Signal::TYPE_OVERTAKING_BAN_END},
    {"TYPE_OVERTAKING_BAN_FOR_TRUCKS_END", Signal::TYPE_OVERTAKING_BAN_FOR_TRUCKS_END},
    {"TYPE_ALL_RESTRICTIONS_END", Signal::TYPE_ALL_RESTRICTIONS_END},
    {"TYPE_NO_STOPPING", Signal::TYPE_NO_STOPPING},
    {"TYPE_NO_PARKING", Signal::TYPE_NO_PARKING},
    {"TYPE_NO_PARKING_ZONE_BEGIN", Signal::TYPE_NO_PARKING_ZONE_BEGIN},
    {"TYPE_NO_PARKING_ZONE_END", Signal::TYPE_NO_PARKING_ZONE_END},
    {"TYPE_RIGHT_OF_WAY_NEXT_INTERSECTION", Signal::TYPE_RIGHT_OF_WAY_NEXT_INTERSECTION},
    {"TYPE_RIGHT_OF_WAY_BEGIN", Signal::TYPE_RIGHT_OF_WAY_BEGIN},
    {"TYPE_RIGHT_OF_WAY_END", Signal::TYPE_RIGHT_OF_WAY_END},
    {"TYPE_PRIORITY_OVER_OPPOSITE_DIRECTION", Signal::TYPE_PRIORITY_OVER_OPPOSITE_DIRECTION},
    {"TYPE_PRIORITY_OVER_OPPOSITE_DIRECTION_UPSIDE_DOWN", Signal::TYPE_PRIORITY_OVER_OPPOSITE_DIRECTION_UPSIDE_DOWN},
    {"TYPE_TOWN_BEGIN", Signal::TYPE_TOWN_BEGIN},
    {"TYPE_TOWN_END", Signal::TYPE_TOWN_END},
    {"TYPE_CAR_PARKING", Signal::TYPE_CAR_PARKING},
    {"TYPE_CAR_PARKING_ZONE_BEGIN", Signal::TYPE_CAR_PARKING_ZONE_BEGIN},
    {"TYPE_CAR_PARKING_ZONE_END", Signal::TYPE_CAR_PARKING_ZONE_END},
    {"TYPE_SIDEWALK_HALF_PARKING_LEFT", Signal::TYPE_SIDEWALK_HALF_PARKING_LEFT},
    {"TYPE_SIDEWALK_HALF_PARKING_RIGHT", Signal::TYPE_SIDEWALK_HALF_PARKING_RIGHT},
    {"TYPE_SIDEWALK_PARKING_LEFT", Signal::TYPE_SIDEWALK_PARKING_LEFT},
    {"TYPE_SIDEWALK_PARKING_RIGHT", Signal::TYPE_SIDEWALK_PARKING_RIGHT},
    {"TYPE_SIDEWALK_PERPENDICULAR_HALF_PARKING_LEFT", Signal::TYPE_SIDEWALK_PERPENDICULAR_HALF_PARKING_LEFT},
    {"TYPE_SIDEWALK_PERPENDICULAR_HALF_PARKING_RIGHT", Signal::TYPE_SIDEWALK_PERPENDICULAR_HALF_PARKING_RIGHT},
    {"TYPE_SIDEWALK_PERPENDICULAR_PARKING_LEFT", Signal::TYPE_SIDEWALK_PERPENDICULAR_PARKING_LEFT},
    {"TYPE_SIDEWALK_PERPENDICULAR_PARKING_RIGHT", Signal::TYPE_SIDEWALK_PERPENDICULAR_PARKING_RIGHT},
    {"TYPE_LIVING_STREET_BEGIN", Signal::TYPE_LIVING_STREET_BEGIN},
    {"TYPE_LIVING_STREET_END", Signal::TYPE_LIVING_STREET_END},
    {"TYPE_TUNNEL", Signal::TYPE_TUNNEL},
    {"TYPE_EMERGENCY_STOPPING_LEFT", Signal::TYPE_EMERGENCY_STOPPING_LEFT},
    {"TYPE_EMERGENCY_STOPPING_RIGHT", Signal::TYPE_EMERGENCY_STOPPING_RIGHT},
    {"TYPE_HIGHWAY_BEGIN", Signal::TYPE_HIGHWAY_BEGIN},
    {"TYPE_HIGHWAY_END", Signal::TYPE_HIGHWAY_END},
    {"TYPE_EXPRESSWAY_BEGIN", Signal::TYPE_EXPRESSWAY_BEGIN},
    {"TYPE_EXPRESSWAY_END", Signal::TYPE_EXPRESSWAY_END},
    {"TYPE_NAMED_HIGHWAY_EXIT", Signal::TYPE_NAMED_HIGHWAY_EXIT},
    {"TYPE_NAMED_EXPRESSWAY_EXIT", Signal::TYPE_NAMED_EXPRESSWAY_EXIT},
    {"TYPE_NAMED_ROAD_EXIT", Signal::TYPE_NAMED_ROAD_EXIT},
    {"TYPE_HIGHWAY_EXIT", Signal::TYPE_HIGHWAY_EXIT},
    {"TYPE_EXPRESSWAY_EXIT", Signal::TYPE_EXPRESSWAY_EXIT},
    {"TYPE_ONEWAY_STREET", Signal::TYPE_ONEWAY_STREET},
    {"TYPE_CROSSING_GUARDS", Signal::TYPE_CROSSING_GUARDS},
    {"TYPE_DEADEND", Signal::TYPE_DEADEND},
    {"TYPE_DEADEND_EXCLUDING_DESIGNATED_ACTORS", Signal::TYPE_DEADEND_EXCLUDING_DESIGNATED_ACTORS},
    {"TYPE_FIRST_AID_STATION", Signal::TYPE_FIRST_AID_STATION},
    {"TYPE_POLICE_STATION", Signal::TYPE_POLICE_STATION},
    {"TYPE_TELEPHONE", Signal::TYPE_TELEPHONE},
    {"TYPE_FILLING_STATION", Signal::TYPE_FILLING_STATION},
    {"TYPE_HOTEL", Signal::TYPE_HOTEL},
    {"TYPE_INN", Signal::TYPE_INN},
    {"TYPE_KIOSK", Signal::TYPE_KIOSK},
    {"TYPE_TOILET", Signal::TYPE_TOILET},
    {"TYPE_CHAPEL", Signal::TYPE_CHAPEL},
    {"TYPE_TOURIST_INFO", Signal::TYPE_TOURIST_INFO},
    {"TYPE_REPAIR_SERVICE", Signal::TYPE_REPAIR_SERVICE},
    {"TYPE_PEDESTRIAN_UNDERPASS", Signal::TYPE_PEDESTRIAN_UNDERPASS},
    {"TYPE_PEDESTRIAN_BRIDGE", Signal::TYPE_PEDESTRIAN_BRIDGE},
    {"TYPE_CAMPER_PLACE", Signal::TYPE_CAMPER_PLACE},
    {"TYPE_ADVISORY_SPEED_LIMIT_BEGIN", Signal::TYPE_ADVISORY_SPEED_LIMIT_BEGIN},
    {"TYPE_ADVISORY_SPEED_LIMIT_END", Signal::TYPE_ADVISORY_SPEED_LIMIT_END},
    {"TYPE_PLACE_NAME", Signal::TYPE_PLACE_NAME},
    {"TYPE_TOURIST_ATTRACTION", Signal::TYPE_TOURIST_ATTRACTION},
    {"TYPE_TOURIST_ROUTE", Signal::TYPE_TOURIST_ROUTE},
    {"TYPE_TOURIST_AREA", Signal::TYPE_TOURIST_AREA},
    {"TYPE_SHOULDER_NOT_PASSABLE_MOTOR_VEHICLES", Signal::TYPE_SHOULDER_NOT_PASSABLE_MOTOR_VEHICLES},
    {"TYPE_SHOULDER_UNSAFE_TRUCKS_TRACTORS", Signal::TYPE_SHOULDER_UNSAFE_TRUCKS_TRACTORS},
    {"TYPE_TOLL_BEGIN", Signal::TYPE_TOLL_BEGIN},
    {"TYPE_TOLL_END", Signal::TYPE_TOLL_END},
    {"TYPE_TOLL_ROAD", Signal::TYPE_TOLL_ROAD},
    {"TYPE_CUSTOMS", Signal::TYPE_CUSTOMS},
    {"TYPE_INTERNATIONAL_BORDER_INFO", Signal::TYPE_INTERNATIONAL_BORDER_INFO},
    {"TYPE_STREETLIGHT_RED_BAND", Signal::TYPE_STREETLIGHT_RED_BAND},
    {"TYPE_FEDERAL_HIGHWAY_ROUTE_NUMBER", Signal::TYPE_FEDERAL_HIGHWAY_ROUTE_NUMBER},
    {"TYPE_HIGHWAY_ROUTE_NUMBER", Signal::TYPE_HIGHWAY_ROUTE_NUMBER},
    {"TYPE_HIGHWAY_INTERCHANGE_NUMBER", Signal::TYPE_HIGHWAY_INTERCHANGE_NUMBER},
    {"TYPE_EUROPEAN_ROUTE_NUMBER", Signal::TYPE_EUROPEAN_ROUTE_NUMBER},
    {"TYPE_FEDERAL_HIGHWAY_DIRECTION_LEFT", Signal::TYPE_FEDERAL_HIGHWAY_DIRECTION_LEFT},
    {"TYPE_FEDERAL_HIGHWAY_DIRECTION_RIGHT", Signal::TYPE_FEDERAL_HIGHWAY_DIRECTION_RIGHT},
    {"TYPE_PRIMARY_ROAD_DIRECTION_LEFT", Signal::TYPE_PRIMARY_ROAD_DIRECTION_LEFT},
    {"TYPE_PRIMARY_ROAD_DIRECTION_RIGHT", Signal::TYPE_PRIMARY_ROAD_DIRECTION_RIGHT},
    {"TYPE_SECONDARY_ROAD_DIRECTION_LEFT", Signal::TYPE_SECONDARY_ROAD_DIRECTION_LEFT},
    {"TYPE_SECONDARY_ROAD_DIRECTION_RIGHT", Signal::TYPE_SECONDARY_ROAD_DIRECTION_RIGHT},
    {"TYPE_DIRECTION_DESIGNATED_ACTORS_LEFT", Signal::TYPE_DIRECTION_DESIGNATED_ACTORS_LEFT},
    {"TYPE_DIRECTION_DESIGNATED_ACTORS_RIGHT", Signal::TYPE_DIRECTION_DESIGNATED_ACTORS_RIGHT},
    {"TYPE_ROUTING_DESIGNATED_ACTORS", Signal::TYPE_ROUTING_DESIGNATED_ACTORS},
    {"TYPE_DIRECTION_TO_HIGHWAY_LEFT", Signal::TYPE_DIRECTION_TO_HIGHWAY_LEFT},
    {"TYPE_DIRECTION_TO_HIGHWAY_RIGHT", Signal::TYPE_DIRECTION_TO_HIGHWAY_RIGHT},
    {"TYPE_DIRECTION_TO_LOCAL_DESTINATION_LEFT", Signal::TYPE_DIRECTION_TO_LOCAL_DESTINATION_LEFT},
    {"TYPE_DIRECTION_TO_LOCAL_DESTINATION_RIGHT", Signal::TYPE_DIRECTION_TO_LOCAL_DESTINATION_RIGHT},
    {"TYPE_CONSOLIDATED_DIRECTIONS", Signal::TYPE_CONSOLIDATED_DIRECTIONS},
    {"TYPE_STREET_NAME", Signal::TYPE_STREET_NAME},
    {"TYPE_DIRECTION_PREANNOUNCEMENT", Signal::TYPE_DIRECTION_PREANNOUNCEMENT},
    {"TYPE_DIRECTION_PREANNOUNCEMENT_LANE_CONFIG", Signal::TYPE_DIRECTION_PREANNOUNCEMENT_LANE_CONFIG},
    {"TYPE_DIRECTION_PREANNOUNCEMENT_HIGHWAY_ENTRIES", Signal::TYPE_DIRECTION_PREANNOUNCEMENT_HIGHWAY_ENTRIES},
    {"TYPE_HIGHWAY_ANNOUNCEMENT", Signal::TYPE_HIGHWAY_ANNOUNCEMENT},
    {"TYPE_OTHER_ROAD_ANNOUNCEMENT", Signal::TYPE_OTHER_ROAD_ANNOUNCEMENT},
    {"TYPE_HIGHWAY_ANNOUNCEMENT_TRUCK_STOP", Signal::TYPE_HIGHWAY_ANNOUNCEMENT_TRUCK_STOP},
    {"TYPE_HIGHWAY_PREANNOUNCEMENT_DIRECTIONS", Signal::TYPE_HIGHWAY_PREANNOUNCEMENT_DIRECTIONS},
    {"TYPE_POLE_EXIT", Signal::TYPE_POLE_EXIT},
    {"TYPE_HIGHWAY_DISTANCE_BOARD", Signal::TYPE_HIGHWAY_DISTANCE_BOARD},
    {"TYPE_DETOUR_LEFT", Signal::TYPE_DETOUR_LEFT},
    {"TYPE_DETOUR_RIGHT", Signal::TYPE_DETOUR_RIGHT},
    {"TYPE_NUMBERED_DETOUR", Signal::TYPE_NUMBERED_DETOUR},
    {"TYPE_DETOUR_BEGIN", Signal::TYPE_DETOUR_BEGIN},
    {"TYPE_DETOUR_END", Signal::TYPE_DETOUR_END},
    {"TYPE_DETOUR_ROUTING_BOARD", Signal::TYPE_DETOUR_ROUTING_BOARD},
    {"TYPE_OPTIONAL_DETOUR", Signal::TYPE_OPTIONAL_DETOUR},
    {"TYPE_OPTIONAL_DETOUR_ROUTING", Signal::TYPE_OPTIONAL_DETOUR_ROUTING},
    {"TYPE_ROUTE_RECOMMENDATION", Signal::TYPE_ROUTE_RECOMMENDATION},
    {"TYPE_ROUTE_RECOMMENDATION_END", Signal::TYPE_ROUTE_RECOMMENDATION_END},
    {"TYPE_ANNOUNCE_LANE_TRANSITION_LEFT", Signal::TYPE_ANNOUNCE_LANE_TRANSITION_LEFT},
    {"TYPE_ANNOUNCE_LANE_TRANSITION_RIGHT", Signal::TYPE_ANNOUNCE_LANE_TRANSITION_RIGHT},
    {"TYPE_ANNOUNCE_RIGHT_LANE_END", Signal::TYPE_ANNOUNCE_RIGHT_LANE_END},
    {"TYPE_ANNOUNCE_LEFT_LANE_END", Signal::TYPE_ANNOUNCE_LEFT_LANE_END},
    {"TYPE_ANNOUNCE_RIGHT_LANE_BEGIN", Signal::TYPE_ANNOUNCE_RIGHT_LANE_BEGIN},
    {"TYPE_ANNOUNCE_LEFT_LANE_BEGIN", Signal::TYPE_ANNOUNCE_LEFT_LANE_BEGIN},
    {"TYPE_ANNOUNCE_LANE_CONSOLIDATION", Signal::TYPE_ANNOUNCE_LANE_CONSOLIDATION},
    {"TYPE_DETOUR_CITY_BLOCK", Signal::TYPE_DETOUR_CITY_BLOCK},
    {"TYPE_GATE", Signal::TYPE_GATE},
    {"TYPE_POLE_WARNING", Signal::TYPE_POLE_WARNING},
    {"TYPE_TRAFFIC_CONE", Signal::TYPE_TRAFFIC_CONE},
    {"TYPE_MOBILE_LANE_CLOSURE", Signal::TYPE_MOBILE_LANE_CLOSURE},
    {"TYPE_REFLECTOR_POST", Signal::TYPE_REFLECTOR_POST},
    {"TYPE_DIRECTIONAL_BOARD_WARNING", Signal::TYPE_DIRECTIONAL_BOARD_WARNING},
    {"TYPE_GUIDING_PLATE", Signal::TYPE_GUIDING_PLATE},
    {"TYPE_GUIDING_PLATE_WEDGES", Signal::TYPE_GUIDING_PLATE_WEDGES},
    {"TYPE_PARKING_HAZARD", Signal::TYPE_PARKING_HAZARD},
    {"TYPE_TRAFFIC_LIGHT_GREEN_ARROW", Signal::TYPE_TRAFFIC_LIGHT_GREEN_ARROW}};

Signal::Signal(double             s,
               double             t,
               int                id,
               const std::string& name,
               bool               dynamic,
               Orientation        orientation,
               double             z_offset,
               const std::string& country,
               int                osi_type,
               const std::string& type,
               const std::string& subtype,
               const std::string& value_str,
               const std::string& unit,
               double             height,
               double             width,
               double             depth,
               const std::string& text,
               double             h_offset,
               double             pitch,
               double             roll,
               double             x,
               double             y,
               double             z,
               double             h)
    : RoadObject(x, y, z, h),
      s_(s),
      t_(t),
      id_(id),
      name_(name),
      dynamic_(dynamic),
      orientation_(orientation),
      z_offset_(z_offset),
      country_(country),
      osi_type_(osi_type),
      type_(type),
      subtype_(subtype),
      combined_type_(""),
      value_str_(value_str),
      unit_(unit),
      height_(height),
      width_(width),
      depth_(depth),
      text_(text),
      h_offset_(h_offset),
      pitch_(pitch),
      roll_(roll)
{
    value_ = strtod(value_str);
}

TrafficLight::TrafficLight(double             s,
                           double             t,
                           int                id,
                           const std::string& name,
                           bool               dynamic,
                           Orientation        orientation,
                           double             z_offset,
                           const std::string& country,
                           int                osi_type,
                           const std::string& type,
                           const std::string& subtype,
                           const std::string& value_str,
                           const std::string& unit,
                           double             height,
                           double             width,
                           double             depth,
                           const std::string& text,
                           double             h_offset,
                           double             pitch,
                           double             roll,
                           double             x,
                           double             y,
                           double             z,
                           double             h)
    : Signal(s,
             t,
             id,
             name,
             dynamic,
             orientation,
             z_offset,
             country,
             osi_type,
             type,
             subtype,
             value_str,
             unit,
             height,
             width,
             depth,
             text,
             h_offset,
             pitch,
             roll,
             x,
             y,
             z,
             h)
{
    LOG_DEBUG("Adding traffic light with id {} of type {} subtype {}", id, type, subtype);
    SetTrafficLightInfo();
}

void TrafficLight::SetTrafficLightInfo()
{
    std::string type_cleaned = GetType();
    type_cleaned.erase(std::remove(type_cleaned.begin(), type_cleaned.end(), '.'), type_cleaned.end());
    SetCombinedType(GetCombinedTypeSubtypeValueStr(type_cleaned, GetSubType(), GetValueStr()));

    auto it = traffic_light_type_map.find(GetCombinedType());
    if (it != traffic_light_type_map.end())
    {
        SetTypeStr(type_cleaned);  // Update type-string with the cleaned version
        const auto& tl_info = it->second;
        light_type_         = tl_info.type;
        nr_lamps_           = tl_info.nr_lamps;
        double lamp_height_ = GetHeight() / static_cast<double>(nr_lamps_);  // Assume all lights occupy entire space
        double lamp_width_  = GetWidth();                                    // Assume light is as wide as the light

        for (size_t i = 0; i < nr_lamps_; i++)
        {
            // Lamps stored [up, ..., down]
            double z  = GetZ() + GetZOffset() + lamp_height_ / 2 + lamp_height_ * static_cast<double>(nr_lamps_ - 1 - i);
            id_t   id = GetNewGlobalId();
            lamps_.emplace_back(id, GetX(), GetY(), z, lamp_width_, lamp_height_, tl_info.icons[i], tl_info.colors[i]);
        }
    }
    else
    {
        light_type_ = TrafficLightType::TYPE_UNDEFINED;
        LOG_WARN("TrafficLight: Traffic light type '{}' subtype '{}' not supported", GetType(), GetSubType());
    }
}

void TrafficLight::ConfigureBulbs(const std::vector<BulbDefinition>& bulbs)
{
    if (bulbs.empty())
    {
        LOG_ERROR_AND_QUIT("TrafficLight {} has an empty signal head", GetId());
        return;
    }

    std::vector<BulbDefinition> ordered = bulbs;
    std::sort(ordered.begin(), ordered.end(), [](const BulbDefinition& lhs, const BulbDefinition& rhs) { return lhs.index < rhs.index; });
    for (size_t i = 0; i < ordered.size(); ++i)
    {
        if (ordered[i].index != i)
        {
            LOG_ERROR_AND_QUIT("TrafficLight {} signal head bulb indices must be unique and contiguous from zero", GetId());
            return;
        }
    }

    has_custom_bulb_layout_ = true;
    lamps_.clear();
    lamps_.reserve(ordered.size());
    nr_lamps_ = ordered.size();
    state_.clear();
    state_vector_.clear();

    for (size_t i = 0; i < ordered.size(); ++i)
    {
        const BulbDefinition& bulb  = ordered[i];
        LampColor             color = LampColor::COLOR_UNKNOWN;
        if (bulb.type == "100020")
        {
            color = LampColor::COLOR_RED;
        }
        else if (bulb.type == "100008")
        {
            color = LampColor::COLOR_YELLOW;
        }
        else if (bulb.type == "100012")
        {
            color = LampColor::COLOR_GREEN;
        }

        double lamp_width  = bulb.width > 0.0 ? bulb.width : GetWidth();
        double lamp_height = bulb.height > 0.0 ? bulb.height : GetHeight() / static_cast<double>(nr_lamps_);
        double v           = bulb.has_geometry ? bulb.v : 0.0;
        double z           = GetZ() + GetZOffset() + bulb.z;
        if (!bulb.has_geometry)
        {
            z += lamp_height / 2.0 + lamp_height * static_cast<double>(nr_lamps_ - 1 - i);
        }
        double x = GetX() - std::sin(GetH()) * v;
        double y = GetY() + std::cos(GetH()) * v;
        lamps_.emplace_back(GetNewGlobalId(), x, y, z, lamp_width, lamp_height, LampIcon::ICON_NONE, color);
    }
}

void TrafficLight::ResetState()
{
    state_.clear();
    state_vector_.clear();
    for (auto& lamp : lamps_)
    {
        lamp.SetMode(LampMode::MODE_OFF);
        lamp.SetIsBroken(false);
    }
}

void TrafficLight::UpdateState(const std::string& state)
{
    state_ = state;
    state_vector_.clear();

    std::stringstream ss(state);
    std::string       token;

    while (std::getline(ss, token, ';'))
    {
        if (!token.empty())
        {
            state_vector_.push_back(token);
        }
    }

    if (state_vector_.size() != nr_lamps_)
    {
        LOG_ERROR_AND_QUIT("TrafficLight::UpdateState: new state does not match number of lamps for traffic light id {}", GetId());
    }
    for (size_t i = 0; i < state_vector_.size(); i++)
    {
        lamps_[i].SetMode(lamp_mode_map_[state_vector_[i]]);
        lamps_[i].SetIsBroken(state_vector_[i] == "broken");
    }
}

void TrafficLight::CheckValidLampModes(const std::string& input) const
{
    std::istringstream ss(input);
    std::string        token;
    size_t             valid_tokens = 0;

    while (std::getline(ss, token, ';'))
    {
        if (token.empty())
            continue;

        if (lamp_mode_map_.count(token))
        {
            valid_tokens++;
        }
        else
        {
            LOG_ERROR_AND_QUIT("TrafficLight: Invalid mode '{}', valid modes are 'unknown', 'other', 'off', 'on', 'flashing' and 'counting'", token);
        }
    }

    if (valid_tokens != nr_lamps_)
    {
        LOG_ERROR_AND_QUIT("TrafficSignalStateAction: Signal of type TrafficLightType::{} takes {} values, but {} were provided",
                           GetTrafficLightType(),
                           GetNrLamps(),
                           valid_tokens);
    }
}

void TrafficLight::AddIndication(const std::string& name, const std::string& state)
{
    CheckValidLampModes(state);
    indications_[name] = state;
}

void TrafficLight::ApplyIndication(const std::string& name)
{
    auto indication = indications_.find(name);
    if (indication == indications_.end())
    {
        LOG_ERROR_AND_QUIT("TrafficLight {} has no indication '{}'", GetId(), name);
        return;
    }
    UpdateState(indication->second);
    SetHasOSCAction(true);
}

void Signal::SetAllValidLanes(Signal* sig, Road* r)
{
    std::vector<std::pair<int, Lane*>> drivable_lanes;
    auto                               ls = r->GetLaneSectionByS(sig->GetS());

    if (ls == nullptr)
    {
        LOG_ERROR_AND_QUIT("Signal::SetAllValidLanes: No lane section found at s={} for signal id {}", sig->GetS(), sig->GetId());
        return;  // for cppcheck
    }

    drivable_lanes.reserve(ls->GetNumberOfLanes());

    for (unsigned int i = 0; i < ls->GetNumberOfLanes(); i++)
    {
        auto lane = ls->GetLaneByIdx(i);
        if (lane->GetLaneType() & Lane::LaneType::LANE_TYPE_ANY_DRIVING)
        {
            drivable_lanes.emplace_back(ls->GetLaneIdByIdx(i), lane);
        }
    }

    if (sig->validity_.empty())
    {
        // Use orientation to find all lanes
        switch (sig->GetOrientation())
        {
            case Orientation::NONE:
            {
                for (const auto& [id, lane] : drivable_lanes)
                {
                    all_valid_global_lanes_.push_back(lane->GetGlobalId());
                }
                break;
            }
            case Orientation::POSITIVE:
            {
                for (const auto& [id, lane] : drivable_lanes)
                {
                    if (id < 0)
                    {
                        all_valid_global_lanes_.push_back(lane->GetGlobalId());
                    }
                }
                break;
            }
            case Orientation::NEGATIVE:
            {
                for (const auto& [id, lane] : drivable_lanes)
                {
                    if (id > 0)
                    {
                        all_valid_global_lanes_.push_back(lane->GetGlobalId());
                    }
                }
                break;
            }
            default:
                break;
        }
    }
    else
    {
        all_valid_global_lanes_.reserve(drivable_lanes.size());
        for (const auto& [from, to] : sig->validity_)
        {
            int step = (from <= to) ? 1 : -1;
            for (int i = from; i <= to; i += step)
            {
                if (i == 0)
                {
                    continue;  // ignore reference line
                }

                auto it = std::find_if(drivable_lanes.begin(), drivable_lanes.end(), [i](const auto& p) { return p.first == i; });
                if (it != drivable_lanes.end())
                {
                    all_valid_global_lanes_.push_back(it->second->GetGlobalId());
                }
            }
        }

        std::sort(all_valid_global_lanes_.begin(), all_valid_global_lanes_.end());
        all_valid_global_lanes_.erase(std::unique(all_valid_global_lanes_.begin(), all_valid_global_lanes_.end()), all_valid_global_lanes_.end());
    }
}

Signal::OSIType Signal::GetOSITypeFromString(const std::string& type)
{
    if (types_mapping_.count(type) != 0)
    {
        return types_mapping_.find(type)->second;
    }
    return Signal::TYPE_UNKNOWN;
}

std::string Signal::GetCombinedTypeSubtypeValueStr(const std::string& type, const std::string& subtype, const std::string& value)
{
    std::string str;

    if (!type.empty())
    {
        str = type;

        if (!(subtype.empty() || subtype == "none" || subtype == "-1"))
        {
            str += "." + subtype;
        }

        if (!value.empty())
        {
            str += "-" + value;
        }
    }

    return str;
}

const char* roadmanager::ReadUserData(pugi::xml_node node, const std::string& code, const std::string& default_value)
{
    for (auto& child : node.children("userData"))
    {
        if (code == child.attribute("code").value())
        {
            return child.attribute("value").value();
        }
    }

    return default_value.c_str();
}

int roadmanager::GetRelativeLaneId(int lane_id, int offset)
{
    int result = lane_id + offset;

    if (lane_id == 0 || offset == 0)
    {
        return result;
    }
    else if (result == 0 || SIGN(result) != SIGN(lane_id))
    {
        result += 1 * SIGN(offset);  // skip reference lane
    }

    return result;
}

int roadmanager::GetLaneIdDelta(int from_lane, int to_lane)
{
    int result = to_lane - from_lane;

    if (from_lane != to_lane)
    {
        if (from_lane == 0 || to_lane == 0 || SIGN(from_lane) != SIGN(to_lane))
        {
            result -= 1 * SIGN(result);  // skip reference lane
        }
    }
    return result;
}

int roadmanager::CheckOverlapingOSIPoints(OSIPoints* first_set, OSIPoints* second_set, double tolerance)
{
    std::vector<double> distances;
    int                 retvalue = 0;

    if (first_set == nullptr || first_set->GetNumOfOSIPoints() == 0 || second_set == nullptr || second_set->GetNumOfOSIPoints() == 0)
    {
        return -1;
    }

    distances.push_back(PointDistance2D(first_set->GetPoint(0).x, first_set->GetPoint(0).y, second_set->GetPoint(0).x, second_set->GetPoint(0).y));
    distances.push_back(PointDistance2D(first_set->GetPoint(0).x,
                                        first_set->GetPoint(0).y,
                                        second_set->GetPoint(second_set->GetNumOfOSIPoints() - 1).x,
                                        second_set->GetPoint(second_set->GetNumOfOSIPoints() - 1).y));
    distances.push_back(PointDistance2D(first_set->GetPoint(first_set->GetNumOfOSIPoints() - 1).x,
                                        first_set->GetPoint(first_set->GetNumOfOSIPoints() - 1).y,
                                        second_set->GetPoint(0).x,
                                        second_set->GetPoint(0).y));
    distances.push_back(PointDistance2D(first_set->GetPoint(first_set->GetNumOfOSIPoints() - 1).x,
                                        first_set->GetPoint(first_set->GetNumOfOSIPoints() - 1).y,
                                        second_set->GetPoint(second_set->GetNumOfOSIPoints() - 1).x,
                                        second_set->GetPoint(second_set->GetNumOfOSIPoints() - 1).y));

    for (unsigned int i = 0; i < distances.size(); i++)
    {
        if (distances[i] < tolerance)
        {
            retvalue++;
        }
    }

    return retvalue;
}

double Polynomial::Evaluate(double p) const
{
    p *= p_scale_;

    return (a_ + p * b_ + p * p * c_ + p * p * p * d_);
}

double Polynomial::EvaluatePrim(double p) const
{
    p *= p_scale_;

    return (b_ + 2 * p * c_ + 3 * p * p * d_);
}

double Polynomial::EvaluatePrimPrim(double p) const
{
    p *= p_scale_;

    return (2 * c_ + 6 * p * d_);
}

void Polynomial::Set(double a, double b, double c, double d, double p_scale)
{
    a_       = a;
    b_       = b;
    c_       = c;
    d_       = d;
    p_scale_ = p_scale;
}

PointStruct& OSIPoints::GetPoint(idx_t i)
{
    if (i >= point_.size())
    {
        LOG_ERROR_AND_QUIT("OSIPoints::GetPoint() -> index {} out of bounds {}", i, point_.size());
    }

    return point_[i];
}

double OSIPoints::GetXfromIdx(idx_t i) const
{
    if (point_.empty() || i >= point_.size())
    {
        throw std::runtime_error("OSIPoints::GetXFromIdx(int i) -> exceeds index");
    }
    else
    {
        return point_[i].x;
    }
}

double OSIPoints::GetYfromIdx(idx_t i) const
{
    if (point_.empty() || i >= point_.size())
    {
        throw std::runtime_error("OSIPoints::GetYFromIdx(int i) -> exceeds index");
    }
    else
    {
        return point_[i].y;
    }
}

double OSIPoints::GetZfromIdx(idx_t i) const
{
    if (point_.empty() || i >= point_.size())
    {
        throw std::runtime_error("OSIPoints::GetZFromIdx(int i) -> exceeds index");
    }
    else
    {
        return point_[i].z;
    }
}

unsigned int OSIPoints::GetNumOfOSIPoints() const
{
    return static_cast<unsigned int>(point_.size());
}

double OSIPoints::GetLength() const
{
    double length = 0;
    for (unsigned int i = 0; i + 1 < point_.size(); i++)
    {
        length += PointDistance2D(point_[i].x, point_[i].y, point_[i + 1].x, point_[i + 1].y);
    }
    return length;
}

void Geometry::Print() const
{
    LOG_INFO("Geometry virtual Print");
}

void Geometry::EvaluateDS(double ds, double* x, double* y, double* h) const
{
    (void)ds;
    (void)x;
    (void)y;
    (void)h;
    LOG_INFO("Geometry virtual Evaluate");
}

void Line::Print() const
{
    LOG_INFO("Line x: {:.2f}, y: {:.2f}, h: {:.2f} length: {:.2f}", GetX(), GetY(), GetHdg(), GetLength());
}

void Line::EvaluateDS(double ds, double* x, double* y, double* h) const
{
    *h = GetHdg();
    *x = GetX() + ds * cos(*h);
    *y = GetY() + ds * sin(*h);
}

double Arc::GetRadius() const
{
    if (abs(curvature_) < SMALL_NUMBER)
    {
        return LARGE_NUMBER;
    }
    else
    {
        return std::fabs(1.0 / curvature_);
    }
}

void Arc::Print() const
{
    LOG_INFO("Arc x: {:.2f}, y: {:.2f}, h: {:.2f} curvature: {:.2f} length: {:.2f}", GetX(), GetY(), GetHdg(), curvature_, GetLength());
}

void Arc::EvaluateDS(double ds, double* x, double* y, double* h) const
{
    if (abs(curvature_) < SMALL_NUMBER)  // line
    {
        *x = GetX() + ds * cos(GetHdg());
        *y = GetY() + ds * sin(GetHdg());
        *h = GetHdg();
    }
    else
    {
        // arc_length = angle * radius -> angle = arc_length / radius = arc_length * curvature
        double angle = ds * curvature_;
        double x_local;
        double y_local;
        // Now calculate x, y in a local unit circle coordinate system
        if (curvature_ < 0)
        {
            // starting from 90 degrees going clockwise
            x_local = cos(angle + M_PI / 2.0);
            y_local = sin(angle + M_PI / 2.0) - 1;  // -1 transform to y = 0
        }
        else
        {
            // starting from -90 degrees going counter clockwise
            x_local = cos(angle + 3.0 * M_PI_2);
            y_local = sin(angle + 3.0 * M_PI_2) + 1;  // +1 transform to y = 0
        }

        // Rotate according to heading and scale according to radius
        *x = GetX() + GetRadius() * (x_local * cos(GetHdg()) - y_local * sin(GetHdg()));
        *y = GetY() + GetRadius() * (x_local * sin(GetHdg()) + y_local * cos(GetHdg()));
        *h = GetHdg() + angle;
    }
}

Spiral::Spiral(double s, double x, double y, double hdg, double length, double curv_start, double curv_end)
    : Geometry(s, x, y, hdg, length, GEOMETRY_TYPE_SPIRAL),
      clothoid_type_(CLOTHOID),
      curv_start_(curv_start),
      curv_end_(curv_end)
{
    SetCDot((curv_end_ - curv_start_) / length_);

    if (fabs(curv_end_ - curv_start_) < SMALL_NUMBER)
    {
        // constant radius => clothoid is actually a line or an arc
        if (fabs(curv_start_) < SMALL_NUMBER)  // Line
        {
            line_          = Line(s, x, y, hdg, length);
            clothoid_type_ = LINE;
        }
        else  // Arc
        {
            arc_           = Arc(s, x, y, hdg, length, curv_start);
            clothoid_type_ = ARC;
        }
    }
    else
    {
        if (fabs(curv_start_) > SMALL_NUMBER)
        {
            // not starting from zero curvature (straight line)
            // How long do we need to follow the spiral to reach start curve value?
            SetS0(curv_start_ / c_dot_);

            // Find out x, y, heading of start position
            double x0, y0, h0;
            odrSpiral(GetS0(), c_dot_, &x0, &y0, &h0);

            SetX0(x0);
            SetY0(y0);
            SetH0(h0);
        }
    }
}

void Spiral::Print() const
{
    LOG_INFO("Spiral x: {:.2f}, y: {:.2f}, h: {:.2f} start curvature: {:.2f} end curvature: {:.2f} length: {:.2f} {}",
             GetX(),
             GetY(),
             GetHdg(),
             GetCurvStart(),
             GetCurvEnd(),
             GetLength(),
             clothoid_type_ == ARC    ? " - actually an Arc"
             : clothoid_type_ == LINE ? " - actually a Line"
                                      : "");
}

void Spiral::EvaluateDS(double ds, double* x, double* y, double* h) const
{
    double xTmp, yTmp, t;

    ds = MAX(MIN(ds, length_), 0.0);

    if (clothoid_type_ == LINE)
    {
        line_.EvaluateDS(ds, x, y, h);
    }
    else if (clothoid_type_ == ARC)
    {
        arc_.EvaluateDS(ds, x, y, h);
    }
    else
    {
        odrSpiral(s0_ + ds, c_dot_, &xTmp, &yTmp, &t);

        *h = t - GetH0() + GetHdg();

        double x1, x2, y1, y2;

        // transform spline segment to origo and start angle = 0
        x1 = xTmp - GetX0();
        y1 = yTmp - GetY0();
        x2 = x1 * cos(-GetH0()) - y1 * sin(-GetH0());
        y2 = x1 * sin(-GetH0()) + y1 * cos(-GetH0());

        // Then transform according to segment start position and heading
        *x = GetX() + x2 * cos(GetHdg()) - y2 * sin(GetHdg());
        *y = GetY() + x2 * sin(GetHdg()) + y2 * cos(GetHdg());
    }
}

double Spiral::EvaluateCurvatureDS(double ds) const
{
    if (clothoid_type_ == LINE)
    {
        return 0.0;
    }
    else if (clothoid_type_ == ARC)
    {
        return arc_.GetCurvature();
    }
    else
    {
        return (curv_start_ + (ds / GetLength()) * (curv_end_ - curv_start_));
    }
}

void Spiral::SetX(double x)
{
    if (clothoid_type_ == LINE)
    {
        line_.SetX(x);
    }
    else if (clothoid_type_ == ARC)
    {
        arc_.SetX(x);
    }
    else
    {
        x_ = x;
    }
}

void Spiral::SetY(double y)
{
    if (clothoid_type_ == LINE)
    {
        line_.SetY(y);
    }
    else if (clothoid_type_ == ARC)
    {
        arc_.SetY(y);
    }
    else
    {
        y_ = y;
    }
}

void Spiral::SetHdg(double h)
{
    if (clothoid_type_ == LINE)
    {
        line_.SetHdg(h);
    }
    else if (clothoid_type_ == ARC)
    {
        arc_.SetHdg(h);
    }
    else
    {
        hdg_ = h;
    }
}

Poly3::Poly3(double s, double x, double y, double hdg, double length, double a, double b, double c, double d)
    : Geometry(s, x, y, hdg, length, GEOMETRY_TYPE_POLY3),
      umax_(0.0)
{
    poly3_.Set(a, b, c, d);

    double xTmp = 0;
    double yTmp = 0;

    EvaluateDSLocal(GetLength() - SMALL_NUMBER, xTmp, yTmp);
    SetUMax(xTmp);
}

void Poly3::Print() const
{
    LOG_INFO("Poly3 x: {:.2f}, y: {:.2f}, h: {:.2f} length: {:.2f} a: {:.2f} b: {:.2f} c: {:.2f} d: {:.2f}",
             GetX(),
             GetY(),
             GetHdg(),
             GetLength(),
             poly3_.GetA(),
             poly3_.GetB(),
             poly3_.GetC(),
             poly3_.GetD());
}

void Poly3::EvaluateDSLocal(double ds, double& u, double& v) const
{
    double steplen = MIN(10, ds);  // along u axis - to be tuned

    u = v = 0;

    if (ds > length_ - SMALL_NUMBER)
    {
        u = umax_;
        v = poly3_.Evaluate(u);
    }
    else if (ds > SMALL_NUMBER)
    {
        double distTmp = 0;
        for (double uTmp = 0; uTmp < length_; uTmp += steplen)
        {
            double vTmp  = poly3_.Evaluate(uTmp);
            double delta = sqrt((uTmp - u) * (uTmp - u) + (vTmp - v) * (vTmp - v));

            if (distTmp + delta > ds)
            {
                // interpolate
                double w = (distTmp + delta - ds) / MAX(delta, SMALL_NUMBER);
                u        = w * u + (1 - w) * uTmp;
                v        = poly3_.Evaluate(u);
                break;
            }
            distTmp += delta;
            u = uTmp;
            v = vTmp;
        }
    }
}

void Poly3::EvaluateDS(double ds, double* x, double* y, double* h) const
{
    double u_local = 0;
    double v_local = 0;

    EvaluateDSLocal(ds, u_local, v_local);

    *x = GetX() + u_local * cos(GetHdg()) - v_local * sin(GetHdg());
    *y = GetY() + u_local * sin(GetHdg()) + v_local * cos(GetHdg());
    *h = GetHdg() + atan(poly3_.EvaluatePrim(u_local));
}

double Poly3::EvaluateCurvatureDS(double ds) const
{
    return poly3_.EvaluatePrimPrim(ds);
}

void ParamPoly3::Print() const
{
    LOG_INFO("ParamPoly3 x: {:.2f}, y: {:.2f}, h: {:.2f} length: {:.2f} U: {:.8f}, {:.8f}, {:.8f}, {:.8f} V: {:.8f}, {:.8f}, {:.8f}, {:.8f}",
             GetX(),
             GetY(),
             GetHdg(),
             GetLength(),
             poly3U_.GetA(),
             poly3U_.GetB(),
             poly3U_.GetC(),
             poly3U_.GetD(),
             poly3V_.GetA(),
             poly3V_.GetB(),
             poly3V_.GetC(),
             poly3V_.GetD());
}

void ParamPoly3::EvaluateDS(double ds, double* x, double* y, double* h) const
{
    double p   = S2P(ds);
    double hdg = GetHdg();

    double u_local = poly3U_.Evaluate(p);
    double v_local = poly3V_.Evaluate(p);

    *x = GetX() + u_local * cos(hdg) - v_local * sin(hdg);
    *y = GetY() + u_local * sin(hdg) + v_local * cos(hdg);
    *h = hdg + atan2(poly3V_.EvaluatePrim(p), poly3U_.EvaluatePrim(p));
}

double ParamPoly3::EvaluateCurvatureDS(double ds) const
{
    double up          = poly3U_.EvaluatePrim(ds);
    double upp         = poly3U_.EvaluatePrimPrim(ds);
    double vp          = poly3V_.EvaluatePrim(ds);
    double vpp         = poly3V_.EvaluatePrimPrim(ds);
    double denominator = pow(pow(up, 2) + pow(vp, 2), 1.5);

    // https://en.wikipedia.org/wiki/Curvature
    // see section "In terms of a general parametrization"

    if (denominator < SMALL_NUMBER)
    {
        return 0;  // derivatives is 0 -> no curvature/straight line
    }

    return (up * vpp - vp * upp) / denominator;
}

void ParamPoly3::calcS2PMap(PRangeType p_range)
{
    double len        = 0;
    double p_step_len = 1.0 / double(PARAMPOLY3_STEPS);
    double p          = 0;

    if (p_range == PRangeType::P_RANGE_ARC_LENGTH)
    {
        p_step_len = length_ / (PARAMPOLY3_STEPS);
    }

    // Calculate actual arc length of the curve
    s2p_map_[0][0] = 0;
    for (size_t i = 1; i < PARAMPOLY3_STEPS + 1; i++)
    {
        p += p_step_len;

        double pm         = p - 0.5 * p_step_len;  // midpoint method
        double integrator = sqrt(pow(3 * poly3U_.GetD() * pm * pm + 2 * poly3U_.GetC() * pm + poly3U_.GetB(), 2) +
                                 pow(3 * poly3V_.GetD() * pm * pm + 2 * poly3V_.GetC() * pm + poly3V_.GetB(), 2));

        len += p_step_len * integrator;
        s2p_map_[i][0] = len;
    }

    // Map length (ds) to p for each sub-segment, adjust for incorrect length attribute
    double scale_factor;
    scale_factor = length_ / len;

    for (unsigned int i = 0; i < PARAMPOLY3_STEPS + 1; i++)
    {
        s2p_map_[i][0] *= scale_factor;
        s2p_map_[i][1] = i * length_ / static_cast<double>(PARAMPOLY3_STEPS);
    }
}

double ParamPoly3::S2P(double s) const
{
    for (size_t i = 0; i < PARAMPOLY3_STEPS; i++)
    {
        if (s2p_map_[i + 1][0] > s)
        {
            double w = (s - s2p_map_[i][0]) / (s2p_map_[i + 1][0] - s2p_map_[i][0]);
            return s2p_map_[i][1] + w * (s2p_map_[i + 1][1] - s2p_map_[i][1]);
        }
    }
    return s2p_map_[PARAMPOLY3_STEPS][1];
}

void Elevation::Print() const
{
    LOG_INFO("Elevation: s: {:.2f} A: {:.4f} B: {:.4f} C: {:.4f} D: {:.4f}", GetS(), poly3_.GetA(), poly3_.GetB(), poly3_.GetC(), poly3_.GetD());
}

void LaneLink::Print() const
{
    LOG_INFO("LaneLink type: {} id: {}", type_, id_);
}

void Lane::SetGlobalId()
{
    g_id_ = GetNewGlobalId();
}

void LaneBoundaryOSI::SetGlobalId()
{
    g_id_ = GetNewGlobalId();
}

void LaneRoadMarkTypeLine::SetGlobalId()
{
    g_id_ = GetNewGlobalId();
}
void Signal::SetGlobalId()
{
    g_id_ = GetNewGlobalId();
}

LaneWidth* Lane::GetWidthByIndex(idx_t index) const
{
    if (lane_width_.empty() || index >= lane_width_.size())
    {
        throw std::runtime_error("Lane::GetWidthByIndex(int index) -> exceeds index");
    }
    else
    {
        return lane_width_[index];
    }
}

LaneWidth* Lane::GetWidthByS(double s) const
{
    if (lane_width_.empty())
    {
        return 0;  // No lanewidth defined
    }

    auto iter = std::upper_bound(lane_width_.begin() + 1, lane_width_.end(), s, [](double stmp, LaneWidth* w) { return stmp < w->GetSOffset(); });
    if (iter != lane_width_.end())
        return *(iter - 1);
    return lane_width_.back();
}

void Lane::AddLaneWidth(LaneWidth* lane_width)
{
    if (lane_width_.size() > 0 && lane_width->GetSOffset() < lane_width_.back()->GetSOffset())
    {
        for (unsigned int i = 0; i < lane_width_.size(); i++)
        {
            if (lane_width->GetSOffset() < lane_width_[i]->GetSOffset())
            {
                lane_width_.insert(lane_width_.begin() + i, lane_width);
                return;
            }
        }
    }

    lane_width_.push_back(lane_width);
}

void Lane::AddLaneHeight(LaneHeight lane_height)
{
    if (lane_height_.size() > 0 && lane_height.s_offset < lane_height_.back().s_offset)
    {
        for (unsigned int i = 0; i < lane_height_.size(); i++)
        {
            if (lane_height.s_offset < lane_height_[i].s_offset)
            {
                lane_height_.insert(lane_height_.begin() + i, lane_height);
                return;
            }
        }
    }

    lane_height_.push_back(lane_height);
}

void Lane::AddLaneRoadMark(LaneRoadMark* lane_roadMark)
{
    if (lane_roadMark_.size() > 0 && lane_roadMark->GetSOffset() < lane_roadMark_.back()->GetSOffset())
    {
        for (unsigned int i = 0; i < lane_roadMark_.size(); i++)
        {
            if (lane_roadMark->GetSOffset() < lane_roadMark_[i]->GetSOffset())
            {
                lane_roadMark_.insert(lane_roadMark_.begin() + i, lane_roadMark);
                return;
            }
        }
    }

    lane_roadMark_.push_back(lane_roadMark);
}

Lane::Material* Lane::GetMaterialByIdx(idx_t idx) const
{
    if (lane_material_.size() <= idx || lane_material_.size() == 0)
    {
        LOG_INFO("Lane::GetMaterialByIdx() -> index {} exceeds list size {}", idx, lane_material_.size());
        return nullptr;
    }

    return lane_material_[idx];
}

Lane::Material* Lane::GetMaterialByS(double s) const
{
    if (lane_material_.empty())
    {
        return 0;  // No lanewidth defined
    }

    auto iter =
        std::upper_bound(lane_material_.begin() + 1, lane_material_.end(), s, [](double stmp, Lane::Material* m) { return stmp < m->s_offset; });
    if (iter != lane_material_.end())
        return *(iter - 1);
    return lane_material_.back();
}

double Lane::GetHeightBySAndOffset(double s, double offset) const
{
    if (lane_height_.empty())
    {
        return 0.0;  // No lane height defined
    }

    auto iter = std::upper_bound(lane_height_.begin(),
                                 lane_height_.end(),
                                 s,
                                 [](double stmp, const LaneHeight& h) { return stmp < h.s_offset - SMALL_NUMBER; });

    if (iter != lane_height_.begin())
    {
        iter = std::prev(iter);
    }

    // map offset to [0,1] for interpolation between outer and inner height
    LaneWidth* width_entry  = GetWidthByS(s);
    double     width        = width_entry->poly3_.Evaluate(s - width_entry->GetSOffset());
    double     height_inner = iter->inner;
    double     height_outer = iter->outer;

    if (iter != lane_height_.end() - 1)
    {
        // not at last height entry, calculate s factor for interpolation between two height entries
        auto   next_iter = std::next(iter);
        double s_factor  = (s - iter->s_offset) / (next_iter->s_offset - iter->s_offset);
        height_inner += s_factor * (next_iter->inner - iter->inner);
        height_outer += s_factor * (next_iter->outer - iter->outer);
    }

    double offset_factor = CLAMP((offset * SIGN(GetId()) + 0.5 * width) / width, 0.0, 1.0);

    return height_inner + offset_factor * (height_outer - height_inner);
}

const Lane::LaneHeight* Lane::GetHeightByIdx(idx_t idx) const
{
    if (lane_height_.size() <= idx)
    {
        return nullptr;
    }
    return &lane_height_[idx];
}

void Lane::AddLaneMaterial(Lane::Material* lane_material)
{
    if (lane_material_.size() > 0 && (lane_material->s_offset - lane_material_.back()->s_offset) < SMALL_NUMBER)
    {
        for (unsigned int i = 0; i < lane_material_.size(); i++)
        {
            if (NEAR_NUMBERS(lane_material->s_offset, lane_material_[i]->s_offset))
            {
                // same s_offset, replace the previous with this later one
                *lane_material_[i] = *lane_material;
                delete lane_material;  // free memory of the unused material entry
                return;
            }
            else if (lane_material->s_offset < lane_material_[i]->s_offset)
            {
                lane_material_.insert(lane_material_.begin() + i, lane_material);
                return;
            }
        }
    }

    lane_material_.push_back(lane_material);
}

LaneLink* Lane::GetLink(LinkType type) const
{
    for (unsigned int i = 0; i < link_.size(); i++)
    {
        LaneLink* l = link_[i];
        if (l->GetType() == type)
        {
            return l;
        }
    }
    return nullptr;  // No link of requested type exists
}
LaneLink* Lane::GetLink(LinkType type, Layer preferred_layer) const
{
    LaneLink* fallback = nullptr;

    for (unsigned int i = 0; i < link_.size(); i++)
    {
        LaneLink* l = link_[i];
        if (l->GetType() != type)
        {
            continue;
        }

        if (fallback == nullptr)
        {
            fallback = l;
        }

        if (l->GetLayer() == preferred_layer)
        {
            return l;
        }
    }

    return fallback;
}

LaneLink* Lane::GetLinkExact(LinkType type, Layer layer) const
{
    for (unsigned int i = 0; i < link_.size(); i++)
    {
        LaneLink* l = link_[i];
        if (l->GetType() == type && l->GetLayer() == layer)
        {
            return l;
        }
    }

    return nullptr;
}

void LaneWidth::Print() const
{
    LOG_INFO("LaneWidth: sOffset: {:.2f}, a: {:.2f}, b: {:.2f}, c: {:.2f}, d: {:.2f}",
             s_offset_,
             poly3_.GetA(),
             poly3_.GetB(),
             poly3_.GetC(),
             poly3_.GetD());
}

LaneRoadMark* Lane::GetLaneRoadMarkByIdx(idx_t idx) const
{
    if (idx >= lane_roadMark_.size())
    {
        LOG_ERROR("Requested roadmark index ({}) out of range [{}, {}]", idx, 0, static_cast<int>(lane_roadMark_.size() - 1));
        return nullptr;
    }
    else
    {
        return lane_roadMark_[idx];
    }
}

std::vector<id_t> Lane::GetLineGlobalIds() const
{
    std::vector<id_t> line_ids;
    for (unsigned int i = 0; i < GetNumberOfRoadMarks(); i++)
    {
        LaneRoadMark* laneroadmark = GetLaneRoadMarkByIdx(i);
        for (unsigned int j = 0; j < laneroadmark->GetNumberOfRoadMarkTypes(); j++)
        {
            LaneRoadMarkType* laneroadmarktype = laneroadmark->GetLaneRoadMarkTypeByIdx(j);

            for (unsigned int h = 0; h < laneroadmarktype->GetNumberOfRoadMarkTypeLines(); h++)
            {
                LaneRoadMarkTypeLine* laneroadmarktypeline = laneroadmarktype->GetLaneRoadMarkTypeLineByIdx(h);
                line_ids.push_back(laneroadmarktypeline->GetGlobalId());
            }
        }
    }

    return line_ids;
}

id_t Lane::GetLaneBoundaryGlobalId() const
{
    if (lane_boundary_)
    {
        return lane_boundary_->GetGlobalId();
    }
    else
    {
        return ID_UNDEFINED;
    }
}

SE_Color::Color roadmanager::ODRColor2SEColor(roadmanager::RoadMarkColor color)
{
    switch (color)
    {
        case roadmanager::RoadMarkColor::BLACK:
            return SE_Color::Color::BLACK;
        case roadmanager::RoadMarkColor::BLUE:
            return SE_Color::Color::BLUE;
        case roadmanager::RoadMarkColor::GREEN:
            return SE_Color::Color::GREEN;
        case roadmanager::RoadMarkColor::ORANGE:
            return SE_Color::Color::ORANGE;
        case roadmanager::RoadMarkColor::RED:
            return SE_Color::Color::RED;
        case roadmanager::RoadMarkColor::STANDARD:
            return SE_Color::Color::WHITE;
        case roadmanager::RoadMarkColor::VIOLET:
            return SE_Color::Color::VIOLET;
        case roadmanager::RoadMarkColor::WHITE:
            return SE_Color::Color::WHITE;
        case roadmanager::RoadMarkColor::YELLOW:
            return SE_Color::Color::YELLOW;
        case roadmanager::RoadMarkColor::UNDEFINED:
            return SE_Color::Color::UNDEFINED;
        default:
            LOG_ERROR("Unexpeccted roadmark color id: {}", color);
    }

    return SE_Color::Color::UNDEFINED;
}

RoadMarkColor LaneRoadMark::ParseColor(pugi::xml_node node)
{
    RoadMarkColor color = RoadMarkColor::UNDEFINED;

    if (!node.attribute("color").empty() && strcmp(node.attribute("color").value(), ""))
    {
        std::string color_str = node.attribute("color").value();
        if (color_str == "black")
        {
            color = RoadMarkColor::BLACK;
        }
        else if (color_str == "blue")
        {
            color = RoadMarkColor::BLUE;
        }
        else if (color_str == "green")
        {
            color = RoadMarkColor::GREEN;
        }
        else if (color_str == "orange")
        {
            color = RoadMarkColor::ORANGE;
        }
        else if (color_str == "red")
        {
            color = RoadMarkColor::RED;
        }
        else if (color_str == "standard")
        {
            color = RoadMarkColor::STANDARD;
        }
        else if (color_str == "violet")
        {
            color = RoadMarkColor::VIOLET;
        }
        else if (color_str == "white")
        {
            color = RoadMarkColor::WHITE;
        }
        else if (color_str == "yellow")
        {
            color = RoadMarkColor::YELLOW;
        }
        else
        {
            color = RoadMarkColor::UNKNOWN;
            LOG_ERROR("Unexpected and unsupported roadmark color {}", node.attribute("color").value());
        }
    }

    return color;
}

std::string LaneRoadMark::RoadMarkColor2Str(RoadMarkColor color)
{
    return SE_Color::ColorIdx2Str(ODRColor2SEColor(color));
}

std::string LaneRoadMark::RoadMarkType2Str(RoadMarkType type)
{
    switch (type)
    {
        case RoadMarkType::NONE_TYPE:
            return "none";
        case RoadMarkType::SOLID:
            return "solid";
        case RoadMarkType::BROKEN:
            return "broken";
        case RoadMarkType::SOLID_SOLID:
            return "solid_solid";
        case RoadMarkType::SOLID_BROKEN:
            return "solid_broken";
        case RoadMarkType::BROKEN_SOLID:
            return "broken_solid";
        case RoadMarkType::BROKEN_BROKEN:
            return "broken_broken";
        case RoadMarkType::BOTTS_DOTS:
            return "botts_dots";
        case RoadMarkType::GRASS:
            return "grass";
        case RoadMarkType::CURB:
            return "curb";
        case RoadMarkType::EDGE:
            return "edge";
        default:
            LOG_ERROR("Unexpected roadmark type id: {}", type);
    }
    return "unknown";
}

std::string LaneRoadMark::Type2Str() const
{
    return RoadMarkType2Str(type_);
}

LaneRoadMarkType* LaneRoadMark::GetLaneRoadMarkTypeByIdx(unsigned int idx) const
{
    if (idx < lane_roadMarkType_.size())
    {
        return lane_roadMarkType_[idx].get();
    }

    return 0;
}

void LaneRoadMark::AddType(std::shared_ptr<LaneRoadMarkType> lane_roadMarkType)
{
    lane_roadMarkType_.push_back(lane_roadMarkType);
}

LaneRoadMarkTypeLine* LaneRoadMarkType::GetLaneRoadMarkTypeLineByIdx(idx_t idx) const
{
    if (idx < lane_roadMarkTypeLine_.size())
    {
        return lane_roadMarkTypeLine_[idx].get();
    }

    return 0;
}

void LaneRoadMarkType::AddLine(std::shared_ptr<LaneRoadMarkTypeLine> lane_roadMarkTypeLine)
{
    lane_roadMarkTypeLine->SetGlobalId();

    if (lane_roadMarkTypeLine_.size() > 0 && lane_roadMarkTypeLine->GetSOffset() < lane_roadMarkTypeLine_.back()->GetSOffset())
    {
        for (unsigned int i = 0; i < lane_roadMarkTypeLine_.size(); i++)
        {
            if (lane_roadMarkTypeLine->GetSOffset() < lane_roadMarkTypeLine_[i]->GetSOffset())
            {
                lane_roadMarkTypeLine_.insert(lane_roadMarkTypeLine_.begin() + i, lane_roadMarkTypeLine);
                return;
            }
        }
    }

    lane_roadMarkTypeLine_.push_back(lane_roadMarkTypeLine);
}

void Lane::SetLaneBoundary(LaneBoundaryOSI* lane_boundary)
{
    lane_boundary->SetGlobalId();
    lane_boundary_ = lane_boundary;
}

void LaneOffset::Print() const
{
    LOG_INFO("LaneOffset s {:.2f} a {:.4f} b {:.2f} c {:.2f} d {:.2f} length {:.2f}",
             s_,
             polynomial_.GetA(),
             polynomial_.GetB(),
             polynomial_.GetC(),
             polynomial_.GetD(),
             length_);
}

double LaneOffset::GetLaneOffset(double s) const
{
    return (polynomial_.Evaluate(s - s_));
}

double LaneOffset::GetLaneOffsetPrim(double s) const
{
    return (polynomial_.EvaluatePrim(s - s_));
}

void Lane::Print() const
{
    LOG_INFO("Lane: {}, type: {}", id_, type_);

    for (size_t i = 0; i < link_.size(); i++)
    {
        link_[i]->Print();
    }

    for (size_t i = 0; i < lane_width_.size(); i++)
    {
        lane_width_[i]->Print();
    }
}

bool Lane::IsCenter() const
{
    if (GetId() == 0)
    {
        return true;  // Ref lane no width -> no driving
    }
    else
    {
        return false;
    }
}
bool Lane::IsType(Lane::LaneType type) const
{
    if (GetId() == 0)
    {
        return false;  // Ref lane no width -> no driving
    }

    return bool(type_ & type);
}

bool Lane::IsDriving() const
{
    if (GetId() == 0)
    {
        return false;  // Ref lane no width -> no driving
    }

    return bool(type_ & Lane::LaneType::LANE_TYPE_ANY_DRIVING);
}

LaneSection* Road::GetLaneSectionByIdx(unsigned int idx) const
{
    if (idx < lane_section_.size())
    {
        return lane_section_[idx];
    }
    else
    {
        return nullptr;
    }
}

idx_t Road::GetLaneSectionIdxByS(double s, idx_t start_at) const
{
    if (lane_section_.empty() || start_at > lane_section_.size() - 1 || start_at == IDX_UNDEFINED)
    {
        return IDX_UNDEFINED;
    }

    LaneSection* lane_section = lane_section_[start_at];
    if (lane_section == nullptr)
    {
        LOG_ERROR("GetLaneSectionIdxByS: lane_section is null (case 1)");
        return IDX_UNDEFINED;
    }

    idx_t i;
    if (s < lane_section->GetS() && start_at > 0 && start_at != IDX_UNDEFINED)
    {
        // Look backwards
        for (i = start_at - 1; i > 0; i--)  // No need to check the first one
        {
            lane_section = GetLaneSectionByIdx(i);
            if (lane_section == nullptr)
            {
                LOG_ERROR("GetLaneSectionIdxByS: lane_section is null (case 2)");
                return IDX_UNDEFINED;
            }

            if (s > lane_section->GetS())
            {
                break;
            }
        }
    }
    else
    {
        // look forward
        for (i = start_at; i < GetNumberOfLaneSections(); i++)
        {
            lane_section = GetLaneSectionByIdx(i);
            if (lane_section == nullptr)
            {
                LOG_ERROR("GetLaneSectionIdxByS: lane_section is null (case 3)");
                return IDX_UNDEFINED;
            }

            // Lane sections are start-inclusive and end-exclusive. Exact boundary
            // values belong to the following section, except for the road end.
            if (s < lane_section->GetS() + lane_section->GetLength())
            {
                break;
            }
        }

        if (i == GetNumberOfLaneSections())
        {
            // Check if s is beyond the road end (be more tolerant for exact road end)
            double road_end = GetLength();

            if (s > road_end + SMALL_NUMBER)
            {
                // s is clearly beyond the road
                LOG_ERROR("GetLaneSectionIdxByS: s {} is beyond the road length {}", s, road_end);
                return IDX_UNDEFINED;
            }
            else
            {
                // s is within road bounds, use last permanent lane section
                i = last_permanent_lane_section_idx_ != IDX_UNDEFINED ? last_permanent_lane_section_idx_ : GetNumberOfLaneSections() - 1;
            }
        }
    }

    return i;
}

idx_t Road::GetLaneSectionIdxByS(double s, Layer preferred_layer, idx_t start_at) const
{
    // Lane sections are stored grouped by layer, so the caller's current index is not a
    // reliable traversal hint once a move crosses between permanent and temporary sections.
    // Resolve the regular section from the start of the road, then select the preferred layer
    // at the same s-position if one exists.
    (void)start_at;
    idx_t regular_idx = GetLaneSectionIdxByS(s, 0);

    if (regular_idx == IDX_UNDEFINED)
    {
        return IDX_UNDEFINED;
    }

    // If we have a preferred layer, look for sections at the same s-coordinate with that layer
    LaneSection* regular_section = GetLaneSectionByIdx(regular_idx);
    if (regular_section == nullptr)
    {
        return regular_idx;
    }

    double target_s = regular_section->GetS();

    // Lane sections are sorted by layer and then s-coordinate.
    auto preferred_section = std::upper_bound(lane_section_.begin(),
                                              lane_section_.end(),
                                              target_s - SMALL_NUMBER,
                                              [preferred_layer](double s_limit, const LaneSection* section)
                                              {
                                                  if (section->GetLayer() != preferred_layer)
                                                  {
                                                      return preferred_layer < section->GetLayer();
                                                  }
                                                  return s_limit < section->GetS();
                                              });
    if (preferred_section != lane_section_.end() && (*preferred_section)->GetLayer() == preferred_layer &&
        fabs((*preferred_section)->GetS() - target_s) < SMALL_NUMBER)
    {
        return static_cast<idx_t>(preferred_section - lane_section_.begin());
    }

    // No preferred layer found, return the regular section
    return regular_idx;
}

int Road::GetLaneInfoByS(double s, idx_t start_lane_section_idx, int start_lane_id, LaneInfo& lane_info, int laneTypeMask, Layer preferred_layer)
    const
{
    lane_info.lane_section_idx_ = start_lane_section_idx;
    lane_info.lane_id_          = start_lane_id;

    if (lane_info.lane_section_idx_ >= lane_section_.size())
    {
        LOG_ERROR("Error idx {} > n_lane_sections {}", lane_info.lane_section_idx_, lane_section_.size());
    }
    else
    {
        LaneSection* lane_section = lane_section_[lane_info.lane_section_idx_];
        if (lane_section == nullptr)
        {
            LOG_ERROR("GetLaneInfoByS: lane_section is null (case 1)");
            return -1;
        }

        // check if we passed current section
        if (s > lane_section->GetS() + lane_section->GetLength() || s < lane_section->GetS())
        {
            double t = SIGN(lane_info.lane_id_) * lane_section->GetCenterOffset(s, lane_info.lane_id_);

            if (s > lane_section->GetS() + lane_section->GetLength())
            {
                size_t remaining_sections = GetNumberOfLaneSections();
                while (lane_section != nullptr && s > lane_section->GetS() + lane_section->GetLength() - SMALL_NUMBER && remaining_sections-- > 0)
                {
                    double current_lane_section_s = lane_section->GetS();

                    // Find out connecting lane, then move to next lane section
                    if (lane_info.lane_id_ != 0)
                    {
                        lane_info.lane_id_ = lane_section->GetConnectingLaneId(lane_info.lane_id_, SUCCESSOR, lane_section->GetLayer());
                    }

                    idx_t next_lane_section_idx =
                        GetLaneSectionIdxByS(lane_section->GetS() + lane_section->GetLength() + SMALL_NUMBER, preferred_layer, 0);
                    if (next_lane_section_idx == IDX_UNDEFINED || next_lane_section_idx == lane_info.lane_section_idx_)
                    {
                        break;
                    }

                    LaneSection* next_lane_section = GetLaneSectionByIdx(next_lane_section_idx);
                    if (next_lane_section == nullptr)
                    {
                        break;
                    }

                    if (next_lane_section->GetS() <= current_lane_section_s + SMALL_NUMBER)
                    {
                        break;
                    }

                    lane_info.lane_section_idx_ = next_lane_section_idx;
                    lane_section                = next_lane_section;
                }
            }
            else if (s < lane_section->GetS())
            {
                size_t remaining_sections = GetNumberOfLaneSections();
                while (lane_section != nullptr && s < lane_section->GetS() && remaining_sections-- > 0)
                {
                    double current_lane_section_s = lane_section->GetS();

                    // Move to previous lane section
                    if (lane_info.lane_id_ != 0)
                    {
                        lane_info.lane_id_ = lane_section->GetConnectingLaneId(lane_info.lane_id_, PREDECESSOR, lane_section->GetLayer());
                    }

                    idx_t previous_lane_section_idx = GetLaneSectionIdxByS(lane_section->GetS() - SMALL_NUMBER, preferred_layer, 0);
                    if (previous_lane_section_idx == IDX_UNDEFINED || previous_lane_section_idx == lane_info.lane_section_idx_)
                    {
                        break;
                    }

                    LaneSection* previous_lane_section = GetLaneSectionByIdx(previous_lane_section_idx);
                    if (previous_lane_section == nullptr)
                    {
                        break;
                    }

                    if (previous_lane_section->GetS() >= current_lane_section_s - SMALL_NUMBER)
                    {
                        break;
                    }

                    lane_info.lane_section_idx_ = previous_lane_section_idx;
                    lane_section                = previous_lane_section;
                }
            }

            if (lane_section == nullptr)
            {
                LOG_ERROR("GetLaneInfoByS: lane_section is null (case 2)");
                return -1;
            }

            // If new lane is not of snapping type, try to move into a close valid lane
            Lane* lane = lane_section->GetLaneById(lane_info.lane_id_);
            if (start_lane_id != 0 && (lane == nullptr || !(laneTypeMask & lane_section->GetLaneById(lane_info.lane_id_)->GetLaneType())))
            {
                double offset = 0;

                if (lane == nullptr)
                {
                    LOG_WARN("GetLaneInfoByS: No valid connecting lane (rid: {} s: {:.2f} lane_id {}) - looking for closest valid lane",
                             GetId(),
                             s,
                             lane_info.lane_id_);
                }
                else
                {
                    LOG_WARN(
                        "GetLaneInfoByS: No connecting lane (rid: {} s: {:.2f} lane_id {}) matching type mask {:#X} - looking for closest valid lane",
                        GetId(),
                        s,
                        lane_info.lane_id_,
                        laneTypeMask);
                }

                double       lane_offset    = GetLaneOffset(s, lane_section->GetLayer());
                unsigned int new_lane_index = lane_section->GetClosestLaneIdx(s, t, lane_offset, 0, offset, true, laneTypeMask);

                lane_info.lane_id_ = lane_section->GetLaneByIdx(new_lane_index)->GetId();
                LOG_INFO("GetLaneInfoByS: Moved to {}", lane_info.lane_id_);

                return static_cast<int>(Position::ReturnCode::REACHED_END_OF_LANE);
            }
        }
    }

    return 0;
}

int Road::GetConnectingLaneId(RoadLink* road_link, int fromLaneId, id_t connectingRoadId, Layer preferred_layer) const
{
    Lane* lane;

    if (road_link == nullptr)
    {
        LOG_ERROR("Missing road_link");
        return 0;
    }

    if (road_link->GetElementId() == ID_UNDEFINED)
    {
        LOG_ERROR("No connecting road or junction at rid {} link_type {}", GetId(), OpenDrive::LinkType2Str(road_link->GetType()).c_str());
        return 0;
    }

    if (road_link->GetType() == LinkType::SUCCESSOR)
    {
        lane = lane_section_.back()->GetLaneById(fromLaneId);
    }
    else
    {
        lane = lane_section_[0]->GetLaneById(fromLaneId);
    }

    if (lane == nullptr)
    {
        LOG_ERROR("Failed to get connecting lane {} {} {}", GetId(), fromLaneId, connectingRoadId);
        return 0;
    }

    if (road_link->GetElementType() == RoadLink::ELEMENT_TYPE_ROAD)
    {
        if (road_link->GetElementId() != connectingRoadId)
        {
            LOG_ERROR("Wrong connectingRoadId {} (expected {})", road_link->GetElementId(), connectingRoadId);
            return 0;
        }

        LaneLink* lane_link = lane->GetLink(road_link->GetType(), preferred_layer);
        if (lane_link != nullptr)
        {
            return lane_link->GetId();
        }
        else
        {
            return 0;
        }
    }
    else if (road_link->GetElementType() == RoadLink::ELEMENT_TYPE_JUNCTION)
    {
        Junction* junction = Position::GetOpenDrive()->GetJunctionById(road_link->GetElementId());

        if (junction == nullptr)
        {
            LOG_ERROR("Error: junction {} not existing", road_link->GetElementId());
            return 0;
        }

        unsigned int n_connections = junction->GetNumberOfRoadConnections(GetId(), lane->GetId());

        for (unsigned int i = 0; i < n_connections; i++)
        {
            LaneRoadLaneConnection lane_road_lane_connection = junction->GetRoadConnectionByIdx(GetId(), lane->GetId(), i);

            if (lane_road_lane_connection.GetConnectingRoadId() == connectingRoadId)
            {
                return lane_road_lane_connection.GetConnectinglaneId();
            }
        }
    }

    return 0;
}

double Road::GetLaneWidthByS(double s, int lane_id) const
{
    LaneSection* lsec = GetLaneSectionByS(s, 0);

    if (lsec == nullptr)
    {
        return 0.0;
    }

    return lsec->GetWidth(s, lane_id);
}

Lane::LaneType Road::GetLaneTypeByS(double s, int lane_id) const
{
    LaneSection* lsec = GetLaneSectionByS(s, 0);

    if (lsec == nullptr)
    {
        return Lane::LaneType::LANE_TYPE_ANY;
    }

    Lane* lane = lsec->GetLaneById(lane_id);
    if (lane == nullptr)
    {
        return Lane::LaneType::LANE_TYPE_ANY;
    }

    return lane->GetLaneType();
}

double Road::GetSpeedByS(double s) const
{
    if (type_.size() > 0)
    {
        auto it = type_.upper_bound(s);
        if (it != type_.begin())
        {
            // Decrement the iterator to get the element immediately preceding 'it'
            --it;
            return it->second->speed_;
        }
        else
        {
            // Pick first, even if s value < first
            if (it->first > s)
            {
                LOG_DEBUG("GetSpeedByS: s {:.2f} < first type entry s {:.2f}, use first value {}", s, it->first, it->second->speed_);
            }
            return it->second->speed_;
        }
    }
    // No type entries, fall back to a speed based on nr of lanes
    return 0;
}

Road::RoadType Road::GetRoadTypeByS(double s) const
{
    if (type_.size() > 0)
    {
        auto it = type_.upper_bound(s);
        if (it != type_.begin())
        {
            // Decrement the iterator to get the element immediately preceding 'it'
            --it;
            return it->second->road_type_;
        }
        else
        {
            // Pick first, even if s value < first
            if (it->first > s)
            {
                LOG_DEBUG("GetRoadTypeByS: s {:.2f} < first type entry s {:.2f}, use first value {}", s, it->first, it->second->road_type_);
            }
            return it->second->road_type_;
        }
    }

    // No type entries, fall back to default road definition
    return Road::RoadType::ROADTYPE_UNKNOWN;
}

Lane::Material* Road::GetLaneMaterialByS(double s, int lane_id) const
{
    LaneSection* lsec = GetLaneSectionByS(s, 0);

    if (lsec == nullptr)
    {
        return nullptr;
    }

    Lane* lane = lsec->GetLaneById(lane_id);

    if (lane != nullptr)
    {
        return lane->GetMaterialByS(s - lsec->GetS());
    }
    else
    {
        LOG_WARN("GetLaneMaterialByS: No valid lane {} at road {} s {:.2f}\n", lane_id, GetId(), s);
    }

    return nullptr;
}

namespace
{
    struct PolyPoint
    {
        double s;
        double t;
    };

    // Even-odd (crossing number) point-in-polygon test; s/t must be in the same local frame as the polygon points.
    bool PointInPolygon(double s, double t, const std::vector<PolyPoint>& polygon)
    {
        bool inside = false;
        if (polygon.empty())
        {
            return inside;
        }

        for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++)
        {
            const PolyPoint& pi = polygon[i];
            const PolyPoint& pj = polygon[j];
            if (((pi.t > t) != (pj.t > t)) && (s < (pj.s - pi.s) * (t - pi.t) / (pj.t - pi.t) + pi.s))
            {
                inside = !inside;
            }
        }

        return inside;
    }
}  // namespace

bool Road::GetObjectFriction(double s, double t, double* friction) const
{
    // last matching object wins, friction is not additive
    bool found = false;

    for (unsigned int i = 0; i < GetNumberOfObjects(); i++)
    {
        RMObject*       obj      = GetRoadObject(i);
        const Material* material = obj != nullptr ? obj->GetMaterial() : nullptr;
        if (material == nullptr || !material->HasFriction())
        {
            continue;
        }

        double delta_s = s - obj->GetS();
        double delta_t = t - obj->GetT();
        double heading = obj->GetHOffset();

        bool inside = false;
        if (obj->GetNumberOfOutlines() > 0)
        {
            // Polygon-shaped patch: test against every outline, in the same s/t-delta frame as delta_s/delta_t.
            for (unsigned int j = 0; j < obj->GetNumberOfOutlines() && !inside; j++)
            {
                Outline* outline = obj->GetOutline(j);
                if (outline == nullptr || outline->corner_.size() < 3)
                {
                    continue;
                }

                std::vector<PolyPoint> polygon;
                polygon.reserve(outline->corner_.size());
                for (OutlineCorner* corner : outline->corner_)
                {
                    if (OutlineCornerRoad* cr = dynamic_cast<OutlineCornerRoad*>(corner))
                    {
                        // Already a road (s,t) offset from the object center - no rotation needed.
                        polygon.push_back({cr->s_ - cr->center_s_, cr->t_ - cr->center_t_});
                    }
                    else if (OutlineCornerLocal* cl = dynamic_cast<OutlineCornerLocal*>(corner))
                    {
                        // Local (u,v) is defined along the object's heading - rotate into the s/t-delta frame.
                        polygon.push_back({cos(heading) * cl->u_ - sin(heading) * cl->v_, sin(heading) * cl->u_ + cos(heading) * cl->v_});
                    }
                }

                if (PointInPolygon(delta_s, delta_t, polygon))
                {
                    inside = true;
                }
            }
        }
        else
        {
            double longitudinal = cos(heading) * delta_s + sin(heading) * delta_t;
            double lateral      = -sin(heading) * delta_s + cos(heading) * delta_t;

            if (obj->GetRadius() > SMALL_NUMBER)
            {
                inside = (longitudinal * longitudinal + lateral * lateral) <= (obj->GetRadius() * obj->GetRadius());
            }
            else
            {
                inside = fabs(longitudinal) <= obj->GetLength() / 2.0 && fabs(lateral) <= obj->GetWidth() / 2.0;
            }
        }

        if (inside)
        {
            if (friction != nullptr)
            {
                *friction = material->GetFriction();
            }
            found = true;
        }
    }

    return found;
}

Geometry* Road::GetGeometry(unsigned int idx) const
{
    if (idx >= geometry_.size())
    {
        LOG_ERROR("Road::GetGeometry index {} out of range [0:{}]", idx, geometry_.size());
        return nullptr;
    }
    return geometry_[idx];
}

void LaneSection::Print() const
{
    LOG_INFO("LaneSection: {:.2f}, {} lanes:", s_, lane_.size());

    for (size_t i = 0; i < lane_.size(); i++)
    {
        lane_[i]->Print();
    }
}

Lane* LaneSection::GetLaneByIdx(unsigned int idx) const
{
    if (idx < lane_.size())
    {
        return lane_[idx];
    }

    return 0;
}

bool LaneSection::IsOSILaneById(int id) const
{
    Lane* lane = GetLaneById(id);
    if (lane == nullptr)
    {
        return false;
    }
    else
    {
        return !lane->IsCenter();
    }
}

Lane* LaneSection::GetLaneById(int id) const
{
    for (size_t i = 0; i < lane_.size(); i++)
    {
        if (lane_[i]->GetId() == id)
        {
            return lane_[i];
        }
    }
    return 0;
}

int LaneSection::GetLaneIdByIdx(idx_t idx) const
{
    if (idx >= lane_.size())
    {
        LOG_ERROR("LaneSection::GetLaneIdByIdx Error: index {}, only {} lanes", idx, lane_.size());
        return 0;
    }
    else
    {
        return (lane_[idx]->GetId());
    }
}

idx_t LaneSection::GetLaneIdxById(int id) const
{
    for (unsigned int i = 0; i < lane_.size(); i++)
    {
        if (lane_[i]->GetId() == id)
        {
            return i;
        }
    }
    return IDX_UNDEFINED;
}

id_t LaneSection::GetLaneGlobalIdByIdx(idx_t idx) const
{
    if (idx >= lane_.size())
    {
        LOG_ERROR("LaneSection::GetLaneGlobalIdByIdx Error: index {}, only {} lanes", idx, lane_.size());
        return ID_UNDEFINED;
    }
    else
    {
        return (lane_[idx]->GetGlobalId());
    }
}

id_t LaneSection::GetLaneGlobalIdById(int id) const
{
    for (size_t i = 0; i < lane_.size(); i++)
    {
        if (lane_[i]->GetId() == id)
        {
            return lane_[i]->GetGlobalId();
        }
    }
    return ID_UNDEFINED;
}

unsigned int LaneSection::GetNumberOfDrivingLanes() const
{
    unsigned int counter = 0;

    for (size_t i = 0; i < lane_.size(); i++)
    {
        if (lane_[i]->IsDriving())
        {
            counter++;
        }
    }
    return counter;
}

unsigned int LaneSection::GetNumberOfDrivingLanesSide(int side) const
{
    unsigned int counter = 0;

    for (size_t i = 0; i < lane_.size(); i++)
    {
        if (SIGN(lane_[i]->GetId()) == SIGN(side) && lane_[i]->IsDriving())
        {
            counter++;
        }
    }
    return counter;
}

unsigned int LaneSection::GetNUmberOfLanesRight() const
{
    unsigned int counter = 0;

    for (size_t i = 0; i < lane_.size(); i++)
    {
        if (lane_[i]->GetId() < 0)
        {
            counter++;
        }
    }
    return counter;
}

unsigned int LaneSection::GetNUmberOfLanesLeft() const
{
    unsigned int counter = 0;

    for (size_t i = 0; i < lane_.size(); i++)
    {
        if (lane_[i]->GetId() > 0)
        {
            counter++;
        }
    }
    return counter;
}

double LaneSection::GetWidth(double s, int lane_id) const
{
    if (lane_id == 0)
    {
        // Center lane (0) has no width
        return 0.0;
    }

    // Enforce s within range of section
    s = CLAMP(s, s_, s_ + GetLength());

    Lane* lane = GetLaneById(lane_id);
    if (lane == nullptr)
    {
        return 0.0;
    }

    LaneWidth* lane_width = lane->GetWidthByS(s - s_);
    if (lane_width == 0)  // No lane width registered
    {
        return 0.0;
    }

    // Calculate local s-parameter in width segment
    double ds = s - (s_ + lane_width->GetSOffset());

    // Calculate width at local s
    return lane_width->poly3_.Evaluate(ds);
}

double LaneSection::GetOuterOffset(double s, int lane_id) const
{
    if (lane_id == 0)
    {
        return 0;
    }

    double width = GetWidth(s, lane_id);

    if (abs(lane_id) == 1)
    {
        // this is the last lane, next to reference lane of width = 0. Stop here.
        return width;
    }
    else
    {
        int step = lane_id < 0 ? +1 : -1;
        return (width + GetOuterOffset(s, lane_id + step));
    }
}

double LaneSection::GetInnerOffset(double s, int lane_id) const
{
    if (lane_id == 0)
    {
        return 0.0;
    }

    if (abs(lane_id) == 1)
    {
        // this is the last lane, next to reference lane of width = 0. Stop here.
        return 0.0;
    }
    else
    {
        int step = lane_id < 0 ? +1 : -1;
        return (GetOuterOffset(s, lane_id + step));
    }
}

double LaneSection::GetCenterOffset(double s, int lane_id) const
{
    if (lane_id == 0)
    {
        // Center lane (0) has no width
        return 0.0;
    }
    double outer_offset = GetOuterOffset(s, lane_id);
    double width        = GetWidth(s, lane_id);

    // Center is simply mean value of inner and outer lane boundries
    return outer_offset - width / 2;
}

double LaneSection::GetTotalLaneWidthPrim(double s, int lane_id, bool center) const
{
    if (lane_id == 0)
    {
        // Center lane (0) has no width
        return 0.0;
    }

    double accumulated_lane_width_prim = 0.0;

    for (int id = lane_id; id != 0; id -= SIGN(id))
    {
        Lane* lane = GetLaneById(id);
        if (lane == nullptr)
        {
            LOG_DEBUG("GetOffsetHeading: No lane with id {} in lane section at s {:.2f}", id, s_);
            continue;
        }

        LaneWidth* lane_width = lane->GetWidthByS(s - s_);
        if (lane_width == nullptr)  // No lane width registered
        {
            return 0.0;
        }

        // Calculate local s-parameter in width segment
        double ds = s - (s_ + lane_width->GetSOffset());

        accumulated_lane_width_prim += lane_width->poly3_.EvaluatePrim(ds) * (center ? 0.5 : 1.0);
        center = false;  // center measurement only applied to given lane
    }

    // Calculate heading based on sum of lane width slopes and lane offset
    return accumulated_lane_width_prim;
}

void LaneSection::AddLane(Lane* lane)
{
    lane->SetGlobalId();

    // Keep list sorted on lane ID, from + to -
    if (lane_.size() > 0 && lane->GetId() > lane_.back()->GetId())
    {
        for (unsigned int i = 0; i < lane_.size(); i++)
        {
            if (lane->GetId() > lane_[i]->GetId())
            {
                lane_.insert(lane_.begin() + i, lane);
                break;
            }
        }
    }
    else
    {
        lane_.push_back(lane);
    }
}

int LaneSection::GetConnectingLaneId(int incoming_lane_id, LinkType link_type, Layer preferred_layer) const
{
    int id = incoming_lane_id;

    if (id == 0)
    {
        // reference lane
        return 0;
    }

    if (GetLaneById(id) == 0)
    {
        LOG_ERROR("Lane id {} not available in lane section!", id);
        return 0;
    }

    LaneLink* lane_link = GetLaneById(id)->GetLink(link_type, preferred_layer);
    if (lane_link)
    {
        id = lane_link->GetId();
    }
    else
    {
        // if no driving lane found - stay on same index
        id = incoming_lane_id;
    }

    return id;
}

double LaneSection::GetWidthBetweenLanes(int lane_id1, int lane_id2, double s) const
{
    double lanewidth = (std::fabs(GetCenterOffset(s, lane_id1)) - std::fabs(GetCenterOffset(s, lane_id2)));

    return lanewidth;
}

// Offset from lane1 to lane2 in direction of reference line
double LaneSection::GetOffsetBetweenLanes(int lane_id1, int lane_id2, double s) const
{
    double laneCenter1 = GetCenterOffset(s, lane_id1) * SIGN(lane_id1);
    double laneCenter2 = GetCenterOffset(s, lane_id2) * SIGN(lane_id2);
    return (laneCenter2 - laneCenter1);
}

OSIPoints& LaneSection::GetRefLineOSIPoints()
{
    return osi_points_ref_line_;
}

// Offset from closest left road mark to current position
RoadMarkInfo Lane::GetRoadMarkInfoByS(id_t track_id, int lane_id, double s) const
{
    Road*             road = Position::GetOpenDrive()->GetRoadById(track_id);
    LaneSection*      lsec;
    Lane*             lane;
    LaneRoadMark*     lane_roadMark;
    LaneRoadMarkType* lane_roadMarkType;
    RoadMarkInfo      rm_info = {IDX_UNDEFINED, IDX_UNDEFINED};
    idx_t             lsec_idx;

    if (road == nullptr)
    {
        LOG_ERROR("GetRoadMarkInfoByS: No road {}", track_id);
        lsec_idx = IDX_UNDEFINED;
    }
    else
    {
        lsec_idx = road->GetLaneSectionIdxByS(s);
        lsec     = road->GetLaneSectionByIdx(lsec_idx);
        if (lsec == nullptr)
        {
            LOG_ERROR("GetRoadMarkInfoByS: No lane section at s {:.2f}", s);
        }
        else
        {
            double lsec_end;
            if (lsec_idx == road->GetNumberOfLaneSections() - 1)
            {
                lsec_end = road->GetLength();
            }
            else
            {
                lsec_end = road->GetLaneSectionByIdx(lsec_idx + 1)->GetS();
            }

            lane = lsec->GetLaneById(lane_id);
            if (lane == nullptr)
            {
                LOG_ERROR("GetRoadMarkInfoByS: No lane with id {}", lane_id);
            }
            else
            {
                unsigned int number_of_roadmarks = lane->GetNumberOfRoadMarks();
                if (number_of_roadmarks > 0)
                {
                    for (unsigned int m = 0; m < number_of_roadmarks; m++)
                    {
                        lane_roadMark     = lane->GetLaneRoadMarkByIdx(m);
                        double s_roadmark = lsec->GetS() + lane_roadMark->GetSOffset();
                        double s_end_roadmark;
                        if (m == number_of_roadmarks - 1)
                        {
                            s_end_roadmark = lsec_end;
                        }
                        else
                        {
                            s_end_roadmark = lane->GetLaneRoadMarkByIdx(m + 1)->GetSOffset();
                        }

                        // Check the existence of "type" keyword under roadmark
                        if (lane_roadMark->GetNumberOfRoadMarkTypes() > 0)
                        {
                            lane_roadMarkType                    = lane_roadMark->GetLaneRoadMarkTypeByIdx(0);
                            unsigned int number_of_roadmarklines = lane_roadMarkType->GetNumberOfRoadMarkTypeLines();

                            // Looping through each roadmarkline under roadmark
                            for (unsigned int n = 0; n < number_of_roadmarklines; n++)
                            {
                                double                s_end_roadmarkline    = 0.0;
                                double                s_roadmarkline        = 0.0;
                                LaneRoadMarkTypeLine* lane_roadMarkTypeLine = lane_roadMarkType->GetLaneRoadMarkTypeLineByIdx(n);
                                if (lane_roadMarkTypeLine == nullptr)
                                {
                                    LOG_ERROR("GetRoadMarkInfoByS Failed to retrieve roadmark line {}", n);
                                    break;
                                }
                                else
                                {
                                    s_roadmarkline = s_roadmark + lane_roadMarkTypeLine->GetSOffset();

                                    if (n == number_of_roadmarklines - 1)
                                    {
                                        s_end_roadmarkline = s_end_roadmark;
                                    }
                                    else
                                    {
                                        s_end_roadmarkline = lane_roadMarkType->GetLaneRoadMarkTypeLineByIdx(n + 1)->GetSOffset();
                                    }
                                }

                                if (s >= s_roadmarkline && s < s_end_roadmarkline)
                                {
                                    rm_info.roadmark_idx_     = m;
                                    rm_info.roadmarkline_idx_ = n;
                                    break;  // done
                                }
                            }
                        }
                        else
                        {
                            rm_info.roadmarkline_idx_ = 0;
                            if (s >= s_roadmark && s < s_end_roadmark)
                            {
                                rm_info.roadmark_idx_ = m;
                                break;  // done
                            }
                        }
                    }
                }
            }
        }
    }
    return rm_info;
}

RoadLink::RoadLink(LinkType type, pugi::xml_node node)
{
    string element_type        = node.attribute("elementType").value();
    string contact_point_type  = "";
    type_                      = type;
    std::string element_id_str = node.attribute("elementId").value();

    if (node.attribute("contactPoint") != NULL)
    {
        contact_point_type = node.attribute("contactPoint").value();
    }

    if (element_type == "road")
    {
        element_id_ = Position::GetOpenDrive()->LookupRoadIdFromStr(element_id_str);

        element_type_ = ELEMENT_TYPE_ROAD;
        if (contact_point_type == "start")
        {
            contact_point_type_ = CONTACT_POINT_START;
        }
        else if (contact_point_type == "end")
        {
            contact_point_type_ = CONTACT_POINT_END;
        }
        else if (contact_point_type.empty())
        {
            LOG_ERROR("Missing contact point type");
        }
        else
        {
            LOG_ERROR("Unsupported contact point type: {}", contact_point_type);
            contact_point_type_ = CONTACT_POINT_UNDEFINED;
        }
    }
    else if (element_type == "junction")
    {
        element_id_         = Position::GetOpenDrive()->LookupJunctionIdFromStr(element_id_str);
        element_type_       = ELEMENT_TYPE_JUNCTION;
        contact_point_type_ = CONTACT_POINT_JUNCTION;
    }
    else if (element_type.empty())
    {
        LOG_ERROR("Missing element type");
    }
    else
    {
        LOG_ERROR("Unsupported element type: {}", element_type);
        element_type_ = ELEMENT_TYPE_UNKNOWN;
    }
}

bool RoadLink::operator==(const RoadLink& rhs) const
{
    return (rhs.type_ == type_ && rhs.element_type_ == element_type_ && rhs.element_id_ == element_id_ &&
            rhs.contact_point_type_ == contact_point_type_);
}

void RoadLink::Print() const
{
    cout << "RoadLink type: " << type_ << " id: " << element_id_ << " element type: " << element_type_
         << " contact point type: " << contact_point_type_ << endl;
}

Road::~Road()
{
    for (auto& t : type_)
    {
        delete t.second;
    }
    type_.clear();
    for (size_t i = 0; i < geometry_.size(); i++)
    {
        delete (geometry_[i]);
    }
    geometry_.clear();
    for (size_t i = 0; i < elevation_profile_.size(); i++)
    {
        delete (elevation_profile_[i]);
    }
    elevation_profile_.clear();
    for (size_t i = 0; i < super_elevation_profile_.size(); i++)
    {
        delete (super_elevation_profile_[i]);
    }
    super_elevation_profile_.clear();

    for (size_t i = 0; i < link_.size(); i++)
    {
        delete (link_[i]);
    }
    link_.clear();
    for (size_t i = 0; i < lane_section_.size(); i++)
    {
        delete (lane_section_[i]);
    }
    lane_section_.clear();
    for (size_t i = 0; i < lane_offset_.size(); i++)
    {
        delete (lane_offset_[i]);
    }
    lane_offset_.clear();
    for (size_t i = 0; i < signal_.size(); i++)
    {
        delete (signal_[i]);
    }
    signal_.clear();
    for (size_t i = 0; i < object_.size(); i++)
    {
        delete (object_[i]);
    }
    object_.clear();
    for (size_t i = 0; i < tunnel_.size(); i++)
    {
        delete (tunnel_[i]);
    }
    tunnel_.clear();
}

void Road::Print() const
{
    LOG_INFO("Road id: {} length: {:.2f}", id_, GetLength());
    cout << "Geometries:" << endl;

    for (size_t i = 0; i < geometry_.size(); i++)
    {
        cout << "Geometry type: " << geometry_[i]->GetType() << endl;
    }

    for (size_t i = 0; i < link_.size(); i++)
    {
        link_[i]->Print();
    }

    for (size_t i = 0; i < lane_section_.size(); i++)
    {
        lane_section_[i]->Print();
    }

    for (size_t i = 0; i < lane_offset_.size(); i++)
    {
        lane_offset_[i]->Print();
    }
}

void Road::AddLine(Line* line)
{
    geometry_.push_back(static_cast<Geometry*>(line));
}

void Road::AddArc(Arc* arc)
{
    geometry_.push_back(static_cast<Geometry*>(arc));
}

void Road::AddSpiral(Spiral* spiral)
{
    geometry_.push_back(static_cast<Geometry*>(spiral));
}

void Road::AddPoly3(Poly3* poly3)
{
    geometry_.push_back(static_cast<Geometry*>(poly3));
}

void Road::AddParamPoly3(ParamPoly3* param_poly3)
{
    geometry_.push_back(static_cast<Geometry*>(param_poly3));
}

void Road::AddElevation(Elevation* elevation)
{
    // Adjust last elevation length
    if (elevation_profile_.size() > 0)
    {
        Elevation* e_previous = elevation_profile_.back();
        e_previous->SetLength(elevation->GetS() - e_previous->GetS());
    }
    elevation->SetLength(length_ - elevation->GetS());

    elevation_profile_.push_back(elevation);
}

void Road::AddSuperElevation(Elevation* super_elevation)
{
    // Adjust last super elevation length
    if (super_elevation_profile_.size() > 0)
    {
        Elevation* e_previous = super_elevation_profile_.back();
        e_previous->SetLength(super_elevation->GetS() - e_previous->GetS());
    }
    super_elevation->SetLength(length_ - super_elevation->GetS());

    super_elevation_profile_.push_back(super_elevation);
}

Elevation* Road::GetElevation(idx_t idx) const
{
    if (idx >= elevation_profile_.size())
    {
        return nullptr;
    }

    return elevation_profile_[idx];
}

Elevation* Road::GetSuperElevation(idx_t idx) const
{
    if (idx >= super_elevation_profile_.size())
    {
        return nullptr;
    }

    return super_elevation_profile_[idx];
}

void Road::AddSignal(Signal* signal)
{
    // Adjust signal length
    if (signal_.size() > 0)
    {
        Signal* sig_previous = signal_.back();
        sig_previous->SetLength(signal->GetS() - sig_previous->GetS());
    }
    signal->SetLength(length_ - signal->GetS());

    LOG_DEBUG("Add signal[{}]: \"{}\" type {} subtype {} to road {}",
              signal_.size(),
              signal->GetName(),
              signal->GetType(),
              signal->GetSubType(),
              GetId());
    signal_.push_back(signal);
}

unsigned int Road::GetNumberOfSignals() const
{
    return static_cast<unsigned int>(signal_.size());
}

Signal* Road::GetSignal(idx_t idx) const
{
    if (idx >= signal_.size())
    {
        return nullptr;
    }

    return signal_[idx];
}

void Road::AddObject(RMObject* object)
{
    object_.push_back(object);
}

void Road::AddTunnel(Tunnel* tunnel)
{
    tunnel_.push_back(tunnel);
}

RMObject* Road::GetRoadObject(idx_t idx) const
{
    if (idx >= object_.size())
    {
        return nullptr;
    }

    return object_[idx];
}

OutlineCornerRoad::OutlineCornerRoad(id_t   roadId,
                                     double s,
                                     double t,
                                     double dz,
                                     double height,
                                     double center_s,
                                     double center_t,
                                     double center_heading)
    : roadId_(roadId),
      s_(s),
      t_(t),
      dz_(dz),
      height_(height),
      center_s_(center_s),
      center_t_(center_t),
      center_heading_(center_heading)
{
}

void OutlineCornerRoad::GetPos(double& x, double& y, double& z)
{
    roadmanager::Position pos;
    pos.SetTrackPos(roadId_, s_, t_);
    x = pos.GetX();
    y = pos.GetY();
    z = pos.GetZ() + dz_;
}

void OutlineCornerRoad::GetPosLocal(double& x, double& y, double& z)
{
    roadmanager::Position pref;
    pref.SetTrackPos(roadId_, center_s_, center_t_);
    roadmanager::Position point;
    point.SetTrackPos(roadId_, s_, t_);

    Global2LocalCoordinates(point.GetX(), point.GetY(), pref.GetX(), pref.GetY(), -(center_heading_ + pref.GetH()), x, y);

    z = pref.GetZ() + dz_;
}

OutlineCornerLocal::OutlineCornerLocal(id_t roadId, double s, double t, double u, double v, double zLocal, double height, double heading)
    : roadId_(roadId),
      s_(s),
      t_(t),
      u_(u),
      v_(v),
      zLocal_(zLocal),
      height_(height),
      heading_(heading)
{
}

void OutlineCornerLocal::GetPos(double& x, double& y, double& z)
{
    roadmanager::Position pref;
    pref.SetTrackPosMode(roadId_,
                         s_,
                         t_,
                         roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_REL | roadmanager::Position::PosMode::P_REL |
                             roadmanager::Position::PosMode::R_REL);
    double total_heading = GetAngleSum(pref.GetH(), heading_);
    double u2, v2;
    RotateVec2D(u_, v_, total_heading, u2, v2);

    x = pref.GetX() + u2;
    y = pref.GetY() + v2;
    z = pref.GetZ() + zLocal_;
}

void OutlineCornerLocal::GetPosLocal(double& x, double& y, double& z)
{
    x = u_;
    y = v_;
    z = heading_;
}

roadmanager::RMObject::RMObject(double             s,
                                double             t,
                                id_t               id,
                                const std::string& name,
                                Orientation        orientation,
                                double             z_offset,
                                ObjectType         type,
                                const std::string& subtype,
                                double             length,
                                double             height,
                                double             width,
                                double             heading,
                                double             pitch,
                                double             roll,
                                double             x,
                                double             y,
                                double             z,
                                double             h)
    : RoadObject(x, y, z, h),
      name_(name),
      type_(type),
      subtype_(subtype),
      id_(id),
      s_(s),
      t_(t),
      z_offset_(z_offset),
      orientation_(orientation),
      length_(length),
      height_(height),
      width_(width),
      heading_(heading),
      pitch_(pitch),
      roll_(roll)
{
    // Give object a unique global id (for OSI)
    SetGlobalId();

    // set defautl color based on object type
    // Set color based on object type
    if (type_ == ObjectType::BUILDING || type_ == ObjectType::BARRIER)
    {
        color_[0] = 0.6;
        color_[1] = 0.6;
        color_[2] = 0.6;
        color_[3] = 1.0;
    }
    else if (type_ == ObjectType::OBSTACLE)
    {
        color_[0] = 0.5;
        color_[1] = 0.3;
        color_[2] = 0.3;
        color_[3] = 1.0;
    }
    else if (type_ == ObjectType::TREE || type_ == ObjectType::VEGETATION)
    {
        color_[0] = 0.22;
        color_[1] = 0.32;
        color_[2] = 0.22;
        color_[3] = 1.0;
    }
    else if (type_ == ObjectType::TRAFFICISLAND)
    {
        color_[0] = 0.61f;
        color_[1] = 0.61f;
        color_[2] = 0.61f;
        color_[3] = 1.0f;
    }
    else
    {
        color_[0] = 0.4;
        color_[1] = 0.4;
        color_[2] = 0.4;
        color_[3] = 1.0;
    }
}

std::string RMObject::Type2Str(RMObject::ObjectType type)
{
    unsigned int t = static_cast<unsigned int>(type);
    if (t < sizeof(object_type_str) / sizeof(char*))
    {
        return object_type_str[t];
    }
    else
    {
        LOG_ERROR("Unsupported object type: {}", t);
    }

    return "";
}

RMObject::ObjectType RMObject::Str2Type(const std::string& type)
{
    int n_types = static_cast<int>(sizeof(object_type_str) / sizeof(char*));

    for (int i = 0; i < n_types; i++)
    {
        if (type == object_type_str[i])
        {
            return static_cast<ObjectType>(i);
        }
    }

    LOG_ERROR("Unsupported object type: {} - interpret as NONE", type);

    return RMObject::ObjectType::NONE;
}

void RMObject::SetColorFromHexString(const std::string& color)
{
    if (color.length() == 7 && color[0] == '#')
    {
        // Convert hex string to RGBA values
        unsigned int      r, g, b;
        std::stringstream ss;
        ss << std::hex << color.substr(1, 2);
        ss >> r;
        ss.clear();
        ss.str("");
        ss << std::hex << color.substr(3, 2);
        ss >> g;
        ss.clear();
        ss.str("");
        ss << std::hex << color.substr(5, 2);
        ss >> b;
        // Normalize to [0, 1] range
        color_[0] = static_cast<double>(r) / 255.0;
        color_[1] = static_cast<double>(g) / 255.0;
        color_[2] = static_cast<double>(b) / 255.0;
        color_[3] = 1.0;  // Set alpha to fully opaque
    }
    else
    {
        LOG_ERROR("Invalid hex color string: {}", color);
    }
}

double Road::GetLaneOffset(double s) const
{
    return GetLaneOffset(s, LAYER_PERMANENT);
}

double Road::GetLaneOffset(double s, Layer preferred_layer) const
{
    if (lane_offset_.size() == 0)
    {
        return 0;
    }

    LaneOffset* active_lane_offset = nullptr;

    for (auto* lane_offset : lane_offset_)
    {
        if (lane_offset->GetLayer() != preferred_layer)
        {
            continue;
        }

        if (lane_offset->GetS() - s > SMALL_NUMBER)
        {
            continue;
        }

        if (active_lane_offset == nullptr || lane_offset->GetS() > active_lane_offset->GetS())
        {
            active_lane_offset = lane_offset;
        }
    }

    return active_lane_offset != nullptr ? active_lane_offset->GetLaneOffset(s) : 0;
}

double Road::GetLaneOffsetPrim(double s) const
{
    return GetLaneOffsetPrim(s, LAYER_PERMANENT);
}

double Road::GetLaneOffsetPrim(double s, Layer preferred_layer) const
{
    if (lane_offset_.size() == 0)
    {
        return 0;
    }

    LaneOffset* active_lane_offset = nullptr;

    for (auto* lane_offset : lane_offset_)
    {
        if (lane_offset->GetLayer() != preferred_layer)
        {
            continue;
        }

        if (lane_offset->GetS() - s > SMALL_NUMBER)
        {
            continue;
        }

        if (active_lane_offset == nullptr || lane_offset->GetS() > active_lane_offset->GetS())
        {
            active_lane_offset = lane_offset;
        }
    }

    return active_lane_offset != nullptr ? active_lane_offset->GetLaneOffsetPrim(s) : 0;
}

unsigned int Road::GetNumberOfLanes(double s) const
{
    LaneSection* lsec = GetLaneSectionByS(s);

    if (lsec)
    {
        return (lsec->GetNumberOfLanes());
    }

    return 0;
}

unsigned int Road::GetNumberOfDrivingLanes(double s) const
{
    LaneSection* lsec = GetLaneSectionByS(s);

    if (lsec)
    {
        return (lsec->GetNumberOfDrivingLanes());
    }

    return 0;
}

Lane* Road::GetDrivingLaneByIdx(double s, idx_t idx) const
{
    unsigned int count = 0;

    LaneSection* ls = GetLaneSectionByS(s);

    for (unsigned int i = 0; i < ls->GetNumberOfLanes(); i++)
    {
        if (ls->GetLaneByIdx(i)->IsDriving())
        {
            if (count++ == idx)
            {
                return ls->GetLaneByIdx(i);
            }
        }
    }

    return 0;
}

Lane* Road::GetDrivingLaneSideByIdx(double s, int side, idx_t idx) const
{
    unsigned int count = 0;

    LaneSection* ls = GetLaneSectionByS(s);

    for (unsigned int i = 0; i < ls->GetNumberOfLanes(); i++)
    {
        Lane* lane = ls->GetLaneByIdx(i);
        if (lane->IsDriving() && SIGN(lane->GetId()) == side)
        {
            if (count++ == idx)
            {
                return lane;
            }
        }
    }

    return 0;
}

Lane* Road::GetDrivingLaneById(double s, int id) const
{
    LaneSection* ls   = GetLaneSectionByS(s);
    Lane*        lane = ls->GetLaneById(id);
    if (lane && lane->IsDriving())
    {
        return lane;
    }

    return 0;
}

unsigned int Road::GetNumberOfDrivingLanesSide(double s, int side) const
{
    unsigned int i;

    for (i = 0; i < GetNumberOfLaneSections() - 1; i++)
    {
        if (s < lane_section_[i + 1]->GetS())
        {
            break;
        }
    }

    return (lane_section_[i]->GetNumberOfDrivingLanesSide(side));
}

int Road::GetConnectedLaneIdAtS(int lane_id, double s_start, double s_target) const
{
    int connected_lane_id = 0;

    if (s_target < 0 - SMALL_NUMBER)
    {
        // -1 indicates end of road
        s_target = GetLength();
    }

    if (s_start < 0 - SMALL_NUMBER)
    {
        // -1 indicates end of road
        s_start = GetLength();
    }

    // Find lane ID at start/end of the road
    idx_t lsec_idx = GetLaneSectionIdxByS(s_start);
    if (lsec_idx != IDX_UNDEFINED)
    {
        LaneSection* lsec = GetLaneSectionByIdx(lsec_idx);
        if (lsec != nullptr)
        {
            int    lane_id_tmp = lane_id;
            double s           = s_start;
            if (s_target > s_start - SMALL_NUMBER)
            {
                for (unsigned int j = lsec_idx; lane_id_tmp != 0 && j < GetNumberOfLaneSections() - 1 && s < s_target; j++)
                {
                    // find connecting lane id
                    lsec        = GetLaneSectionByIdx(j);
                    lane_id_tmp = lsec->GetConnectingLaneId(lane_id_tmp, LinkType::SUCCESSOR);
                    s           = lsec->GetS();
                }
            }
            else
            {
                for (unsigned int j = lsec_idx; lane_id_tmp != 0 && j > 0 && s > s_target; j--)
                {
                    // find connecting lane id
                    lsec        = GetLaneSectionByIdx(j);
                    lane_id_tmp = lsec->GetConnectingLaneId(lane_id_tmp, LinkType::PREDECESSOR);
                    s           = lsec->GetS();
                }
            }
            connected_lane_id = lane_id_tmp;
        }
        else
        {
            return 0;
        }
    }
    else
    {
        return 0;
    }

    return connected_lane_id;
}

bool Road::IsDirectlyConnected(const Road* road, LinkType link_type, ContactPointType* contact_point, int fromLaneId) const
{
    if (road == nullptr)
    {
        return false;
    }

    RoadLink* link = GetLink(link_type);
    if (link == nullptr)
    {
        return false;  // lacking successor
    }

    if (link->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_ROAD)
    {
        if (link->GetElementId() == road->GetId())
        {
            if (contact_point != nullptr)
            {
                *contact_point = link->GetContactPointType();
            }
            return true;
        }
    }
    else if (link->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_JUNCTION)
    {
        // Check all connections
        Junction* junction = Position::GetOpenDrive()->GetJunctionById(link->GetElementId());
        for (unsigned int i = 0; junction != nullptr && i < junction->GetNumberOfConnections(); i++)
        {
            Connection* connection = junction->GetConnectionByIdx(i);
            if (connection->GetIncomingRoad() == this && connection->GetConnectingRoad() == road)
            {
                if (contact_point != nullptr)
                {
                    *contact_point = connection->GetContactPoint();
                }
                // need to calculate contact point for non direct junctions?

                if (fromLaneId != 0)
                {
                    for (unsigned int j = 0; j < connection->GetNumberOfLaneLinks(); j++)
                    {
                        if (connection->GetLaneLink(j)->from_ == fromLaneId)
                        {
                            return true;
                        }
                    }
                }
                else
                {
                    return true;
                }
            }
        }
    }

    return false;
}

bool Road::IsSuccessor(const Road* road, ContactPointType* contact_point, int fromLaneId) const
{
    return IsDirectlyConnected(road, LinkType::SUCCESSOR, contact_point, fromLaneId) != 0;
}

bool Road::IsPredecessor(const Road* road, ContactPointType* contact_point, int fromLaneId) const
{
    return IsDirectlyConnected(road, LinkType::PREDECESSOR, contact_point, fromLaneId) != 0;
}

bool Road::IsDirectlyConnected(const Road* road, double* heading_change, int fromLaneId) const
{
    ContactPointType contact_point = ContactPointType::CONTACT_POINT_UNDEFINED;
    LinkType         link_type     = LinkType::SUCCESSOR;

    // Unspecified link, check both ends
    if (!IsSuccessor(road, &contact_point, fromLaneId))
    {
        link_type = LinkType::PREDECESSOR;
        if (!IsPredecessor(road, &contact_point, fromLaneId))
        {
            return false;
        }
    }

    if (contact_point != ContactPointType::CONTACT_POINT_START && contact_point != ContactPointType::CONTACT_POINT_END)
    {
        LOG_ERROR("Unexpected contact type {} between roads {} and {}", contact_point, GetId(), road->GetId());
        return true;
    }

    if (heading_change != nullptr && GetNumberOfGeometries() > 0 && road->GetNumberOfGeometries() > 0)
    {
        // Reference line heading (direction of increasing s) at start or end of a road
        auto ref_heading = [](const Road* r, bool at_end)
        {
            const Geometry* geom = at_end ? r->GetGeometry(r->GetNumberOfGeometries() - 1) : r->GetGeometry(0);
            double          x = 0.0, y = 0.0, h = geom->GetHdg();
            if (at_end)
            {
                geom->EvaluateDS(geom->GetLength(), &x, &y, &h);
            }
            return h;
        };

        // Direction of travel when leaving current road at the linked end
        const bool   leaving_at_end = link_type == LinkType::SUCCESSOR;
        const double h_in           = ref_heading(this, leaving_at_end) + (leaving_at_end ? 0.0 : M_PI);

        // Direction of travel along the connected road, entered at the contact point
        const bool entered_at_start = contact_point == ContactPointType::CONTACT_POINT_START;

        // For a junction connecting road use the exit end, for plain road links compare at the contact point
        const bool   use_far_end = road->GetJunction() != ID_UNDEFINED;
        const bool   sample_end  = (entered_at_start == use_far_end);
        const double h_out       = ref_heading(road, sample_end) + (entered_at_start ? 0.0 : M_PI);

        *heading_change = fabs(GetAngleDifference(h_out, h_in));
    }

    return true;
}

double Road::GetWidth(double s, int side, int laneTypeMask) const
{
    double       offset0 = 0;
    double       offset1 = 0;
    unsigned int i       = 0;

    for (; i < GetNumberOfLaneSections() - 1; i++)
    {
        if (s < lane_section_[i + 1]->GetS())
        {
            break;
        }
    }

    if (i < GetNumberOfLaneSections())
    {
        LaneSection* lsec = lane_section_[i];
        // Since the lanes are sorted from left to right,
        // side == +1 means first lane and side == -1 means last lane
        int index;
        if (side > 0)
        {
            index = 0;
        }
        else
        {
            if (lsec->GetNumberOfLanes() > 0)
            {
                index = static_cast<int>(lsec->GetNumberOfLanes()) - 1;
            }
            else
            {
                index = 0;
            }
        }

        int lane_id = lsec->GetLaneIdByIdx(static_cast<unsigned int>(index));
        int step    = side > 0 ? +1 : -1;

        // Find outmost lane matching requested lane type
        while (lane_id != 0 && !(lsec->GetLaneByIdx(static_cast<unsigned int>(index))->GetLaneType() & laneTypeMask))
        {
            lane_id = lsec->GetLaneIdByIdx(static_cast<unsigned int>(index += step));
        }
        offset0 = fabs(lsec->GetOuterOffset(s, lane_id));

        if (side == 0)
        {
            // offset0 holds rightmost offset, now find outmost lane on left side of centerlane
            index   = 0;
            lane_id = lsec->GetLaneIdByIdx(static_cast<unsigned int>(index));

            while (lane_id != 0 && !(lsec->GetLaneByIdx(static_cast<unsigned int>(index))->GetLaneType() & laneTypeMask))
            {
                lane_id = lsec->GetLaneIdByIdx(static_cast<unsigned int>(index += 1));
            }
            offset1 = fabs(lsec->GetOuterOffset(s, lane_id));
        }
    }

    return offset0 + offset1;
}

void Road::AddLaneOffset(LaneOffset* lane_offset)
{
    auto previous_lane_offset =
        std::find_if(lane_offset_.rbegin(),
                     lane_offset_.rend(),
                     [lane_offset](const LaneOffset* existing_lane_offset) { return existing_lane_offset->GetLayer() == lane_offset->GetLayer(); });

    if (previous_lane_offset != lane_offset_.rend())
    {
        (*previous_lane_offset)->SetLength(lane_offset->GetS() - (*previous_lane_offset)->GetS());
    }
    else if (lane_offset->GetS() > SMALL_NUMBER)
    {
        // first lane offset entry for this layer does not start from 0, pad with a zero offset up to that point
        LaneOffset* initial_lane_offset = new LaneOffset(0.0, 0.0, 0.0, 0.0, 0.0, lane_offset->GetLayer());
        initial_lane_offset->SetLength(lane_offset->GetS());
        lane_offset_.push_back(initial_lane_offset);
    }
    lane_offset->SetLength(length_ - lane_offset->GetS());

    lane_offset_.push_back(lane_offset);
}

double Road::GetCenterOffset(double s, int lane_id) const
{
    // First find out what lane section
    LaneSection* lane_section = GetLaneSectionByS(s);
    if (lane_section != nullptr)
    {
        return lane_section->GetCenterOffset(s, lane_id);
    }

    LOG_ERROR("Lane section not found for road id {} s: {}", GetId(), s);

    return 0.0;
}

double Road::GetCenterOffset(double s, int lane_id, Layer preferred_layer) const
{
    // First find out what lane section, preferring the specified layer
    idx_t        lane_section_idx = GetLaneSectionIdxByS(s, preferred_layer);
    LaneSection* lane_section     = GetLaneSectionByIdx(lane_section_idx);
    if (lane_section != nullptr)
    {
        return lane_section->GetCenterOffset(s, lane_id);
    }

    LOG_ERROR("Lane section not found for road id {} s: {} layer: {}", GetId(), s, (preferred_layer == LAYER_TEMPORARY) ? "temporary" : "permanent");

    return 0.0;
}

const std::map<double, Road::RoadTypeEntry*>& Road::GetRoadType() const
{
    return type_;
}

RoadLink* Road::GetLink(LinkType type) const
{
    for (size_t i = 0; i < link_.size(); i++)
    {
        if (link_[i]->GetType() == type)
        {
            return link_[i];
        }
    }
    return 0;  // Link of requested type is missing
}

void Road::AddLaneSection(LaneSection* lane_section)
{
    // Adjust last lane section length only if it doesn't have an explicit length
    if (lane_section_.size() > 0)
    {
        LaneSection* ls_previous       = lane_section_.back();
        double       current_length    = ls_previous->GetLength();
        double       calculated_length = lane_section->GetS() - ls_previous->GetS();

        if (current_length <= SMALL_NUMBER)  // No explicit length set, use SMALL_NUMBER instead of 0.0
        {
            ls_previous->SetLength(MIN(calculated_length, GetLength() - ls_previous->GetS()));
        }
        else  // Explicit length was set, use minimum to avoid overflow
        {
            ls_previous->SetLength(MIN(current_length, MIN(calculated_length, GetLength() - ls_previous->GetS())));
        }
    }

    // Set initial length for new lane section if not explicitly set
    if (lane_section->GetLength() <= SMALL_NUMBER)  // Use SMALL_NUMBER instead of 0.0
    {
        lane_section->SetLength(GetLength() - lane_section->GetS());
    }

    lane_section_.push_back(lane_section);

    if (lane_section->GetLayer() == LAYER_PERMANENT)
    {
        last_permanent_lane_section_idx_ = static_cast<idx_t>(lane_section_.size() - 1);
    }
    else if (lane_section->GetLayer() == LAYER_TEMPORARY)
    {
        last_temporary_lane_section_idx_ = static_cast<idx_t>(lane_section_.size() - 1);
    }
}

void Road::CalculateLaneSectionLengths()
{
    if (lane_section_.empty())
    {
        return;
    }

    std::sort(lane_section_.begin(),
              lane_section_.end(),
              [](const LaneSection* lhs, const LaneSection* rhs)
              {
                  if (lhs->GetLayer() != rhs->GetLayer())
                  {
                      return lhs->GetLayer() < rhs->GetLayer();
                  }
                  return lhs->GetS() < rhs->GetS();
              });

    LOG_DEBUG("CalculateLaneSectionLengths: Road {} has {} lane sections, road length = {:.2f}", GetId(), lane_section_.size(), GetLength());

    // Find the last section for each layer to ensure proper extension to road end
    last_permanent_lane_section_idx_ = IDX_UNDEFINED;
    last_temporary_lane_section_idx_ = IDX_UNDEFINED;

    for (size_t i = 0; i < lane_section_.size(); i++)
    {
        if (lane_section_[i]->GetLayer() == LAYER_PERMANENT)
        {
            last_permanent_lane_section_idx_ = static_cast<idx_t>(i);
        }
        else if (lane_section_[i]->GetLayer() == LAYER_TEMPORARY)
        {
            last_temporary_lane_section_idx_ = static_cast<idx_t>(i);
        }
    }

    // Recalculate length for each lane section
    for (size_t i = 0; i < lane_section_.size(); i++)
    {
        LaneSection* lane_section   = lane_section_[i];
        double       current_length = lane_section->GetLength();
        double       calculated_length;
        bool         is_last_in_layer = false;

        // Check if this is the last section of its layer
        if ((lane_section->GetLayer() == LAYER_PERMANENT && static_cast<idx_t>(i) == last_permanent_lane_section_idx_) ||
            (lane_section->GetLayer() == LAYER_TEMPORARY && static_cast<idx_t>(i) == last_temporary_lane_section_idx_))
        {
            is_last_in_layer = true;
        }

        if (is_last_in_layer)
        {
            // Last lane section of its layer: length is from section start to road end
            calculated_length = GetLength() - lane_section->GetS();
        }
        else
        {
            // Other lane sections: find the next section in the same layer or road end
            calculated_length = GetLength() - lane_section->GetS();  // default to road end

            for (size_t j = i + 1; j < lane_section_.size(); j++)
            {
                if (lane_section_[j]->GetLayer() == lane_section->GetLayer() && lane_section_[j]->GetS() > lane_section->GetS())
                {
                    calculated_length = lane_section_[j]->GetS() - lane_section->GetS();
                    break;
                }
            }
        }

        // Ensure calculated length is non-negative and doesn't exceed remaining road length
        calculated_length = MAX(0.0, MIN(calculated_length, GetLength() - lane_section->GetS()));

        // Handle explicit length vs calculated length
        double final_length;
        if (current_length > SMALL_NUMBER && !is_last_in_layer)  // Not the last section of its layer
        {
            // Use the minimum between explicit length and calculated length
            final_length = MIN(current_length, calculated_length);
            LOG_DEBUG("Lane section {}: s={:.2f}, explicit_length={:.2f}, calculated_length={:.2f}, final_length={:.2f} (using minimum), layer={}",
                      i,
                      lane_section->GetS(),
                      current_length,
                      calculated_length,
                      final_length,
                      (lane_section->GetLayer() == LAYER_TEMPORARY) ? "temp" : "perm");
        }
        else if (is_last_in_layer)
        {
            // Last section of its layer - use calculated length to reach road end, unless explicit length is shorter
            if (current_length > SMALL_NUMBER)
            {
                final_length = MIN(current_length, calculated_length);
                LOG_DEBUG(
                    "Lane section {} (LAST in layer): s={:.2f}, explicit_length={:.2f}, calculated_length={:.2f}, final_length={:.2f} (min of explicit/calculated), layer={}",
                    i,
                    lane_section->GetS(),
                    current_length,
                    calculated_length,
                    final_length,
                    (lane_section->GetLayer() == LAYER_TEMPORARY) ? "temp" : "perm");
            }
            else
            {
                final_length = calculated_length;
                LOG_DEBUG("Lane section {} (LAST in layer): s={:.2f}, calculated_length={:.2f}, final_length={:.2f} (forced to road end), layer={}",
                          i,
                          lane_section->GetS(),
                          calculated_length,
                          final_length,
                          (lane_section->GetLayer() == LAYER_TEMPORARY) ? "temp" : "perm");
            }
        }
        else
        {
            // No explicit length set - use calculated length
            final_length = calculated_length;
            LOG_DEBUG("Lane section {}: s={:.2f}, calculated_length={:.2f}, final_length={:.2f} (no explicit length), layer={}",
                      i,
                      lane_section->GetS(),
                      calculated_length,
                      final_length,
                      (lane_section->GetLayer() == LAYER_TEMPORARY) ? "temp" : "perm");
        }

        lane_section->SetLength(final_length);
    }
}

bool Road::GetZAndPitchByS(double s, double* z_centerline, double* z_prim, double* z_primPrim, double* pitch, idx_t* index) const
{
    if (GetNumberOfElevations() > 0)
    {
        if (*index >= GetNumberOfElevations())
        {
            *index = 0;
        }
        Elevation* elevation = GetElevation(*index);
        if (elevation == NULL)
        {
            LOG_ERROR("Elevation error NULL, nelev: {} elev_idx: {}", GetNumberOfElevations(), *index);
            return false;
        }

        if (s > elevation->GetS() + elevation->GetLength() - SMALL_NUMBER)
        {
            while (s > elevation->GetS() + elevation->GetLength() - SMALL_NUMBER && *index < GetNumberOfElevations() - 1)
            {
                // Move to next elevation section
                elevation = GetElevation(++*index);
            }
        }
        else if (s < elevation->GetS())
        {
            while (s < elevation->GetS() && *index > 0)
            {
                // Move to previous elevation section
                elevation = GetElevation(--*index);
            }
        }

        if (elevation)
        {
            double p      = s - elevation->GetS();
            *z_centerline = elevation->poly3_.Evaluate(p);
            *z_prim       = elevation->poly3_.EvaluatePrim(p);
            *z_primPrim   = elevation->poly3_.EvaluatePrimPrim(p);
            *pitch        = -atan(elevation->poly3_.EvaluatePrim(p));
            return true;
        }
    }

    *z_centerline = 0.0;
    *z_prim       = 0.0;
    *z_primPrim   = 0.0;
    *pitch        = 0.0;

    return false;
}

bool Road::UpdateRollByS(double s, double* roadSuperElevationPrim, double* roll, idx_t* index) const
{
    if (GetNumberOfSuperElevations() > 0)
    {
        if (*index >= GetNumberOfSuperElevations())
        {
            *index = 0;
        }
        Elevation* super_elevation = GetSuperElevation(*index);
        if (super_elevation == NULL)
        {
            LOG_ERROR("Superelevation error NULL, nelev: {} elev_idx: {}", GetNumberOfSuperElevations(), *index);
            return false;
        }

        if (s > super_elevation->GetS() + super_elevation->GetLength())
        {
            while (s > super_elevation->GetS() + super_elevation->GetLength() && *index < GetNumberOfSuperElevations() - 1)
            {
                // Move to next elevation section
                super_elevation = GetSuperElevation(++*index);
            }
        }
        else if (s < super_elevation->GetS())
        {
            while (s < super_elevation->GetS() && *index > 0)
            {
                // Move to previous elevation section
                super_elevation = GetSuperElevation(--*index);
            }
        }

        if (super_elevation)
        {
            double ds               = s - super_elevation->GetS();
            *roll                   = super_elevation->poly3_.Evaluate(ds);
            *roadSuperElevationPrim = super_elevation->poly3_.EvaluatePrim(ds);
            return true;
        }
    }
    else
    {
        *roll = 0.0;
    }

    return false;
}

idx_t OpenDrive::FindRoadIdxById(id_t id) const
{
    if (roads_sorted_)
    {
        auto road_it = std::lower_bound(road_.begin(), road_.end(), id, [](const Road* road, id_t target_id) { return road->GetId() < target_id; });

        if (road_it != road_.end() && (*road_it)->GetId() == id)
        {
            return static_cast<idx_t>(road_it - road_.begin());
        }
        return IDX_UNDEFINED;
    }

    for (idx_t i = 0; i < static_cast<idx_t>(road_.size()); i++)
    {
        if (road_[i]->GetId() == id)
        {
            return i;
        }
    }
    return IDX_UNDEFINED;
}

Road* OpenDrive::GetRoadById(id_t id) const
{
    idx_t road_idx = FindRoadIdxById(id);
    return road_idx == IDX_UNDEFINED ? nullptr : road_[road_idx];
}

Road* OpenDrive::GetRoadByIdx(idx_t idx) const
{
    return idx < road_.size() ? road_[idx] : nullptr;
}

Road* roadmanager::OpenDrive::GetRoadByIdStr(const std::string& id_str) const
{
    std::vector<Road*>::const_iterator itr = std::find_if(road_.begin(), road_.end(), [&id_str](Road* r) { return r->GetIdStr() == id_str; });
    if (itr != road_.end())
    {
        return *itr;
    }
    return nullptr;
}

Junction* roadmanager::OpenDrive::GetJunctionByIdStr(const std::string& id_str) const
{
    std::vector<Junction*>::const_iterator itr =
        std::find_if(junction_.begin(), junction_.end(), [&id_str](Junction* j) { return j->GetIdStr() == id_str; });
    if (itr != junction_.end())
    {
        return *itr;
    }
    return nullptr;
}

Geometry* OpenDrive::GetGeometryByIdx(idx_t road_idx, idx_t geom_idx) const
{
    if (road_idx < road_.size())
    {
        return road_[road_idx]->GetGeometry(geom_idx);
    }
    else
    {
        return nullptr;
    }
}

Junction* OpenDrive::GetJunctionById(id_t id) const
{
    for (size_t i = 0; i < junction_.size(); i++)
    {
        if (junction_[i]->GetId() == id)
        {
            return junction_[i];
        }
    }
    return nullptr;
}

Junction* OpenDrive::GetJunctionByIdx(idx_t idx) const
{
    if (idx < junction_.size())
    {
        return junction_[idx];
    }
    else
    {
        LOG_ERROR("GetJunctionByIdx error (idx {}, njunctions {})", idx, junction_.size());
        return nullptr;
    }
}

OpenDrive::OpenDrive(const char* filename) : speed_unit_(SpeedUnit::UNDEFINED)
{
    if (!LoadOpenDriveFile(filename))
    {
        throw std::invalid_argument(std::string("Failed to load OpenDrive file: ") + filename);
    }
}

Controller* OpenDrive::GetControllerByIdx(idx_t index)
{
    if (index < controller_.size())
    {
        return &controller_[index];
    }

    return 0;
}

Controller* OpenDrive::GetControllerById(id_t id)
{
    // look for this controller in global list
    for (unsigned int i = 0; i < GetNumberOfControllers(); i++)
    {
        if (id == GetControllerByIdx(i)->GetId())
        {
            return GetControllerByIdx(i);
        }
    }

    return nullptr;
}

std::string ReadAttribute(pugi::xml_node node, const std::string& attribute_name, bool required)
{
    if (!strcmp(attribute_name.c_str(), ""))
    {
        if (required)
        {
            LOG_WARN("Warning: Required but empty attribute");
        }
        return "";
    }

    pugi::xml_attribute attr;

    if ((attr = node.attribute(attribute_name.c_str())))
    {
        return attr.value();
    }
    else
    {
        if (required)
        {
            LOG_WARN("Warning: missing required attribute: {} -> {}", node.name(), attribute_name);
        }
    }

    return "";
}

void OpenDrive::Clear(bool reuse_odr)
{
    if (reuse_odr)
    {
        ResetDynamicSignals();
        SetGlobalIdCounter(GetGlobalIdCounterAfterLoad());
        return;
    }
#ifdef _USE_PROJ
    proj_destroy(static_cast<PJ*>(geo_to_cartesian_));
    proj_destroy(static_cast<PJ*>(cartesian_to_geo_));
    proj_context_destroy(static_cast<PJ_CONTEXT*>(proj_context_));
#endif
    geo_to_cartesian_ = nullptr;
    cartesian_to_geo_ = nullptr;
    proj_context_     = nullptr;

    ResetGlobalIdCounter();
    global_id_counter_after_load_ = 0;

    road_ids_.clear();
    junction_ids_.clear();
    dynamic_signals_.clear();

    for (Road* road : road_)
    {
        delete road;
    }
    road_.clear();
    roads_sorted_ = true;

    for (size_t i = 0; i < junction_.size(); i++)
    {
        delete junction_[i];
    }
    junction_.clear();

    SetSpeedUnit(SpeedUnit::UNDEFINED);

    geo_offset_.hdg_                = 0.0;
    geo_offset_.orig_geooffset_str_ = "";
    geo_offset_.x_                  = 0.0;
    geo_offset_.y_                  = 0.0;
    geo_offset_.z_                  = 0.0;

    friction_.Reset();
}

bool OpenDrive::ParseOpenDriveXML(const pugi::xml_document& doc)
{
    pugi::xml_node node = doc.child("OpenDRIVE");
    if (node == NULL)
    {
        LOG_ERROR("Invalid OpenDRIVE file, can't find OpenDRIVE element");
        return false;
    }

    // Initialize GeoRef and GeoOffset structure
    geo_ref_ = {std::numeric_limits<double>::quiet_NaN(),
                "",
                std::numeric_limits<double>::quiet_NaN(),
                "",
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                "",
                "",
                "",
                "",
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(),
                "",
                "",
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<int>::quiet_NaN(),
                ""};

    pugi::xml_node header_node = node.child("header");
    if (node != NULL)
    {
        versionMajor_ = strtoi(header_node.attribute("revMajor").value());
        versionMinor_ = strtoi(header_node.attribute("revMinor").value());

        for (pugi::xml_node child : header_node.children())
        {
            if (std::strcmp(child.name(), "geoReference") == 0)
            {
                // Get the string to parse, geoReference tag is just a string with the data separated by spaces and each attribute start with a +
                // character
                std::string geo_ref_str = header_node.child_value("geoReference");
                ParseGeoLocalization(geo_ref_str);
            }
            else if (std::strcmp(child.name(), "offset") == 0)
            {
                geo_offset_.x_   = child.attribute("x").as_double();
                geo_offset_.y_   = child.attribute("y").as_double();
                geo_offset_.z_   = child.attribute("z").as_double();
                geo_offset_.hdg_ = child.attribute("hdg").as_double();

                std::ostringstream offset_stream;
                offset_stream << "offset x=" << child.attribute("x").value() << " "
                              << "y=" << child.attribute("y").value() << " "
                              << "z=" << child.attribute("z").value() << " "
                              << "hdg=" << child.attribute("hdg").value();

                geo_offset_.orig_geooffset_str_ = offset_stream.str();
            }
        }
    }

    signal_regulations_.clear();
    signal_bulb_layouts_.clear();
    for (pugi::xml_node regulation : node.child("defaultRegulations").children("signalRegulations"))
    {
        std::string type        = regulation.attribute("type").value();
        std::string subtype     = regulation.attribute("subType").value();
        std::string key         = Signal::GetCombinedTypeSubtypeValueStr(type, subtype, "");
        auto&       indications = signal_regulations_[key];

        std::vector<TrafficLight::BulbDefinition> bulbs;
        for (pugi::xml_node bulb : regulation.child("signalHead").children("signalBulb"))
        {
            TrafficLight::BulbDefinition definition;
            definition.index        = static_cast<size_t>(bulb.attribute("index").as_uint());
            definition.v            = bulb.attribute("v").as_double();
            definition.z            = bulb.attribute("z").as_double();
            definition.width        = bulb.attribute("width").as_double();
            definition.height       = bulb.attribute("height").as_double();
            definition.type         = bulb.attribute("type").value();
            definition.has_geometry = true;
            bulbs.push_back(definition);
        }
        bool has_signal_head = !bulbs.empty();
        if (has_signal_head)
        {
            signal_bulb_layouts_[key] = bulbs;
        }

        auto   type_info  = traffic_light_type_map.find(key);
        size_t lamp_count = has_signal_head ? bulbs.size() : type_info == traffic_light_type_map.end() ? 0 : type_info->second.nr_lamps;
        if (lamp_count == 0)
        {
            size_t highest_index   = 0;
            bool   has_active_bulb = false;
            for (pugi::xml_node indication : regulation.child("signalIndications").children("signalIndication"))
            {
                for (pugi::xml_node bulb : indication.children("activeBulb"))
                {
                    highest_index   = std::max(highest_index, static_cast<size_t>(bulb.attribute("index").as_uint()));
                    has_active_bulb = true;
                }
            }
            if (has_active_bulb)
            {
                lamp_count = highest_index + 1;
            }
        }
        if (lamp_count == 0)
        {
            LOG_ERROR_AND_QUIT("Signal regulation '{}' has no signal bulbs or active bulb indices", key);
        }
        else if (!has_signal_head && type_info == traffic_light_type_map.end())
        {
            auto& fallback_bulbs = signal_bulb_layouts_[key];
            fallback_bulbs.resize(lamp_count);
            for (size_t i = 0; i < lamp_count; ++i)
            {
                fallback_bulbs[i].index = i;
            }
        }

        for (pugi::xml_node indication : regulation.child("signalIndications").children("signalIndication"))
        {
            std::string              name = indication.attribute("name").value();
            std::vector<std::string> state(lamp_count, "off");
            for (pugi::xml_node bulb : indication.children("activeBulb"))
            {
                size_t index = static_cast<size_t>(bulb.attribute("index").as_uint());
                if (index >= lamp_count)
                {
                    LOG_ERROR_AND_QUIT("Signal indication '{}' has out-of-range bulb index {}", name, index);
                }
                double duty_cycle = bulb.attribute("dutyCycle").as_double(1.0);
                double frequency  = bulb.attribute("frequency").as_double(0.0);
                state[index]      = frequency > 0.0 && duty_cycle < 1.0 ? "flashing" : "on";
            }

            std::string value;
            for (const std::string& bulb_state : state)
            {
                if (!value.empty())
                {
                    value += ';';
                }
                value += bulb_state;
            }
            indications[name] = value;
        }
    }

    EstablishUniqueIds(node, "road", road_ids_);
    EstablishUniqueIds(node, "junction", junction_ids_);

    for (pugi::xml_node road_node : node.children("road"))
    {
        std::string rname   = road_node.attribute("name").value();
        std::string rid_str = road_node.attribute("id").value();

        double roadlength  = atof(road_node.attribute("length").value());
        id_t   junction_id = ID_UNDEFINED;
        if (!road_node.attribute("junction").empty())
        {
            junction_id = LookupJunctionIdFromStr(road_node.attribute("junction").value());
            if (junction_id == ID_UNDEFINED && strcmp(road_node.attribute("junction").value(), "-1"))
            {
                LOG_WARN("Junction {} not found for road {}", road_node.attribute("junction").value(), rid_str);
            }
        }
        Road::RoadRule rrule = Road::RoadRule::RIGHT_HAND_TRAFFIC;  // right hand traffic is default

        if (!road_node.attribute("rule").empty())
        {
            std::string rule_str = road_node.attribute("rule").value();
            if (rule_str == "LHT" || rule_str == "lht")
            {
                rrule = Road::RoadRule::LEFT_HAND_TRAFFIC;
            }
        }

        Road* r = new Road(road_ids_[road_.size()].first, rid_str, rname, rrule);
        r->SetLength(roadlength);
        r->SetJunction(junction_id);

        for (pugi::xml_node type_node = road_node.child("type"); type_node; type_node = type_node.next_sibling("type"))
        {
            Road::RoadTypeEntry* r_type = new Road::RoadTypeEntry();

            std::string type = type_node.attribute("type").value();
            if (type == "unknown")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_UNKNOWN;
            }
            else if (type == "rural")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_RURAL;
            }
            else if (type == "motorway")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_MOTORWAY;
            }
            else if (type == "town")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_TOWN;
            }
            else if (type == "lowSpeed")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_LOWSPEED;
            }
            else if (type == "pedestrian")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_PEDESTRIAN;
            }
            else if (type == "bicycle")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_BICYCLE;
            }
            else if (type == "townArterial")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_TOWNARTERIAL;
            }
            else if (type == "townCollector")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_TOWNCOLLECTOR;
            }
            else if (type == "townExpressway")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_TOWNEXPRESSWAY;
            }
            else if (type == "townLocal")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_TOWNLOCAL;
            }
            else if (type == "townPlayStreet")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_TOWNPLAYSTREET;
            }
            else if (type == "townPrivate")
            {
                r_type->road_type_ = Road::RoadType::ROADTYPE_TOWNPRIVATE;
            }
            else
            {
                LOG_WARN("Unsupported road type: {} - setting default (unknown)", type);
                r_type->road_type_ = Road::RoadType::ROADTYPE_UNKNOWN;
            }
            // Lägg in lite mer 1.8

            double road_type_s_ = atof(type_node.attribute("s").value());

            // Check for optional speed record
            r_type->unit_        = SpeedUnit::MS;  // default
            pugi::xml_node speed = type_node.child("speed");
            if (speed != NULL)
            {
                r_type->speed_   = atof(speed.attribute("max").value());
                std::string unit = speed.attribute("unit").value();
                if (unit == "km/h")
                {
                    r_type->speed_ /= 3.6;  // Convert to m/s from km/h
                    r_type->unit_ = SpeedUnit::KMH;
                }
                else if (unit == "mph")
                {
                    r_type->speed_ *= 0.44704;  // Convert to m/s from mph
                    r_type->unit_ = SpeedUnit::MPH;
                }
                else if (unit == "m/s")
                {
                    // SI unit - do nothing
                }
                else
                {
                    LOG_WARN("Unsupported speed unit: {} - set UNDEFINED", unit);
                    r_type->unit_ = SpeedUnit::UNDEFINED;
                }
            }
            if (Position::GetOpenDrive()->GetSpeedUnit() == SpeedUnit::UNDEFINED)
            {
                Position::GetOpenDrive()->SetSpeedUnit(r_type->unit_);
            }

            r->AddRoadType(road_type_s_, r_type);
        }

        pugi::xml_node link = road_node.child("link");
        if (link != NULL)
        {
            pugi::xml_node successor = link.child("successor");
            if (successor != NULL)
            {
                r->AddLink(new RoadLink(SUCCESSOR, successor));
            }

            pugi::xml_node predecessor = link.child("predecessor");
            if (predecessor != NULL)
            {
                r->AddLink(new RoadLink(PREDECESSOR, predecessor));
            }

            if (r->GetJunction() != ID_UNDEFINED)
            {
                // As connecting road it is expected to have connections in both ends
                if (successor == NULL)
                {
                    LOG_WARN("Warning: connecting road {} in junction {} lacks successor", r->GetIdStr(), r->GetJunction());
                }
                if (predecessor == NULL)
                {
                    LOG_WARN("Warning: connecting road {} in junction {} lacks predesessor", r->GetIdStr(), r->GetJunction());
                }
            }
        }

        pugi::xml_node plan_view = road_node.child("planView");
        if (plan_view != NULL)
        {
            for (pugi::xml_node geometry = plan_view.child("geometry"); geometry; geometry = geometry.next_sibling())
            {
                double s       = atof(geometry.attribute("s").value());
                double x0      = atof(geometry.attribute("x").value());
                double y0      = atof(geometry.attribute("y").value());
                double hdg0    = atof(geometry.attribute("hdg").value());
                double glength = atof(geometry.attribute("length").value());

                // tranform according to offset specification
                double x1 = x0 + geo_offset_.x_;
                double y1 = y0 + geo_offset_.y_;
                double x, y;

                RotateVec2D(x1, y1, geo_offset_.hdg_, x, y);
                double hdg = GetAngleInInterval2PI(hdg0 + geo_offset_.hdg_);

                pugi::xml_node type = geometry.last_child();
                if (type != NULL)
                {
                    // Find out the type of geometry
                    if (!strcmp(type.name(), "line"))
                    {
                        r->AddLine(new Line(s, x, y, hdg, glength));
                    }
                    else if (!strcmp(type.name(), "arc"))
                    {
                        double curvature = atof(type.attribute("curvature").value());
                        r->AddArc(new Arc(s, x, y, hdg, glength, curvature));
                    }
                    else if (!strcmp(type.name(), "spiral"))
                    {
                        double curv_start = atof(type.attribute("curvStart").value());
                        double curv_end   = atof(type.attribute("curvEnd").value());
                        r->AddSpiral(new Spiral(s, x, y, hdg, glength, curv_start, curv_end));
                    }
                    else if (!strcmp(type.name(), "poly3"))
                    {
                        double a = atof(type.attribute("a").value());
                        double b = atof(type.attribute("b").value());
                        double c = atof(type.attribute("c").value());
                        double d = atof(type.attribute("d").value());
                        r->AddPoly3(new Poly3(s, x, y, hdg, glength, a, b, c, d));
                    }
                    else if (!strcmp(type.name(), "paramPoly3"))
                    {
                        double                 aU      = atof(type.attribute("aU").value());
                        double                 bU      = atof(type.attribute("bU").value());
                        double                 cU      = atof(type.attribute("cU").value());
                        double                 dU      = atof(type.attribute("dU").value());
                        double                 aV      = atof(type.attribute("aV").value());
                        double                 bV      = atof(type.attribute("bV").value());
                        double                 cV      = atof(type.attribute("cV").value());
                        double                 dV      = atof(type.attribute("dV").value());
                        ParamPoly3::PRangeType p_range = ParamPoly3::P_RANGE_NORMALIZED;

                        pugi::xml_attribute attr = type.attribute("pRange");
                        if (attr && !strcmp(attr.value(), "arcLength"))
                        {
                            p_range = ParamPoly3::P_RANGE_ARC_LENGTH;
                        }

                        ParamPoly3* pp3 = new ParamPoly3(s, x, y, hdg, glength, aU, bU, cU, dU, aV, bV, cV, dV, p_range);
                        if (pp3 != NULL)
                        {
                            r->AddParamPoly3(pp3);
                        }
                        else
                        {
                            LOG_ERROR("ParamPoly3: Major error");
                        }
                    }
                    else
                    {
                        cout << "Unknown geometry type: " << type.name() << endl;
                    }
                }
                else
                {
                    cout << "Type == NULL" << endl;
                }
            }

            if (r->GetLength() > SMALL_NUMBER && r->GetNumberOfGeometries() > 0)
            {
                Geometry* geom = r->GetGeometry(r->GetNumberOfGeometries() - 1);
                if (fabs(r->GetLength() - (geom->GetS() + geom->GetLength())) > MAX_ROAD_LEN_ERROR)
                {
                    LOG_ERROR("Last geometry of road {} does not end at road end (s={:.2f} vs road length {:.2f})",
                              r->GetId(),
                              geom->GetS() + geom->GetLength(),
                              r->GetLength());
                }
            }
        }

        pugi::xml_node elevation_profile = road_node.child("elevationProfile");
        if (elevation_profile != NULL)
        {
            for (pugi::xml_node elevation = elevation_profile.child("elevation"); elevation; elevation = elevation.next_sibling())
            {
                double s = atof(elevation.attribute("s").value());
                double a = atof(elevation.attribute("a").value());
                double b = atof(elevation.attribute("b").value());
                double c = atof(elevation.attribute("c").value());
                double d = atof(elevation.attribute("d").value());

                Elevation* ep = new Elevation(s, a + geo_offset_.z_, b, c, d);
                if (ep != NULL)
                {
                    r->AddElevation(ep);
                }
                else
                {
                    LOG_ERROR("Elevation: Major error");
                }
            }
        }

        pugi::xml_node super_elevation_profile = road_node.child("lateralProfile");
        if (super_elevation_profile != NULL)
        {
            for (pugi::xml_node super_elevation = super_elevation_profile.child("superelevation"); super_elevation;
                 super_elevation                = super_elevation.next_sibling("superelevation"))
            {
                double s = atof(super_elevation.attribute("s").value());
                double a = atof(super_elevation.attribute("a").value());
                double b = atof(super_elevation.attribute("b").value());
                double c = atof(super_elevation.attribute("c").value());
                double d = atof(super_elevation.attribute("d").value());

                Elevation* ep = new Elevation(s, a, b, c, d);
                if (ep != NULL)
                {
                    r->AddSuperElevation(ep);
                }
                else
                {
                    LOG_ERROR("SuperElevation: Major error");
                }
            }
        }

        // Parse lanes - handle multiple lanes elements with different layer attributes
        for (pugi::xml_node lanes : road_node.children("lanes"))
        {
            Layer layer = LAYER_PERMANENT;  // Default to permanent

            // Check for layer attribute
            if (!lanes.attribute("layer").empty())
            {
                std::string layer_str = lanes.attribute("layer").value();
                if (layer_str == "temporary")
                {
                    layer = LAYER_TEMPORARY;
                }
                else if (layer_str == "permanent")
                {
                    layer = LAYER_PERMANENT;
                }
                else
                {
                    LOG_WARN("Unknown layer '{}' for road {}, defaulting to permanent", layer_str, r->GetIdStr());
                    layer = LAYER_PERMANENT;
                }
            }

            for (pugi::xml_node_iterator child = lanes.children().begin(); child != lanes.children().end(); child++)
            {
                if (!strcmp(child->name(), "laneOffset"))
                {
                    double s = atof(child->attribute("s").value());
                    double a = atof(child->attribute("a").value());
                    double b = atof(child->attribute("b").value());
                    double c = atof(child->attribute("c").value());
                    double d = atof(child->attribute("d").value());
                    r->AddLaneOffset(new LaneOffset(s, a, b, c, d, layer));
                }
                else if (!strcmp(child->name(), "laneSection"))
                {
                    double s = atof(child->attribute("s").value());
                    if (s > r->GetLength())
                    {
                        LOG_INFO("Truncating lane section {} of road {} at s={:.2f} (road length)",
                                 r->GetNumberOfLaneSections(),
                                 r->GetIdStr(),
                                 r->GetLength());
                        s = r->GetLength();
                    }
                    LaneSection* lane_section = new LaneSection(s, layer);

                    // Check for explicit length attribute with validation
                    if (!child->attribute("length").empty())
                    {
                        double explicit_length = atof(child->attribute("length").value());
                        // Only use explicit length if it's positive and reasonable
                        if (explicit_length > 0.0 && explicit_length <= r->GetLength())
                        {
                            lane_section->SetLength(explicit_length);
                            LOG_DEBUG("Lane section at s={:.2f} has explicit length={:.2f}", s, explicit_length);
                        }
                        else
                        {
                            LOG_WARN("Ignoring invalid explicit length {:.2f} for lane section at s={:.2f}", explicit_length, s);
                        }
                    }

                    r->AddLaneSection(lane_section);

                    for (pugi::xml_node_iterator child2 = child->children().begin(); child2 != child->children().end(); child2++)
                    {
                        // check for expected lane sides: left, right, center
                        if (strcmp(child2->name(), "left") != 0 && strcmp(child2->name(), "right") != 0 && strcmp(child2->name(), "center") != 0)
                        {
                            if (!strcmp(child2->name(), "userData"))
                            {
                                LOG_DEBUG("Lane side userData not supported");
                                continue;
                            }
                            else
                            {
                                LOG_ERROR("Unexpected lane side: {}", child2->name());
                                continue;
                            }
                        }

                        for (pugi::xml_node_iterator lane_node = child2->children().begin(); lane_node != child2->children().end(); lane_node++)
                        {
                            if (strcmp(lane_node->name(), "lane"))
                            {
                                LOG_ERROR("Unexpected element: {}, expected \"lane\"", lane_node->name());
                                continue;
                            }

                            int lane_id = atoi(lane_node->attribute("id").value());

                            Lane::LaneType lane_type = Lane::LANE_TYPE_NONE;
                            if (lane_id != 0 && lane_node->attribute("type") == 0)
                            {
                                LOG_ERROR("Lane type error");
                            }

                            std::string lane_type_str = lane_node->attribute("type").value();
                            if (lane_type_str == "none")
                            {
                                lane_type = Lane::LANE_TYPE_NONE;
                            }
                            else if (lane_type_str == "driving")
                            {
                                lane_type = Lane::LANE_TYPE_DRIVING;
                            }
                            else if (lane_type_str == "stop")
                            {
                                lane_type = Lane::LANE_TYPE_STOP;
                            }
                            else if (lane_type_str == "shoulder")
                            {
                                lane_type = Lane::LANE_TYPE_SHOULDER;
                            }
                            else if (lane_type_str == "biking")
                            {
                                lane_type = Lane::LANE_TYPE_BIKING;
                            }
                            else if (lane_type_str == "sidewalk")
                            {
                                lane_type = Lane::LANE_TYPE_SIDEWALK;
                            }
                            else if (lane_type_str == "border")
                            {
                                lane_type = Lane::LANE_TYPE_BORDER;
                            }
                            else if (lane_type_str == "restricted")
                            {
                                lane_type = Lane::LANE_TYPE_RESTRICTED;
                            }
                            else if (lane_type_str == "parking")
                            {
                                lane_type = Lane::LANE_TYPE_PARKING;
                            }
                            else if (lane_type_str == "bidirectional")
                            {
                                lane_type = Lane::LANE_TYPE_BIDIRECTIONAL;
                            }
                            else if (lane_type_str == "median")
                            {
                                lane_type = Lane::LANE_TYPE_MEDIAN;
                            }
                            else if (lane_type_str == "special1")
                            {
                                lane_type = Lane::LANE_TYPE_SPECIAL1;
                            }
                            else if (lane_type_str == "special2")
                            {
                                lane_type = Lane::LANE_TYPE_SPECIAL2;
                            }
                            else if (lane_type_str == "special3")
                            {
                                lane_type = Lane::LANE_TYPE_SPECIAL3;
                            }
                            else if (lane_type_str == "roadWorks")
                            {
                                lane_type = Lane::LANE_TYPE_ROADWORKS;
                            }
                            else if (lane_type_str == "tram")
                            {
                                lane_type = Lane::LANE_TYPE_TRAM;
                            }
                            else if (lane_type_str == "rail")
                            {
                                lane_type = Lane::LANE_TYPE_RAIL;
                            }
                            else if (lane_type_str == "entry" || lane_type_str == "mwyEntry")
                            {
                                lane_type = Lane::LANE_TYPE_ENTRY;
                            }
                            else if (lane_type_str == "exit" || lane_type_str == "mwyExit")
                            {
                                lane_type = Lane::LANE_TYPE_EXIT;
                            }
                            else if (lane_type_str == "offRamp")
                            {
                                lane_type = Lane::LANE_TYPE_OFF_RAMP;
                            }
                            else if (lane_type_str == "onRamp")
                            {
                                lane_type = Lane::LANE_TYPE_ON_RAMP;
                            }
                            else if (lane_type_str == "curb")
                            {
                                lane_type = Lane::LANE_TYPE_CURB;
                            }
                            else if (lane_type_str == "connectingRamp")
                            {
                                lane_type = Lane::LANE_TYPE_CONNECTING_RAMP;
                            }
                            else if (lane_type_str == "bus")
                            {
                                lane_type = Lane::LANE_TYPE_BUS;
                            }
                            else if (lane_type_str == "HOV")
                            {
                                lane_type = Lane::LANE_TYPE_HOV;
                            }
                            else if (lane_id != 0)
                            {
                                LOG_ERROR("unknown lane type: {} (road id={})", lane_type_str, r->GetId());
                            }

                            // If lane ID == 0, make sure it's not a driving lane
                            if (lane_id == 0 && lane_type == Lane::LANE_TYPE_DRIVING)
                            {
                                lane_type = Lane::LANE_TYPE_NONE;
                            }

                            Lane* lane = new Lane(lane_id, lane_type);
                            if (lane == NULL)
                            {
                                LOG_ERROR("Error: creating lane");
                                return false;
                            }
                            lane_section->AddLane(lane);

                            // Link
                            pugi::xml_node lane_link = lane_node->child("link");
                            if (lane_link != NULL)
                            {
                                for (pugi::xml_node successor = lane_link.child("successor"); successor;
                                     successor                = successor.next_sibling("successor"))
                                {
                                    Layer link_layer = LAYER_PERMANENT;
                                    if (!successor.attribute("layer").empty())
                                    {
                                        std::string link_layer_str = successor.attribute("layer").value();
                                        if (link_layer_str == "temporary")
                                        {
                                            link_layer = LAYER_TEMPORARY;
                                        }
                                        else if (link_layer_str == "permanent")
                                        {
                                            link_layer = LAYER_PERMANENT;
                                        }
                                    }
                                    lane->AddLink(new LaneLink(SUCCESSOR, atoi(successor.attribute("id").value()), link_layer));
                                }
                                for (pugi::xml_node predecessor = lane_link.child("predecessor"); predecessor;
                                     predecessor                = predecessor.next_sibling("predecessor"))
                                {
                                    Layer link_layer = LAYER_PERMANENT;
                                    if (!predecessor.attribute("layer").empty())
                                    {
                                        std::string link_layer_str = predecessor.attribute("layer").value();
                                        if (link_layer_str == "temporary")
                                        {
                                            link_layer = LAYER_TEMPORARY;
                                        }
                                        else if (link_layer_str == "permanent")
                                        {
                                            link_layer = LAYER_PERMANENT;
                                        }
                                    }
                                    lane->AddLink(new LaneLink(PREDECESSOR, atoi(predecessor.attribute("id").value()), link_layer));
                                }
                            }

                            // Width
                            for (pugi::xml_node width = lane_node->child("width"); width; width = width.next_sibling("width"))
                            {
                                double s_offset = atof(width.attribute("sOffset").value());
                                double a        = atof(width.attribute("a").value());
                                double b        = atof(width.attribute("b").value());
                                double c        = atof(width.attribute("c").value());
                                double d        = atof(width.attribute("d").value());
                                lane->AddLaneWidth(new LaneWidth(s_offset, a, b, c, d));
                            }

                            // Height
                            for (pugi::xml_node height = lane_node->child("height"); height; height = height.next_sibling("height"))
                            {
                                double s_offset = atof(height.attribute("sOffset").value());
                                double inner    = atof(height.attribute("inner").value());
                                double outer    = atof(height.attribute("outer").value());
                                lane->AddLaneHeight({s_offset, inner, outer});
                            }

                            // roadMark
                            for (pugi::xml_node roadMark = lane_node->child("roadMark"); roadMark; roadMark = roadMark.next_sibling("roadMark"))
                            {
                                // s_offset
                                double s_offset = atof(roadMark.attribute("sOffset").value());
                                if (s_offset > r->GetLength() - SMALL_NUMBER)
                                {
                                    LOG_ERROR("Roadmark sOffset {:.2f} beyond road length {:.2f}, ignoring roadmark", s_offset, r->GetLength());
                                    continue;
                                }
                                else if (s_offset < 0.0)
                                {
                                    LOG_ERROR("Roadmark sOffset {:.2f} < 0, truncating to 0.0", s_offset);
                                    s_offset = 0.0;
                                }

                                double roadMark_fade = CLAMP(atof(ReadUserData(roadMark, "fade", "0.0")), 0.0, 1.0);

                                // type
                                LaneRoadMark::RoadMarkType roadMark_type = LaneRoadMark::NONE_TYPE;
                                if (roadMark.attribute("type") == 0 || !strcmp(roadMark.attribute("type").value(), ""))
                                {
                                    LOG_ERROR("Lane road mark type error");
                                }
                                if (!strcmp(roadMark.attribute("type").value(), "none"))
                                {
                                    roadMark_type = LaneRoadMark::NONE_TYPE;
                                }
                                else if (!strcmp(roadMark.attribute("type").value(), "solid"))
                                {
                                    roadMark_type = LaneRoadMark::SOLID;
                                }
                                else if (!strcmp(roadMark.attribute("type").value(), "broken"))
                                {
                                    roadMark_type = LaneRoadMark::BROKEN;
                                }
                                else if (!strcmp(roadMark.attribute("type").value(), "solid solid"))
                                {
                                    roadMark_type = LaneRoadMark::SOLID_SOLID;
                                }
                                else if (!strcmp(roadMark.attribute("type").value(), "solid broken"))
                                {
                                    roadMark_type = LaneRoadMark::SOLID_BROKEN;
                                }
                                else if (!strcmp(roadMark.attribute("type").value(), "broken solid"))
                                {
                                    roadMark_type = LaneRoadMark::BROKEN_SOLID;
                                }
                                else if (!strcmp(roadMark.attribute("type").value(), "broken broken"))
                                {
                                    roadMark_type = LaneRoadMark::BROKEN_BROKEN;
                                }
                                else if (!strcmp(roadMark.attribute("type").value(), "botts dots"))
                                {
                                    roadMark_type = LaneRoadMark::BOTTS_DOTS;
                                }
                                else if (!strcmp(roadMark.attribute("type").value(), "grass"))
                                {
                                    roadMark_type = LaneRoadMark::GRASS;
                                }
                                else if (!strcmp(roadMark.attribute("type").value(), "curb"))
                                {
                                    roadMark_type = LaneRoadMark::CURB;
                                }
                                else if (!strcmp(roadMark.attribute("type").value(), "edge"))
                                {
                                    roadMark_type = LaneRoadMark::EDGE;
                                }
                                else
                                {
                                    LOG_ERROR("unknown lane road mark type: {} (road id={})", roadMark.attribute("type").value(), r->GetId());
                                }

                                // weight - consider it optional with default value = STANDARD
                                LaneRoadMark::RoadMarkWeight roadMark_weight = LaneRoadMark::STANDARD;
                                if (!roadMark.attribute("weight").empty() && strcmp(roadMark.attribute("weight").value(), ""))
                                {
                                    if (!strcmp(roadMark.attribute("weight").value(), "standard"))
                                    {
                                        roadMark_weight = LaneRoadMark::STANDARD;
                                    }
                                    else if (!strcmp(roadMark.attribute("weight").value(), "bold"))
                                    {
                                        roadMark_weight = LaneRoadMark::BOLD;
                                    }
                                    else
                                    {
                                        LOG_ERROR("unknown lane road mark weight: {} (road id={}) setting to standard",
                                                  roadMark.attribute("type").value(),
                                                  r->GetId());
                                        roadMark_weight = LaneRoadMark::STANDARD;
                                    }
                                }

                                // color - consider it optional with default value = STANDARD_COLOR
                                RoadMarkColor roadMark_color = LaneRoadMark::ParseColor(roadMark);
                                if (GetVersionMajor() == 1 && GetVersionMinor() > 4 && roadMark_color == RoadMarkColor::UNDEFINED)
                                {
                                    LOG_WARN("Missing lane road mark color: {} (road id={}), set to standard (white)",
                                             LaneRoadMark::RoadMarkColor2Str(roadMark_color),
                                             r->GetId());
                                    roadMark_color = RoadMarkColor::STANDARD;
                                }

                                // material
                                LaneRoadMark::RoadMarkMaterial roadMark_material = LaneRoadMark::STANDARD_MATERIAL;

                                // optional laneChange
                                LaneRoadMark::RoadMarkLaneChange roadMark_laneChange = LaneRoadMark::NONE_LANECHANGE;
                                if (!roadMark.attribute("laneChange").empty())
                                {
                                    if (!strcmp(roadMark.attribute("laneChange").value(), ""))
                                    {
                                        LOG_ERROR("Lane roadmark lanechange error");
                                    }
                                    else
                                    {
                                        if (!strcmp(roadMark.attribute("laneChange").value(), "none"))
                                        {
                                            roadMark_laneChange = LaneRoadMark::NONE_LANECHANGE;
                                        }
                                        else if (!strcmp(roadMark.attribute("laneChange").value(), "increase"))
                                        {
                                            roadMark_laneChange = LaneRoadMark::INCREASE;
                                        }
                                        else if (!strcmp(roadMark.attribute("laneChange").value(), "decrease"))
                                        {
                                            roadMark_laneChange = LaneRoadMark::DECREASE;
                                        }
                                        else if (!strcmp(roadMark.attribute("laneChange").value(), "both"))
                                        {
                                            roadMark_laneChange = LaneRoadMark::BOTH;
                                        }
                                        else
                                        {
                                            LOG_ERROR("unknown lane road mark lane change: {} (road id={})",
                                                      roadMark.attribute("laneChange").value(),
                                                      r->GetId());
                                        }
                                    }
                                }

                                double roadMark_width;
                                if (roadMark.attribute("width").empty())
                                {
                                    if (roadMark_type == LaneRoadMark::NONE_TYPE || roadMark_type == LaneRoadMark::EDGE)
                                    {
                                        roadMark_width = 0.0;  // no visible roadmark
                                    }
                                    else
                                    {
                                        roadMark_width = (roadMark_weight == LaneRoadMark::BOLD) ? ROADMARK_WIDTH_BOLD : ROADMARK_WIDTH_STANDARD;
                                    }
                                }
                                else
                                {
                                    roadMark_width = atof(roadMark.attribute("width").value());
                                }

                                double        roadMark_height = atof(roadMark.attribute("height").value());
                                LaneRoadMark* lane_roadMark   = new LaneRoadMark(s_offset,
                                                                               roadMark_type,
                                                                               roadMark_weight,
                                                                               roadMark_color,
                                                                               roadMark_material,
                                                                               roadMark_laneChange,
                                                                               roadMark_width,
                                                                               roadMark_height,
                                                                               roadMark_fade);
                                // sub_type
                                LaneRoadMarkType* lane_roadMarkType = 0;
                                pugi::xml_node    sub_type          = roadMark.child("type");
                                bool              skip              = sub_type != nullptr;  // track whether valid line definitions exists
                                if (sub_type != nullptr)
                                {
                                    std::string sub_type_name  = sub_type.attribute("name").value();
                                    double      sub_type_width = atof(sub_type.attribute("width").value());
                                    lane_roadMarkType          = new LaneRoadMarkType(sub_type_name, sub_type_width);

                                    for (pugi::xml_node line = sub_type.child("line"); line; line = line.next_sibling("line"))
                                    {
                                        double llength    = atof(line.attribute("length").value());
                                        double space      = atof(line.attribute("space").value());
                                        double t_offset   = atof(line.attribute("tOffset").value());
                                        double s_offset_l = atof(line.attribute("sOffset").value());

                                        if (s_offset_l > r->GetLength() - SMALL_NUMBER)
                                        {
                                            LOG_ERROR(
                                                "Roadmark line sOffset {:.2f} beyond road length {:.2f}, ignoring roadmark line for lane {} road {}",
                                                s_offset_l,
                                                r->GetLength(),
                                                lane->GetId(),
                                                r->GetId());
                                            continue;
                                        }
                                        else if (s_offset_l < 0.0)
                                        {
                                            LOG_ERROR("Roadmark line sOffset {:.2f} < 0, truncating to 0.0", s_offset_l);
                                            s_offset_l = 0.0;
                                        }

                                        if (!line.attribute("color").empty())
                                        {
                                            RoadMarkColor tmp_color = LaneRoadMark::ParseColor(line);
                                            if (tmp_color != RoadMarkColor::UNDEFINED)
                                            {
                                                roadMark_color = tmp_color;  // supersedes the setting in <RoadMark> element (available from odr v1.5)
                                            }
                                        }

                                        // rule (optional)
                                        LaneRoadMarkTypeLine::RoadMarkTypeLineRule rule = LaneRoadMarkTypeLine::NONE;
                                        if (!line.attribute("rule").empty() && strcmp(line.attribute("rule").value(), ""))
                                        {
                                            if (!strcmp(line.attribute("rule").value(), "none"))
                                            {
                                                rule = LaneRoadMarkTypeLine::NONE;
                                            }
                                            else if (!strcmp(line.attribute("rule").value(), "caution"))
                                            {
                                                rule = LaneRoadMarkTypeLine::CAUTION;
                                            }
                                            else if (!strcmp(line.attribute("rule").value(), "no passing"))
                                            {
                                                rule = LaneRoadMarkTypeLine::NO_PASSING;
                                            }
                                            else
                                            {
                                                LOG_ERROR("unknown lane road mark type line rule: {} (road id={})",
                                                          line.attribute("rule").value(),
                                                          r->GetId());
                                            }
                                        }

                                        double width = atof(line.attribute("width").value());

                                        LaneRoadMarkTypeLine* lane_roadMarkTypeLine =
                                            new LaneRoadMarkTypeLine(llength, space, t_offset, s_offset_l, rule, width, roadMark_color);

                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>(lane_roadMarkTypeLine));

                                        skip = false;  // at least one line added
                                    }

                                    if (lane_roadMarkType->GetNumberOfRoadMarkTypeLines() > 0)
                                    {
                                        lane_roadMark->AddType(std::shared_ptr<LaneRoadMarkType>{lane_roadMarkType});
                                    }
                                }

                                // explicit lines
                                pugi::xml_node sub_explicit = roadMark.child("explicit");
                                if (sub_explicit)
                                {
                                    if (lane_roadMark->GetNumberOfRoadMarkTypes() == 0)
                                    {
                                        lane_roadMarkType = new LaneRoadMarkType("stand-in", roadMark_width);
                                        lane_roadMark->AddType(std::shared_ptr<LaneRoadMarkType>{lane_roadMarkType});
                                    }

                                    for (pugi::xml_node line = sub_explicit.child("line"); line; line = line.next_sibling("line"))
                                    {
                                        double llength    = atof(line.attribute("length").value());
                                        double t_offset   = atof(line.attribute("tOffset").value());
                                        double s_offset_l = atof(line.attribute("sOffset").value());
                                        double width      = atof(line.attribute("width").value());

                                        // rule (optional)
                                        LaneRoadMarkTypeLine::RoadMarkTypeLineRule rule = LaneRoadMarkTypeLine::NONE;
                                        if (!line.attribute("rule").empty() && strcmp(line.attribute("rule").value(), ""))
                                        {
                                            if (!strcmp(line.attribute("rule").value(), "none"))
                                            {
                                                rule = LaneRoadMarkTypeLine::NONE;
                                            }
                                            else if (!strcmp(line.attribute("rule").value(), "caution"))
                                            {
                                                rule = LaneRoadMarkTypeLine::CAUTION;
                                            }
                                            else if (!strcmp(line.attribute("rule").value(), "no passing"))
                                            {
                                                rule = LaneRoadMarkTypeLine::NO_PASSING;
                                            }
                                            else
                                            {
                                                LOG_ERROR("Unknown lane road mark type line rule: {} (road id={})",
                                                          line.attribute("rule").value(),
                                                          r->GetId());
                                            }
                                        }

                                        LaneRoadMarkTypeLine* lane_roadMarkTypeLine =
                                            new LaneRoadMarkTypeLine(llength, 0, t_offset, s_offset_l, rule, width, RoadMarkColor::STANDARD);

                                        lane_roadMarkTypeLine->SetRepeat(false);

                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>(lane_roadMarkTypeLine));
                                    }
                                }

                                if (lane_roadMark->GetNumberOfRoadMarkTypes() == 0 && !skip)
                                {
                                    // no type or explicit elements - create standin type according to the specified roadMark type
                                    int side = lane->GetId() < 1 ? -1 : 1;
                                    if (roadMark_type == LaneRoadMark::NONE_TYPE || roadMark_type == LaneRoadMark::EDGE)
                                    {
                                        lane_roadMarkType = new LaneRoadMarkType("stand-in", roadMark_width);
                                        lane_roadMark->AddType(std::shared_ptr<LaneRoadMarkType>{lane_roadMarkType});
                                        LaneRoadMarkTypeLine::RoadMarkTypeLineRule rule = LaneRoadMarkTypeLine::RoadMarkTypeLineRule::NONE;
                                        LaneRoadMarkTypeLine*                      lane_roadMarkTypeLine =
                                            new LaneRoadMarkTypeLine(0, 0, 0, 0, rule, roadMark_width, roadMark_color);
                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>{lane_roadMarkTypeLine});
                                    }
                                    else if (roadMark_type == LaneRoadMark::SOLID || roadMark_type == LaneRoadMark::CURB)
                                    {
                                        lane_roadMarkType = new LaneRoadMarkType("stand-in", roadMark_width);
                                        lane_roadMark->AddType(std::shared_ptr<LaneRoadMarkType>{lane_roadMarkType});
                                        LaneRoadMarkTypeLine::RoadMarkTypeLineRule rule = LaneRoadMarkTypeLine::RoadMarkTypeLineRule::NONE;
                                        LaneRoadMarkTypeLine*                      lane_roadMarkTypeLine =
                                            new LaneRoadMarkTypeLine(0, 0, 0, 0, rule, roadMark_width, roadMark_color);
                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>{lane_roadMarkTypeLine});
                                    }
                                    else if (roadMark_type == LaneRoadMark::SOLID_SOLID)
                                    {
                                        lane_roadMarkType = new LaneRoadMarkType("stand-in", roadMark_width);
                                        lane_roadMark->AddType(std::shared_ptr<LaneRoadMarkType>{lane_roadMarkType});
                                        LaneRoadMarkTypeLine::RoadMarkTypeLineRule rule = LaneRoadMarkTypeLine::RoadMarkTypeLineRule::NONE;
                                        LaneRoadMarkTypeLine*                      lane_roadMarkTypeLine =
                                            new LaneRoadMarkTypeLine(0, 0, -roadMark_width * side, 0, rule, roadMark_width, roadMark_color);
                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>{lane_roadMarkTypeLine});
                                        LaneRoadMarkTypeLine* lane_roadMarkTypeLine2 =
                                            new LaneRoadMarkTypeLine(0, 0, roadMark_width * side, 0, rule, roadMark_width, roadMark_color);
                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>{lane_roadMarkTypeLine2});
                                    }
                                    else if (roadMark_type == LaneRoadMark::BROKEN)
                                    {
                                        lane_roadMarkType = new LaneRoadMarkType("stand-in", roadMark_width);
                                        lane_roadMark->AddType(std::shared_ptr<LaneRoadMarkType>{lane_roadMarkType});
                                        LaneRoadMarkTypeLine::RoadMarkTypeLineRule rule = LaneRoadMarkTypeLine::RoadMarkTypeLineRule::NONE;
                                        LaneRoadMarkTypeLine*                      lane_roadMarkTypeLine =
                                            new LaneRoadMarkTypeLine(4, 8, 0, 0, rule, roadMark_width, roadMark_color);
                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>{lane_roadMarkTypeLine});
                                    }
                                    else if (roadMark_type == LaneRoadMark::BROKEN_BROKEN)
                                    {
                                        lane_roadMarkType = new LaneRoadMarkType("stand-in", roadMark_width);
                                        lane_roadMark->AddType(std::shared_ptr<LaneRoadMarkType>{lane_roadMarkType});
                                        LaneRoadMarkTypeLine::RoadMarkTypeLineRule rule = LaneRoadMarkTypeLine::RoadMarkTypeLineRule::NONE;
                                        LaneRoadMarkTypeLine*                      lane_roadMarkTypeLine =
                                            new LaneRoadMarkTypeLine(4, 8, -roadMark_width * side, 0, rule, roadMark_width, roadMark_color);
                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>{lane_roadMarkTypeLine});
                                        LaneRoadMarkTypeLine* lane_roadMarkTypeLine2 =
                                            new LaneRoadMarkTypeLine(4, 8, roadMark_width * side, 0, rule, roadMark_width, roadMark_color);
                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>{lane_roadMarkTypeLine2});
                                    }
                                    else if (roadMark_type == LaneRoadMark::BROKEN_SOLID)
                                    {
                                        lane_roadMarkType = new LaneRoadMarkType("stand-in", roadMark_width);
                                        lane_roadMark->AddType(std::shared_ptr<LaneRoadMarkType>{lane_roadMarkType});
                                        LaneRoadMarkTypeLine::RoadMarkTypeLineRule rule = LaneRoadMarkTypeLine::RoadMarkTypeLineRule::NONE;
                                        LaneRoadMarkTypeLine*                      lane_roadMarkTypeLine =
                                            new LaneRoadMarkTypeLine(4, 8, -roadMark_width * side, 0, rule, roadMark_width, roadMark_color);
                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>{lane_roadMarkTypeLine});
                                        LaneRoadMarkTypeLine* lane_roadMarkTypeLine2 =
                                            new LaneRoadMarkTypeLine(0, 0, roadMark_width * side, 0, rule, roadMark_width, roadMark_color);
                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>{lane_roadMarkTypeLine2});
                                    }
                                    else if (roadMark_type == LaneRoadMark::SOLID_BROKEN)
                                    {
                                        lane_roadMarkType = new LaneRoadMarkType("stand-in", roadMark_width);
                                        lane_roadMark->AddType(std::shared_ptr<LaneRoadMarkType>{lane_roadMarkType});
                                        LaneRoadMarkTypeLine::RoadMarkTypeLineRule rule = LaneRoadMarkTypeLine::RoadMarkTypeLineRule::NONE;
                                        LaneRoadMarkTypeLine*                      lane_roadMarkTypeLine =
                                            new LaneRoadMarkTypeLine(0, 0, -roadMark_width * side, 0, rule, roadMark_width, roadMark_color);
                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>{lane_roadMarkTypeLine});
                                        LaneRoadMarkTypeLine* lane_roadMarkTypeLine2 =
                                            new LaneRoadMarkTypeLine(4, 8, roadMark_width * side, 0, rule, roadMark_width, roadMark_color);
                                        lane_roadMarkType->AddLine(std::shared_ptr<LaneRoadMarkTypeLine>{lane_roadMarkTypeLine2});
                                    }
                                    else
                                    {
                                        LOG_WARN(
                                            "No road mark created for road {} lane {}. Type {} not supported. Either switch type or add a roadMark <type> element.",
                                            r->GetId(),
                                            lane_id,
                                            roadMark_type);
                                    }
                                }

                                if (lane_roadMark->GetNumberOfRoadMarkTypes() > 0)
                                {
                                    lane->AddLaneRoadMark(lane_roadMark);
                                }
                                else
                                {
                                    delete lane_roadMark;
                                }
                            }

                            // Lane material - only friction supported
                            lane->AddLaneMaterial(new Lane::Material{
                                0.0,
                                FRICTION_DEFAULT});  // Add default material, so we'll always have a material at s=0.0. Might be overwritten below.
                            for (pugi::xml_node material = lane_node->child("material"); material; material = material.next_sibling("material"))
                            {
                                Lane::Material* lane_material = new Lane::Material();
                                lane_material->s_offset       = atof(material.attribute("sOffset").value());
                                if (!material.attribute("friction").empty())
                                {
                                    lane_material->friction = atof(material.attribute("friction").value());
                                }
                                else
                                {
                                    lane_material->friction = FRICTION_DEFAULT;
                                }

                                // update global friction value used for optimization
                                Position::GetOpenDrive()->SetFriction(lane_material->friction);

                                lane->AddLaneMaterial(lane_material);
                            }
                        }
                    }
                    // Check lane indices and identify road edge

                    int last_road_lane_right_id = 0;
                    int last_road_lane_left_id  = 0;

                    int lastLaneId = 0;
                    for (unsigned int i = 0; i < lane_section->GetNumberOfLanes(); i++)
                    {
                        Lane* lane = lane_section->GetLaneByIdx(i);

                        if (i > 0 && lane->GetId() != lastLaneId - 1)
                        {
                            LOG_WARN("Warning: expected laneId {} missing of roadId {}. Found laneIds {} and {}",
                                     lastLaneId - 1,
                                     r->GetId(),
                                     lastLaneId,
                                     lane->GetId());
                        }
                        lastLaneId = lane->GetId();

                        if (lane->GetLaneType() & roadmanager::Lane::LaneType::LANE_TYPE_ANY_ROAD)
                        {
                            if (lane->GetId() < 0)
                            {
                                if (lane->GetId() < last_road_lane_right_id)
                                {
                                    last_road_lane_right_id = lane->GetId();
                                }
                            }
                            else if (lane->GetId() > 0)
                            {
                                if (lane->GetId() > last_road_lane_left_id)
                                {
                                    last_road_lane_left_id = lane->GetId();
                                }
                            }
                            else
                            {
                                LOG_ERROR("Unexpected lane id {}", lane->GetId());
                            }
                        }
                    }

                    if (lane_section->GetNumberOfLanes() > 0)
                    {
                        if (last_road_lane_right_id < 0)
                        {
                            lane_section->GetLaneById(last_road_lane_right_id)->SetRoadEdge(true);
                        }

                        if (last_road_lane_left_id > 0)
                        {
                            lane_section->GetLaneById(last_road_lane_left_id)->SetRoadEdge(true);
                        }

                        if (last_road_lane_right_id == 0 || last_road_lane_left_id == 0)
                        {
                            // at least one side of reference lane is empty, set as road boundary
                            lane_section->GetLaneById(0)->SetRoadEdge(true);
                        }
                    }
                }
                else
                {
                    LOG_ERROR("Unsupported lane type: {}", child->name());
                }
            }
            if (r->GetLength() > SMALL_NUMBER && r->GetNumberOfLaneSections() == 0)
            {
                LOG_ERROR("Road {} non zero length {:.2f} but no lane sections", r->GetId(), r->GetLength());
            }
        }

        roads_sorted_ = false;
        road_.push_back(r);

        // Calculate proper lane section lengths now that all sections are added
        r->CalculateLaneSectionLengths();

        pugi::xml_node signals = road_node.child("signals");
        if (signals != NULL)
        {
            // Variables to check if the country file is loaded
            bool        country_file_loaded = false;
            std::string current_country     = "";
            for (pugi::xml_node signal = signals.child("signal"); signal; signal = signal.next_sibling())
            {
                if (!strcmp(signal.name(), "signal"))
                {
                    double      s    = atof(signal.attribute("s").value());
                    double      t    = atof(signal.attribute("t").value());
                    int         ids  = atoi(signal.attribute("id").value());
                    std::string name = signal.attribute("name").value();

                    // dynamic
                    bool dynamic = false;
                    if (!strcmp(signal.attribute("dynamic").value(), ""))
                    {
                        LOG_ERROR("Signal dynamic check error");
                    }
                    if (!strcmp(signal.attribute("dynamic").value(), "no"))
                    {
                        dynamic = false;
                    }
                    else if (!strcmp(signal.attribute("dynamic").value(), "yes"))
                    {
                        dynamic = true;
                    }
                    else
                    {
                        LOG_WARN("unknown dynamic signal identification: {} (road ids={})", signal.attribute("dynamic").value(), r->GetId());
                    }

                    // orientation
                    Signal::Orientation orientation = Signal::NONE;
                    if (signal.attribute("orientation") == 0 || !strcmp(signal.attribute("orientation").value(), ""))
                    {
                        LOG_ERROR("Road signal orientation error");
                    }
                    if (!strcmp(signal.attribute("orientation").value(), "none"))
                    {
                        orientation = Signal::NONE;
                    }
                    else if (!strcmp(signal.attribute("orientation").value(), "+"))
                    {
                        orientation = Signal::POSITIVE;
                    }
                    else if (!strcmp(signal.attribute("orientation").value(), "-"))
                    {
                        orientation = Signal::NEGATIVE;
                    }
                    else
                    {
                        LOG_ERROR("unknown road signal orientation: {} (road ids={})", signal.attribute("orientation").value(), r->GetId());
                    }

                    double      z_offset = atof(signal.attribute("zOffset").value());
                    std::string country  = ToLower(signal.attribute("country").value());

                    unsigned int country_revision = 2013;  // default

                    if (signal.attribute("countryRevision").empty())
                    {
                        country_revision = signal.attribute("countryRevision").as_uint();
                    }

                    // Load the country file for types
                    if (!country.empty() && (!country_file_loaded || current_country != country))
                    {
                        current_country     = country;
                        country_file_loaded = LoadSignalsByCountry(country);
                    }

                    std::string type;
                    std::string subtype;
                    std::string value;

                    type         = signal.attribute("type").value();
                    subtype      = signal.attribute("subtype").value();
                    value        = signal.attribute("value").value();
                    int osi_type = static_cast<int>(Signal::OSIType::TYPE_UNKNOWN);

                    if (!type.empty() && type != "-1" && type != "none")
                    {
                        std::string type_to_find = Signal::GetCombinedTypeSubtypeValueStr(type, subtype, value);

                        if (signals_types_.count(country + type_to_find) != 0)
                        {
                            std::string enum_string = signals_types_.find(country + type_to_find)->second;
                            osi_type                = static_cast<int>(Signal::GetOSITypeFromString(enum_string));
                        }
                        else
                        {
                            // Try without value
                            if (signals_types_.count(country + type + (subtype.empty() ? "" : "." + subtype)) != 0)
                            {
                                std::string enum_string =
                                    signals_types_.find(country + type + ((subtype.empty() || subtype == "-1") ? "" : "." + subtype))->second;
                                osi_type = static_cast<int>(Signal::GetOSITypeFromString(enum_string));
                            }
                            else
                            {
                                LOG_INFO("Signal Type {} doesn't exists for country {}", type_to_find, country);
                            }
                        }

                        if (osi_type == static_cast<int>(Signal::OSIType::TYPE_UNKNOWN))
                        {
                            LOG_INFO("Signal Type {} exists for country {} - but no OSI type defined", type_to_find, country);
                        }
                    }
                    else
                    {
                        LOG_INFO("No signal type defined in signal with id {} - setting OSI type TYPE_UNKNOWN", ids);
                    }

                    std::string unit     = signal.attribute("unit").value();
                    double      height   = atof(signal.attribute("height").value());
                    double      width    = atof(signal.attribute("width").value());
                    double      depth    = atof(signal.attribute("length").value());
                    std::string text     = signal.attribute("text").value();
                    double      h_offset = atof(signal.attribute("hOffset").value());
                    double      pitch    = atof(signal.attribute("pitch").value());
                    double      roll     = atof(signal.attribute("roll").value());

                    Position pos(r->GetId(), s, t);

                    Signal*     sig;
                    std::string regulation_key  = Signal::GetCombinedTypeSubtypeValueStr(type, subtype, value);
                    bool        has_regulations = signal_regulations_.count(regulation_key) != 0;
                    if (country == "opendrive" && dynamic && (country_revision < 2013 || has_regulations))
                    {
                        sig                    = new TrafficLight(s,
                                               t,
                                               ids,
                                               name,
                                               dynamic,
                                               orientation,
                                               z_offset,
                                               country,
                                               osi_type,
                                               type,
                                               subtype,
                                               value,
                                               unit,
                                               height,
                                               width,
                                               depth,
                                               text,
                                               h_offset,
                                               pitch,
                                               roll,
                                               pos.GetX(),
                                               pos.GetY(),
                                               pos.GetZ(),
                                               pos.GetHRoad() + (orientation == Signal::Orientation::NEGATIVE ? M_PI : 0.0));
                        auto light_regulations = signal_regulations_.find(regulation_key);
                        auto bulb_layout       = signal_bulb_layouts_.find(regulation_key);
                        if (bulb_layout != signal_bulb_layouts_.end())
                        {
                            static_cast<TrafficLight*>(sig)->ConfigureBulbs(bulb_layout->second);
                        }
                        if (light_regulations != signal_regulations_.end())
                        {
                            auto* traffic_light = static_cast<TrafficLight*>(sig);
                            for (const auto& indication : light_regulations->second)
                            {
                                traffic_light->AddIndication(indication.first, indication.second);
                            }
                        }
                    }
                    else
                    {
                        sig = new Signal(s,
                                         t,
                                         ids,
                                         name,
                                         dynamic,
                                         orientation,
                                         z_offset,
                                         country,
                                         osi_type,
                                         type,
                                         subtype,
                                         value,
                                         unit,
                                         height,
                                         width,
                                         depth,
                                         text,
                                         h_offset,
                                         pitch,
                                         roll,
                                         pos.GetX(),
                                         pos.GetY(),
                                         pos.GetZ(),
                                         pos.GetHRoad() + (orientation == Signal::Orientation::NEGATIVE ? M_PI : 0.0));
                    }

                    if (sig == NULL)
                    {
                        LOG_ERROR("Signal: Major error");
                    }

                    for (pugi::xml_node validity_node = signal.child("validity"); validity_node;
                         validity_node                = validity_node.next_sibling("validity"))
                    {
                        ValidityRecord validity;
                        validity.fromLane_ = atoi(validity_node.attribute("fromLane").value());
                        validity.toLane_   = atoi(validity_node.attribute("toLane").value());
                        sig->validity_.push_back(validity);
                    }

                    sig->SetGlobalId();
                    sig->SetAllValidLanes(sig, r);

                    if (sig->IsDynamic())
                    {
                        dynamic_signals_.push_back(sig);
                    }

                    r->AddSignal(sig);
                }
                else
                {
                    LOG_ERROR_ONCE("INFO: signal element \"{}\" not supported yet", signal.name());
                }
            }
        }

        pugi::xml_node objects = road_node.child("objects");
        if (objects != NULL)
        {
            for (pugi::xml_node object = objects.child("object"); object; object = object.next_sibling("object"))
            {
                RMObject* obj = nullptr;
                Position  pos;

                double      s    = atof(object.attribute("s").value());
                double      t    = atof(object.attribute("t").value());
                id_t        ids  = object.attribute("id").as_uint();
                std::string name = object.attribute("name").value();

                // orientation
                RMObject::Orientation orientation = RMObject::Orientation::NONE;
                if (!object.attribute("orientation").empty() && strcmp(object.attribute("orientation").value(), ""))
                {
                    if (!strcmp(object.attribute("orientation").value(), "none"))
                    {
                        orientation = RMObject::Orientation::NONE;
                    }
                    else if (!strcmp(object.attribute("orientation").value(), "+"))
                    {
                        orientation = RMObject::Orientation::POSITIVE;
                    }
                    else if (!strcmp(object.attribute("orientation").value(), "-"))
                    {
                        orientation = RMObject::Orientation::NEGATIVE;
                    }
                    else
                    {
                        LOG_WARN("unknown road object orientation: {} (road ids={})", object.attribute("orientation").value(), r->GetId());
                    }
                }
                std::string          type_str    = object.attribute("type").value();
                RMObject::ObjectType type        = RMObject::Str2Type(type_str);
                std::string          subtype_str = object.attribute("subtype").value();
                double               length      = object.attribute("length").as_double();
                double               width       = object.attribute("width").as_double();
                double               radius      = object.attribute("radius").as_double();

                if (!object.attribute("radius").empty())
                {
                    if (!object.attribute("length").empty() || !object.attribute("width").empty())
                    {
                        LOG_WARN("Found object {} radius {:.2f} together with length/width. Using length and width attributes instead", name, radius);
                        radius = 0.0;
                    }
                    else
                    {
                        // Circular (cylinder) object: keep the radius for visualization and set the
                        // bounding box length/width to the diameter so downstream box based logic still works.
                        width  = 2 * radius;
                        length = 2 * radius;
                    }
                }

                double z_offset = object.attribute("zOffset").as_double();
                double height   = object.attribute("height").as_double();
                double heading  = object.attribute("hdg").as_double();
                double pitch    = object.attribute("pitch").as_double();
                double roll     = object.attribute("roll").as_double();

                // Read any repeat elements

                std::vector<Repeat*> Repeats;
                for (pugi::xml_node repeat_node = object.child("repeat"); repeat_node; repeat_node = repeat_node.next_sibling("repeat"))
                {
                    std::string rattr;
                    double      rs = (rattr = ReadAttribute(repeat_node, "s", true)) == "" ? 0.0 : std::stod(rattr);
                    if (rs > r->GetLength() - SMALL_NUMBER)
                    {
                        LOG_ERROR("Repeat s value {:.2f} beyond road length {:.2f}, ignoring", rs, r->GetLength());
                        continue;
                    }
                    double rlength       = (rattr = ReadAttribute(repeat_node, "length", true)) == "" ? 0.0 : std::stod(rattr);
                    double rdistance     = (rattr = ReadAttribute(repeat_node, "distance", true)) == "" ? 0.0 : std::stod(rattr);
                    double rtStart       = (rattr = ReadAttribute(repeat_node, "tStart", true)) == "" ? 0.0 : std::stod(rattr);
                    double rtEnd         = (rattr = ReadAttribute(repeat_node, "tEnd", true)) == "" ? 0.0 : std::stod(rattr);
                    double rheightStart  = (rattr = ReadAttribute(repeat_node, "heightStart", true)) == "" ? 0.0 : std::stod(rattr);
                    double rheightEnd    = (rattr = ReadAttribute(repeat_node, "heightEnd", true)) == "" ? 0.0 : std::stod(rattr);
                    double rzOffsetStart = (rattr = ReadAttribute(repeat_node, "zOffsetStart", true)) == "" ? 0.0 : std::stod(rattr);
                    double rzOffsetEnd   = (rattr = ReadAttribute(repeat_node, "zOffsetEnd", true)) == "" ? 0.0 : std::stod(rattr);

                    double rwidthStart  = (rattr = ReadAttribute(repeat_node, "widthStart", false)) == "" ? 0.0 : std::stod(rattr);
                    double rwidthEnd    = (rattr = ReadAttribute(repeat_node, "widthEnd", false)) == "" ? 0.0 : std::stod(rattr);
                    double rlengthStart = (rattr = ReadAttribute(repeat_node, "lengthStart", false)) == "" ? 0.0 : std::stod(rattr);
                    double rlengthEnd   = (rattr = ReadAttribute(repeat_node, "lengthEnd", false)) == "" ? 0.0 : std::stod(rattr);
                    double rradiusStart = (rattr = ReadAttribute(repeat_node, "radiusStart", false)) == "" ? 0.0 : std::stod(rattr);
                    double rradiusEnd   = (rattr = ReadAttribute(repeat_node, "radiusEnd", false)) == "" ? 0.0 : std::stod(rattr);

                    if (obj == nullptr)
                    {
                        // create object with position of main element
                        pos.SetTrackPos(r->GetId(), s, t);

                        obj = new RMObject(s,
                                           t,
                                           ids,
                                           name,
                                           orientation,
                                           z_offset,
                                           type,
                                           subtype_str,
                                           length,
                                           height,
                                           width,
                                           heading,
                                           pitch,
                                           roll,
                                           pos.GetX(),
                                           pos.GetY(),
                                           pos.GetZ(),
                                           pos.GetHRoad());
                    }

                    if (rdistance < SMALL_NUMBER)
                    {
                        Outline* outline = CreateContinuousRepeatOutline(r,
                                                                         ids,
                                                                         s,
                                                                         t,
                                                                         heading,
                                                                         length,
                                                                         rs,
                                                                         rlength,
                                                                         rwidthStart,
                                                                         rwidthEnd,
                                                                         rheightStart,
                                                                         rheightEnd,
                                                                         rtStart,
                                                                         rtEnd,
                                                                         rzOffsetStart,
                                                                         rzOffsetEnd);
                        obj->AddOutline(outline);
                    }

                    // Always add the repeat object, even if treated as outline - in case 3D model should be used in visualization
                    Repeat* repeat = new Repeat(rs, rlength, rdistance, rtStart, rtEnd, rheightStart, rheightEnd, rzOffsetStart, rzOffsetEnd);
                    Repeats.push_back(repeat);

                    if (fabs(rwidthStart) > SMALL_NUMBER)
                        repeat->SetWidthStart(rwidthStart);
                    if (fabs(rwidthEnd) > SMALL_NUMBER)
                        repeat->SetWidthEnd(rwidthEnd);
                    if (fabs(rlengthStart) > SMALL_NUMBER)
                        repeat->SetLengthStart(rlengthStart);
                    if (fabs(rlengthEnd) > SMALL_NUMBER)
                        repeat->SetLengthEnd(rlengthEnd);
                    if (fabs(rradiusStart) > SMALL_NUMBER)
                        repeat->SetRadiusStart(rradiusStart);
                    if (fabs(rradiusEnd) > SMALL_NUMBER)
                        repeat->SetRadiusEnd(rradiusEnd);
                }

                if (obj == nullptr)
                {
                    // create object with position of the object main element
                    pos.SetTrackPos(r->GetId(), s, t);

                    obj = new RMObject(s,
                                       t,
                                       ids,
                                       name,
                                       orientation,
                                       z_offset,
                                       type,
                                       subtype_str,
                                       length,
                                       height,
                                       width,
                                       heading,
                                       pitch,
                                       roll,
                                       pos.GetX(),
                                       pos.GetY(),
                                       pos.GetZ(),
                                       pos.GetHRoad());
                }

                if (Repeats.size() > 0)
                {
                    for (Repeat* rp : Repeats)
                    {
                        obj->AddRepeat(rp);
                    }
                    obj->SetRepeat(Repeats[0]);
                }

                if (radius > SMALL_NUMBER)
                {
                    obj->SetRadius(radius);
                }

                pugi::xml_node outlines_node = object.child("outlines");
                if (outlines_node != NULL)
                {
                    for (pugi::xml_node outline_node = outlines_node.child("outline"); outline_node; outline_node = outline_node.next_sibling())
                    {
                        id_t     id      = outline_node.attribute("id").as_uint();
                        bool     closed  = !strcmp(outline_node.attribute("closed").value(), "true") ? true : false;
                        Outline* outline = new Outline(id, Outline::FillType::FILL_TYPE_UNDEFINED, closed);

                        for (pugi::xml_node corner_node = outline_node.first_child(); corner_node; corner_node = corner_node.next_sibling())
                        {
                            OutlineCorner* corner = 0;

                            if (!strcmp(corner_node.name(), "cornerRoad"))
                            {
                                double sc      = atof(corner_node.attribute("s").value());
                                double tc      = atof(corner_node.attribute("t").value());
                                double dz      = atof(corner_node.attribute("dz").value());
                                double heightc = atof(corner_node.attribute("height").value());

                                corner = static_cast<OutlineCorner*>(new OutlineCornerRoad(r->GetId(), sc, tc, dz, heightc, s, t, heading));
                            }
                            else if (!strcmp(corner_node.name(), "cornerLocal"))
                            {
                                double u       = atof(corner_node.attribute("u").value());
                                double v       = atof(corner_node.attribute("v").value());
                                double zLocal  = atof(corner_node.attribute("z").value());
                                double heightc = atof(corner_node.attribute("height").value());

                                corner = static_cast<OutlineCorner*>(
                                    new OutlineCornerLocal(r->GetId(), obj->GetS(), obj->GetT(), u, v, zLocal, heightc, heading));
                            }
                            if (corner != nullptr)
                            {
                                corner->SetId(corner_node.attribute("id").as_uint());
                                outline->AddCorner(corner);
                            }
                        }
                        obj->AddOutline(outline);
                    }
                }

                pugi::xml_node parking_space_node = object.child("parkingSpace");
                if (!parking_space_node.empty())
                {
                    ParkingSpace parking_space;

                    std::string          access_string = parking_space_node.attribute("access").value();
                    ParkingSpace::Access access;
                    if (access_string == "all")
                    {
                        access = ParkingSpace::Access::ACCESS_ALL;
                    }
                    else if (access_string == "bus")
                    {
                        access = ParkingSpace::Access::ACCESS_BUS;
                    }
                    else if (access_string == "car")
                    {
                        access = ParkingSpace::Access::ACCESS_CAR;
                    }
                    else if (access_string == "electric")
                    {
                        access = ParkingSpace::Access::ACCESS_ELECTRIC;
                    }
                    else if (access_string == "handicapped")
                    {
                        access = ParkingSpace::Access::ACCESS_HANDICAPPED;
                    }
                    else if (access_string == "residents")
                    {
                        access = ParkingSpace::Access::ACCESS_RESIDENTS;
                    }
                    else if (access_string == "truck")
                    {
                        access = ParkingSpace::Access::ACCESS_TRUCK;
                    }
                    else if (access_string == "women")
                    {
                        access = ParkingSpace::Access::ACCESS_WOMEN;
                    }
                    else
                    {
                        access = ParkingSpace::Access::ACCESS_ALL;
                    }

                    std::string restrictions = parking_space_node.attribute("restrictions").value();

                    obj->SetParkingSpace(roadmanager::ParkingSpace(access, restrictions));
                }

                pugi::xml_node material_node = object.child("material");
                if (!material_node.empty())
                {
                    Material material;

                    material.surface_       = material_node.attribute("surface").value();
                    material.roughness_     = material_node.attribute("roughness").as_double(1.0);
                    material.roadMarkColor_ = LaneRoadMark::ParseColor(material_node);

                    if (!material_node.attribute("friction").empty())
                    {
                        material.SetFriction(material_node.attribute("friction").as_double());

                        // Object-level friction patches are inherently local/varying, so the global
                        // single-friction-value optimization must not be used once any exist.
                        SetFriction(std::nan(""));
                    }

                    obj->SetMaterial(material);
                }

                pugi::xml_node markings_node = object.child("markings");
                if (!markings_node.empty())
                {
                    for (pugi::xml_node marking_node = markings_node.child("marking"); marking_node;
                         marking_node                = marking_node.next_sibling("marking"))
                    {
                        ObjectMarking marking;

                        marking.color_        = LaneRoadMark::ParseColor(marking_node);
                        marking.line_length_  = marking_node.attribute("lineLength").as_double();
                        marking.space_length_ = marking_node.attribute("spaceLength").as_double();
                        marking.start_offset_ = marking_node.attribute("startOffset").as_double();
                        marking.stop_offset_  = marking_node.attribute("stopOffset").as_double();
                        marking.side_         = ObjectMarking::Str2Side(marking_node.attribute("side").value());

                        // Custom esmini feature (OpenDRIVE userData): shift the marking sideways from the
                        // edge/side center, positive to the left, negative to the right [m].
                        marking.lateral_offset_ = atof(ReadUserData(marking_node, "lateralOffset", "0.0"));

                        if (!marking_node.attribute("width").empty())
                        {
                            marking.width_ = marking_node.attribute("width").as_double();
                        }
                        if (!marking_node.attribute("zOffset").empty())
                        {
                            marking.z_offset_ = marking_node.attribute("zOffset").as_double();
                        }
                        if (!strcmp(marking_node.attribute("weight").value(), "bold"))
                        {
                            marking.weight_ = LaneRoadMark::RoadMarkWeight::BOLD;
                        }

                        for (pugi::xml_node corner_ref_node = marking_node.child("cornerReference"); corner_ref_node;
                             corner_ref_node                = corner_ref_node.next_sibling("cornerReference"))
                        {
                            marking.corner_references_.push_back(corner_ref_node.attribute("id").as_uint());
                        }

                        if (marking.side_ == ObjectMarking::Side::NONE && marking.corner_references_.size() < 2)
                        {
                            LOG_WARN("Object {} marking ignored: needs a valid 'side' or at least two cornerReference points (road id={})",
                                     name,
                                     r->GetId());
                            continue;
                        }

                        obj->AddMarking(marking);
                    }
                }

                for (pugi::xml_node validity_node = object.child("validity"); validity_node; validity_node = validity_node.next_sibling("validity"))
                {
                    ValidityRecord validity;
                    validity.fromLane_ = atoi(validity_node.attribute("fromLane").value());
                    validity.toLane_   = atoi(validity_node.attribute("toLane").value());
                    obj->validity_.push_back(validity);
                }

                for (pugi::xml_node userDataNode = object.child("userData"); userDataNode; userDataNode = userDataNode.next_sibling("userData"))
                {
                    std::string key = userDataNode.attribute("code").value();
                    if (key == "texture")
                    {
                        obj->SetTextureFilename(userDataNode.attribute("value").value());
                    }
                    else if (key == "textureScale")
                    {
                        obj->SetTextureScale(AVOID_ZERO(userDataNode.attribute("value").as_double()));
                    }
                    else if (key == "color")
                    {
                        std::string color = userDataNode.attribute("value").as_string();
                        if (!color.empty())
                        {
                            if (color[0] != '#' || color.size() != 7)
                            {
                                LOG_ERROR("Property: color format invalid, shall be #RRGGBB, skipping");
                            }
                            else
                            {
                                obj->SetColorFromRGB(HexToDouble(color));
                            }
                        }
                    }
                    else
                    {
                        LOG_WARN("Unknown userData key: {}", key);
                    }
                }

                if (obj != NULL)
                {
                    r->AddObject(obj);
                }
                else
                {
                    LOG_ERROR("RMObject: Major error");
                }
            }

            for (pugi::xml_node tunnel_node = objects.child("tunnel"); tunnel_node; tunnel_node = tunnel_node.next_sibling("tunnel"))
            {
                Tunnel* tunnel    = nullptr;
                tunnel            = new Tunnel();
                tunnel->daylight_ = tunnel_node.attribute("daylight").as_double();
                tunnel->id_       = tunnel_node.attribute("id").as_uint();
                tunnel->length_   = tunnel_node.attribute("length").as_double();
                tunnel->lighting_ = tunnel_node.attribute("lighting").as_double();
                tunnel->name_     = tunnel_node.attribute("name").as_string();
                tunnel->s_        = tunnel_node.attribute("s").as_double();
                tunnel->type_     = static_cast<Tunnel::Type>(tunnel_node.attribute("type").as_uint());

                tunnel->width_ = r->GetWidth(tunnel->s_, 0, Lane::LaneType::LANE_TYPE_TUNNEL) + TUNNEL_WALL_THICKNESS;

                // generate 3D model by default, skip only if corresponding userData field set to "false"
                tunnel->generate_3D_model = strcmp(ReadUserData(tunnel_node, "generate3DModel", "true"), "false");

                // optionally make tunnel more or less transparent, to allow seing what's going on inside
                tunnel->transparency_ = atof(SE_Env::Inst().GetOptions().GetOptionValue("tunnel_transparency").c_str());

                r->AddTunnel(tunnel);
            }
        }

        if (r->GetNumberOfLaneSections() == 0)
        {
            // Add empty center reference lane
            LaneSection* lane_section = new LaneSection(0.0);
            lane_section->AddLane(new Lane(0, Lane::LANE_TYPE_NONE));
            r->AddLaneSection(lane_section);
        }
    }

    std::sort(road_.begin(), road_.end(), [](const Road* lhs, const Road* rhs) { return lhs->GetId() < rhs->GetId(); });
    roads_sorted_ = true;

    for (pugi::xml_node controller_node = node.child("controller"); controller_node; controller_node = controller_node.next_sibling("controller"))
    {
        id_t        id       = controller_node.attribute("id").as_uint();
        std::string name     = controller_node.attribute("name").value();
        int         sequence = atoi(controller_node.attribute("sequence").value());
        Controller  controller(id, name, sequence);

        for (pugi::xml_node control_node = controller_node.child("control"); control_node; control_node = control_node.next_sibling("control"))
        {
            Control control;

            control.signalId_ = atoi(control_node.attribute("signalId").value());
            control.type_     = control_node.attribute("type").value();
            controller.AddControl(control);
        }

        AddController(controller);
    }

    for (pugi::xml_node junction_node = node.child("junction"); junction_node; junction_node = junction_node.next_sibling("junction"))
    {
        std::string name              = junction_node.attribute("name").value();
        std::string junction_type_str = junction_node.attribute("type").value();
        std::string jid_str           = junction_node.attribute("id").value();

        Junction::JunctionType junction_type = Junction::JunctionType::DEFAULT;
        if (junction_type_str == "direct")
        {
            junction_type = Junction::JunctionType::DIRECT;
        }
        else if (junction_type_str == "virtual")
        {
            LOG_WARN("Virtual junction type found. Not supported yet. Continue treating it as default type");
            junction_type = Junction::JunctionType::DEFAULT;
        }

        Junction* j = new Junction(junction_ids_[junction_.size()].first, jid_str, name, junction_type);

        for (pugi::xml_node connection_node = junction_node.child("connection"); connection_node;
             connection_node                = connection_node.next_sibling("connection"))
        {
            if (connection_node != NULL)
            {
                int idc = atoi(connection_node.attribute("id").value());
                (void)idc;
                std::string incoming_road_id_str = connection_node.attribute("incomingRoad").value();
                Road*       incoming_road        = GetRoadByIdStr(incoming_road_id_str);

                std::string connecting_road_id_str;
                if (junction_type == Junction::JunctionType::DIRECT)
                {
                    connecting_road_id_str = connection_node.attribute("linkedRoad").value();
                }
                else
                {
                    connecting_road_id_str = connection_node.attribute("connectingRoad").value();
                }
                Road* connecting_road = GetRoadByIdStr(connecting_road_id_str);

                if (connecting_road == nullptr)
                {
                    LOG_WARN("Missing connecting road with id {}", connecting_road_id_str);
                    return false;
                }

                // Check that the connecting road is referring back to this junction
                if (j->GetType() != Junction::JunctionType::DIRECT && connecting_road->GetJunction() != j->GetId())
                {
                    LOG_WARN(
                        "Warning: Connecting road (id {}) junction attribute ({}) is not referring back to junction {} which is making use of it",
                        connecting_road->GetIdStr(),
                        connecting_road->GetJunction() == ID_UNDEFINED ? "Undefined" : std::to_string(connecting_road->GetJunction()),
                        j->GetId());
                }

                ContactPointType contact_point     = CONTACT_POINT_UNDEFINED;
                std::string      contact_point_str = connection_node.attribute("contactPoint").value();
                if (contact_point_str == "start")
                {
                    contact_point = CONTACT_POINT_START;
                }
                else if (contact_point_str == "end")
                {
                    contact_point = CONTACT_POINT_END;
                }
                else
                {
                    LOG_ERROR("Unsupported contact point: {}", contact_point_str);
                }

                Connection* connection = new Connection(incoming_road, connecting_road, contact_point);

                for (pugi::xml_node lane_link_node = connection_node.child("laneLink"); lane_link_node;
                     lane_link_node                = lane_link_node.next_sibling("laneLink"))
                {
                    int from_id = atoi(lane_link_node.attribute("from").value());
                    int to_id   = atoi(lane_link_node.attribute("to").value());
                    connection->AddJunctionLaneLink(from_id, to_id);
                }
                j->AddConnection(connection);
            }
        }

        for (pugi::xml_node controller_node = junction_node.child("controller"); controller_node;
             controller_node                = controller_node.next_sibling("controller"))
        {
            JunctionController controller;
            controller.id_       = controller_node.attribute("id").as_uint();
            controller.type_     = controller_node.attribute("type").value();
            controller.sequence_ = atoi(controller_node.attribute("sequence").value());
            j->AddController(controller);
        }

        junction_.push_back(j);
    }

    CheckConnections();

    if (!SetRoadOSI())
    {
        LOG_ERROR("Failed to create OSI points for OpenDrive road!");
    }

    global_id_counter_after_load_ = GetGlobalIdCounter();

    return true;
}

bool OpenDrive::LoadOpenDriveFromXMLString(const char* xml_string, bool replace)
{
    if (replace)
    {
        Reset();
    }

    // parse XML string as document
    pugi::xml_document doc;

    pugi::xml_parse_result result = doc.load_buffer(xml_string, strlen(xml_string));

    if (!result)
    {
        LOG_WARN("{} at offset (character position): {}", result.description(), result.offset);
        return false;
    }

    return ParseOpenDriveXML(doc);
}

bool OpenDrive::LoadOpenDriveFile(const char* filename, bool replace)
{
    if (replace)
    {
        Reset();
    }

    odr_filename_ = filename;

    if (odr_filename_ == "")
    {
        return false;
    }

    pugi::xml_document doc;

    // First assume absolute path
    pugi::xml_parse_result result = doc.load_file(filename);
    if (!result)
    {
        LOG_WARN("{} at offset (character position): {}", result.description(), result.offset);
        return false;
    }

    return ParseOpenDriveXML(doc);
}

void RMObject::SetRepeat(Repeat* repeat)
{
    repeat_ = repeat;
}

std::vector<RepeatInstance> RMObject::GetRepeatInstances(Road* road) const
{
    std::vector<RepeatInstance> instances;

    Repeat*    rep      = GetRepeat();
    const bool repeated = (rep != nullptr && rep->GetLength() > SMALL_NUMBER && rep->GetDistance() > SMALL_NUMBER && road != nullptr);

    // Resolve every outline corner once for the given instance and cache the result on the instance.
    // The corner position is computed here (the single source of truth) and reused by both the viewer
    // and the OSI reporter. cornerRoad corners are re-evaluated on the road at the instance position so
    // they follow the road curvature; cornerLocal corners keep a fixed local shape. The result is stored
    // in the instance local frame so OSI can use it directly for base_polygon, while the viewer rotates
    // and translates it by the instance pose to obtain world coordinates.
    auto resolve_corners = [this, road](RepeatInstance& ri)
    {
        const double ch = cos(ri.h);
        const double sh = sin(ri.h);

        // Resolve a single corner to world coordinates. The lateral position (wx, wy) is scaled by the
        // instance length/width. The world z is split into a base part (independent of the height scale)
        // and a unit extrusion offset (z_unit) that is multiplied by scale_hgt, so the caller can form
        // both the scaled outline z (z_base + z_unit * scale_hgt) and the marking floor z (z_base +
        // z_unit), which only differ in height scaling.
        auto resolve_one = [this,
                            road,
                            &ri,
                            ch,
                            sh](OutlineCorner* corner, double scale_len, double scale_wid, double& wx, double& wy, double& z_base, double& z_unit)
        {
            if (OutlineCornerRoad* cr = dynamic_cast<OutlineCornerRoad*>(corner))
            {
                // cornerRoad: re-evaluate on the road at the instance position (curvature aware)
                const double corner_s = ri.s + (cr->s_ - cr->center_s_) * scale_len;
                const double corner_t = ri.t + (cr->t_ - cr->center_t_) * scale_wid;
                Position     cp;
                cp.SetTrackPos(road != nullptr ? road->GetId() : cr->roadId_, corner_s, corner_t);
                wx     = cp.GetX();
                wy     = cp.GetY();
                z_base = cp.GetZ();
                z_unit = cr->dz_;
            }
            else
            {
                // cornerLocal: fixed local (u, v) shape rigidly placed in the instance frame
                double u, v, dummy_z;
                corner->GetPosLocal(u, v, dummy_z);
                double zloc = 0.0;
                if (OutlineCornerLocal* cl = dynamic_cast<OutlineCornerLocal*>(corner))
                {
                    zloc = cl->zLocal_;
                }
                const double su = u * scale_len;
                const double sv = v * scale_wid;
                wx              = ri.x + su * ch - sv * sh;
                wy              = ri.y + su * sh + sv * ch;
                z_base          = ri.z;
                z_unit          = zloc;
            }
        };

        for (unsigned int k = 0; k < GetNumberOfOutlines(); k++)
        {
            Outline* outline = GetOutline(k);
            if (outline == nullptr)
            {
                continue;
            }

            std::vector<ResolvedOutlineCorner> group;
            group.reserve(outline->corner_.size());

            for (OutlineCorner* corner : outline->corner_)
            {
                // Lateral position follows the (scaled) outline edge - shared by the outline mesh, the
                // OSI outline polygon and the markings. Only z differs: the outline mesh scales the base
                // extrusion offset by scale_hgt, while markings stay at the object floor (scale_hgt = 1)
                // so they extend/shrink with the edge but do not move up/down with the height scaling.
                double wx, wy, z_base, z_unit;
                resolve_one(corner, ri.scale_len, ri.scale_wid, wx, wy, z_base, z_unit);

                // Store in the instance local frame: R(-h) * (world - instance position)
                ResolvedOutlineCorner rc;
                rc.id           = corner->GetId();
                const double dx = wx - ri.x;
                const double dy = wy - ri.y;
                rc.x            = dx * ch + dy * sh;
                rc.y            = -dx * sh + dy * ch;
                rc.z            = z_base + z_unit * ri.scale_hgt;
                rc.height       = corner->GetHeight() * ri.scale_hgt;
                rc.marking_z    = z_base + z_unit;
                group.push_back(rc);
            }

            ri.outline_corners.push_back(std::move(group));
        }
    };

    if (!repeated)
    {
        // Single instance placed at the object's own resolved position
        RepeatInstance ri;
        ri.s        = GetS();
        ri.t        = GetT();
        ri.z_off    = GetZOffset();
        ri.inst_len = GetLength();
        ri.inst_wid = GetWidth();
        ri.inst_hgt = GetHeight();
        ri.x        = GetX();
        ri.y        = GetY();
        ri.z        = GetZ() + GetZOffset();
        ri.h        = GetH() + GetHOffset();
        ri.p        = GetPitch();
        ri.r        = GetRoll();
        resolve_corners(ri);
        instances.push_back(ri);
        return instances;
    }

    // Angle of the repeat line relative to the road reference line (from delta t over the span)
    const double h_offset = atan2(rep->GetTEnd() - rep->GetTStart(), rep->GetLength());
    Position     pos;

    for (double cur_s = 0.0; cur_s < rep->GetLength() + SMALL_NUMBER && cur_s < road->GetLength(); cur_s += rep->GetDistance())
    {
        RepeatInstance ri;
        const double   factor = cur_s / rep->GetLength();
        ri.s                  = rep->GetS() + cur_s;
        ri.t                  = rep->GetTStart() + factor * (rep->GetTEnd() - rep->GetTStart());
        ri.z_off              = rep->GetZOffsetStart() + factor * (rep->GetZOffsetEnd() - rep->GetZOffsetStart());
        ri.inst_len           = (rep->GetLengthStart() > SMALL_NUMBER || rep->GetLengthEnd() > SMALL_NUMBER)
                                    ? rep->GetLengthStart() + factor * (rep->GetLengthEnd() - rep->GetLengthStart())
                                    : GetLength();
        ri.inst_wid           = (rep->GetWidthStart() > SMALL_NUMBER || rep->GetWidthEnd() > SMALL_NUMBER)
                                    ? rep->GetWidthStart() + factor * (rep->GetWidthEnd() - rep->GetWidthStart())
                                    : GetWidth();
        ri.inst_hgt           = (rep->GetHeightStart() > SMALL_NUMBER || rep->GetHeightEnd() > SMALL_NUMBER)
                                    ? rep->GetHeightStart() + factor * (rep->GetHeightEnd() - rep->GetHeightStart())
                                    : GetHeight();

        // Scale factors for outline geometry: the authored outline represents the object at the start of
        // the repeat span, so scale relative to the repeat start dimension (lengthStart/widthStart/
        // heightStart) when given, otherwise relative to the object's nominal dimension. The result grows
        // linearly from 1.0 (start) to end/start, matching how the bounding box grows from start to end.
        const double ref_len = (rep->GetLengthStart() > SMALL_NUMBER) ? rep->GetLengthStart() : GetLength();
        const double ref_wid = (rep->GetWidthStart() > SMALL_NUMBER) ? rep->GetWidthStart() : GetWidth();
        const double ref_hgt = (rep->GetHeightStart() > SMALL_NUMBER) ? rep->GetHeightStart() : GetHeight();
        ri.scale_len         = (ref_len > SMALL_NUMBER) ? ri.inst_len / ref_len : 1.0;
        ri.scale_wid         = (ref_wid > SMALL_NUMBER) ? ri.inst_wid / ref_wid : 1.0;
        ri.scale_hgt         = (ref_hgt > SMALL_NUMBER) ? ri.inst_hgt / ref_hgt : 1.0;

        // Count instances by accumulated length only; the repeat start s offset compensates for the
        // bounding box center, not the object border, so it must not reduce how many copies fit.
        if (cur_s + ri.inst_len * cos(GetHOffset()) > road->GetLength())
        {
            break;  // instance would reach outside the road
        }

        pos.SetTrackPosMode(road->GetId(),
                            ri.s,
                            ri.t,
                            Position::PosMode::H_REL | Position::PosMode::Z_REL | Position::PosMode::P_REL | Position::PosMode::R_REL);
        pos.SetHeadingRelative(h_offset);
        ri.x = pos.GetX();
        ri.y = pos.GetY();
        ri.z = pos.GetZ() + ri.z_off;
        ri.h = pos.GetH() + GetHOffset();
        ri.p = pos.GetP();
        ri.r = pos.GetR();
        resolve_corners(ri);
        instances.push_back(ri);
    }

    return instances;
}

Connection::Connection(Road* incoming_road, Road* connecting_road, ContactPointType contact_point)
{
    // Find corresponding road objects
    incoming_road_   = incoming_road;
    connecting_road_ = connecting_road;
    contact_point_   = contact_point;
}

Connection::~Connection()
{
    for (size_t i = 0; i < lane_link_.size(); i++)
    {
        delete lane_link_[i];
    }
}

void Connection::AddJunctionLaneLink(int from, int to)
{
    lane_link_.push_back(new JunctionLaneLink(from, to));
}

int Connection::GetConnectingLaneId(int incoming_lane_id) const
{
    for (size_t i = 0; i < lane_link_.size(); i++)
    {
        if (lane_link_[i]->from_ == incoming_lane_id)
        {
            return lane_link_[i]->to_;
        }
    }
    return 0;
}

void Connection::Print() const
{
    LOG_INFO("Connection: incoming {} connecting {}", incoming_road_->GetId(), connecting_road_->GetId());
    for (size_t i = 0; i < lane_link_.size(); i++)
    {
        lane_link_[i]->Print();
    }
}

Junction::~Junction()
{
    for (size_t i = 0; i < connection_.size(); i++)
    {
        delete connection_[i];
    }
}

unsigned int Junction::GetNumberOfRoadConnections(id_t roadId, int laneId) const
{
    unsigned int counter = 0;

    for (unsigned int i = 0; i < GetNumberOfConnections(); i++)
    {
        Connection* connection = GetConnectionByIdx(i);
        if (connection && connection->GetIncomingRoad() && roadId == connection->GetIncomingRoad()->GetId())
        {
            for (unsigned int j = 0; j < connection->GetNumberOfLaneLinks(); j++)
            {
                JunctionLaneLink* lane_link = connection->GetLaneLink(j);
                if (laneId == lane_link->from_)
                {
                    counter++;
                }
            }
        }
    }
    return counter;
}

LaneRoadLaneConnection Junction::GetRoadConnectionByIdx(id_t roadId, int laneId, idx_t idx, int laneTypeMask) const
{
    unsigned int           counter = 0;
    LaneRoadLaneConnection lane_road_lane_connection;

    for (unsigned int i = 0; i < GetNumberOfConnections(); i++)
    {
        Connection* connection = GetConnectionByIdx(i);

        if (connection && connection->GetIncomingRoad() && roadId == connection->GetIncomingRoad()->GetId())
        {
            for (unsigned int j = 0; j < connection->GetNumberOfLaneLinks(); j++)
            {
                JunctionLaneLink* lane_link = connection->GetLaneLink(j);
                if (laneId == lane_link->from_)
                {
                    if (counter == idx)
                    {
                        lane_road_lane_connection.SetLane(laneId);
                        lane_road_lane_connection.contact_point_ = connection->GetContactPoint();
                        lane_road_lane_connection.SetConnectingRoad(connection->GetConnectingRoad()->GetId());
                        lane_road_lane_connection.SetConnectingLane(lane_link->to_);
                        // find out driving direction
                        unsigned int laneSectionIdx = 0;
                        if (lane_link->to_ < 0)
                        {
                            laneSectionIdx = 0;
                        }
                        else
                        {
                            laneSectionIdx = connection->GetConnectingRoad()->GetNumberOfLaneSections() - 1;
                        }
                        Lane* lane = connection->GetConnectingRoad()->GetLaneSectionByIdx(laneSectionIdx)->GetLaneById(lane_link->to_);

                        if (lane == nullptr)
                        {
                            LOG_ERROR("Error: OpenDrive::GetJunctionConnection target lane not found! from {}, {} to {}, {}",
                                      roadId,
                                      laneId,
                                      connection->GetConnectingRoad()->GetId(),
                                      lane_link->to_);
                        }
                        else if (!(lane->GetLaneType() & laneTypeMask))
                        {
                            LOG_WARN("OpenDrive::GetJunctionConnection target lane not driving! from {}, {} to {}, {}",
                                     roadId,
                                     laneId,
                                     connection->GetConnectingRoad()->GetId(),
                                     lane_link->to_);
                        }

                        return lane_road_lane_connection;
                    }
                    counter++;
                }
            }
        }
    }

    return lane_road_lane_connection;
}

void Junction::SetGlobalId()
{
    global_id_ = GetNewGlobalId();
}

bool Junction::IsOsiIntersection() const
{
    if (type_ == JunctionType::DIRECT)
    {
        return false;  // direct junction has no area -> no free lane boundaries
    }
    else if (!connection_.empty() && connection_[0] != nullptr && connection_[0]->GetIncomingRoad() != nullptr)
    {
        // check if the first road is of type highway, then assumes it is not a intersection
        if (connection_[0]->GetIncomingRoad()->GetRoadTypeByS(0.0) == Road::RoadType::ROADTYPE_MOTORWAY)
        {
            return false;
        }
        else
        {
            return true;
        }
    }
    else
    {
        LOG_ERROR_ONCE("Type of roads are missing, cannot determine for OSI intersection or not, assuming that it is an intersection.");
        return true;
    }
}

unsigned int Junction::GetNoConnectionsFromRoadId(id_t incomingRoadId) const
{
    unsigned int counter = 0;

    for (unsigned int i = 0; i < GetNumberOfConnections(); i++)
    {
        Connection* connection = GetConnectionByIdx(i);
        if (connection && connection->GetIncomingRoad()->GetId() == incomingRoadId)
        {
            counter++;
        }
    }

    return counter;
}

id_t Junction::GetConnectingRoadIdFromIncomingRoadId(id_t incomingRoadId, idx_t index) const
{
    unsigned int counter = 0;

    for (unsigned int i = 0; i < GetNumberOfConnections(); i++)
    {
        Connection* connection = GetConnectionByIdx(i);
        if (connection && connection->GetIncomingRoad()->GetId() == incomingRoadId)
        {
            if (counter == index)
            {
                return GetConnectionByIdx(i)->GetConnectingRoad()->GetId();
            }
            else
            {
                counter++;
            }
        }
    }
    return ID_UNDEFINED;
}

void Junction::Print() const
{
    LOG_INFO("Junction {} {}:", id_, name_.c_str());

    for (size_t i = 0; i < connection_.size(); i++)
    {
        connection_[i]->Print();
    }
}

JunctionController* Junction::GetJunctionControllerByIdx(idx_t index)
{
    if (index < controller_.size())
    {
        return &controller_[index];
    }

    return 0;
}

Road* Junction::GetRoadAtOtherEndOfConnectingRoad(Road* connecting_road, Road* incoming_road) const
{
    if (connecting_road->GetJunction() == ID_UNDEFINED)
    {
        LOG_WARN("Unexpected: Road {} not a connecting road", connecting_road->GetId());
        return nullptr;
    }

    // Check both ends
    const LinkType link_type[2] = {LinkType::PREDECESSOR, LinkType::SUCCESSOR};
    for (int i = 0; i < 2; i++)
    {
        RoadLink* link = connecting_road->GetLink(link_type[i]);
        if (link && link->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_ROAD)
        {
            if (link->GetElementId() == incoming_road->GetId())
            {
                // Get road at other end
                RoadLink* link2 = connecting_road->GetLink(link_type[(i + 1) % 2]);
                if (link2 && link2->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_ROAD)
                {
                    return Position::GetOpenDrive()->GetRoadById(link2->GetElementId());
                }
            }
        }
    }

    LOG_ERROR("Failed to find road at other end of the connecting road {} from road {}", connecting_road->GetId(), incoming_road->GetId());
    return nullptr;
}

bool RoadPath::CheckRoad(Road* checkRoad, RoadPath::PathNode* srcNode, Road* fromRoad, int fromLaneId)
{
    // Register length of this road and find node in other end of the road (link)
    RoadLink*        nextLink      = 0;
    ContactPointType contact_point = ContactPointType::CONTACT_POINT_UNDEFINED;

    int nextLaneId = fromRoad->GetConnectingLaneId(srcNode->link, fromLaneId, checkRoad->GetId());
    if (nextLaneId == 0)
    {
        return false;
    }

    if (srcNode->link->GetElementType() == RoadLink::RoadLink::ELEMENT_TYPE_ROAD)
    {
        // node link is a road, find link in the other end of it
        if (srcNode->link->GetContactPointType() == ContactPointType::CONTACT_POINT_END)
        {
            nextLink      = checkRoad->GetLink(LinkType::PREDECESSOR);
            contact_point = ContactPointType::CONTACT_POINT_START;
        }
        else
        {
            nextLink      = checkRoad->GetLink(LinkType::SUCCESSOR);
            contact_point = ContactPointType::CONTACT_POINT_END;
        }
    }
    else if (srcNode->link->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_JUNCTION)
    {
        Junction* junction = Position::GetOpenDrive()->GetJunctionById(srcNode->link->GetElementId());
        if (junction && junction->GetType() == Junction::JunctionType::DIRECT)
        {
            if (checkRoad->GetLink(LinkType::SUCCESSOR) && checkRoad->GetLink(LinkType::SUCCESSOR)->GetElementId() == junction->GetId())
            {
                // Node link is a direct junction. The pivot road (fromRoad) is successor
                // to the checked road. Hence next link is in the other end, predecessor.
                nextLink      = checkRoad->GetLink(LinkType::PREDECESSOR);
                contact_point = ContactPointType::CONTACT_POINT_START;
            }
            else if (checkRoad->GetLink(LinkType::PREDECESSOR) && checkRoad->GetLink(LinkType::PREDECESSOR)->GetElementId() == junction->GetId())
            {
                // Node link is a direct junction. The pivot road (fromRoad) is predecessor
                // to the checked road. Hence next link is in the other end, successor.
                nextLink      = checkRoad->GetLink(LinkType::SUCCESSOR);
                contact_point = ContactPointType::CONTACT_POINT_END;
            }
        }
        else
        {
            if (checkRoad->GetLink(LinkType::SUCCESSOR) && checkRoad->GetLink(LinkType::SUCCESSOR)->GetElementId() == fromRoad->GetId())
            {
                // Node link is a non direct junction. The pivot road (fromRoad) is successor
                // to the checked road. Hence next link is in the other end, predecessor.
                nextLink      = checkRoad->GetLink(LinkType::PREDECESSOR);
                contact_point = ContactPointType::CONTACT_POINT_START;
            }
            else if (checkRoad->GetLink(LinkType::PREDECESSOR) && checkRoad->GetLink(LinkType::PREDECESSOR)->GetElementId() == fromRoad->GetId())
            {
                // Node link is a non direct junction. The pivot road (fromRoad) is predecessor
                // to the checked road. Hence next link is in the other end, successor.
                nextLink      = checkRoad->GetLink(LinkType::SUCCESSOR);
                contact_point = ContactPointType::CONTACT_POINT_END;
            }
        }
    }

    if (nextLink == nullptr)
    {
        // end of road
        return false;
    }

    if (contact_point == ContactPointType::CONTACT_POINT_START)
    {
        nextLaneId = checkRoad->GetConnectedLaneIdAtS(nextLaneId, -1.0, 0.0);
    }
    else
    {
        nextLaneId = checkRoad->GetConnectedLaneIdAtS(nextLaneId, 0.0, -1.0);
    }

    // Check if next node is already visited
    for (size_t i = 0; i < visited_.size(); i++)
    {
        if (visited_[i]->link == nextLink)
        {
            // Already visited, ignore and return
            return false;
        }
    }

    // Check if next node is already among unvisited
    size_t i;
    for (i = 0; i < unvisited_.size(); i++)
    {
        if (unvisited_[i]->link == nextLink)
        {
            // Consider it, i.e. calc distance and potentially store it (if less than old)
            if (srcNode->dist + checkRoad->GetLength() < unvisited_[i]->dist)
            {
                unvisited_[i]->dist = srcNode->dist + checkRoad->GetLength();
            }
        }
    }

    if (i == unvisited_.size())
    {
        // link not visited before, add it
        PathNode* pNode     = new PathNode;
        pNode->dist         = srcNode->dist + checkRoad->GetLength();
        pNode->link         = nextLink;
        pNode->fromRoad     = checkRoad;
        pNode->fromLaneId   = nextLaneId;
        pNode->previous     = srcNode;
        pNode->contactPoint = contact_point;
        unvisited_.push_back(pNode);
    }

    return true;
}

int RoadPath::Calculate(double& dist, bool bothDirections, double maxDist)
{
    OpenDrive* odr = startPos_->GetOpenDrive();
    RoadLink*  link;
    Junction*  junction;
    Road*      startRoad   = odr->GetRoadById(startPos_->GetTrackId());
    Road*      targetRoad  = odr->GetRoadById(targetPos_->GetTrackId());
    Road*      pivotRoad   = startRoad;
    int        pivotLaneId = startPos_->GetLaneId();
    Road*      nextRoad;
    bool       found   = false;
    double     tmpDist = 0;
    size_t     i;

    // This method will find and measure the length of the shortest path
    // between a start position and a target position
    // The implementation is based on Dijkstra's algorithm
    // https://en.wikipedia.org/wiki/Dijkstra%27s_algorithm

    if (pivotRoad == nullptr)
    {
        LOG_ERROR("Invalid startpos road ID: {}", startPos_->GetTrackId());
        return -2;
    }

    if (targetRoad == nullptr)
    {
        LOG_ERROR("Invalid targetpos road ID: {}", targetPos_->GetTrackId());
        return -2;
    }

    for (i = 0; i < (bothDirections ? 2 : 1); i++)
    {
        ContactPointType contact_point = ContactPointType::CONTACT_POINT_START;
        if (bothDirections)
        {
            if (i == 0)
            {
                link = pivotRoad->GetLink(LinkType::PREDECESSOR);  // Find link to previous road or junction
            }
            else
            {
                contact_point = ContactPointType::CONTACT_POINT_END;
                link          = pivotRoad->GetLink(LinkType::SUCCESSOR);  // Find link to previous road or junction
            }
        }
        else
        {
            // Look only in forward direction, w.r.t. entity heading
            if (startPos_->GetHRelative() < M_PI_2 || startPos_->GetHRelative() > 3 * M_PI_2)
            {
                // Along road direction
                contact_point = ContactPointType::CONTACT_POINT_END;
                link          = pivotRoad->GetLink(LinkType::SUCCESSOR);  // Find link to next road or junction
            }
            else
            {
                // Opposite road direction
                link = pivotRoad->GetLink(LinkType::PREDECESSOR);  // Find link to previous road or junction
            }
        }

        if (link)
        {
            PathNode* pNode = new PathNode;
            pNode->link     = link;
            pNode->fromRoad = pivotRoad;

            if (contact_point == ContactPointType::CONTACT_POINT_END)
            {
                pivotLaneId = pivotRoad->GetConnectedLaneIdAtS(pivotLaneId, startPos_->GetS(), -1.0);
            }
            else if (contact_point == ContactPointType::CONTACT_POINT_START)
            {
                pivotLaneId = pivotRoad->GetConnectedLaneIdAtS(pivotLaneId, startPos_->GetS(), 0);
            }
            else
            {
                LOG_ERROR("Unexpected contact point type: {}", contact_point);
            }

            pNode->fromLaneId   = pivotLaneId;
            pNode->previous     = 0;
            pNode->contactPoint = contact_point;
            if (contact_point == ContactPointType::CONTACT_POINT_START)
            {
                pNode->dist = startPos_->GetS();  // distance to first road link is distance to start of road
            }
            else if (contact_point == ContactPointType::CONTACT_POINT_END)
            {
                pNode->dist = pivotRoad->GetLength() - startPos_->GetS();  // distance to end of road
            }

            unvisited_.push_back(pNode);
        }
    }

    if (startRoad == targetRoad)
    {
        dist = targetPos_->GetS() - startPos_->GetS();

        // Special case: On same road, distance is equal to delta s
        if (startPos_->GetLaneId() < 0)
        {
            if (startPos_->GetHRelative() > M_PI_2 && startPos_->GetHRelative() < 3 * M_PI_2)
            {
                // facing opposite road direction
                dist *= -1;
            }
        }
        else
        {
            // decreasing in lanes with positive IDs
            dist *= -1;

            if (startPos_->GetHRelative() < M_PI_2 || startPos_->GetHRelative() > 3 * M_PI_2)
            {
                // facing along road direction
                dist *= -1;
            }
        }

        return 0;
    }

    if (unvisited_.size() == 0)
    {
        // No links
        dist = 0;
        return -1;
    }

    for (i = 0; i < 100 && !found && unvisited_.size() > 0 && tmpDist < maxDist; i++)
    {
        found = false;

        // Find unvisited PathNode with shortest distance
        double minDist  = LARGE_NUMBER;
        idx_t  minIndex = 0;
        for (unsigned int j = 0; j < unvisited_.size(); j++)
        {
            if (unvisited_[j]->dist < minDist)
            {
                minIndex = j;
                minDist  = unvisited_[j]->dist;
            }
        }

        link        = unvisited_[minIndex]->link;
        tmpDist     = unvisited_[minIndex]->dist;
        pivotRoad   = unvisited_[minIndex]->fromRoad;
        pivotLaneId = unvisited_[minIndex]->fromLaneId;

        // - Inspect all unvisited neighbor nodes (links), measure edge (road) distance to that link
        // - Note the total distance
        // - If not already in invisited list, put it there.
        // - Update distance to this link if shorter than previously registered value
        if (link->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_ROAD)
        {
            // only one edge (road)
            nextRoad = odr->GetRoadById(link->GetElementId());

            if (nextRoad == targetRoad)
            {
                // Special case: On same road, distance is equal to delta s, direction considered
                if (link->GetContactPointType() == ContactPointType::CONTACT_POINT_START)
                {
                    tmpDist += targetPos_->GetS();
                }
                else
                {
                    tmpDist += nextRoad->GetLength() - targetPos_->GetS();
                }

                found = true;
            }
            else
            {
                CheckRoad(nextRoad, unvisited_[minIndex], pivotRoad, pivotLaneId);
            }
        }
        else if (link->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_JUNCTION)
        {
            // check all junction links (connecting roads) that has pivot road as incoming road
            junction = odr->GetJunctionById(link->GetElementId());
            if (junction == nullptr)
            {
                LOG_ERROR("Failed to lookup junction with id {}", link->GetElementId());
            }
            for (unsigned int j = 0; junction && j < junction->GetNoConnectionsFromRoadId(pivotRoad->GetId()); j++)
            {
                nextRoad = odr->GetRoadById(junction->GetConnectingRoadIdFromIncomingRoadId(pivotRoad->GetId(), j));
                if (nextRoad == nullptr)
                {
                    return 0;
                }

                if (nextRoad == targetRoad)  // target road reached
                {
                    ContactPointType contact_point = ContactPointType::CONTACT_POINT_UNDEFINED;
                    // if (nextRoad->IsSuccessor(pivotRoad, &contact_point) || nextRoad->IsPredecessor(pivotRoad, &contact_point))
                    if (pivotRoad->IsSuccessor(nextRoad, &contact_point) || pivotRoad->IsPredecessor(nextRoad, &contact_point))
                    {
                        if (contact_point == ContactPointType::CONTACT_POINT_START)
                        {
                            tmpDist += targetPos_->GetS();
                        }
                        else if (contact_point == ContactPointType::CONTACT_POINT_END)
                        {
                            tmpDist += nextRoad->GetLength() - targetPos_->GetS();
                        }
                        else
                        {
                            LOG_ERROR("Unexpected contact point {}", OpenDrive::ContactPointType2Str(contact_point));
                            return -1;
                        }
                    }
                    else
                    {
                        LOG_ERROR("Failed to check link in junction");
                        return -1;
                    }
                    found = true;
                }
                else
                {
                    CheckRoad(nextRoad, unvisited_[minIndex], pivotRoad, pivotLaneId);
                }
            }
        }

        // Mark pivot link as visited (move it from unvisited to visited)
        visited_.push_back(unvisited_[minIndex]);
        unvisited_.erase(unvisited_.begin() + minIndex);
    }

    if (found)
    {
        // Find out whether the path goes forward or backwards from starting position
        if (visited_.size() > 0)
        {
            RoadPath::PathNode* node = visited_.back();

            while (node)
            {
                if (node->previous == nullptr)
                {
                    // This is the first node - inspect whether it is in front or behind start position
                    bool isPred         = node->link == startRoad->GetLink(LinkType::PREDECESSOR);
                    bool isGTPi2        = abs(startPos_->GetHRelative()) > M_PI_2;
                    bool isLT3Pi2       = abs(startPos_->GetHRelative()) < 3 * M_PI / 2;
                    bool isSucc         = node->link == startRoad->GetLink(LinkType::SUCCESSOR);
                    bool isLTPi2        = !isGTPi2;
                    bool isGT3Pi2       = !isLT3Pi2;
                    bool isPredAndBack  = isPred && isGTPi2 && isLT3Pi2;
                    bool isSuccAndFront = isSucc && (isLTPi2 || isGT3Pi2);
                    if (isPredAndBack || isSuccAndFront)
                    {
                        direction_ = 1;
                    }
                    else
                    {
                        direction_ = -1;
                    }
                    firstNode_ = node;
                }
                node = node->previous;
            }
        }
    }

    dist = direction_ * tmpDist;

    // Also take intial heading of the start position into consideration for the sign of the distance
    if (startPos_->GetHRelativeDrivingDirection() > M_PI_2 && startPos_->GetHRelativeDrivingDirection() < 3 * M_PI_2)
    {
        dist *= -1;
    }

    return found ? 0 : -1;
}

RoadPath::~RoadPath()
{
    for (size_t i = 0; i < visited_.size(); i++)
    {
        delete (visited_[i]);
    }
    visited_.clear();

    for (size_t i = 0; i < unvisited_.size(); i++)
    {
        delete (unvisited_[i]);
    }
    unvisited_.clear();
}

OpenDrive::~OpenDrive()
{
    Clear();
}

void OpenDrive::Init()
{
    speed_unit_ = SpeedUnit::UNDEFINED;
}

void OpenDrive::Reset(bool reuse_odr)
{
    Clear(reuse_odr);
    if (!reuse_odr)
    {
        Init();
    }
}

idx_t OpenDrive::GetTrackIdxById(id_t id) const
{
    idx_t road_idx = FindRoadIdxById(id);
    if (road_idx == IDX_UNDEFINED)
    {
        LOG_ERROR("OpenDrive::GetTrackIdxById Error: Road id {} not found", id);
    }
    return road_idx;
}

id_t OpenDrive::GetTrackIdByIdx(idx_t idx) const
{
    if (idx < road_.size())
    {
        return (road_[idx]->GetId());
    }
    LOG_ERROR("OpenDrive::GetTrackIdByIdx: idx {} out of range [0:{}]", idx, road_.size());
    return ID_UNDEFINED;
}

bool OpenDrive::IsIndirectlyConnected(id_t road1_id, id_t road2_id, id_t*& connecting_road_id, int*& connecting_lane_id, int lane1_id, int lane2_id)
    const
{
    Road* road1 = GetRoadById(road1_id);
    Road* road2 = GetRoadById(road2_id);

    LinkType link_type[2] = {SUCCESSOR, PREDECESSOR};

    // Try both ends
    for (int k = 0; k < 2; k++)
    {
        RoadLink* link = road1->GetLink(link_type[k]);
        if (link == nullptr)
        {
            continue;
        }

        LaneSection* lane_section = 0;

        if (link->GetElementType() == RoadLink::ELEMENT_TYPE_ROAD)
        {
            if (link->GetElementId() == road2->GetId())
            {
                if (lane1_id != 0 && lane2_id != 0)
                {
                    // Check lane connected
                    if (link_type[k] == SUCCESSOR)
                    {
                        lane_section = road1->GetLaneSectionByIdx(road1->GetNumberOfLaneSections() - 1);
                    }
                    else if (link_type[k] == PREDECESSOR)
                    {
                        lane_section = road1->GetLaneSectionByIdx(0);
                    }
                    else
                    {
                        LOG_ERROR("Error LinkType {} not suppoered", link_type[k]);
                        return false;
                    }

                    if (lane_section == nullptr)
                    {
                        LOG_ERROR("Error lane section == 0");
                        return false;
                    }

                    Lane* lane = lane_section->GetLaneById(lane1_id);
                    (void)lane;
                    if (!(lane_section->GetConnectingLaneId(lane1_id, link_type[k]) == lane2_id))
                    {
                        return false;
                    }
                    // Now, check other end lane connectivitiy
                }
                return true;
            }
        }
        // check whether the roads are connected via a junction connecting road and specified lane
        else if (link->GetElementType() == RoadLink::ELEMENT_TYPE_JUNCTION)
        {
            Junction* junction = GetJunctionById(link->GetElementId());

            for (unsigned int i = 0; i < junction->GetNumberOfConnections(); i++)
            {
                Connection* connection = junction->GetConnectionByIdx(i);

                if (connection->GetIncomingRoad()->GetId() == road1_id)
                {
                    Road*     connecting_road = connection->GetConnectingRoad();
                    RoadLink* exit_link       = 0;

                    // Found a connecting road - first check if this is the second road
                    if (connecting_road->GetId() == road2_id)
                    {
                        // Check lanes
                        for (unsigned int j = 0; j < connection->GetNumberOfLaneLinks(); j++)
                        {
                            if (connection->GetLaneLink(j)->from_ == lane1_id && connection->GetLaneLink(j)->to_ == lane2_id)
                            {
                                return true;
                            }
                        }
                    }

                    // Then check if it connects to second road
                    if (connection->GetContactPoint() == ContactPointType::CONTACT_POINT_START)
                    {
                        exit_link = connecting_road->GetLink(SUCCESSOR);
                    }
                    else
                    {
                        exit_link = connecting_road->GetLink(PREDECESSOR);
                    }

                    if (exit_link->GetElementId() == road2_id)
                    {
                        // Finally check that lanes are connected through the junction
                        // Look at lane section and locate lane connecting both roads
                        // Assume connecting road has only one lane section
                        lane_section = connecting_road->GetLaneSectionByIdx(0);
                        if (lane_section == nullptr)
                        {
                            LOG_ERROR("Error lane section == 0");
                            return false;
                        }

                        for (unsigned int j = 0; j < lane_section->GetNumberOfLanes(); j++)
                        {
                            Lane*     lane                  = lane_section->GetLaneByIdx(j);
                            LaneLink* lane_link_predecessor = lane->GetLink(PREDECESSOR);
                            LaneLink* lane_link_successor   = lane->GetLink(SUCCESSOR);
                            if (lane_link_predecessor == nullptr || lane_link_successor == nullptr)
                            {
                                continue;
                            }
                            if ((connection->GetContactPoint() == ContactPointType::CONTACT_POINT_START &&
                                 lane_link_predecessor->GetId() == lane1_id && lane_link_successor->GetId() == lane2_id) ||
                                (connection->GetContactPoint() == ContactPointType::CONTACT_POINT_END && lane_link_predecessor->GetId() == lane2_id &&
                                 lane_link_successor->GetId() == lane1_id))
                            {
                                // Found link
                                if (connecting_road_id != 0)
                                {
                                    *connecting_road_id = connection->GetConnectingRoad()->GetId();
                                }
                                if (connecting_lane_id != 0)
                                {
                                    *connecting_lane_id = lane->GetId();
                                }
                                return true;
                            }
                        }
                    }
                }
            }
        }
        else
        {
            LOG_ERROR("Error: LinkElementType {} unsupported", link->GetElementType());
        }
    }

    LOG_ERROR("Link not found");

    return false;
}

int OpenDrive::CheckConnectedRoad(Road* road, ContactPointType expected_contact_point_type, RoadLink* link)
{
    if (link == nullptr)
    {
        return -1;
    }

    if (link->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_ROAD)
    {
        if (link->GetElementId() == road->GetId())
        {
            if (link->GetContactPointType() != expected_contact_point_type)
            {
                LOG_DEBUG("Found connecting road from other end, but contact point is wrong (expected START, got {})",
                          ContactPointType2Str(link->GetContactPointType()).c_str());
                return -1;
            }
        }
    }

    return 0;
}

int OpenDrive::CheckJunctionConnection(Junction* junction, Connection* connection) const
{
    if (junction == nullptr)
    {
        return -1;
    }

    // Check if junction is referred to from the connected road
    Road* road = connection->GetConnectingRoad();
    if (road == nullptr)
    {
        LOG_ERROR("Error no connecting road");
        return -1;
    }

    RoadLink* link[2];
    link[0] = road->GetLink(LinkType::PREDECESSOR);
    link[1] = road->GetLink(LinkType::SUCCESSOR);
    for (int i = 0; i < 2; i++)
    {
        if (link[i] != nullptr)
        {
            if (junction->GetType() == Junction::JunctionType::DIRECT)
            {
                if ((i == 0 &&  // link points to predecessor
                     connection->GetContactPoint() == ContactPointType::CONTACT_POINT_START &&
                     link[i]->GetContactPointType() == ContactPointType::CONTACT_POINT_JUNCTION && link[i]->GetElementId() != junction->GetId()) ||
                    (i == 1 &&  // link points to successor
                     connection->GetContactPoint() == ContactPointType::CONTACT_POINT_END &&
                     link[i]->GetContactPointType() == ContactPointType::CONTACT_POINT_JUNCTION && link[i]->GetElementId() != junction->GetId()))
                {
                    LOG_ERROR("Expected direct junction linkedRoad to connect back to junction id {}, found id {}",
                              junction->GetId(),
                              link[i]->GetElementId());
                    return -1;
                }

                if (link[i]->GetContactPointType() == ContactPointType::CONTACT_POINT_JUNCTION && link[i]->GetElementId() == junction->GetId())
                {
                    // Create counter connections, treating linkedRoad as incomingRoad
                    // Find out contact point for original incoming road
                    ContactPointType new_contact_point = ContactPointType::CONTACT_POINT_UNDEFINED;
                    if (connection->GetIncomingRoad()->GetLink(LinkType::SUCCESSOR) &&
                        connection->GetIncomingRoad()->GetLink(LinkType::SUCCESSOR)->GetElementId() == junction->GetId())
                    {
                        new_contact_point = ContactPointType::CONTACT_POINT_END;
                    }
                    else if (connection->GetIncomingRoad()->GetLink(LinkType::PREDECESSOR) &&
                             connection->GetIncomingRoad()->GetLink(LinkType::PREDECESSOR)->GetElementId() == junction->GetId())
                    {
                        new_contact_point = ContactPointType::CONTACT_POINT_START;
                    }
                    else
                    {
                        LOG_ERROR("Failed to find out contactpoint of direct junction incoming road");
                        return -1;
                    }

                    // Check that it does not already exist
                    Connection* new_connection = 0;
                    for (unsigned int k = 0; k < junction->GetNumberOfConnections(); k++)
                    {
                        if (junction->GetConnectionByIdx(k)->GetConnectingRoad() == connection->GetIncomingRoad() &&
                            junction->GetConnectionByIdx(k)->GetIncomingRoad() == connection->GetConnectingRoad())
                        {
                            new_connection = junction->GetConnectionByIdx(k);
                            break;
                        }
                    }
                    if (!new_connection)
                    {
                        new_connection = new Connection(connection->GetConnectingRoad(), connection->GetIncomingRoad(), new_contact_point);
                        for (unsigned int j = 0; j < connection->GetNumberOfLaneLinks(); j++)
                        {
                            JunctionLaneLink* tmp_link = connection->GetLaneLink(j);
                            new_connection->AddJunctionLaneLink(tmp_link->to_, tmp_link->from_);
                        }
                        junction->AddConnection(new_connection);
                    }
                }
            }
            else
            {
                if (link[i]->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_ROAD)
                {
                    if (link[i]->GetElementId() != connection->GetIncomingRoad()->GetId())
                    {
                        // Check connection from this outgoing road
                        Road* roadc = GetRoadById(link[i]->GetElementId());
                        if (roadc == nullptr)
                        {
                            LOG_ERROR("Failed to resolve road {} in junction {}", link[i]->GetElementId(), junction->GetId());
                            return 0;
                        }
                        RoadLink* link2[2];
                        link2[0] = roadc->GetLink(LinkType::PREDECESSOR);
                        link2[1] = roadc->GetLink(LinkType::SUCCESSOR);
                        for (int j = 0; j < 2; j++)
                        {
                            if (link2[j] != nullptr)
                            {
                                if (link2[j]->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_JUNCTION &&
                                    link2[j]->GetElementId() == junction->GetId())
                                {
                                    // Now finally find the reverse link
                                    for (unsigned int k = 0; k < junction->GetNumberOfConnections(); k++)
                                    {
                                        if (junction->GetConnectionByIdx(k)->GetIncomingRoad() == roadc)
                                        {
                                            // Sharing same connecting road?
                                            if (junction->GetConnectionByIdx(k)->GetConnectingRoad() == connection->GetConnectingRoad())
                                            {
                                                return 0;
                                            }
                                        }
                                    }

                                    // Create counter connections on other side of connecting road
                                    LinkType  newLinkType = (i == 0 ? LinkType::PREDECESSOR : LinkType::SUCCESSOR);
                                    RoadLink* newLink     = connection->GetConnectingRoad()->GetLink(newLinkType);
                                    if (newLink && newLink->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_ROAD)
                                    {
                                        ContactPointType new_contact_point = connection->GetContactPoint() == ContactPointType::CONTACT_POINT_END
                                                                                 ? ContactPointType::CONTACT_POINT_START
                                                                                 : ContactPointType::CONTACT_POINT_END;

                                        // Create new connection to the connecting road from other side
                                        Connection* newConnection =
                                            new Connection(GetRoadById(newLink->GetElementId()), connection->GetConnectingRoad(), new_contact_point);

                                        // Add lane links
                                        LaneSection* ls = newConnection->GetConnectingRoad()->GetLaneSectionByIdx(
                                            newLinkType == LinkType::PREDECESSOR ? 0
                                                                                 : newConnection->GetConnectingRoad()->GetNumberOfLaneSections() - 1);
                                        for (unsigned int l = 0; l < ls->GetNumberOfLanes(); l++)
                                        {
                                            Lane* lane = ls->GetLaneByIdx(l);
                                            if (lane->GetLink(newLinkType))
                                            {
                                                int from_id = lane->GetId();
                                                int to_id   = lane->GetLink(newLinkType)->GetId();
                                                newConnection->AddJunctionLaneLink(to_id, from_id);
                                            }
                                        }

                                        if (newConnection->GetNumberOfLaneLinks() > 0)
                                        {
                                            junction->AddConnection(newConnection);
                                            LOG_DEBUG("Add missing junction {} counter connection, road {} -> {}",
                                                      junction->GetId(),
                                                      newConnection->GetConnectingRoad()->GetIdStr(),
                                                      newConnection->GetIncomingRoad()->GetIdStr());
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                else if (link[i]->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_JUNCTION)
                {
                    Junction* junction2 = GetJunctionById(link[i]->GetElementId());
                    if (junction2 == nullptr)
                    {
                        LOG_ERROR("Failed to resolve junction {} in junction {}", link[i]->GetElementId(), junction->GetId());
                        return 0;
                    }
                    for (unsigned int j = 0; j < junction2->GetNumberOfConnections(); j++)
                    {
                        Connection* connection2 = junction2->GetConnectionByIdx(j);
                        if (connection2->GetIncomingRoad() == road)
                        {
                            // Check if this connection is already present
                            for (unsigned int k = 0; k < junction->GetNumberOfConnections(); k++)
                            {
                                if (junction->GetConnectionByIdx(k)->GetIncomingRoad() == connection2->GetConnectingRoad() &&
                                    junction->GetConnectionByIdx(k)->GetConnectingRoad() == connection2->GetIncomingRoad())
                                {
                                    return 0;
                                }
                            }

                            // Create counter connections
                            Connection* newConnection =
                                new Connection(connection2->GetConnectingRoad(), connection2->GetIncomingRoad(), connection2->GetContactPoint());
                            for (unsigned int l = 0; l < connection2->GetNumberOfLaneLinks(); l++)
                            {
                                JunctionLaneLink* tmp_link = connection2->GetLaneLink(l);
                                newConnection->AddJunctionLaneLink(tmp_link->to_, tmp_link->from_);
                            }

                            if (newConnection->GetNumberOfLaneLinks() > 0)
                            {
                                junction->AddConnection(newConnection);
                                LOG_DEBUG("Add missing junction {} counter (junction) connection, road {} -> {}",
                                          junction->GetId(),
                                          newConnection->GetConnectingRoad()->GetIdStr(),
                                          newConnection->GetIncomingRoad()->GetIdStr());
                            }
                        }
                    }
                }
            }
        }
    }

    return -1;
}

int OpenDrive::CheckLink(Road* road, RoadLink* link, ContactPointType expected_contact_point_type)
{
    // does this connection exist in the other direction?
    if (link->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_ROAD)
    {
        Road* connecting_road = GetRoadById(link->GetElementId());
        if (connecting_road != nullptr)
        {
            if (CheckConnectedRoad(road, expected_contact_point_type, connecting_road->GetLink(LinkType::PREDECESSOR)) == 0)
            {
                return 0;
            }
            else if (CheckConnectedRoad(road, expected_contact_point_type, connecting_road->GetLink(LinkType::SUCCESSOR)) == 0)
            {
                return 0;
            }
            else
            {
                LOG_WARN("Warning: Reversed road link {}->{} not found. Might be a flaw in the OpenDRIVE description.",
                         road->GetId(),
                         connecting_road->GetId());
            }
        }
    }
    else if (link->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_JUNCTION)
    {
        Junction* junction = GetJunctionById(link->GetElementId());

        // Check all outgoing connections
        if (junction == nullptr)
        {
            LOG_ERROR("Info: Junction id {}, referred to by road {}, does not exist", link->GetElementId(), road->GetId());
            return -1;
        }

        unsigned int nrConnections = junction->GetNumberOfConnections();
        for (unsigned int i = 0; i < nrConnections; i++)
        {
            Connection* connection = junction->GetConnectionByIdx(i);

            if (connection->GetIncomingRoad() == road)
            {
                CheckJunctionConnection(junction, connection);
            }
        }
    }

    return 0;
}

int OpenDrive::CheckConnections()
{
    int counter = 0;

    for (auto road : road_)
    {
        RoadLink* link;
        // Check for connections
        if ((link = road->GetLink(LinkType::PREDECESSOR)) != nullptr)
        {
            // resolve road ID
            CheckLink(road, link, ContactPointType::CONTACT_POINT_START);
        }
        if ((link = road->GetLink(LinkType::SUCCESSOR)) != nullptr)
        {
            CheckLink(road, link, ContactPointType::CONTACT_POINT_END);
        }
    }

    return counter;
}

void OpenDrive::Print() const
{
    LOG_INFO("Roads:");
    for (Road* road : road_)
    {
        road->Print();
    }

    LOG_INFO("junctions");
    for (size_t i = 0; i < junction_.size(); i++)
    {
        junction_[i]->Print();
    }
}

void OpenDrive::EstablishUniqueIds(pugi::xml_node& parent, const std::string& name, std::vector<std::pair<id_t, std::string>>& ids)
{
    // First loop through all roads to establish unique road ids
    id_t id_next    = 0;
    id_t id_current = ID_UNDEFINED;

    for (auto node : parent.children(name.c_str()))
    {
        std::string id_str = node.attribute("id").value();

        uint64_t id_long = node.attribute("id").as_ullong();
        if (IsNumber(id_str, 10) && id_long <= ID_MAX)
        {
            // this id has priority, change any same id
            id_current = static_cast<id_t>(id_long);
            for (size_t i = 0; i < ids.size(); i++)
            {
                if (ids[i].first == id_current)
                {
                    // conflict: replace previously assigned id with new one
                    LOG_WARN("{} internal ID conflict, updating former {} -> {} with {}", name, ids[i].second, id_current, id_next);
                    ids[i].first = id_next++;
                }
            }
            if (id_current >= id_next)
            {
                id_next = id_current + 1;
            }
        }
        else
        {
            // string ID not a valid integer number, assign new id
            if (id_next <= ID_MAX)
            {
                if (id_long == ID_UNDEFINED)
                {
                    LOG_INFO("Found {} with reserved ID {}", name, ID_UNDEFINED);
                }
                LOG_INFO("Assign internal id {} for {} {}", id_next, name, id_str);
            }
            id_current = id_next++;
        }

        if (id_current > ID_MAX)
        {
            LOG_ERROR_AND_QUIT("Error: Out of internal IDs while processing {} {}", name, id_str);
        }

        ids.push_back(std::make_pair(id_current, id_str));
    }
}

id_t OpenDrive::LookupIdFromStr(std::vector<std::pair<id_t, std::string>>& ids, const std::string& id_str)
{
    std::vector<std::pair<id_t, std::string>>::iterator itr =
        std::find_if(ids.begin(), ids.end(), [&id_str](const std::pair<id_t, std::string>& id) { return id.second == id_str; });
    if (itr != ids.end())
    {
        return itr->first;
    }
    return ID_UNDEFINED;
}

id_t OpenDrive::LookupRoadIdFromStr(const std::string& id_str)
{
    id_t id = LookupIdFromStr(road_ids_, id_str);

    return id;
}

id_t OpenDrive::LookupJunctionIdFromStr(const std::string& id_str)
{
    if (id_str == "-1")
    {
        return ID_UNDEFINED;
    }

    id_t id = LookupIdFromStr(junction_ids_, id_str);

    if (id == ID_UNDEFINED)
    {
        LOG_DEBUG("Failed to lookup junction id from string {}", id_str);
    }

    return id;
}

Outline* roadmanager::OpenDrive::CreateContinuousRepeatOutline(Road*  r,
                                                               id_t   ids,
                                                               double s,
                                                               double t,
                                                               double heading,
                                                               double length,
                                                               double rs,
                                                               double rlength,
                                                               double rwidthStart,
                                                               double rwidthEnd,
                                                               double rheightStart,
                                                               double rheightEnd,
                                                               double rtStart,
                                                               double rtEnd,
                                                               double rzOffsetStart,
                                                               double rzOffsetEnd)
{
    // inter-distance is zero, treat as outline
    Outline* outline = new Outline(ids, Outline::FillType::FILL_TYPE_UNDEFINED, true);
    if (outline == nullptr)
    {
        LOG_ERROR("Failed to create outline {}", ids);
        return nullptr;
    }
    else
    {
        outline->contourType_ = Outline::ContourType::CONTOUR_TYPE_QUAD_STRIP;

        const double max_segment_length = 10.0;

        // find smallest value of length and rlength, but between SMALL_NUMBER and max_segment_length
        double segment_length = max_segment_length;
        if (length > SMALL_NUMBER && length < segment_length)
        {
            segment_length = length;
        }
        if (rlength > SMALL_NUMBER && rlength < segment_length)
        {
            segment_length = rlength;
        }

        unsigned int n_segments = static_cast<unsigned int>((MAX(1.0, rlength / segment_length)));

        // Create outline polygon, visiting corners counter clockwise
        for (unsigned int i = 0; i < 2; i++)
        {
            for (unsigned int j = 0; j < n_segments + 1; j++)
            {
                double       factor  = static_cast<double>((i == 0 ? j : (n_segments - j))) / n_segments;
                const double min_dim = 0.05;
                double       w_start = rwidthStart;
                double       w_end   = rwidthEnd;
                double       h_start = rheightStart;
                double       h_end   = rheightEnd;

                if (w_start < SMALL_NUMBER && w_end < SMALL_NUMBER)
                {
                    w_start = w_end = min_dim;
                }
                if (h_start < SMALL_NUMBER && h_end < SMALL_NUMBER)
                {
                    h_start = h_end = min_dim;
                }

                double         w_local = w_start + factor * (w_end - w_start);
                OutlineCorner* corner  = static_cast<OutlineCorner*>(
                    new OutlineCornerRoad(r->GetId(),
                                          rs + factor * rlength,
                                          rtStart + factor * (rtEnd - rtStart) + (i == 0 ? -w_local / 2.0 : w_local / 2.0),
                                          rzOffsetStart + factor * (rzOffsetEnd - rzOffsetStart),
                                          h_start + factor * (h_end - h_start),
                                          s,
                                          t,
                                          heading));

                outline->AddCorner(corner);
            }
        }
    }

    return outline;
}

id_t roadmanager::OpenDrive::GenerateRoadId()
{
    id_t max_id = 0;
    auto it     = std::max_element(road_.begin(), road_.end(), [](const auto& a, const auto& b) { return a->GetId() < b->GetId(); });

    if (it != road_.end())
    {
        max_id = (*it)->GetId();
    }
    return max_id + 1;
}

void OpenDrive::GlobalFriction::Set(double friction)
{
    if (!set_)
    {
        // set first friction value
        friction_ = friction;
        set_      = true;
    }
    else if (!NEAR_NUMBERS(friction, friction_))
    {
        // multiple friciton values in the road network, reset global friction value accordingly
        friction_ = std::nan("");
    }
}

double OpenDrive::GlobalFriction::Get() const
{
    return friction_;
}

void OpenDrive::GlobalFriction::Reset()
{
    set_      = false;
    friction_ = FRICTION_DEFAULT;
}

GeoReference* OpenDrive::GetGeoReference()
{
    return &geo_ref_;
}

std::string OpenDrive::GetGeoReferenceOriginalString() const
{
    return geo_ref_.orig_georef_str_;
}

std::string OpenDrive::GetGeoReferenceAsString() const
{
    std::ostringstream out;
    if (!std::isnan(geo_ref_.lat_0_) && !std::isnan(geo_ref_.lon_0_))
    {
        out.precision(13);
        out << "+proj=" << geo_ref_.proj_ << " +lat_0=" << std::fixed << geo_ref_.lat_0_ << " +lon_0=" << std::fixed << geo_ref_.lon_0_;
    }
    return out.str();
}

void OpenDrive::ParseGeoLocalization(const std::string& geoLocalization)
{
    std::map<std::string, std::string> attributes;
    char                               space_char     = ' ';
    char                               asignment_char = '=';

    // store complete original string as is
    geo_ref_.orig_georef_str_ = geoLocalization;

    // Get each attribute of geoReference
    std::stringstream sstream(geoLocalization);
    std::string       attribute = "";
    while (std::getline(sstream, attribute, space_char))
    {
        std::stringstream sstream_attrib(attribute);
        std::string       key_value       = "";
        std::string       attribute_key   = "";
        std::string       attribute_value = "";
        // Get key and value of each attribute
        while (std::getline(sstream_attrib, key_value, asignment_char))
        {
            // Keys starts with a + character
            if (key_value.rfind('+', 0) == 0)
            {
                attribute_key = key_value;
            }
            else
            {
                attribute_value = key_value;
            }
        }
        attributes.emplace(attribute_key, attribute_value);
    }

    for (const auto& attr : attributes)
    {
        if (attr.first == "+a")
        {
            geo_ref_.a_ = std::stod(attr.second);
        }
        else if (attr.first == "+axis")
        {
            geo_ref_.axis_ = attr.second;
        }
        else if (attr.first == "+b")
        {
            geo_ref_.b_ = std::stod(attr.second);
        }
        else if (attr.first == "+ellps")
        {
            geo_ref_.ellps_ = attr.second;
        }
        else if (attr.first == "+k" || attr.first == "+k_0")
        {
            // +k and +k_0 are aliases for the same scale factor parameter in PROJ
            geo_ref_.k_ = std::stod(attr.second);
        }
        else if (attr.first == "+lat_0")
        {
            geo_ref_.lat_0_ = std::stod(attr.second);
        }
        else if (attr.first == "+lon_0")
        {
            geo_ref_.lon_0_ = std::stod(attr.second);
        }
        else if (attr.first == "+lon_wrap")
        {
            geo_ref_.lon_wrap_ = std::stod(attr.second);
        }
        else if (attr.first == "+over")
        {
            geo_ref_.over_ = std::stod(attr.second);
        }
        else if (attr.first == "+pm")
        {
            geo_ref_.pm_ = attr.second;
        }
        else if (attr.first == "+proj")
        {
            geo_ref_.proj_ = attr.second;
        }
        else if (attr.first == "+units")
        {
            geo_ref_.units_ = attr.second;
        }
        else if (attr.first == "+vunits")
        {
            geo_ref_.vunits_ = attr.second;
        }
        else if (attr.first == "+x_0")
        {
            geo_ref_.x_0_ = std::stod(attr.second);
        }
        else if (attr.first == "+y_0")
        {
            geo_ref_.y_0_ = std::stod(attr.second);
        }
        else if (attr.first == "+datum")
        {
            geo_ref_.datum_ = attr.second;
        }
        else if (attr.first == "+geoidgrids")
        {
            geo_ref_.geo_id_grids_ = attr.second;
        }
        else if (attr.first == "+zone")
        {
            geo_ref_.zone_ = std::stod(attr.second);
        }
        else if (attr.first == "+towgs84")
        {
            geo_ref_.towgs84_ = std::stoi(attr.second);
        }
        else if (attr.first == "+no_defs")
        {
        }
    }

    if (std::isnan(geo_ref_.lat_0_) || std::isnan(geo_ref_.lon_0_))
    {
        LOG_WARN("cannot parse georeference: '{}'. Using default values.", geoLocalization);
        geo_ref_.lat_0_ = 0.0;
        geo_ref_.lon_0_ = 0.0;
    }

#ifdef _USE_PROJ
    proj_context_ = proj_context_create();
    if (proj_context_ == nullptr)
    {
        LOG_ERROR("Failed to create PROJ context for georeference: '{}'", geoLocalization);
        return;
    }

    const std::string geo_reference_2d = GeoReference2D(geoLocalization);
    PJ* geo_to_cartesian = proj_create_crs_to_crs(static_cast<PJ_CONTEXT*>(proj_context_), "EPSG:4326", geo_reference_2d.c_str(), nullptr);
    if (geo_to_cartesian == nullptr)
    {
        LOG_ERROR("Failed to create PROJ transformation from WGS84 to georeference: '{}'", geoLocalization);
        return;
    }

    geo_to_cartesian_ = proj_normalize_for_visualization(static_cast<PJ_CONTEXT*>(proj_context_), geo_to_cartesian);
    proj_destroy(geo_to_cartesian);
    if (geo_to_cartesian_ == nullptr)
    {
        LOG_ERROR("Failed to normalize PROJ transformation from WGS84 to georeference: '{}'", geoLocalization);
        return;
    }

    PJ* cartesian_to_geo = proj_create_crs_to_crs(static_cast<PJ_CONTEXT*>(proj_context_), geo_reference_2d.c_str(), "EPSG:4326", nullptr);
    if (cartesian_to_geo == nullptr)
    {
        LOG_ERROR("Failed to create PROJ transformation from georeference to WGS84: '{}'", geoLocalization);
        return;
    }

    cartesian_to_geo_ = proj_normalize_for_visualization(static_cast<PJ_CONTEXT*>(proj_context_), cartesian_to_geo);
    proj_destroy(cartesian_to_geo);
    if (cartesian_to_geo_ == nullptr)
    {
        LOG_ERROR("Failed to normalize PROJ transformation from georeference to WGS84: '{}'", geoLocalization);
    }
#endif
}

bool OpenDrive::GeoPositionToCartesian(double latitude, double longitude, double& x, double& y) const
{
#ifdef _USE_PROJ
    PJ* transform = static_cast<PJ*>(geo_to_cartesian_);
    if (transform == nullptr)
    {
        return false;
    }

    PJ_COORD result = proj_trans(transform, PJ_FWD, proj_coord(longitude, latitude, 0.0, 0.0));
    if (proj_errno(transform) != 0 || !std::isfinite(result.xy.x) || !std::isfinite(result.xy.y))
    {
        return false;
    }

    x = result.xy.x;
    y = result.xy.y;
    return true;
#else
    LOG_WARN_ONCE("GeoPositionToCartesian is unavailable because esmini was built without USE_PROJ");
    static_cast<void>(latitude);
    static_cast<void>(longitude);
    static_cast<void>(x);
    static_cast<void>(y);
    return false;
#endif
}

bool OpenDrive::CartesianToGeoPosition(double x, double y, double& latitude, double& longitude) const
{
#ifdef _USE_PROJ
    PJ* transform = static_cast<PJ*>(cartesian_to_geo_);
    if (transform == nullptr)
    {
        return false;
    }

    PJ_COORD result = proj_trans(transform, PJ_FWD, proj_coord(x, y, 0.0, 0.0));
    if (proj_errno(transform) != 0 || !std::isfinite(result.lp.lam) || !std::isfinite(result.lp.phi))
    {
        return false;
    }

    longitude = result.lp.lam;
    latitude  = result.lp.phi;
    return true;
#else
    LOG_WARN_ONCE("CartesianToGeoPosition is unavailable because esmini was built without USE_PROJ");
    static_cast<void>(x);
    static_cast<void>(y);
    static_cast<void>(latitude);
    static_cast<void>(longitude);
    return false;
#endif
}

std::string OpenDrive::GetGeoOffsetOriginalString() const
{
    return geo_offset_.orig_geooffset_str_;
}

bool OpenDrive::LoadSignalsByCountry(const std::string& country)
{
    std::string sign_filename = "traffic_signals/" + country + "_traffic_signals.txt";
    bool        found         = false;

    std::string file_path =
        LocateFile(sign_filename, {DirNameOf(SE_Env::Inst().GetEXEFilePath()) + "/../resources", "./resources"}, "Traffic sign mapping file", found);

    if (found)
    {
        // assuming the file is text
        std::ifstream fs;
        fs.open(file_path.c_str());

        if (fs.fail())
        {
            LOG_ERROR("Failed to load traffic signals file {}", file_path);
        }
        else
        {
            const char  delimiter = '=';
            std::string line;
            // process each line in turn
            while (std::getline(fs, line))
            {
                std::stringstream sstream(country + line);
                std::string       key   = "";
                std::string       value = "";

                std::getline(sstream, key, delimiter);
                std::getline(sstream, value, delimiter);

                signals_types_.emplace(key, value);
            }

            fs.close();
        }
    }
    else
    {
        LOG_WARN("Traffic sign mapping file {} not located", sign_filename);
        return false;
    }

    return true;
}

void Position::Init()
{
    track_id_               = ID_UNDEFINED;
    lane_id_                = 0;
    s_                      = 0.0;
    t_trajectory_           = 0.0;
    t_                      = 0.0;
    offset_                 = 0.0;
    x_                      = 0.0;
    y_                      = 0.0;
    z_                      = 0.0;
    h_                      = 0.0;
    p_                      = 0.0;
    r_                      = 0.0;
    velX_                   = 0.0;
    velY_                   = 0.0;
    velZ_                   = 0.0;
    accX_                   = 0.0;
    accY_                   = 0.0;
    accZ_                   = 0.0;
    h_rate_                 = 0.0;
    p_rate_                 = 0.0;
    r_rate_                 = 0.0;
    h_acc_                  = 0.0;
    p_acc_                  = 0.0;
    r_acc_                  = 0.0;
    h_offset_               = 0.0;
    h_road_                 = 0.0;
    h_relative_             = 0.0;
    z_relative_             = 0.0;
    curvature_              = 0.0;
    p_road_                 = 0.0;
    p_relative_             = 0.0;
    r_road_                 = 0.0;
    r_relative_             = 0.0;
    roadSuperElevationPrim_ = 0.0;
    z_roadPrimPrim_         = 0.0;
    z_roadPrim_             = 0.0;
    rel_pos_                = 0;
    direction_mode_         = DirectionMode::ALONG_S;  // Default is along road construction direction
    type_                   = PositionType::NORMAL;
    snapToLaneTypes_        = Lane::LaneType::LANE_TYPE_ANY_DRIVING;
    status_                 = 0;
    lockOnLane_             = false;
    osi_x_                  = 0.0;
    osi_y_                  = 0.0;
    osi_z_                  = 0.0;

    z_road_              = 0.0;
    z_centerline_        = 0.0;
    track_idx_           = IDX_UNDEFINED;
    geometry_idx_        = IDX_UNDEFINED;
    lane_section_idx_    = IDX_UNDEFINED;
    lane_idx_            = IDX_UNDEFINED;
    elevation_idx_       = IDX_UNDEFINED;
    super_elevation_idx_ = IDX_UNDEFINED;
    osi_point_idx_       = IDX_UNDEFINED;
    route_               = 0;
    trajectory_          = 0;

    mode_set_    = 0;
    mode_update_ = 0;
    mode_init_   = 0;
    SetModeDefault(PosModeType::SET);
    SetModeDefault(PosModeType::UPDATE);
    SetModeDefault(PosModeType::INIT);

    route_waypoint_s_   = 0.0;
    route_waypoint_dir_ = 0;

    has_explicit_lane_layer_ = false;
    explicit_lane_layer_     = LAYER_PERMANENT;
}

Position::Position()
{
    Init();
}

Position::Position(id_t track_id, double s, double t)
{
    Init();
    SetTrackPos(track_id, s, t);
}

Position::Position(id_t track_id, int lane_id, double s, double offset)
{
    Init();
    SetLanePos(track_id, lane_id, s, offset);
}

Position::Position(double x, double y, double z, double h, double p, double r)
{
    Init();
    SetInertiaPos(x, y, z, h, p, r);
}

Position::Position(double x, double y, double z, double h, double p, double r, bool calculateTrackPosition)
{
    Init();
    SetInertiaPos(x, y, z, h, p, r, calculateTrackPosition);
}

Position::Position(const Position& other)
{
    Init();
    Duplicate(other);
}

Position& Position::operator=(const Position& other)
{
    Init();
    this->Duplicate(other);
    return *this;
}

Position::~Position()
{
    if (route_ != nullptr)
    {
        delete route_;
        route_ = nullptr;
    }
}

Position::Position(Position&& other)
{
    Init();
    Duplicate(other);
    if (other.route_ != nullptr)
    {
        delete other.route_;
        other.route_ = nullptr;
    }
}

Position& Position::operator=(Position&& other)
{
    this->Duplicate(other);
    if (route_ != nullptr)
    {
        delete route_;
        route_ = nullptr;
    }
    return *this;
}

void Position::CopyLocation(const Position& from)
{
    if (this == &from)
    {
        return;
    }

    // copy only specific fields
    x_                      = from.x_;
    y_                      = from.y_;
    z_                      = from.z_;
    h_                      = from.h_;
    p_                      = from.p_;
    r_                      = from.r_;
    h_relative_             = from.h_relative_;
    p_relative_             = from.p_relative_;
    r_relative_             = from.r_relative_;
    z_relative_             = from.z_relative_;
    h_road_                 = from.h_road_;
    p_road_                 = from.p_road_;
    r_road_                 = from.r_road_;
    s_                      = from.s_;
    t_                      = from.t_;
    track_id_               = from.track_id_;
    lane_id_                = from.lane_id_;
    offset_                 = from.offset_;
    curvature_              = from.curvature_;
    elevation_idx_          = from.elevation_idx_;
    track_idx_              = from.track_idx_;
    lane_idx_               = from.lane_idx_;
    geometry_idx_           = from.geometry_idx_;
    z_road_                 = from.z_road_;
    z_centerline_           = from.z_centerline_;
    z_roadPrim_             = from.z_roadPrim_;
    z_roadPrimPrim_         = from.z_roadPrimPrim_;
    h_offset_               = from.h_offset_;
    lane_section_idx_       = from.lane_section_idx_;
    osi_point_idx_          = from.osi_point_idx_;
    roadmarkline_idx_       = from.roadmarkline_idx_;
    roadmarktype_idx_       = from.roadmarktype_idx_;
    roadmark_idx_           = from.roadmark_idx_;
    roadSuperElevationPrim_ = from.roadSuperElevationPrim_;
    routeStrategy_          = from.routeStrategy_;
    route_waypoint_s_       = from.route_waypoint_s_;
    route_waypoint_dir_     = from.route_waypoint_dir_;
}

void Position::CopyState(const Position& from)
{
    if (this == &from)
    {
        return;
    }

    // copy only specific fields
    velX_   = from.velX_;
    velY_   = from.velY_;
    velZ_   = from.velZ_;
    accX_   = from.accX_;
    accY_   = from.accY_;
    accZ_   = from.accZ_;
    h_rate_ = from.h_rate_;
    p_rate_ = from.p_rate_;
    r_rate_ = from.r_rate_;
    h_acc_  = from.h_acc_;
    p_acc_  = from.p_acc_;
    r_acc_  = from.r_acc_;
    status_ = from.status_;
}

void roadmanager::Position::CopyConfig(const Position& from)
{
    if (this == &from)
    {
        return;
    }

    // copy only specific fields
    mode_init_       = from.mode_init_;
    mode_set_        = from.mode_set_;
    mode_update_     = from.mode_update_;
    direction_mode_  = from.direction_mode_;
    type_            = from.type_;
    relative_        = from.relative_;
    snapToLaneTypes_ = from.snapToLaneTypes_;
    lockOnLane_      = from.lockOnLane_;
    rel_pos_         = from.rel_pos_;
    t_trajectory_    = from.t_trajectory_;

    has_explicit_lane_layer_ = from.has_explicit_lane_layer_;
    explicit_lane_layer_     = from.explicit_lane_layer_;
}

void Position::Duplicate(const Position& from)
{
    if (this == &from)
    {
        return;
    }

    CopyConfig(from);
    CopyLocation(from);
    CopyState(from);
}

void Position::Clean()
{
    if (route_ != nullptr)
    {
        delete route_;
        route_ = nullptr;
    }

    if (trajectory_ != nullptr)
    {
        delete trajectory_;
        trajectory_ = nullptr;
    }
}

bool Position::LoadOpenDrive(const char* filename)
{
    return GetOpenDrive()->LoadOpenDriveFile(filename);
}

bool Position::LoadOpenDrive(const OpenDrive* odr)
{
    *GetOpenDrive() = *odr;
    return (GetOpenDrive() != nullptr);
}

bool Position::LoadOpenDriveFromXMLString(const char* xml_string)
{
    return GetOpenDrive()->LoadOpenDriveFromXMLString(xml_string);
}

OpenDrive* Position::GetOpenDrive()
{
    static OpenDrive od;
    return &od;
}

static double GetMaxSegmentLen(const Position* pivot, const Position* pos, double min, double max, double resScale, bool& osi_requirement)
{
    double max_segment_length;

    // Consider local vertical change rate, including pitch and roll change rates and influence of banked curvature
    // the tesselation (triangulation) of road surface model

    double zRoadPrimPrim          = pos->GetZRoadPrimPrim();
    double roadSuperElevationPrim = pos->GetRoadSuperElevationPrim();
    double roadXYCurvature        = pos->GetCurvature();
    double rollAngle              = pos->GetR();

    // calculate a combined factor 1. pitch change rate, 2. roll change rate, and 3. combo curvature and roll angle (local pitch change rate)
    double polygonDensityFactor = sqrt(pow(zRoadPrimPrim, 2) + pow(roadSuperElevationPrim, 2) + pow(roadXYCurvature * sin(rollAngle), 2));
    max_segment_length          = MAX(min, MIN(max, max * resScale / (1 + 1.75e3 * polygonDensityFactor)));

    if (pivot)
    {
        // check slope and delta z for discontinuities
        double z_change_rate_elev       = pivot->GetZRoadPrim();
        double z_change_rate_super_elev = tan(pivot->GetRoadSuperElevationPrim()) * pivot->GetT();

        if (
            // radical change of slope
            abs(pos->GetZRoadPrim() - pivot->GetZRoadPrim()) > 0.1 - SMALL_NUMBER ||
            // change of z not according to slope based on elevation and superelevation change rate (discontinuity found)
            (abs((pos->GetZ() - pivot->GetZ()) - (z_change_rate_elev + z_change_rate_super_elev) * (pos->GetS() - pivot->GetS())) >
             0.1 - SMALL_NUMBER))
        {
            max_segment_length = min;
            osi_requirement    = false;
        }
    }

    return max_segment_length;
}

int OpenDrive::CheckAndAddOSIPoint(Position&                 pos_pivot,
                                   Position&                 pos_candidate,
                                   Position&                 pos_last_ok,
                                   std::vector<double>&      x0,
                                   std::vector<double>&      y0,
                                   std::vector<double>&      x1,
                                   std::vector<double>&      y1,
                                   std::vector<double>&      x_last_ok,
                                   std::vector<double>&      y_last_ok,
                                   double&                   step,
                                   bool&                     osi_requirement,
                                   std::vector<PointStruct>& osi_point,
                                   bool&                     insert,
                                   const double              s_max) const
{
    const double min_segment_length = 0.2;
    double       max_segment_length = SE_Env::Inst().GetOSIMaxLongitudinalDistance();
    PointStruct  p;
    int          returncode = 0;

    osi_requirement = CheckLaneOSIRequirement(x0, y0, x1, y1);

    // If requirement is satisfied -> look further points
    // If requirement is not satisfied:
    //    Assign last unique satisfied point as OSI point
    //    Continue searching from the last satisfied point

    // potentially adjust step length for elevation discontinuities and change rate
    if (osi_requirement)
    {
        max_segment_length = GetMaxSegmentLen(&pos_pivot,
                                              &pos_candidate,
                                              min_segment_length,
                                              SE_Env::Inst().GetOSIMaxLongitudinalDistance(),
                                              OSI_POINT_DIST_SCALE,
                                              osi_requirement);

        if (max_segment_length < pos_candidate.GetS() - pos_pivot.GetS() - SMALL_NUMBER)
        {
            osi_requirement = false;
        }
    }

    if ((osi_requirement && pos_candidate.GetS() + SMALL_NUMBER > s_max - SMALL_NUMBER) || (abs(step) < min_segment_length + SMALL_NUMBER) ||
        (osi_requirement && pos_candidate.GetS() - pos_pivot.GetS() > max_segment_length - SMALL_NUMBER))
    {
        // reached minimum step length?
        if (osi_requirement == false && abs(step) < min_segment_length + SMALL_NUMBER &&
            // check that last good point is not already inserted
            pos_last_ok.GetS() > osi_point.back().s + SMALL_NUMBER)
        {
            // add last good point
            p = {pos_last_ok.GetS(),
                 pos_last_ok.GetX(),
                 pos_last_ok.GetY(),
                 pos_last_ok.GetZ(),
                 pos_last_ok.GetHRoad(),
                 pos_last_ok.GetPRoad(),
                 pos_last_ok.GetRRoad(),
                 0.0,
                 0.0,
                 false};
        }
        else
        {
            // add candidate
            p           = {pos_candidate.GetS(),
                           pos_candidate.GetX(),
                           pos_candidate.GetY(),
                           pos_candidate.GetZ(),
                           pos_candidate.GetHRoad(),
                           pos_candidate.GetPRoad(),
                           pos_candidate.GetRRoad(),
                           0.0,
                           0.0,
                           false};
            pos_last_ok = pos_candidate;
            x_last_ok   = x1;
            y_last_ok   = y1;
        }

        osi_point.push_back(p);
        insert = false;

        if (p.s + SMALL_NUMBER > s_max - SMALL_NUMBER)
        {
            return 2;  // reach max_s, end of roadmark segment
        }

        // If last step length was small, guess next one will also be small to reduce search
        step = fabs(MIN(MIN(OSI_POINT_CALC_STEPSIZE, s_max - p.s), 2.0 * (p.s - pos_pivot.GetS())));

        pos_pivot = pos_last_ok;

        // reuse candidate x-y collectors for pivot position
        x0 = x_last_ok;
        y0 = y_last_ok;

        returncode = 1;
    }
    else if (osi_requirement == false)
    {
        insert = true;              // indicate that a point needs to be inserted, i.e. closer to pivot point
        step   = -abs(step) / 2.0;  // look backwards half current stepsize for a point fulfilling requirements
    }
    else
    {
        if (insert)
        {
            step = abs(step) / 2.0;  // insert mode, look forward half current stepsize for a point still fulfilling requirements
        }
        else
        {
            step = OSI_POINT_CALC_STEPSIZE;
        }

        // register candidate in case we need to revert to it
        pos_last_ok = pos_candidate;
        x_last_ok   = x1;
        y_last_ok   = y1;
    }

    // Clear x-y collectors for next iteration
    x1.clear();
    y1.clear();

    return returncode;
}

bool OpenDrive::CheckLaneOSIRequirement(std::vector<double> x0, std::vector<double> y0, std::vector<double> x1, std::vector<double> y1) const
{
    // check for heading discontinuity
    if (GetAngleBetweenVectors(x0[2] - x0[0], y0[2] - y0[0], x1[2] - x1[0], y1[2] - y1[0]) > 0.5)
    {
        return false;
    }

    // Find intersection between tangent lines at the two points
    double intersection[2] = {0.0, 0.0};

    if (GetIntersectionOfTwoLineSegments(x0[0], y0[0], x0[2], y0[2], x1[0], y1[0], x1[2], y1[2], intersection[0], intersection[1]) == -1)
    {
        // tangents are parallel, is there a gap (discontinuity) or not?
        // check if distance of a point of the second tangent to first tangent line is small
        if (DistanceFromPointToLine2D(x1[0], y1[0], x0[0], y0[0], x0[2], y0[2], nullptr, nullptr) < 0.1)
        {
            return true;  // on same line
        }
        else
        {
            return false;  // not on same line
        }
    }

    // Calculate the distance between the intersection point and the line passing through the original points
    double error = DistanceFromPointToLine2D(intersection[0], intersection[1], x0[1], y0[1], x1[1], y1[1], nullptr, nullptr);

    if (error < SE_Env::Inst().GetOSIMaxLateralDeviation() || std::isnan(error))
    {
        return true;
    }
    else
    {
        return false;
    }
}

void OpenDrive::SetLaneOSIPoints()
{
    // Initialization
    Position                 pos_pivot, pos_tmp, pos_candidate, pos_last_ok;
    LaneSection*             lsec;
    Lane*                    lane;
    unsigned int             number_of_lanes;
    double                   lsec_end;
    std::vector<PointStruct> osi_point;
    bool                     osi_requirement;
    id_t                     osiintersection = ID_UNDEFINED;

    pos_pivot.SetMode(Position::PosModeType::SET, Position::PosMode::H_REL);
    pos_tmp.SetMode(Position::PosModeType::SET, Position::PosMode::H_REL);
    pos_candidate.SetMode(Position::PosModeType::SET, Position::PosMode::H_REL);

    // Looping through each road
    for (Road* road : road_)
    {
        if (road->GetJunction() == ID_UNDEFINED)
        {
            osiintersection = ID_UNDEFINED;
        }
        else
        {
            Junction* junction = GetJunctionById(road->GetJunction());
            if (junction && junction->IsOsiIntersection())
            {
                osiintersection = GetJunctionById(road->GetJunction())->GetGlobalId();
            }
            else
            {
                osiintersection = ID_UNDEFINED;
            }
        }

        // Looping through each lane section
        unsigned int number_of_lane_sections = road->GetNumberOfLaneSections();
        for (unsigned int j = 0; j < number_of_lane_sections; j++)
        {
            // Get the ending position of the current lane section
            lsec = road->GetLaneSectionByIdx(j);

            // Use the lane section's own length (which accounts for explicit length attributes)
            lsec_end = lsec->GetS() + lsec->GetLength();

            // Looping through each lane
            number_of_lanes        = lsec->GetNumberOfLanes();
            double lane_offset_max = 0.0;
            for (unsigned int k = 0; k < number_of_lanes + 1; k++)  // +1 for center lane
            {
                std::vector<double> x0, y0, x1, y1, x_last_ok, y_last_ok;

                if (k < number_of_lanes)
                {
                    lane = lsec->GetLaneByIdx(k);
                }
                else
                {
                    lane = lsec->GetLaneById(0);
                    if (lane_offset_max < SMALL_NUMBER)
                    {
                        // no lane offset, reference line identical to center lane
                        lsec->GetRefLineOSIPoints().Set(lane->GetOSIPoints()->GetPoints());
                        continue;
                    }
                    else
                    {
                        // create unique points for reference line
                    }
                }
                int counter = 0;

                // [XO, YO] = Real position with no tolerance
                if (k < number_of_lanes)
                {
                    if (pos_pivot.SetLanePos(road->GetId(), lane->GetId(), lsec->GetS(), 0, j) != Position::ReturnCode::OK)
                    {
                        break;
                    }
                }
                else
                {
                    if (pos_pivot.SetTrackPos(road->GetId(), lsec->GetS(), 0.0) != Position::ReturnCode::OK)
                    {
                        break;
                    }
                }

                // Add the starting point of each lane as osi point
                PointStruct p = {lsec->GetS(),
                                 pos_pivot.GetX(),
                                 pos_pivot.GetY(),
                                 pos_pivot.GetZ(),
                                 pos_pivot.GetHRoad(),
                                 pos_pivot.GetPRoad(),
                                 pos_pivot.GetRRoad(),
                                 0.0,
                                 0.0,
                                 false};
                osi_point.push_back(p);

                // [XO, YO] = closest position with given (-) tolerance
                if (k < number_of_lanes)
                {
                    pos_tmp.SetLanePos(road->GetId(), lane->GetId(), MAX(0, lsec->GetS() - OSI_TANGENT_LINE_TOLERANCE), 0, j);
                }
                else
                {
                    pos_tmp.SetTrackPos(road->GetId(), MAX(0, lsec->GetS() - OSI_TANGENT_LINE_TOLERANCE), 0.0);
                }
                x0.push_back(pos_tmp.GetX());
                y0.push_back(pos_tmp.GetY());

                // Push real position between the +/- tolerance points
                x0.push_back(pos_pivot.GetX());
                y0.push_back(pos_pivot.GetY());

                // [XO, YO] = closest position with given (+) tolerance
                if (k < number_of_lanes)
                {
                    pos_tmp.SetLanePos(road->GetId(), lane->GetId(), MIN(lsec->GetS() + OSI_TANGENT_LINE_TOLERANCE, lsec_end), 0, j);
                }
                else
                {
                    pos_tmp.SetTrackPos(road->GetId(), MIN(lsec->GetS() + OSI_TANGENT_LINE_TOLERANCE, lsec_end), 0.0);
                }
                x0.push_back(pos_tmp.GetX());
                y0.push_back(pos_tmp.GetY());

                pos_last_ok   = pos_pivot;
                pos_candidate = pos_pivot;
                x_last_ok     = x0;
                y_last_ok     = y0;

                bool   insert = false;
                double step   = MIN(OSI_POINT_CALC_STEPSIZE, lsec->GetLength());

                // Looping through sequential points along the track determined by "OSI_POINT_CALC_STEPSIZE"
                while (++counter)
                {
                    // Make sure we stay within lane section length
                    double s = MIN(pos_candidate.GetS() + step, lsec_end - SMALL_NUMBER / 2);

                    if (lane->GetId() == 0)  // center lane
                    {
                        lane_offset_max = MAX(lane_offset_max, fabs(road->GetLaneOffset(s)));
                    }

                    // [X1, Y1] = Real position with no tolerance
                    if (k < number_of_lanes)
                    {
                        pos_candidate.SetLanePos(road->GetId(), lane->GetId(), s, 0, j);
                    }
                    else
                    {
                        pos_candidate.SetTrackPos(road->GetId(), s, 0.0);
                    }

                    // [X1, Y1] = closest position with given (-) tolerance
                    if (k < number_of_lanes)
                    {
                        pos_tmp.SetLanePos(road->GetId(), lane->GetId(), MAX(s - OSI_TANGENT_LINE_TOLERANCE, 0), 0, j);
                    }
                    else
                    {
                        pos_tmp.SetTrackPos(road->GetId(), MAX(s - OSI_TANGENT_LINE_TOLERANCE, 0), 0.0);
                    }
                    x1.push_back(pos_tmp.GetX());
                    y1.push_back(pos_tmp.GetY());

                    x1.push_back(pos_candidate.GetX());
                    y1.push_back(pos_candidate.GetY());

                    // [X1, Y1] = closest position with given (+) tolerance
                    if (k < number_of_lanes)
                    {
                        pos_tmp.SetLanePos(road->GetId(), lane->GetId(), MIN(s + OSI_TANGENT_LINE_TOLERANCE, lsec_end), 0, j);
                    }
                    else
                    {
                        pos_tmp.SetTrackPos(road->GetId(), MIN(s + OSI_TANGENT_LINE_TOLERANCE, lsec_end), 0.0);
                    }

                    x1.push_back(pos_tmp.GetX());
                    y1.push_back(pos_tmp.GetY());

                    int add_point_status = CheckAndAddOSIPoint(pos_pivot,
                                                               pos_candidate,
                                                               pos_last_ok,
                                                               x0,
                                                               y0,
                                                               x1,
                                                               y1,
                                                               x_last_ok,
                                                               y_last_ok,
                                                               step,
                                                               osi_requirement,
                                                               osi_point,
                                                               insert,
                                                               lsec_end);
                    if (add_point_status == 2)
                    {
                        break;
                    }
                    else if (add_point_status == 1)
                    {
                        pos_candidate = pos_pivot;
                    }
                }

                // calculate 2D normals
                double unused = 0.0;
                for (auto& point : osi_point)
                {
                    RotateVec3d(point.h, point.p, point.r, 0.0, 1.0, 0.0, point.nx, point.ny, unused);
                    if (fabs(p.p) > SMALL_NUMBER && fabs(p.r) > SMALL_NUMBER)
                    {
                        // 2D projected normal needs to be normalized if both pitch and roll is present
                        NormalizeVec2D(point.nx, point.ny, point.nx, point.ny);
                    }
                }

                if (k < number_of_lanes)
                {
                    // Set all collected osi points for the current lane
                    lane->osi_points_.Set(osi_point);
                    lane->SetOSIIntersection(osiintersection);
                }
                else
                {
                    // Set collected osi points for the reference line
                    lsec->GetRefLineOSIPoints().Set(osi_point);
                }

                // Clear osi collectors for next iteration
                osi_point.clear();
            }
        }
    }
}

void OpenDrive::SetLaneBoundaryPoints()
{
    // Initialization
    Position                 pos_pivot, pos_tmp, pos_candidate, pos_last_ok;
    LaneSection*             lsec;
    Lane*                    lane;
    unsigned int             number_of_lanes;
    double                   lsec_end;
    std::vector<PointStruct> osi_point;
    bool                     osi_requirement;

    pos_pivot.SetMode(Position::PosModeType::SET, Position::PosMode::H_REL);
    pos_tmp.SetMode(Position::PosModeType::SET, Position::PosMode::H_REL);
    pos_candidate.SetMode(Position::PosModeType::SET, Position::PosMode::H_REL);

    // Looping through each road
    for (Road* road : road_)
    {
        // Looping through each lane section
        unsigned int number_of_lane_sections = road->GetNumberOfLaneSections();
        for (unsigned int j = 0; j < number_of_lane_sections; j++)
        {
            // Get the ending position of the current lane section
            lsec = road->GetLaneSectionByIdx(j);

            // Respect explicit length attribute if set (e.g., for temporary lane sections)
            if (lsec->GetLength() > SMALL_NUMBER)
            {
                lsec_end = lsec->GetS() + lsec->GetLength();
            }
            else if (j == number_of_lane_sections - 1)
            {
                lsec_end = road->GetLength();
            }
            else
            {
                lsec_end = road->GetLaneSectionByIdx(j + 1)->GetS();
            }

            // Looping through each lane
            number_of_lanes = lsec->GetNumberOfLanes();
            for (unsigned int k = 0; k < number_of_lanes; k++)
            {
                lane                     = lsec->GetLaneByIdx(k);
                unsigned int n_roadmarks = lane->GetNumberOfRoadMarks();

                if (n_roadmarks == 0)
                {
                    std::vector<double> x0, y0, x1, y1, x_last_ok, y_last_ok;

                    lane                 = lsec->GetLaneByIdx(k);
                    unsigned int counter = 0;

                    // [XO, YO] = Real position with no tolerance
                    if (pos_pivot.SetLaneBoundaryPos(road->GetId(), lane->GetId(), lsec->GetS(), j) != Position::ReturnCode::OK)
                    {
                        break;
                    }

                    // Add the starting point of each lane as osi point
                    PointStruct p = {lsec->GetS(),
                                     pos_pivot.GetX(),
                                     pos_pivot.GetY(),
                                     pos_pivot.GetZ(),
                                     pos_pivot.GetHRoad(),
                                     pos_pivot.GetPRoad(),
                                     pos_pivot.GetRRoad(),
                                     0.0,
                                     0.0,
                                     false};
                    osi_point.push_back(p);

                    // [XO, YO] = closest position with given (-) tolerance
                    pos_tmp.SetLaneBoundaryPos(road->GetId(), lane->GetId(), MAX(0, lsec->GetS() - OSI_TANGENT_LINE_TOLERANCE), j);
                    x0.push_back(pos_tmp.GetX());
                    y0.push_back(pos_tmp.GetY());

                    // Push real position between the +/- tolerance points
                    x0.push_back(pos_pivot.GetX());
                    y0.push_back(pos_pivot.GetY());

                    // [XO, YO] = closest position with given (+) tolerance
                    pos_tmp.SetLaneBoundaryPos(road->GetId(), lane->GetId(), MIN(lsec->GetS() + OSI_TANGENT_LINE_TOLERANCE, lsec_end), j);
                    x0.push_back(pos_tmp.GetX());
                    y0.push_back(pos_tmp.GetY());

                    bool   insert = false;
                    double step   = MIN(OSI_POINT_CALC_STEPSIZE, lsec->GetLength());

                    pos_candidate = pos_pivot;
                    pos_last_ok   = pos_pivot;
                    x_last_ok     = x0;
                    y_last_ok     = y0;

                    // Looping through sequential points along the track determined by "OSI_POINT_CALC_STEPSIZE"
                    while (++counter)
                    {
                        // Make sure we stay within lane section length
                        double s = MIN(pos_candidate.GetS() + step, lsec_end - SMALL_NUMBER / 2);

                        // [X1, Y1] = Real position with no tolerance
                        pos_candidate.SetLaneBoundaryPos(road->GetId(), lane->GetId(), s, j);

                        // [X1, Y1] = closest position with given (-) tolerance
                        pos_tmp.SetLaneBoundaryPos(road->GetId(), lane->GetId(), MAX(s - OSI_TANGENT_LINE_TOLERANCE, 0), j);
                        x1.push_back(pos_tmp.GetX());
                        y1.push_back(pos_tmp.GetY());

                        x1.push_back(pos_candidate.GetX());
                        y1.push_back(pos_candidate.GetY());

                        // [X1, Y1] = closest position with given (+) tolerance
                        pos_tmp.SetLaneBoundaryPos(road->GetId(), lane->GetId(), MIN(s + OSI_TANGENT_LINE_TOLERANCE, lsec_end), j);
                        x1.push_back(pos_tmp.GetX());
                        y1.push_back(pos_tmp.GetY());

                        int add_point_status = CheckAndAddOSIPoint(pos_pivot,
                                                                   pos_candidate,
                                                                   pos_last_ok,
                                                                   x0,
                                                                   y0,
                                                                   x1,
                                                                   y1,
                                                                   x_last_ok,
                                                                   y_last_ok,
                                                                   step,
                                                                   osi_requirement,
                                                                   osi_point,
                                                                   insert,
                                                                   lsec_end);
                        if (add_point_status == 2)
                        {
                            break;
                        }
                        else if (add_point_status == 1)
                        {
                            pos_candidate = pos_pivot;
                        }
                    }

                    // Initialization of LaneBoundary class
                    LaneBoundaryOSI* lb = new LaneBoundaryOSI(0);
                    // add the lane boundary class to the lane class and generating the global id
                    lane->SetLaneBoundary(lb);
                    // Fills up the osi points in the lane boundary class
                    lb->osi_points_.Set(osi_point);
                    // Clear osi collectors for next iteration
                    osi_point.clear();
                }
            }
        }
    }
}

void OpenDrive::SetRoadMarkOSIPoints()
{
    // Initialization
    Position              pos_pivot, pos_tmp, pos_candidate, pos_last_ok;
    LaneSection*          lsec;
    Lane*                 lane;
    LaneRoadMark*         lane_roadMark;
    LaneRoadMarkType*     lane_roadMarkType;
    LaneRoadMarkTypeLine* lane_roadMarkTypeLine;

    unsigned int             number_of_lanes, number_of_roadmarks, number_of_roadmarktypes, number_of_roadmarklines;
    double                   lsec_end, s_roadmark, s_end_roadmark, s_end_roadmarkline;
    std::vector<double>      x0, y0, x1, y1, x_last_ok, y_last_ok;
    std::vector<PointStruct> osi_point;
    bool                     osi_requirement;

    pos_pivot.SetMode(Position::PosModeType::SET, Position::PosMode::H_REL);
    pos_tmp.SetMode(Position::PosModeType::SET, Position::PosMode::H_REL);
    pos_candidate.SetMode(Position::PosModeType::SET, Position::PosMode::H_REL);

    // Looping through each road
    for (Road* road : road_)
    {
        // Looping through each lane section
        unsigned int number_of_lane_sections = road->GetNumberOfLaneSections();
        for (unsigned int j = 0; j < number_of_lane_sections; j++)
        {
            // Get the ending position of the current lane section
            lsec = road->GetLaneSectionByIdx(j);

            // Respect explicit length attribute if set (e.g., for temporary lane sections)
            if (lsec->GetLength() > SMALL_NUMBER)
            {
                lsec_end = lsec->GetS() + lsec->GetLength();
            }
            else if (j == number_of_lane_sections - 1)
            {
                lsec_end = road->GetLength();
            }
            else
            {
                lsec_end = road->GetLaneSectionByIdx(j + 1)->GetS();
            }

            // Looping through each lane
            number_of_lanes = lsec->GetNumberOfLanes();
            for (unsigned int k = 0; k < number_of_lanes; k++)
            {
                lane = lsec->GetLaneByIdx(k);

                // Looping through each roadMark within the lane
                number_of_roadmarks = lane->GetNumberOfRoadMarks();
                if (number_of_roadmarks != 0)
                {
                    for (unsigned int m = 0; m < number_of_roadmarks; m++)
                    {
                        lane_roadMark = lane->GetLaneRoadMarkByIdx(m);
                        s_roadmark    = lsec->GetS() + lane_roadMark->GetSOffset();
                        if (m == number_of_roadmarks - 1)
                        {
                            s_end_roadmark = MAX(0, lsec_end - SMALL_NUMBER);
                        }
                        else
                        {
                            // apply this roadmark definition until next roadmark segment
                            s_end_roadmark = MAX(0, lsec->GetS() + lane->GetLaneRoadMarkByIdx(m + 1)->GetSOffset() - SMALL_NUMBER);

                            // but not beyond end of lane section
                            if (s_end_roadmark > lsec_end + SMALL_NUMBER)
                            {
                                LOG_WARN("Roadmark (road {} lsec {} lane {} marking {}) passed ({}) end of lane section ({}), truncating",
                                         road->GetId(),
                                         k,
                                         lane->GetId(),
                                         m + 1,
                                         s_end_roadmark,
                                         lsec_end);
                                s_end_roadmark = lsec_end;
                            }
                        }

                        // create point and lines for the road marks
                        number_of_roadmarktypes = lane_roadMark->GetNumberOfRoadMarkTypes();
                        if (number_of_roadmarktypes != 0)
                        {
                            lane_roadMarkType       = lane_roadMark->GetLaneRoadMarkTypeByIdx(0);
                            number_of_roadmarklines = lane_roadMarkType->GetNumberOfRoadMarkTypeLines();

                            // Looping through each roadmark line under roadmark
                            for (unsigned int n = 0; n < number_of_roadmarklines; n++)
                            {
                                lane_roadMarkTypeLine = lane_roadMarkType->GetLaneRoadMarkTypeLineByIdx(n);
                                if (lane_roadMarkTypeLine != nullptr)
                                {
                                    double s_roadmark_point = s_roadmark + lane_roadMarkTypeLine->GetSOffset();

                                    if (lane_roadMark->GetType() == LaneRoadMark::RoadMarkType::BOTTS_DOTS)
                                    {
                                        // Setting OSI points for each dot
                                        while (true)
                                        {
                                            pos_candidate.SetRoadMarkPos(road->GetId(), lane->GetId(), m, 0, n, s_roadmark_point, 0, j);
                                            PointStruct p = {s_roadmark_point,
                                                             pos_candidate.GetX(),
                                                             pos_candidate.GetY(),
                                                             pos_candidate.GetZ(),
                                                             pos_candidate.GetHRoad(),
                                                             pos_candidate.GetPRoad(),
                                                             pos_candidate.GetRRoad(),
                                                             0.0,
                                                             0.0,
                                                             true};
                                            osi_point.push_back(p);

                                            s_roadmark_point += lane_roadMarkTypeLine->GetSpace();
                                            if (s_roadmark_point < SMALL_NUMBER || s_roadmark_point > s_end_roadmark - SMALL_NUMBER)
                                            {
                                                if (s_roadmark_point < SMALL_NUMBER)
                                                {
                                                    LOG_WARN("Roadmark length + space = 0 - ignoring");
                                                }
                                                break;
                                            }
                                        }
                                    }
                                    else
                                    {
                                        int counter = 0;

                                        // create one line at a time for dashed markings, or complete line segment for solid marking
                                        while (s_roadmark_point < s_end_roadmark - SMALL_NUMBER)
                                        {
                                            // [XO, YO] = Real position with no tolerance
                                            x0.clear();
                                            y0.clear();
                                            x1.clear();
                                            y1.clear();

                                            pos_pivot.SetRoadMarkPos(road->GetId(), lane->GetId(), m, 0, n, s_roadmark_point, 0, j);

                                            // Add the starting point of each lane as osi point
                                            PointStruct p = {s_roadmark_point,
                                                             pos_pivot.GetX(),
                                                             pos_pivot.GetY(),
                                                             pos_pivot.GetZ(),
                                                             pos_pivot.GetHRoad(),
                                                             pos_pivot.GetPRoad(),
                                                             pos_pivot.GetRRoad(),
                                                             0.0,
                                                             0.0,
                                                             false};
                                            osi_point.push_back(p);

                                            // [XO, YO] = closest position with given (-) tolerance
                                            pos_tmp.SetRoadMarkPos(road->GetId(),
                                                                   lane->GetId(),
                                                                   m,
                                                                   0,
                                                                   n,
                                                                   MAX(0, s_roadmark_point - OSI_TANGENT_LINE_TOLERANCE),
                                                                   0,
                                                                   j);
                                            x0.push_back(pos_tmp.GetX());
                                            y0.push_back(pos_tmp.GetY());

                                            // Push real position between the +/- tolerance points
                                            x0.push_back(pos_pivot.GetX());
                                            y0.push_back(pos_pivot.GetY());

                                            // [XO, YO] = closest position with given (+) tolerance
                                            pos_tmp.SetRoadMarkPos(road->GetId(),
                                                                   lane->GetId(),
                                                                   m,
                                                                   0,
                                                                   n,
                                                                   MIN(s_roadmark_point + OSI_TANGENT_LINE_TOLERANCE, s_end_roadmark),
                                                                   0,
                                                                   j);
                                            x0.push_back(pos_tmp.GetX());
                                            y0.push_back(pos_tmp.GetY());

                                            bool   insert = false;
                                            double step   = MIN(OSI_POINT_CALC_STEPSIZE, lsec->GetLength());

                                            pos_candidate = pos_pivot;
                                            pos_last_ok   = pos_pivot;
                                            x_last_ok     = x1;
                                            y_last_ok     = y1;

                                            // Make sure we stay within lane section length
                                            if (lane_roadMarkTypeLine->GetSpace() > SMALL_NUMBER || lane_roadMarkTypeLine->GetRepeat() == false)
                                            {
                                                s_end_roadmarkline =
                                                    MIN(s_end_roadmark - SMALL_NUMBER / 2.0, s_roadmark_point + lane_roadMarkTypeLine->GetLength());
                                            }
                                            else
                                            {
                                                s_end_roadmarkline = s_end_roadmark - SMALL_NUMBER / 2.0;
                                            }

                                            double s = s_roadmark_point;
                                            while (++counter)
                                            {
                                                // [X1, Y1] = Real position with no tolerance
                                                if (pos_candidate.GetS() + step > s_end_roadmarkline - SMALL_NUMBER / 2)
                                                {
                                                    step = s_end_roadmarkline - SMALL_NUMBER / 2 - pos_candidate.GetS();
                                                }
                                                s = pos_candidate.GetS() + step;

                                                pos_candidate.SetRoadMarkPos(road->GetId(), lane->GetId(), m, 0, n, s, 0, j);

                                                // [X1, Y1] = closest position with given (-) tolerance
                                                pos_tmp.SetRoadMarkPos(road->GetId(),
                                                                       lane->GetId(),
                                                                       m,
                                                                       0,
                                                                       n,
                                                                       MAX(0, s - OSI_TANGENT_LINE_TOLERANCE),
                                                                       0,
                                                                       j);
                                                x1.push_back(pos_tmp.GetX());
                                                y1.push_back(pos_tmp.GetY());

                                                x1.push_back(pos_candidate.GetX());
                                                y1.push_back(pos_candidate.GetY());

                                                // [X1, Y1] = closest position with given (+) tolerance
                                                pos_tmp.SetRoadMarkPos(road->GetId(),
                                                                       lane->GetId(),
                                                                       m,
                                                                       0,
                                                                       n,
                                                                       MIN(s + OSI_TANGENT_LINE_TOLERANCE, road->GetLength()),
                                                                       0,
                                                                       j);
                                                x1.push_back(pos_tmp.GetX());
                                                y1.push_back(pos_tmp.GetY());

                                                // Make sure we stay within lane section length
                                                int add_point_status = CheckAndAddOSIPoint(pos_pivot,
                                                                                           pos_candidate,
                                                                                           pos_last_ok,
                                                                                           x0,
                                                                                           y0,
                                                                                           x1,
                                                                                           y1,
                                                                                           x_last_ok,
                                                                                           y_last_ok,
                                                                                           step,
                                                                                           osi_requirement,
                                                                                           osi_point,
                                                                                           insert,
                                                                                           s_end_roadmarkline);
                                                if (add_point_status == 2)
                                                {
                                                    break;
                                                }
                                                else if (add_point_status == 1)
                                                {
                                                    pos_candidate = pos_pivot;
                                                }
                                            }

                                            if (s > s_end_roadmarkline - SMALL_NUMBER || lane_roadMarkTypeLine->GetRepeat() == false)
                                            {
                                                osi_point.back().endpoint = true;

                                                if (lane_roadMarkTypeLine->GetRepeat() == false)
                                                {
                                                    break;
                                                }
                                            }

                                            s_roadmark_point = MIN(s_end_roadmark, s_end_roadmarkline + lane_roadMarkTypeLine->GetSpace());
                                        }
                                    }

                                    // Set all collected osi points for the current lane roadmarkline
                                    lane_roadMarkTypeLine->osi_points_.Set(osi_point);

                                    // Clear osi collectors for roadmarks for next iteration
                                    osi_point.clear();
                                }
                                else
                                {
                                    LOG_ERROR("LaneRoadMarkTypeLine {} for LaneRoadMarkType for LaneRoadMark {} for lane {} is not defined",
                                              n,
                                              m,
                                              lane->GetId());
                                }
                            }
                        }
                        else
                        {
                            LOG_ERROR("Unexpected missing roadmark type or explicit element for lane {} road {}!", lane->GetId(), road->GetId());
                        }
                    }
                }
            }
        }
    }
}

void OpenDrive::CreateTunnelOSIPointsAndObjects()
{
    for (auto road : road_)
    {
        if (road->GetNumberOfGeometries() == 0)
        {
            continue;
        }

        for (auto tunnel : road->GetTunnels())
        {
            struct tpoint_struct
            {
                double s;
                double t;
                double x;
                double y;
                double z;
                double h;
            };
            unsigned int      steps = static_cast<unsigned int>(tunnel->length_ / 10.0) + 1;  // nr of tunnel segments
            double            ds    = tunnel->length_ / static_cast<double>(steps);
            Position          pos;
            RMObject*         rm_obj[3] = {nullptr, nullptr, nullptr};
            std::vector<bool> keep[2]   = {std::vector<bool>(steps + 1), std::vector<bool>(steps + 1)};  // keep track of which vertices to keep
            std::vector<tpoint_struct> tpoint[2] = {std::vector<tpoint_struct>(steps + 1),
                                                    std::vector<tpoint_struct>(steps + 1)};  // OSI points for left and right side

            // OSI points for the two tunnel walls, starting with the right side (-1)
            for (unsigned int i = 0; i < 2; i++)
            {
                unsigned int pivot = 0;
                int          side  = (i == 0) ? -1 : 1;

                // points needs to be entered counter clockwise, starting with points of the right wall side
                // right side of right wall will offset by wall thickness from inner side

                for (unsigned int step = 0; step < steps + 1; step++)  // add one for endpoints of last segment
                {
                    keep[i][step] = true;  // preliminary
                    double t      = side * road->GetWidth(tunnel->s_ + step * ds, side, Lane::LaneType::LANE_TYPE_TUNNEL);
                    pos.SetTrackPos(road->GetId(), tunnel->s_ + step * ds, t);
                    tpoint[i][step] = {pos.GetS(), pos.GetT(), pos.GetX(), pos.GetY(), pos.GetZ(), pos.GetHRoad()};

                    if (step > 1)
                    {
                        // after the two first points are established, start checking whether to replace previous one based on error threshold
                        // check error in 3D, i.e. consider both XY plane and elevation curvature
                        tpoint_struct p0 = tpoint[i][pivot];
                        tpoint_struct p1 = tpoint[i][pivot + 1];

                        double angle_error =
                            GetAngleBetweenVectors3D(p1.x - p0.x, p1.y - p0.y, p1.z - p0.z, pos.GetX() - p0.x, pos.GetY() - p0.y, pos.GetZ() - p0.z);

                        if (ds * tan(angle_error) < 0.2)  // error threshold = 0.2 meter
                        {
                            // this point is roughly aligned with previous one, skip previous
                            keep[i][step - 1] = false;
                        }
                        else
                        {
                            // keep previous point
                            pivot = step - 1;
                        }
                    }
                }
            }

            // pick points to keep, only remove points that no side need
            for (unsigned int step = 0; step < steps + 1; step++)
            {
                if (keep[0][step] == true || keep[1][step] == true)
                {
                    keep[0][step] = true;
                    keep[1][step] = true;
                }
            }

            // pick points for OSI
            for (unsigned int i = 0; i < 2; i++)
            {
                for (unsigned int step = 0; step < steps + 1; step++)
                {
                    if (keep[i][step])
                    {
                        tpoint_struct& p = tpoint[i][step];
                        tunnel->boundary_[i].osi_points_.GetPoints().push_back({p.s, p.x, p.y, p.z, p.h, 0.0, 0.0, 0.0, 0.0, false});
                    }
                }
            }

            if (tunnel->generate_3D_model)
            {
                // pick points for tessellation
                for (unsigned int i = 0; i < 2; i++)
                {
                    Outline* outline = new Outline(tunnel->id_, Outline::FillType::FILL_TYPE_UNDEFINED, true);
                    if (outline != nullptr)
                    {
                        outline->SetCountourType(Outline::ContourType::CONTOUR_TYPE_QUAD_STRIP);
                        outline->roof_ = false;  // no top face on walls
                        int side       = (i == 0) ? -1 : 1;

                        for (unsigned int j = 0; j < 2; j++)  // add two points for each step, one for each side
                        {
                            for (unsigned int step = 0; step < steps + 1; step++)
                            {
                                int          wallside = (j == 0) ? -1 : 1;  // right side is -1, left side is +1
                                unsigned int index    = (wallside == -1) ? step : (steps - step);

                                if (keep[i][index])
                                {
                                    double t_offset = (side * wallside < 0) ? 0.0 : wallside * TUNNEL_WALL_THICKNESS;  // offset for wall side

                                    tpoint_struct& p = tpoint[i][index];

                                    // center_s must be the object reference s (tunnel->s_) since the corner s (p.s) is
                                    // absolute; resolve_corners computes corner_s = ri.s + (corner_s - center_s), so a
                                    // zero center_s would add the object s twice and shift the tunnel along the road.
                                    OutlineCorner* corner = static_cast<OutlineCorner*>(
                                        new OutlineCornerRoad(road->GetId(), p.s, p.t + t_offset, 0.0, TUNNEL_HEIGHT, tunnel->s_, 0.0, 0.0));
                                    outline->AddCorner(corner);
                                }
                            }
                        }

                        rm_obj[i] = new RMObject(tunnel->s_,
                                                 0.0,
                                                 tunnel->id_,
                                                 tunnel->name_,
                                                 RoadObject::Orientation(),
                                                 0.0,
                                                 RMObject::ObjectType::BARRIER,
                                                 "wall",
                                                 tunnel->length_,
                                                 TUNNEL_HEIGHT,
                                                 tunnel->width_,
                                                 0.0,
                                                 0.0,
                                                 0.0,
                                                 road->GetGeometry(0)->GetX(),
                                                 road->GetGeometry(0)->GetY(),
                                                 0.0,
                                                 0.0);
                        rm_obj[i]->AddOutline(outline);
                        rm_obj[i]->SetTunnelComponentType(RMObject::TunnelComponentType::TUNNEL_WALL);
                        road->AddObject(rm_obj[i]);
                    }
                }

                if (rm_obj[0] != nullptr && rm_obj[1] != nullptr)
                {
                    // and the roof which covers the outer points of both walls
                    Outline* outline = new Outline(tunnel->id_, Outline::FillType::FILL_TYPE_UNDEFINED, true);
                    outline->SetCountourType(Outline::ContourType::CONTOUR_TYPE_QUAD_STRIP);
                    outline->roof_ = true;  // top face on tunnel roof

                    // starting with points along right side along tunnel, coming back left side
                    for (unsigned int i = 0; i < 2; i++)
                    {
                        int side = (i == 0) ? -1 : 1;
                        for (unsigned int j = 0; rm_obj[i]->GetOutline(0) && j < rm_obj[i]->GetOutline(0)->corner_.size() / 2; j++)
                        {
                            unsigned int index =
                                (side == -1 ? j : (static_cast<unsigned int>(rm_obj[i]->GetOutline(0)->corner_.size()) / 2 - (j + 1)));
                            OutlineCornerRoad* tmp = static_cast<OutlineCornerRoad*>(rm_obj[i]->GetOutline(0)->corner_[index]);
                            OutlineCorner*     corner =
                                static_cast<OutlineCorner*>(new OutlineCornerRoad(tmp->roadId_,
                                                                                  tmp->s_,
                                                                                  tmp->t_ + (side == 1 ? TUNNEL_WALL_THICKNESS : 0.0),
                                                                                  TUNNEL_HEIGHT,
                                                                                  TUNNEL_ROOF_THICKNESS,
                                                                                  tunnel->s_,
                                                                                  0.0,
                                                                                  0.0));
                            outline->AddCorner(corner);
                        }
                    }

                    rm_obj[2] = new RMObject(tunnel->s_,
                                             0.0,
                                             tunnel->id_,
                                             tunnel->name_,
                                             RoadObject::Orientation(),
                                             0.0,
                                             RMObject::ObjectType::BARRIER,
                                             "overhead_structure",
                                             tunnel->length_,
                                             TUNNEL_HEIGHT,
                                             tunnel->width_,
                                             0.0,
                                             0.0,
                                             0.0,
                                             road->GetGeometry(0)->GetX(),
                                             road->GetGeometry(0)->GetY(),
                                             0.0,
                                             0.0);
                    rm_obj[2]->AddOutline(outline);
                    rm_obj[2]->SetTunnelComponentType(RMObject::TunnelComponentType::TUNNEL_ROOF);
                    road->AddObject(rm_obj[2]);

                    for (auto o : rm_obj)
                    {
                        o->GetColor()[3] = 1.0 - tunnel->transparency_;  // set semitransparent
                    }
                }
            }
        }
    }
}

bool OpenDrive::SetRoadOSI()
{
    if (this == Position::GetOpenDrive())
    {
        SetLaneOSIPoints();
        SetRoadMarkOSIPoints();
        SetLaneBoundaryPoints();
        CreateTunnelOSIPointsAndObjects();
        return true;
    }

    return false;
}

idx_t LaneSection::GetClosestLaneIdx(double s, double t, double laneOffset, int side, double& offset, bool noZeroWidth, int laneTypeMask) const
{
    double min_offset         = t - laneOffset;  // Initial offset relates to center lane
    idx_t  candidate_lane_idx = IDX_UNDEFINED;

    for (unsigned int i = 0; i < GetNumberOfLanes(); i++)  // Search through all lanes
    {
        int lane_id = GetLaneIdByIdx(i);

        // Only consider lanes with matching lane type and side
        if (laneTypeMask & GetLaneById(lane_id)->GetLaneType() && (!noZeroWidth || GetWidth(s, lane_id) > SMALL_NUMBER) &&
            (side == 0 || SIGN(lane_id) == SIGN(side)))
        {
            double laneCenterOffset = SIGN(lane_id) * GetCenterOffset(s, lane_id);

            // If position is within a lane, we can return it without further checks
            if (fabs(t - laneOffset - laneCenterOffset) < (GetWidth(s, lane_id) / 2.))
            {
                min_offset         = t - laneOffset - laneCenterOffset;
                candidate_lane_idx = i;
                break;
            }
            if (candidate_lane_idx == IDX_UNDEFINED || fabs(t - laneOffset - laneCenterOffset) < fabs(min_offset))
            {
                min_offset         = t - laneOffset - laneCenterOffset;
                candidate_lane_idx = i;
            }
        }
    }

    offset = min_offset;

    if (candidate_lane_idx == IDX_UNDEFINED)
    {
        // Fall back to reference lane
        LOG_DEBUG("Failed to find a closest snapping lane - fall back to reference lane (id 0)");

        candidate_lane_idx = GetLaneIdxById(0);
    }

    return candidate_lane_idx;
}

int Position::GotoClosestDrivingLaneAtCurrentPosition()
{
    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    if (road == nullptr)
    {
        LOG_ERROR("No road {}", track_idx_);
        return -1;
    }

    LaneSection* lane_section = road->GetLaneSectionByIdx(lane_section_idx_);

    if (lane_section == nullptr)
    {
        LOG_ERROR("No lane section for idx {} - keeping current lane setting", lane_section_idx_);
        return -1;
    }

    double offset;
    double lane_offset = road->GetLaneOffset(s_, lane_section->GetLayer());
    idx_t  lane_idx    = lane_section->GetClosestLaneIdx(s_, t_, lane_offset, 0, offset, true, snapToLaneTypes_);

    if (lane_idx == IDX_UNDEFINED)
    {
        LOG_ERROR("Failed to find a valid drivable lane");
        return -1;
    }

    lane_id_ = lane_section->GetLaneIdByIdx(lane_idx);

    offset_ = offset;

    return 0;
}

void Position::Track2Lane()
{
    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    if (road == nullptr)
    {
        LOG_ERROR("Position::Track2Lane Error: No road {}", track_idx_);
        return;
    }

    Geometry* geometry = road->GetGeometry(geometry_idx_);
    if (geometry == nullptr)
    {
        LOG_ERROR("Position::Track2Lane Error: No geometry {}", geometry_idx_);
        return;
    }

    // Find LaneSection according to s, starting from current
    idx_t        lane_section_idx = road->GetLaneSectionIdxByS(s_, lane_section_idx_);
    LaneSection* lane_section     = road->GetLaneSectionByIdx(lane_section_idx);
    if (lane_section == nullptr)
    {
        LOG_WARN("No lane section for idx {} - keeping current lane setting", lane_section_idx_);
        return;
    }

    // Find the closest driving lane within the lane section
    double offset;
    double lane_offset = road->GetLaneOffset(s_, lane_section->GetLayer());
    idx_t  lane_idx    = lane_section->GetClosestLaneIdx(s_, t_, lane_offset, 0, offset, true, snapToLaneTypes_);

    if (lane_idx == IDX_UNDEFINED)
    {
        LOG_ERROR("Failed find closest lane");
        return;
    }

    offset_ = offset;
    // Update cache indices
    lane_idx_         = lane_idx;
    lane_id_          = lane_section->GetLaneIdByIdx(lane_idx_);
    lane_section_idx_ = lane_section_idx;
}

typedef struct
{
    idx_t        lsec_idx;   // lane section index
    idx_t        k;          // osi point index (on given lane section)
    SE_Vector    p;          // position (x, y)
    SE_Vector    n;          // normal
    double       h;          // heading
    double       z;          // height
    PointStruct* osi_point;  // osi point reference
} XYZHVertex;

Position::ReturnCode
Position::XYZ2TrackPos(double x3, double y3, double z3, int mode, bool connectedOnly, id_t roadId, bool check_overlapping_roads, bool along_route)
{
    // Overall method:
    //   1. Iterate over all roads, looking at OSI points of each lane sections center line (lane 0)
    //   2. Identify line segment (between two OSI points) closest to xyz point
    //   3. Identify which vertex of the line is closest
    //   4. Given the normals of lines on each side of the vertex, identify which line the points projects onto
    //   5. The s value for projected xyz point on the line segment corresponds to the rate
    //      between angle from xyz point to projected point and the difference of angle normals

    Road *            road, *current_road = 0;
    Road*             roadMin           = nullptr;
    bool              directlyConnected = false;
    double            weight            = 0;  // Add some resistance to switch from current road, applying a stronger bound to current road
    double            headingChange     = 0;  // heading change through candidate road, 0 = straight
    bool              search_done       = false;
    double            closestS          = 0;
    idx_t             jMin = IDX_UNDEFINED, kMin = IDX_UNDEFINED;
    double            closestPointDist              = INFINITY;
    bool              closestPointInside            = false;
    bool              insideCurrentRoad             = false;  // current postion projects on current road
    double            headingChangeMin              = INFINITY;
    bool              closestPointDirectlyConnected = false;
    std::vector<id_t> overlapping_roads_tmp;

    if (mode == PosMode::UNDEFINED)
    {
        // mode "set" is default
        mode = GetMode(PosModeType::SET);
    }

    if (check_overlapping_roads)
    {
        overlapping_roads.clear();
    }

    if (GetOpenDrive()->GetNumOfRoads() == 0)
    {
        SetX(x3);
        SetY(y3);

        if (CheckBitsEqual(mode, mode & PosMode::Z_MASK, PosMode::Z_ABS))
        {
            SetZ(z3);
        }

        return ReturnCode::ERROR_GENERIC;
    }

    // First step is to identify closest road and OSI line segment

    size_t nrOfRoads;
    if (along_route && route_ && route_->IsValid())
    {
        // Route assigned. Iterate over all roads in the route. I.e. check all waypoints road ID.
        nrOfRoads = route_->minimal_waypoints_.size();
    }
    else
    {
        // Iterate over all roads in the road network
        nrOfRoads = GetOpenDrive()->GetNumOfRoads();
    }

    if (roadId == ID_UNDEFINED)
    {
        current_road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    }
    else
    {
        // Look only at specified road
        current_road = GetOpenDrive()->GetRoadById(roadId);
        nrOfRoads    = 0;
    }

    for (int i = -2; !search_done && i < static_cast<int>(nrOfRoads); i++)
    {
        // i == -2: Check limited point window around last known point
        // i == -1: Check current road
        // i > 0: Check all other roads
        if (i < 0)
        {
            // First check current road (from last known position).
            if (current_road)
            {
                if (along_route)
                {
                    // check whether current road is part of the route
                    if (route_ != nullptr && route_->IsValid())
                    {
                        bool road_on_route = std::any_of(route_->minimal_waypoints_.begin(),
                                                         route_->minimal_waypoints_.end(),
                                                         [current_road](const auto& wp) { return wp.GetTrackId() == current_road->GetId(); });

                        if (!road_on_route)
                        {
                            // only consider roads that are part of the route, skip current one
                            continue;
                        }
                    }
                }
                // is current
                road = current_road;
            }
            else
            {
                continue;  // Skip, no current road
            }
        }
        else
        {
            if (along_route && route_ && route_->IsValid())
            {
                road = GetOpenDrive()->GetRoadById(route_->minimal_waypoints_[static_cast<unsigned int>(i)].GetTrackId());
            }
            else
            {
                road = GetOpenDrive()->GetRoadByIdx(static_cast<unsigned int>(i));
            }

            if (current_road && current_road == road)
            {
                continue;  // Skip, already checked this one
            }
        }

        if (road->GetNumberOfGeometries() == 0)
        {
            // Do not consider empty roads, i.e. roads lacking geometries
            continue;
        }

        // Check whether complete road is too far away - then skip to next
        // NOTE: Do this cheap geometric check BEFORE the (potentially expensive, graph-search based)
        // connectedOnly reachability check below, so roads that are obviously out of range never pay
        // for a shortest-path search just to be discarded anyway.
        const double potentialWidthOfRoad = 25;
        if (PointDistance2D(x3, y3, road->GetGeometry(0)->GetX(), road->GetGeometry(0)->GetY()) - (road->GetLength() + potentialWidthOfRoad) >
            closestPointDist)  // add potential width of the road
        {
            continue;
        }

        if (i >= 0 && connectedOnly)
        {
            // Check whether the road is reachble from current position
            Position     tmpPos(road->GetId(), 0.0, 0.0);
            PositionDiff posDiff;
            if (Delta(&tmpPos, posDiff) == false)
            {
                continue;  // skip unreachable road
            }
        }

        weight        = 0;
        headingChange = INFINITY;

        // Add resistance to leave current road or directly connected ones
        // actual weights are totally unscientific... up to tuning
        // but when looking only along route, disregard connectivity wrt current road
        if (!(along_route && route_ && route_->IsValid()) && road != current_road)
        {
            if (current_road && current_road->IsDirectlyConnected(road, &headingChange, lane_id_))
            {
                directlyConnected = true;
            }
            else
            {
                weight += 3;  // For non connected roads add additional "penalty" threshold
                directlyConnected = false;
            }
        }

        // First find distance from current position
        double distFromCurrentPos = GetLengthOfLine2D(x3, y3, GetX(), GetY());

        unsigned int startLaneSecIdx  = 0;
        unsigned int startOSIPointIdx = 0;
        unsigned int search_win       = 10;

        // If new point is close to current/old, then look at the 10 closest osi points surrounding current one
        if (i == -2)
        {
            if (osi_point_idx_ != IDX_UNDEFINED && distFromCurrentPos < 5.0 && lane_section_idx_ != IDX_UNDEFINED)
            {
                startLaneSecIdx = lane_section_idx_;

                if (osi_point_idx_ < search_win / 2)
                {
                    if (startLaneSecIdx > 0 && road->GetId() == track_idx_)
                    {
                        unsigned int n_points = search_win / 2 - osi_point_idx_;  // consider remaining points in previous lane sections
                        // look in previous lane sections
                        for (size_t j = 0; n_points > 0 && startLaneSecIdx > 0 && j < search_win / 2; j++)
                        {
                            startLaneSecIdx--;
                            LaneSection* lsec_tmp = road->GetLaneSectionByIdx(startLaneSecIdx);
                            if (n_points > lsec_tmp->GetLaneById(0)->GetOSIPoints()->GetNumOfOSIPoints())
                            {
                                n_points -= lsec_tmp->GetLaneById(0)->GetOSIPoints()->GetNumOfOSIPoints();
                            }
                            else
                            {
                                startOSIPointIdx = lsec_tmp->GetLaneById(0)->GetOSIPoints()->GetNumOfOSIPoints() - n_points;
                                break;
                            }
                        }
                    }
                    else
                    {
                        startOSIPointIdx = 0;
                    }
                }
                else
                {
                    startOSIPointIdx = osi_point_idx_ - search_win / 2;
                }
            }
            else
            {
                continue;
            }
        }

        XYZHVertex   v[3];                       // circular buffer for osi points and additional info
        int          l0 = -1, l1 = -2, l2 = -3;  // circular buffer indices
        unsigned int counter   = 0;              // only for potential first (i==-2) limited search round
        double       s_norm    = -1.0;
        idx_t        jMinLocal = startLaneSecIdx;   // keep track of "best" lane section candidate
        idx_t        kMinLocal = startOSIPointIdx;  // keep track of "best" osi point candidate (on given lane section)

        for (unsigned int j = startLaneSecIdx; (i != -2 || counter < search_win) && j < road->GetNumberOfLaneSections() && !search_done; j++)
        {
            OSIPoints* osiPoints = road->GetLaneSectionByIdx(j)->GetLaneById(0)->GetOSIPoints();

            // add two loops at last lane section to handle calculations at last segments. Skip last point on intermediate segments, since
            // it's duplicated by first in following segment
            unsigned int n_iter =
                (j == road->GetNumberOfLaneSections() - 1) ? osiPoints->GetNumOfOSIPoints() + 2 : osiPoints->GetNumOfOSIPoints() - 1;
            for (unsigned int k = (j == startLaneSecIdx ? startOSIPointIdx : 0); (i != -2 || counter < search_win) && k < n_iter; k++, counter++)
            {
                double distTmp      = 0.0;
                double weightedDist = 0.0;
                bool   inside       = false;

                // OSI points is an approximation of actual geometry
                // To find out whether a point is within a road (segment), check if the point is within the
                // area formed by extending normals at OSI segment endpoints.
                // Normal at endpoints is calculate as mean normal between the two neighbor OSI segments.
                Position pos;
                l2 = l1;
                l1 = l0;

                if (k < osiPoints->GetNumOfOSIPoints())
                {
                    l0 = (l0 + 1) % 3;

                    v[l0].k         = k;
                    v[l0].lsec_idx  = j;
                    v[l0].osi_point = &(osiPoints->GetPoint(k));

                    if ((j == 0 && k == 0) ||                                                                       // first segment
                        ((j == road->GetNumberOfLaneSections() - 1) && (k == osiPoints->GetNumOfOSIPoints() - 1)))  // last segment
                    {
                        if (j == 0 && k == 0)
                        {
                            // road startpoint, pick actual road heading (relative h=0)
                            pos.SetLanePosMode(road->GetId(), 0, 0.0, 0.0, PosMode::Z_REL | PosMode::H_REL | PosMode::P_REL | PosMode::R_REL);
                        }
                        else
                        {
                            // road endpoint, pick actual road heading (relative h=0)
                            pos.SetLanePosMode(road->GetId(),
                                               0,
                                               road->GetLength(),
                                               0.0,
                                               PosMode::Z_REL | PosMode::H_REL | PosMode::P_REL | PosMode::R_REL);
                            v[l0].h = pos.GetH();
                        }
                        v[l0].p.Set(pos.GetX(), pos.GetY());
                        v[l0].z = pos.GetZ();
                        if (fabs(pos.GetR()) < SMALL_NUMBER || fabs(pos.GetP()) < SMALL_NUMBER)
                        {
                            v[l0].n = SE_Vector(1.0, 0.0).Rotate(GetAngleSum(pos.GetH(), M_PI_2));  // +90 degree from heading
                        }
                        else
                        {
                            // road is pitched and banked - we need to apply 3D calculations for normal
                            double n_3d[3] = {0, 0, 0};
                            RotateVec3d(pos.GetH(), pos.GetP(), pos.GetR(), 0.0, 1.0, 0.0, n_3d[0], n_3d[1], n_3d[2]);

                            // project normal on 2D Z plane and normalize it (again)
                            NormalizeVec2D(n_3d[0], n_3d[1], n_3d[0], n_3d[1]);
                            v[l0].n = SE_Vector(n_3d[0], n_3d[1]);
                        }
                    }
                    else
                    {
                        // intermediate point
                        v[l0].p.Set(v[l0].osi_point->x, v[l0].osi_point->y);
                        v[l0].z = v[l0].osi_point->z;
                    }
                }

                if (counter > 0 && !((j == road->GetNumberOfLaneSections() - 1) && (k > osiPoints->GetNumOfOSIPoints() - 1)))
                {
                    // All vertex headings, except the last one, are based on osi points
                    v[l1].h = GetAngleOfVector(v[l0].p.x() - v[l1].p.x(), v[l0].p.y() - v[l1].p.y());
                }

                if (counter < 2)
                {
                    continue;  // skip first two rounds, wait until needed data collected
                }
                else if (!((j == road->GetNumberOfLaneSections() - 1) && (k > osiPoints->GetNumOfOSIPoints() - 1)))
                {
                    // Calculate normal of previous segment based on mean heading of previous two osi segments.
                    // Except last vertex where actual normal is used
                    double h_mean = GetAngleInInterval2PI(v[l2].h + 0.5 * GetAngleDifference(v[l1].h, v[l2].h));
                    v[l1].n       = SE_Vector(1.0, 0.0).Rotate(GetAngleSum(h_mean, M_PI_2));  // +90 degree from heading
                }

                // in case of multiple roads with the same reference line, also look at width of the road of relevant side
                // side of road is determined by cross product of position (relative OSI point) and road heading
                double cp    = GetCrossProduct2D(cos(v[l2].osi_point->h), sin(v[l2].osi_point->h), x3 - v[l2].p.x(), y3 - v[l2].p.y());
                double width = road->GetWidth(v[l2].osi_point->s, SIGN(cp), ~Lane::LaneType::LANE_TYPE_NONE);

                // Now check if the point is between extended normals
                inside = IsPointWithinSectorBetweenTwoLines(SE_Vector(x3, y3), v[l2].p, v[l2].p + v[l2].n, v[l1].p, v[l1].p + v[l1].n, s_norm);
                // Also require that the point is on the positive side of the first vector
                inside = (inside && s_norm >= 0.0);

                // Find out distance from the point projected at (extended) osi segment. We're only interested in the orthogonal distance
                // distTmp = DistanceFromPointToLine2D(x3, y3, v[l2].p.x(), v[l2].p.y(), v[l1].p.x(), v[l1].p.y(), 0, 0) -
                // road->GetLaneOffset(s_norm);
                if (fabs(v[l2].osi_point->p) < SMALL_NUMBER || fabs(v[l2].osi_point->r) < SMALL_NUMBER)
                {
                    distTmp = DistanceFromPointToLine2D(x3, y3, v[l2].p.x(), v[l2].p.y(), v[l1].p.x(), v[l1].p.y(), 0, 0);
                }
                else
                {
                    // road is pitched and banked - we need to consider normal not perpendicular to 2D projection of segment
                    distTmp = PointToLineDistance3DSigned(x3, y3, z3, v[l2].p.x(), v[l2].p.y(), v[l2].z, v[l1].p.x(), v[l1].p.y(), v[l1].z);
                }

                // Find closest point of the two
                if (PointSquareDistance2D(x3, y3, v[l2].p.x(), v[l2].p.y()) < PointSquareDistance2D(x3, y3, v[l1].p.x(), v[l1].p.y()))
                {
                    kMinLocal = v[l2].k;
                    jMinLocal = v[l2].lsec_idx;
                }
                else
                {
                    kMinLocal = v[l1].k;
                    jMinLocal = v[l1].lsec_idx;
                }

                // subtract width of the road
                distTmp = distTmp - width;
                if (distTmp < 0)
                {
                    // On road - distance is zero, but continue search because
                    // we could be in a junction where roads are overlapping
                    distTmp = 0;
                }

                double z = v[l1].z;
                if (inside)
                {
                    z = (1 - s_norm) * v[l2].z + s_norm * v[l1].z;
                }
                else
                {
                    // Find distance to line endpoint
                    distTmp = sqrt(distTmp * distTmp + s_norm * s_norm);
                }

                weightedDist = distTmp;

                double z_input = CheckBitsEqual(mode, PosMode::Z_MASK, PosMode::Z_REL) ? GetZ() + z3 : z3;

                if (fabs(z_input - z) > 2.0)
                {
                    // Add threshold for considering z - to avoid noise in co-planar distance calculations
                    weightedDist += fabs(z_input - z);
                }

                if (!insideCurrentRoad && road == current_road)
                {
                    // Register whether current position is on current road
                    // Allow for 2 meter lateral slack outside road edges
                    insideCurrentRoad = inside && weightedDist < 2;
                }
                else if (insideCurrentRoad)
                {
                    // Only add weight if position inside current road
                    // longitudinal (end points) and lateral (road width)
                    weightedDist += weight;
                }

                if (!inside)
                {
                    // additional penalty weight/dist for projected point not being inside road endpoints
                    weightedDist += 3.0;
                }

                if (weightedDist < closestPointDist + SMALL_NUMBER)
                {
                    bool directlyConnectedCandidate = directlyConnected;

                    if (directlyConnected && closestPointDirectlyConnected)
                    {
                        // For directly connected roads (junction), we might have options
                        // among equally close ones, pick the one with least heading change from the
                        // incoming road, i.e. the one going most straight forward
                        if (fabs(weightedDist - closestPointDist) < SMALL_NUMBER)
                        {
                            if (headingChange > headingChangeMin)
                            {
                                directlyConnectedCandidate = false;
                            }
                        }
                    }

                    if (directlyConnectedCandidate || weightedDist < closestPointDist)
                    {
                        closestPointDist              = weightedDist;
                        roadMin                       = road;
                        jMin                          = jMinLocal;
                        kMin                          = kMinLocal;
                        closestPointInside            = inside;
                        closestPointDirectlyConnected = directlyConnected;
                        osi_point_idx_                = kMinLocal;

                        if (directlyConnected)
                        {
                            headingChangeMin = headingChange;
                        }
                    }
                }
                else if (i == -2)
                {
                    // distance is now increasing, indicating that we already passed the closest point
                    if (closestPointInside && closestPointDist < SMALL_NUMBER && !check_overlapping_roads)
                    {
                        search_done = true;
                        break;
                    }
                }

                if (inside && distTmp < SMALL_NUMBER && (overlapping_roads_tmp.size() == 0 || overlapping_roads_tmp.back() != road->GetId()))
                {
                    overlapping_roads_tmp.push_back(road->GetId());  // add overlap candidate
                }
            }
        }
    }

    overlapping_roads = std::move(overlapping_roads_tmp);

    if (closestPointInside)
    {
        status_ &= ~static_cast<int>(Position::PositionStatusMode::POS_STATUS_END_OF_ROAD);
    }
    else
    {
        status_ |= static_cast<int>(Position::PositionStatusMode::POS_STATUS_END_OF_ROAD);
    }

    // The closest OSI vertex has been identified
    // Now, find out exact road s-value based on interpolation of normal angles
    // for the two lines having the vertex in common

    if (roadMin == nullptr)
    {
        SetX(x3);
        SetY(y3);

        if ((mode & PosMode::Z_SET) && ((mode & PosMode::Z_MASK) == PosMode::Z_ABS))
        {
            SetZ(z3);
        }

        return ReturnCode::ERROR_GENERIC;
    }

    if (jMin != IDX_UNDEFINED && kMin != IDX_UNDEFINED)
    {
        // Find out what line the points projects to, starting or ending with closest point?
        // Do this by comparing the angle to the position with the road normal at found point

        PointStruct osip_closest, osip_first, osip_second;
        osip_closest = roadMin->GetLaneSectionByIdx(jMin)->GetLaneById(0)->GetOSIPoints()->GetPoint(kMin);

        double crossP = GetCrossProduct2D(osip_closest.nx, osip_closest.ny, x3 - osip_closest.x, y3 - osip_closest.y);

        unsigned int jFirst, jSecond, kFirst, kSecond;

        if (crossP < SMALL_NUMBER)
        {
            // Positive dot product means closest OSI point is behind
            osip_first = osip_closest;
            jFirst     = jMin;
            kFirst     = kMin;

            if (kMin < roadMin->GetLaneSectionByIdx(jMin)->GetLaneById(0)->GetOSIPoints()->GetNumOfOSIPoints() - 1)
            {
                jSecond = jMin;
                kSecond = kMin + 1;
            }
            else
            {
                if (jMin < roadMin->GetNumberOfLaneSections() - 1)
                {
                    jSecond = jMin + 1;
                    if (roadMin->GetLaneSectionByIdx(jSecond)->GetLaneById(0)->GetOSIPoints()->GetNumOfOSIPoints() > 1)
                    {
                        kSecond = 1;  // Skip first point, it's the same as last in last lane section
                    }
                    else
                    {
                        kSecond = 0;  // Only one point available in lane section - don't go further
                    }
                }
                else
                {
                    // Last point
                    jSecond = jMin;
                    kSecond = kMin;
                }
            }
            osip_second = roadMin->GetLaneSectionByIdx(jSecond)->GetLaneById(0)->GetOSIPoints()->GetPoint(kSecond);
        }
        else
        {
            // Negative dot product means closest OSI point is ahead
            osip_second = osip_closest;
            jSecond     = jMin;
            kSecond     = kMin;

            if (kMin > 0)
            {
                jFirst = jMin;
                kFirst = kMin - 1;
            }
            else
            {
                if (jMin > 0)
                {
                    jFirst = jMin - 1;
                    if (roadMin->GetLaneSectionByIdx(jFirst)->GetLaneById(0)->GetOSIPoints()->GetNumOfOSIPoints() > 1)
                    {
                        // Skip last point, it's the same as first in successor lane section
                        kFirst = roadMin->GetLaneSectionByIdx(jFirst)->GetLaneById(0)->GetOSIPoints()->GetNumOfOSIPoints() - 2;
                    }
                    else
                    {
                        // Only one point available in lane section - don't go further
                        kFirst = roadMin->GetLaneSectionByIdx(jFirst)->GetLaneById(0)->GetOSIPoints()->GetNumOfOSIPoints() - 1;
                    }
                }
                else
                {
                    // First point
                    jFirst = jMin;
                    kFirst = kMin;
                }
            }
            osip_first = roadMin->GetLaneSectionByIdx(jFirst)->GetLaneById(0)->GetOSIPoints()->GetPoint(kFirst);
        }

        if (jFirst == jSecond && kFirst == kSecond)
        {
            // Same point
            closestS           = osip_first.s;
            closestPointInside = false;
        }
        else
        {
            // Different points

            double sNorm = 0;

            closestPointInside = true;
            // Check for straight line
            if (fabs(osip_first.h - osip_second.h) < 1e-5)  // Select threshold to avoid precision issues in calculations
            {
                double px, py, l1, l2;
                double offset = 0.0;

                if (fabs(osip_closest.r) > SMALL_NUMBER && fabs(osip_closest.p) > SMALL_NUMBER)
                {
                    // normals are not perpendicular to segment in 2D, projected points needs to be offseted
                    double angle = GetSignedAngleBetweenVectors(cos(osip_closest.h), sin(osip_closest.h), osip_closest.nx, osip_closest.ny);
                    double dt    = DistanceFromPointToLine2DWithAngle(x3, y3, osip_first.x, osip_first.y, osip_closest.h);
                    offset       = dt / AVOID_ZERO(tan(angle));
                }

                ProjectPointOnLine2D(x3 + offset * cos(osip_first.h),  // apply offset for the non perpendicular normals
                                     y3 + offset * sin(osip_first.h),  // apply offset for the non perpendicular normals
                                     osip_first.x,
                                     osip_first.y,
                                     osip_second.x,
                                     osip_second.y,
                                     px,
                                     py);

                // Find relative position of projected point on line segment
                l1    = GetLengthOfLine2D(osip_first.x, osip_first.y, px, py);
                l2    = GetLengthOfLine2D(osip_first.x, osip_first.y, osip_second.x, osip_second.y);
                sNorm = l1 / l2;
            }
            else
            {
                // Find normals at end points of line segment
                double xn0, yn0, xn1, yn1;
                RotateVec2D(cos(osip_first.h), sin(osip_first.h), M_PI_2, xn0, yn0);
                RotateVec2D(cos(osip_second.h), sin(osip_second.h), M_PI_2, xn1, yn1);
                double normalIntersectionX, normalIntersectionY;
                double angleBetweenNormals, angleToPosition;
                // Find intersection of extended normals
                GetIntersectionOfTwoLineSegments(osip_first.x,
                                                 osip_first.y,
                                                 osip_first.x + xn0,
                                                 osip_first.y + yn0,
                                                 osip_second.x,
                                                 osip_second.y,
                                                 osip_second.x + xn1,
                                                 osip_second.y + yn1,
                                                 normalIntersectionX,
                                                 normalIntersectionY);

                // Align normal vectors to direction from intersection towards line segment
                NormalizeVec2D(osip_first.x - normalIntersectionX, osip_first.y - normalIntersectionY, xn0, yn0);
                NormalizeVec2D(osip_second.x - normalIntersectionX, osip_second.y - normalIntersectionY, xn1, yn1);

                // Find angle between normals
                angleBetweenNormals = acos(GetDotProduct2D(-xn0, -yn0, -xn1, -yn1));

                // Find angle between the two vectors:
                // 1. line between normals intersection and the point of query
                // 2. Normal in the first point of closest line segment (turned around to match direction of first line)
                double lx       = normalIntersectionX - x3;
                double ly       = normalIntersectionY - y3;
                double lLength  = sqrt(lx * lx + ly * ly);
                angleToPosition = acos(CLAMP(GetDotProduct2D(-xn0, -yn0, lx / lLength, ly / lLength), -1.0, 1.0));

                // Finally calculate interpolation factor
                if (fabs(angleBetweenNormals) < SMALL_NUMBER)
                {
                    sNorm = 0.0;
                }
                else
                {
                    sNorm = angleToPosition / angleBetweenNormals;
                }

                // printf("road_id %d jMin %d kMin %d lx %.2f ly %.2f angle0 %.2f angle1 %.2f normalIntersectionX %.2f normalIntersectionY %.2f
                // sNorm
                // %.2f\n", 	roadMin->GetId(), jMin, kMin, lx, ly, angleToPosition, angleBetweenNormals, normalIntersectionX,
                // normalIntersectionY, sNorm);
            }

            closestS = (1 - sNorm) * osip_first.s + sNorm * osip_second.s;
            closestS = CLAMP(closestS, 0, roadMin->GetLength());
        }
    }
    else
    {
        LOG_ERROR("Unexpected: No closest OSI point found!");
    }

    double fixed_t     = 0;
    int    fixedLaneId = 0;
    if (lockOnLane_ && current_road != nullptr && roadMin != nullptr)
    {
        // Register lateral position of previous lane
        LaneSection* lsec = current_road->GetLaneSectionByIdx(lane_section_idx_);
        if (lsec)
        {
            bool change_direction = false;
            if (closestPointDirectlyConnected)
            {
                if ((current_road->GetLink(LinkType::SUCCESSOR) && current_road->GetLink(LinkType::SUCCESSOR)->GetElementId() == roadMin->GetId() &&
                     current_road->GetLink(LinkType::SUCCESSOR)->GetContactPointType() == ContactPointType::CONTACT_POINT_END) ||
                    (current_road->GetLink(LinkType::PREDECESSOR) &&
                     current_road->GetLink(LinkType::PREDECESSOR)->GetElementId() == roadMin->GetId() &&
                     current_road->GetLink(LinkType::PREDECESSOR)->GetContactPointType() == ContactPointType::CONTACT_POINT_START))
                {
                    change_direction = true;
                }
            }

            // Now find closest lane at that lateral position, at updated s value
            Layer  lane_layer  = lsec != nullptr ? lsec->GetLayer() : LAYER_PERMANENT;
            double lane_offset = roadMin->GetLaneOffset(closestS, lane_layer);
            fixed_t            = (change_direction ? -1 : 1) * SIGN(lane_id_) * lsec->GetCenterOffset(s_, lane_id_) + lane_offset;
            fixed_t /= AVOID_ZERO(cos(GetRRoad()));  // compensate for banking

            LaneSection* lsec_new = roadMin->GetLaneSectionByS(closestS, lane_layer);
            if (lsec_new)
            {
                double offset;
                idx_t  lane_idx = lsec_new->GetClosestLaneIdx(closestS, fixed_t, lane_offset, 0, offset, true, snapToLaneTypes_);
                fixedLaneId     = lsec_new->GetLaneIdByIdx(lane_idx);
            }
        }
    }

    // Set position exact on reference line
    ReturnCode retvalue = SetTrackPosMode(roadMin->GetId(), closestS, 0.0, 0, true);  // skip z, h, p, r

    double xCenterLine = x_;
    double yCenterLine = y_;

    // Find out actual lateral position
    double latOffset = PointToLineDistance2DSigned(x3, y3, xCenterLine, yCenterLine, xCenterLine + cos(GetHRoad()), yCenterLine + sin(GetHRoad()));
    latOffset /= cos(AVOID_ZERO(GetRRoad()));  // compensate for banking

    // Update lateral offsets
    if (lockOnLane_)
    {
        SetLanePosMode(roadMin->GetId(), fixedLaneId, closestS, latOffset - fixed_t, 0);  // skip z, h, p, r
    }
    else
    {
        SetTrackPosMode(roadMin->GetId(), closestS, latOffset, 0, true);  // skip z, h, p, r
    }

    static id_t rid = 0;
    if (roadMin->GetId() != rid)
    {
        rid = roadMin->GetId();
    }

    // Set given X, Y overriding calculated ones
    SetX(x3);
    SetY(y3);

    if (!closestPointInside)
    {
        // if outside road endpoint boundries, ignore road pitch and roll but use latest z_road
        p_road_ = 0.0;
        SetPitch(0.0, false);

        r_road_ = 0.0;
        SetRoll(0.0, false);

        EvaluateHPR();
    }

    if (mode & PosMode::Z_SET)
    {
        if ((mode & PosMode::Z_MASK) == PosMode::Z_REL)
        {
            SetZRelative(z3);
        }
        else if ((mode & PosMode::Z_MASK) == PosMode::Z_ABS)
        {
            SetZ(z3);
        }
    }

    return retvalue;
}

bool Position::EvaluateRoadCenterlineZHPR(int mode)
{
    if (track_id_ == ID_UNDEFINED)
    {
        return false;
    }

    bool ret_value = false;

    Road* road = GetRoadById(track_id_);
    if (road != nullptr)
    {
        h_road_   = GetRoadH();
        ret_value = road->GetZAndPitchByS(s_, &z_centerline_, &z_roadPrim_, &z_roadPrimPrim_, &p_road_, &elevation_idx_);
        ret_value &= road->UpdateRollByS(s_, &roadSuperElevationPrim_, &r_road_, &super_elevation_idx_);
    }
    else
    {
        LOG_ERROR("Failed to lookup road id {}", track_id_);
    }

    CreateRotationMatrix3d(r_road_, p_road_, h_road_, rot_mat_road_);

    EvaluateHPR(mode);

    return ret_value;
}

double Position::EvaluateLaneHeight() const
{
    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    if (road != nullptr)
    {
        if (road->GetNumberOfLaneSections() > 0)
        {
            LaneSection* lane_section = road->GetLaneSectionByIdx(lane_section_idx_);
            if (lane_section != nullptr)
            {
                Lane* lane = lane_section->GetLaneById(lane_id_);
                if (lane != nullptr)
                {
                    // interpolate lane height
                    return lane->GetHeightBySAndOffset(s_ - lane_section->GetS(), offset_);
                }
            }
        }
    }

    return 0.0;
}

Position::ReturnCode Position::Track2XYZ(int mode)
{
    if (GetOpenDrive()->GetNumOfRoads() == 0)
    {
        return ReturnCode::ERROR_GENERIC;
    }

    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    if (road == nullptr)
    {
        LOG_ERROR("Position::Track2XYZ Error: No road {}", track_idx_);
        return ReturnCode::ERROR_GENERIC;
    }

    Geometry* geometry = road->GetGeometry(geometry_idx_);
    if (geometry == nullptr)
    {
        LOG_ERROR("Position::Track2XYZ Error: No geometry {}", geometry_idx_);
        return ReturnCode::ERROR_GENERIC;
    }

    geometry->EvaluateDS(s_ - geometry->GetS(), &x_, &y_, &h_road_);

    double v_out[3] = {0, 0, 0};

    double z_lane = EvaluateLaneHeight();

    const double y[3] = {0, t_, z_lane};
    EvaluateRoadCenterlineZHPR(mode);
    MultMatrixVector3d(rot_mat_road_, y, v_out);

    x_ += v_out[0];
    y_ += v_out[1];

    z_road_ = z_centerline_ + v_out[2];

    if (CheckBitsEqual(mode, PosMode::Z_MASK, PosMode::Z_REL))
    {
        z_ = z_road_ + z_relative_;
    }
    else if (CheckBitsEqual(mode, PosMode::Z_MASK, PosMode::Z_ABS))
    {
        SetZ(z_);
    }

    return ReturnCode::OK;
}

void Position::LaneBoundary2Track()
{
    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    t_         = 0;

    if (road != nullptr && road->GetNumberOfLaneSections() > 0)
    {
        // Always use the explicitly set lane_section_idx_
        // This ensures OSI point generation and visualization work correctly for all layers
        LaneSection* lane_section = road->GetLaneSectionByIdx(lane_section_idx_);

        if (lane_section != nullptr)
        {
            t_        = road->GetLaneOffset(s_, lane_section->GetLayer()) + lane_section->GetOuterOffset(s_, lane_id_) * (lane_id_ < 0 ? -1 : 1);
            h_offset_ = GetHOffset(road, lane_section);
        }
    }
}

double Position::GetTotalLaneWidthPrim(LaneSection* lane_section) const
{
    if (lane_section != nullptr)
    {
        return lane_section->GetTotalLaneWidthPrim(s_, lane_id_, true) * (lane_id_ < 0 ? -1 : 1);
    }

    return 0.0;
}

double Position::GetTotalLaneWidthPrim() const
{
    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);

    if (road != nullptr && road->GetNumberOfLaneSections() > 0)
    {
        return GetTotalLaneWidthPrim(road->GetLaneSectionByIdx(lane_section_idx_));
    }

    return 0.0;
}

void Position::Lane2Track()
{
    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    t_         = 0;

    if (road != nullptr && road->GetNumberOfLaneSections() > 0)
    {
        // Always use the explicitly set lane_section_idx_
        // This ensures OSI point generation and visualization work correctly for all layers
        LaneSection* lane_section = road->GetLaneSectionByIdx(lane_section_idx_);

        if (lane_section != nullptr)
        {
            t_ = offset_ + road->GetLaneOffset(s_, lane_section->GetLayer()) + lane_section->GetCenterOffset(s_, lane_id_) * (lane_id_ < 0 ? -1 : 1);
            h_offset_ = GetHOffset(road, lane_section);
        }
    }
}

void Position::RoadMark2Track()
{
    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    t_         = 0;

    if (road != nullptr && road->GetNumberOfLaneSections() > 0)
    {
        // Always use the explicitly set lane_section_idx_
        // This ensures OSI point generation and visualization work correctly for all layers
        LaneSection* lane_section = road->GetLaneSectionByIdx(lane_section_idx_);

        if (lane_section != nullptr)
        {
            t_        = road->GetLaneOffset(s_, lane_section->GetLayer()) + lane_section->GetOuterOffset(s_, lane_id_) * (lane_id_ < 0 ? -1 : 1);
            h_offset_ = GetHOffset(road, lane_section);

            Lane* lane = lane_section->GetLaneByIdx(lane_idx_);
            if (lane != nullptr)
            {
                LaneRoadMark* lane_roadmark = lane->GetLaneRoadMarkByIdx(roadmark_idx_);
                if (lane_roadmark != nullptr)
                {
                    LaneRoadMarkType* lane_roadmarktype = lane_roadmark->GetLaneRoadMarkTypeByIdx(roadmarktype_idx_);
                    if (lane_roadmarktype != nullptr)
                    {
                        LaneRoadMarkTypeLine* lane_roadmarktypeline = lane_roadmarktype->GetLaneRoadMarkTypeLineByIdx(roadmarkline_idx_);
                        if (lane_roadmarktypeline != nullptr)
                        {
                            t_ = t_ + lane_roadmarktypeline->GetTOffset();
                        }
                    }
                }
            }
        }
    }
}

void Position::XYZ2Track(int mode)
{
    XYZ2TrackPos(x_, y_, z_, mode == PosMode::UNDEFINED ? GetMode(PosModeType::SET) : mode);
}

Position::ReturnCode Position::XYZ2Route(int mode)
{
    return XYZ2TrackPos(x_, y_, z_, mode == PosMode::UNDEFINED ? GetMode(PosModeType::SET) : mode, false, ID_UNDEFINED, false, true);
}

Position::ReturnCode Position::SetLongitudinalTrackPos(id_t track_id, double s)
{
    Road* road;

    if (GetOpenDrive()->GetNumOfRoads() == 0 || track_id == ID_UNDEFINED)
    {
        return ReturnCode::ERROR_GENERIC;
    }

    if ((road = GetOpenDrive()->GetRoadById(track_id)) == nullptr)
    {
        LOG_ERROR("Position::Set Error: track {} not found", track_id);

        // Just hard code values and return
        track_id_ = track_id;
        s_        = s;

        return ReturnCode::ERROR_GENERIC;
    }
    if (track_id != track_id_)
    {
        // update internal track and geometry indices
        track_id_            = track_id;
        track_idx_           = GetOpenDrive()->GetTrackIdxById(track_id);
        geometry_idx_        = 0;
        elevation_idx_       = 0;
        super_elevation_idx_ = 0;
        lane_section_idx_    = 0;
        lane_id_             = 0;
        lane_idx_            = 0;
        osi_point_idx_       = 0;
    }

    Geometry* geometry = road->GetGeometry(geometry_idx_);
    if (geometry == nullptr)
    {
        return ReturnCode::ERROR_GENERIC;
    }

    // check if still on same geometry
    if (s > geometry->GetS() + geometry->GetLength())
    {
        while ((s > geometry->GetS() + geometry->GetLength()) && (geometry_idx_ < road->GetNumberOfGeometries() - 1))
        {
            // Move to next geometry
            geometry = road->GetGeometry(++geometry_idx_);
        }
    }
    else if (s < geometry->GetS())
    {
        while (s < geometry->GetS() && geometry_idx_ > 0)
        {
            // Move to previous geometry
            geometry = road->GetGeometry(--geometry_idx_);
        }
    }

    if (s > road->GetLength())
    {
        if (s > road->GetLength() + SMALL_NUMBER)
        {
            LOG_WARN("Position::Set Warning: s ({:.7f}) too large, track {} only {:.7f} m long", s, track_id_, road->GetLength());
        }
        s_ = road->GetLength();
        status_ |= static_cast<int>(PositionStatusMode::POS_STATUS_END_OF_ROAD);
        return ReturnCode::ERROR_END_OF_ROAD;
    }
    else if (s < 0.0)
    {
        s_ = 0.0;
    }
    else
    {
        s_ = s;
    }

    if ((s_ < SMALL_NUMBER && road->GetLink(LinkType::PREDECESSOR) == nullptr) ||
        (s_ > road->GetLength() - SMALL_NUMBER && (road->GetLink(LinkType::SUCCESSOR) == nullptr)))
    {
        status_ |= static_cast<int>(PositionStatusMode::POS_STATUS_END_OF_ROAD);
    }
    else
    {
        status_ &= ~static_cast<int>(PositionStatusMode::POS_STATUS_END_OF_ROAD);
    }

    return ReturnCode::OK;
}

Position::ReturnCode Position::SetTrackPos(id_t track_id, double s, double t, bool UpdateXY)
{
    return SetTrackPosMode(track_id, s, t, GetMode(PosModeType::UPDATE), UpdateXY);
}

Position::ReturnCode Position::SetTrackPosMode(id_t track_id, double s, double t, int mode, bool UpdateXY)
{
    ReturnCode retval_long = SetLongitudinalTrackPos(track_id, s);

    if (retval_long != ReturnCode::ERROR_GENERIC)
    {
        t_ = t;
        Track2Lane();

        if (UpdateXY)
        {
            ReturnCode retval_lat = Track2XYZ(mode);
            if (static_cast<int>(retval_lat) < 0)
            {
                return retval_lat;
            }
        }
        else
        {
            // just update road orientation info
            EvaluateRoadCenterlineZHPR(mode);
        }
    }

    return retval_long;
}

void Position::ForceLaneId(int lane_id, Layer preferred_layer)
{
    if (lane_idx_ == IDX_UNDEFINED || lane_section_idx_ == IDX_UNDEFINED)
    {
        return;
    }
    // find out lateral distance between current and target lane
    Road* road = GetRoadById(GetTrackId());

    // Use explicit layer parameter to find the correct lane section
    idx_t        target_lane_section_idx = road->GetLaneSectionIdxByS(GetS(), preferred_layer, lane_section_idx_);
    LaneSection* target_lane_section     = road->GetLaneSectionByIdx(target_lane_section_idx);

    if (target_lane_section == nullptr || target_lane_section->GetLaneById(lane_id) == nullptr)
    {
        LOG_WARN("ForceLaneId: Target lane {} not found in layer {} at s={}",
                 lane_id,
                 preferred_layer == LAYER_PERMANENT ? "permanent" : "temporary",
                 GetS());
        return;
    }

    if (target_lane_section_idx != lane_section_idx_)
    {
        // Cross-section move (e.g., layer change): preserve the physical lateral position
        // and express it as an offset relative to the target lane center.
        double target_lane_center =
            road->GetLaneOffset(GetS(), target_lane_section->GetLayer()) + target_lane_section->GetCenterOffset(GetS(), lane_id) * SIGN(lane_id);
        offset_ = t_ - target_lane_center;
    }
    else
    {
        double lat_dist = target_lane_section->GetOffsetBetweenLanes(lane_id_, lane_id, GetS());
        offset_ -= lat_dist;
    }

    lane_id_          = lane_id;
    lane_section_idx_ = target_lane_section_idx;

    // Find lane index in the new lane section
    lane_idx_ = target_lane_section->GetLaneIdxById(lane_id_);

    // Update track position (t) as well
    Lane2Track();
}

std::string OpenDrive::ContactPointType2Str(ContactPointType type)
{
    if (type == ContactPointType::CONTACT_POINT_START)
    {
        return "PREDECESSOR";
    }
    else if (type == ContactPointType::CONTACT_POINT_END)
    {
        return "SUCCESSOR";
    }
    else if (type == ContactPointType::CONTACT_POINT_JUNCTION)
    {
        return "JUNCTION";
    }
    else
    {
        return "UNDEFINED";
    }
}

std::string OpenDrive::ElementType2Str(RoadLink::ElementType type)
{
    if (type == RoadLink::ElementType::ELEMENT_TYPE_JUNCTION)
    {
        return "JUNCTION";
    }
    else if (type == RoadLink::ElementType::ELEMENT_TYPE_ROAD)
    {
        return "ROAD";
    }
    else if (type == RoadLink::ElementType::ELEMENT_TYPE_UNKNOWN)
    {
        return "UNKNOWN";
    }
    else
    {
        return "UNDEFINED";
    }
}

std::string OpenDrive::LinkType2Str(LinkType linkType)
{
    if (linkType == LinkType::PREDECESSOR)
    {
        return "PREDECESSOR";
    }
    else if (linkType == LinkType::SUCCESSOR)
    {
        return "SUCCESSOR";
    }
    else if (linkType == LinkType::NONE)
    {
        return "NONE";
    }
    else
    {
        return std::string("Unknown link type: " + linkType);
    }
}

void OpenDrive::ResetDynamicSignals()
{
    for (auto* signal : dynamic_signals_)
    {
        signal->SetHasOSCAction(false);
        if (auto* traffic_light = dynamic_cast<roadmanager::TrafficLight*>(signal))
        {
            traffic_light->ResetState();
        }
    }
}

int Position::TeleportTo(Position* position)
{
    if (position->GetRelativePosition() != nullptr || position->GetTrajectory() != nullptr)
    {
        // Resolve relation
        position->EvaluateRelation(false);
    }

    // Copy only location from target position, keep state and config (e.g. lane type snapping)
    CopyLocation(*position);

    if (GetRoute())  // on a route
    {
        CalcRoutePosition();
    }

    if (GetTrajectory())  // on a trajectory
    {
        if (position->GetTrajectory() != nullptr)
        {
            // assume compatible trajectories and use s value of teleport action
            position->SetTrajectoryS(GetTrajectoryS());
        }
    }

    return 0;
}

Position::ReturnCode Position::MoveToConnectingRoad(RoadLink*         road_link,
                                                    ContactPointType& contact_point_type,
                                                    double            junctionSelectorAngle,
                                                    Layer             preferred_layer)
{
    Road*        road      = GetOpenDrive()->GetRoadByIdx(track_idx_);
    Road*        next_road = 0;
    LaneSection* lane_section;
    Lane*        lane;
    int          new_lane_id       = 0;
    Layer        target_lane_layer = preferred_layer;
    ReturnCode   ret_val           = ReturnCode::OK;

    if (road == nullptr)
    {
        LOG_ERROR("Invalid road returning");
        return ReturnCode::ERROR_GENERIC;
    }

    if (road_link == nullptr)
    {
        LOG_ERROR("Lacking link of road id {}", road->GetId());
        return ReturnCode::ERROR_GENERIC;
    }

    if (road_link->GetElementId() == ID_UNDEFINED)
    {
        LOG_ERROR("No connecting road or junction at rid {} link_type {}", road->GetId(), OpenDrive::LinkType2Str(road_link->GetType()));
        return ReturnCode::ERROR_GENERIC;
    }

    // Get lane info from current road
    lane_section = road->GetLaneSectionByIdx(lane_section_idx_);
    if (lane_section == nullptr)
    {
        LOG_ERROR("No lane section rid {} ls_idx {} link_type  {}", road->GetId(), lane_section_idx_, OpenDrive::LinkType2Str(road_link->GetType()));
        return ReturnCode::ERROR_GENERIC;
    }

    lane = lane_section->GetLaneByIdx(lane_idx_);
    if (lane == nullptr)
    {
        LOG_WARN("No lane rid {} lidx {} nlanes {} link_type {} lsecidx {}",
                 road->GetId(),
                 lane_idx_,
                 lane_section->GetNumberOfLanes(),
                 OpenDrive::LinkType2Str(road_link->GetType()),
                 lane_section_idx_);
        return ReturnCode::ERROR_GENERIC;
    }

    if (road_link->GetElementType() == RoadLink::ELEMENT_TYPE_ROAD)
    {
        LaneLink* lane_link = lane->GetLink(road_link->GetType(), preferred_layer);
        if (lane_link != nullptr)
        {
            new_lane_id       = lane_link->GetId();
            target_lane_layer = lane_link->GetLayer();
            if (new_lane_id == 0)
            {
                LOG_INFO("Road+ new lane id {}", new_lane_id);
            }
        }
        else
        {
            LOG_DEBUG("No lane link from rid {} lid {} to rid {}", GetTrackId(), GetLaneId(), road_link->GetElementId());
        }
        contact_point_type = road_link->GetContactPointType();
        next_road          = GetOpenDrive()->GetRoadById(road_link->GetElementId());

        ret_val = ReturnCode::ENTERED_NEW_ROAD;
    }
    else if (road_link->GetElementType() == RoadLink::ELEMENT_TYPE_JUNCTION)
    {
        Junction* junction = GetOpenDrive()->GetJunctionById(road_link->GetElementId());

        if (junction == nullptr)
        {
            LOG_ERROR("Error: junction {} not existing", road_link->GetElementId());
            return ReturnCode::ERROR_GENERIC;
        }

        idx_t        connection_idx = 0;
        unsigned int n_connections  = junction->GetNumberOfRoadConnections(road->GetId(), lane->GetId());

        if (n_connections == 0)
        {
            //			LOG_ERROR("No connections from road id {} lane id {} in junction {}", road->GetId(), lane->GetId(),
            // junction->GetId());
            return ReturnCode::ERROR_GENERIC;
        }
        else if (n_connections == 1)
        {
            connection_idx = 0;
        }
        else
        {
            // find valid connecting road, if multiple choices choose either most straight one OR by random
            if (GetRoute() && GetRoute()->IsValid())
            {
                // Choose direction of the route
                Route* r = GetRoute();

                // Find next road in route
                Road* outgoing_road_target = r->GetRoadAtOtherEndOfIncomingRoad(junction, road);

                idx_t optimal_connection_idx = IDX_UNDEFINED;
                for (unsigned int i = 0; i < n_connections; i++)
                {
                    LaneRoadLaneConnection lane_road_lane_connection =
                        junction->GetRoadConnectionByIdx(road->GetId(), lane->GetId(), i, snapToLaneTypes_);
                    Road* connecting_road = GetOpenDrive()->GetRoadById(lane_road_lane_connection.GetConnectingRoadId());
                    if (connecting_road)
                    {
                        Road* outgoing_road = junction->GetRoadAtOtherEndOfConnectingRoad(connecting_road, road);
                        if (outgoing_road == outgoing_road_target)
                        {
                            connection_idx = i;
                            if (connecting_road->GetId() == r->GetTrackId())
                            {
                                optimal_connection_idx = connection_idx;
                            }
                        }
                    }
                }
                if (optimal_connection_idx != IDX_UNDEFINED)
                {
                    connection_idx = optimal_connection_idx;
                }
            }
            else if (junctionSelectorAngle >= 0.0)
            {
                // Find the link best matching selected angle
                idx_t  best_road_index  = 0;
                double min_heading_diff = 1E10;  // set huge number
                for (unsigned int i = 0; i < n_connections; i++)
                {
                    LaneRoadLaneConnection lane_road_lane_connection =
                        junction->GetRoadConnectionByIdx(road->GetId(), lane->GetId(), i, snapToLaneTypes_);
                    next_road = GetOpenDrive()->GetRoadById(lane_road_lane_connection.GetConnectingRoadId());

                    // Get a position at end of the connecting road
                    Position test_pos;
                    double   outHeading = 0.0;
                    if (lane_road_lane_connection.contact_point_ == CONTACT_POINT_START)
                    {
                        test_pos.SetLanePos(next_road->GetId(), 0, next_road->GetLength(), 0);
                        outHeading = test_pos.GetHRoad();
                    }
                    else if (lane_road_lane_connection.contact_point_ == CONTACT_POINT_END)
                    {
                        test_pos.SetLanePos(next_road->GetId(), 0, 0, 0);
                        outHeading = GetAngleSum(test_pos.GetHRoad(), M_PI);
                    }
                    else
                    {
                        LOG_ERROR("Unexpected contact point type: {}", lane_road_lane_connection.contact_point_);
                    }

                    // Compare heading angle difference, find smallest
                    double deltaHeading = GetAngleInInterval2PI(GetAngleDifference(outHeading, GetHRoadInDrivingDirection()));
                    double heading_diff = GetAbsAngleDifference(deltaHeading, junctionSelectorAngle);
                    if (heading_diff < min_heading_diff ||  // closest angle so far
                        (fabs(heading_diff - min_heading_diff) < SMALL_NUMBER &&
                         SE_Env::Inst().GetRand().GetNumberBetween(0, 1) == 1))  // if angle is equal to previous candidate, randomize choice
                    {
                        // closest heading so far, or equal to previous candidate
                        min_heading_diff = heading_diff;
                        best_road_index  = i;
                    }
                }
                connection_idx = best_road_index;
            }
            else  // randomize
            {
                connection_idx = static_cast<idx_t>(SE_Env::Inst().GetRand().GetNumberBetween(0, static_cast<int>(n_connections) - 1));
            }
        }

        LaneRoadLaneConnection lane_road_lane_connection =
            junction->GetRoadConnectionByIdx(road->GetId(), lane->GetId(), connection_idx, snapToLaneTypes_);
        contact_point_type = lane_road_lane_connection.contact_point_;

        new_lane_id = lane_road_lane_connection.GetConnectinglaneId();
        next_road   = GetOpenDrive()->GetRoadById(lane_road_lane_connection.GetConnectingRoadId());

        ret_val = ReturnCode::MADE_JUNCTION_CHOICE;
    }

    if (next_road == nullptr)
    {
        LOG_ERROR("No next road");
        return ReturnCode::ERROR_GENERIC;
    }

    if (new_lane_id == 0)
    {
        LOG_WARN("No connection from rid {} lid {} -> rid {} eltype {} - trying move to closest lane",
                 road->GetId(),
                 lane->GetId(),
                 road_link->GetElementId(),
                 road_link->GetElementType());

        // Find closest lane on new road - by convert to track pos and then set lane offset = 0
        if (contact_point_type == CONTACT_POINT_START)
        {
            ret_val = SetTrackPos(next_road->GetId(), 0, GetT(), false);
        }
        else if (contact_point_type == CONTACT_POINT_END)
        {
            ret_val = SetTrackPos(next_road->GetId(), next_road->GetLength(), GetT(), false);
        }
        else
        {
            LOG_ERROR("MoveToConnectingRoad: Unexpected contact point type: {}", contact_point_type);
            return ReturnCode::ERROR_GENERIC;
        }

        LOG_INFO("{}onnection found (rid {} lid {})", ret_val < ReturnCode::OK ? "No c" : "C", GetTrackId(), GetLaneId());

        if (ret_val >= ReturnCode::OK)
        {
            // Indicate we reached end of lane and found no connection, possibly snapped to another lane
            ret_val = ReturnCode::REACHED_END_OF_LANE;
        }
        else
        {
            LOG_ERROR("Failed to move to next road {} - cannot find closest lane", next_road->GetId());
        }

        offset_ = 0;  // Reset lane offset when new move to new lane was enforced

        return ret_val;
    }

    double new_offset = offset_;
    if ((road_link->GetType() == LinkType::PREDECESSOR && contact_point_type == ContactPointType::CONTACT_POINT_START) ||
        (road_link->GetType() == LinkType::SUCCESSOR && contact_point_type == ContactPointType::CONTACT_POINT_END))
    {
        h_relative_ = GetAngleSum(h_relative_, M_PI);
        new_offset  = -offset_;
    }

    // Find out if connecting to start or end of new road
    if (road_link->GetContactPointType() == CONTACT_POINT_START)
    {
        // Specify first (0) lane section
        SetLanePos(next_road->GetId(), new_lane_id, 0, new_offset, 0, target_lane_layer);
    }
    else if (road_link->GetContactPointType() == CONTACT_POINT_END)
    {
        // Find out and specify last lane section
        SetLanePos(next_road->GetId(),
                   new_lane_id,
                   next_road->GetLength(),
                   new_offset,
                   GetRoadById(road_link->GetElementId())->GetNumberOfLaneSections() - 1,
                   target_lane_layer);
    }
    else if (road_link->GetContactPointType() == CONTACT_POINT_JUNCTION && road_link->GetElementType() == RoadLink::ELEMENT_TYPE_JUNCTION)
    {
        if (contact_point_type == CONTACT_POINT_START)
        {
            SetLanePos(next_road->GetId(), new_lane_id, 0, new_offset, IDX_UNDEFINED, target_lane_layer);
        }
        else if (contact_point_type == CONTACT_POINT_END)
        {
            SetLanePos(next_road->GetId(), new_lane_id, next_road->GetLength(), new_offset, IDX_UNDEFINED, target_lane_layer);
        }
        else
        {
            LOG_ERROR("Unexpected contact point: {}", contact_point_type);
        }
    }
    else
    {
        LOG_ERROR("Unsupported contact point type {}", road_link->GetContactPointType());
        return ReturnCode::ERROR_GENERIC;
    }

    return ret_val;
}

void Position::SetRelativePosition(Position* rel_pos, PositionType type)
{
    if (rel_pos != rel_pos_)
    {
        rel_pos_ = rel_pos;
    }
    type_ = type;
}

double Position::DistanceToDS(double ds)
{
    // Add or subtract stepsize according to curvature and offset, in order to keep constant speed
    double curvature = GetCurvature();
    double offset    = GetT();

    if (abs(curvature) > SMALL_NUMBER)
    {
        // Approximate delta length by sampling curvature in current position
        if (curvature * offset > 1.0 - SMALL_NUMBER)
        {
            // Radius not large enough for offset, probably being closer to another road segment
            XYZ2TrackPos(GetX(), GetY(), GetZ(), PosMode::Z_REL | PosMode::H_REL | PosMode::P_REL | PosMode::R_REL, true);
            SetHeadingRelative(GetHRelative());
            curvature = GetCurvature();
            offset    = GetT();
        }
        double stepScaleFactor = 1.0 / (1.0 - curvature * offset);
        ds *= stepScaleFactor;
    }

    return ds;
}

Position::ReturnCode Position::MoveAlongS(double            ds,
                                          double            dLaneOffset,
                                          double            junctionSelectorAngle,
                                          bool              actualDistance,
                                          MoveDirectionMode mode,
                                          bool              updateRoute,
                                          Layer             preferred_layer)
{
    RoadLink*        link      = nullptr;
    int              max_links = 8;  // limit lookahead through junctions/links
    ContactPointType contact_point_type;
    ReturnCode       ret_val = ReturnCode::OK;
    Road*            road    = GetOpenDrive()->GetRoadById(track_id_);

    if (road == nullptr)
    {
        return Position::ReturnCode::ERROR_GENERIC;
    }

    // find out ds along road s-axis
    double ds_road = ds;
    if (actualDistance)
    {
        ds_road = DistanceToDS(ds_road);
    }

    if (mode == MoveDirectionMode::HEADING_DIRECTION)
    {
        ds_road = ds_road * (IsAngleForward(GetHRelative()) ? 1 : -1);
    }
    else if (mode == MoveDirectionMode::LANE_DIRECTION)
    {
        if (road->GetRule() == Road::RoadRule::LEFT_HAND_TRAFFIC)
        {
            ds_road = ds_road * SIGN(GetLaneId());
        }
        else
        {
            ds_road = ds_road * -SIGN(GetLaneId());
        }
    }

    if (updateRoute && route_ && route_->IsValid())
    {
        ReturnCode route_status = MoveRouteDS(ds_road, false);

        if (route_status == ReturnCode::ERROR_END_OF_ROUTE)
        {
            status_ |= static_cast<int>(PositionStatusMode::POS_STATUS_END_OF_ROUTE);
        }
        else
        {
            status_ &= ~static_cast<int>(PositionStatusMode::POS_STATUS_END_OF_ROUTE);
        }

        if (route_status == ReturnCode::ERROR_GENERIC)
        {
            return route_status;
        }
    }

    if (GetOpenDrive()->GetNumOfRoads() == 0 || track_idx_ == IDX_UNDEFINED)
    {
        // No roads available or current track undefined
        return Position::ReturnCode::ERROR_GENERIC;
    }

    Road* track_road = GetOpenDrive()->GetRoadByIdx(track_idx_);

    double s_stop             = 0;
    double signed_dLaneOffset = dLaneOffset;
    bool   done               = false;

    // move from road to road until ds-value is within road length or maximum of connections has been crossed
    for (int i = 0; done == false && i < max_links; i++)
    {
        const double track_road_length = track_road->GetLength();
        if (s_ + ds_road > track_road_length)
        {
            // beyond end of road, ensure last lane section
            lane_section_idx_ = track_road->GetLaneSectionIdxByS(track_road_length);

            // Calculate remaining s-value once we moved to the connected road
            ds_road = s_ + ds_road - track_road_length;
            link    = track_road->GetLink(SUCCESSOR);

            // register s-value at end of the road, to be used in case of bad connection
            s_stop = track_road_length;
        }
        else if (s_ + ds_road < 0)
        {
            // beyond start of road, ensure first lane section
            lane_section_idx_ = 0;

            // Calculate remaining s-value once we moved to the connected road
            ds_road = s_ + ds_road;
            link    = track_road->GetLink(PREDECESSOR);

            // register s-value at end of the road, to be used in case of bad connection
            s_stop = 0;
        }
        else  // New position is within current track (road)
        {
            done = true;
        }

        if (!done)
        {
            // If link is OK then move to the start- or endpoint of the connected road, depending on contact point
            if (link == nullptr || link->GetElementId() == ID_UNDEFINED ||
                static_cast<int>((ret_val = MoveToConnectingRoad(link, contact_point_type, junctionSelectorAngle, preferred_layer))) < 0)
            {
                // Failed to find a connection, stay at end of current road
                SetLanePos(track_id_, lane_id_, s_stop, offset_, IDX_UNDEFINED, preferred_layer);

                status_ |= static_cast<int>(PositionStatusMode::POS_STATUS_END_OF_ROAD);
                return ReturnCode::ERROR_END_OF_ROAD;
            }

            // Adjust sign of ds based on connection point
            if (contact_point_type == ContactPointType::CONTACT_POINT_END)
            {
                ds_road            = -fabs(ds_road);
                signed_dLaneOffset = -dLaneOffset;
            }
            else
            {
                ds_road            = fabs(ds_road);
                signed_dLaneOffset = dLaneOffset;
            }
        }

        // Update position to connected road
        road = GetOpenDrive()->GetRoadById(track_id_);
        if (!done)
        {
            track_road = GetOpenDrive()->GetRoadByIdx(track_idx_);
        }

        Position   pos_save = *this;
        ReturnCode ret_val2 =
            SetLanePos(track_id_, lane_id_, s_ + (done ? ds_road : 0.0), offset_ + signed_dLaneOffset, IDX_UNDEFINED, preferred_layer);

        if (SIGN(lane_id_) != SIGN(pos_save.lane_id_))
        {
            LOG_ERROR("MoveAlongS: Prevent move from road {} lane {} to opposite directed lane {}", track_id_, pos_save.lane_id_, lane_id_);
            ret_val = ReturnCode::ERROR_GENERIC;
        }
        else if (ret_val2 >= ReturnCode::OK)
        {
            // Check if lane has narrowed down to zero width, except still on lane 0
            if (lane_id_ != 0)
            {
                LaneInfo li;
                if (road->GetLaneInfoByS(GetS(), lane_section_idx_, lane_id_, li, snapToLaneTypes_, preferred_layer) != 0)
                {
                    ret_val = ReturnCode::ERROR_GENERIC;
                }
                else if (road->GetLaneWidthByS(GetS(), li.lane_id_) < SMALL_NUMBER)
                {
                    double offset       = 0;
                    double lane_offset  = road->GetLaneOffset(GetS(), road->GetLaneSectionByIdx(li.lane_section_idx_)->GetLayer());
                    int    old_lane_id  = lane_id_;
                    idx_t  new_lane_idx = road->GetLaneSectionByIdx(li.lane_section_idx_)
                                             ->GetClosestLaneIdx(GetS(), GetT(), lane_offset, SIGN(lane_id_), offset, true, snapToLaneTypes_);
                    if (new_lane_idx == IDX_UNDEFINED)
                    {
                        ret_val = ReturnCode::ERROR_GENERIC;
                    }
                    else
                    {
                        int new_lane_id = road->GetLaneSectionByIdx(li.lane_section_idx_)->GetLaneByIdx(new_lane_idx)->GetId();
                        if (new_lane_id == 0 && GetSnapLaneTypes() != Lane::LaneType::LANE_TYPE_ANY)
                        {
                            LOG_ERROR("MoveAlongS Lane {} on road {} is or became zero width. Failed to move to a close lane with matching type 0x{}",
                                      old_lane_id,
                                      road->GetId(),
                                      GetSnapLaneTypes());
                            ret_val = ReturnCode::ERROR_GENERIC;
                        }
                        else
                        {
                            SetLanePos(track_id_, new_lane_id, GetS(), 0, IDX_UNDEFINED, preferred_layer);
                            LOG_INFO("MoveAlongS Lane {} on road {} is or became zero width, moved to closest available lane: {}",
                                     old_lane_id,
                                     road->GetId(),
                                     GetLaneId());
                        }
                    }
                }
                else if (ret_val == ReturnCode::OK)
                {
                    ret_val = ret_val2;  // propagate previous informative return code, but only if no errors occurred
                }
            }
        }
        else
        {
            ret_val = ret_val2;  // errors override status codes from e.g. MoveToConnectingRoad
        }

        if (ret_val == ReturnCode::ERROR_GENERIC)
        {
            done  = true;
            *this = pos_save;  // restore last valid position
        }
    }

    if (road)
    {
        if ((s_ < SMALL_NUMBER && road->GetLink(LinkType::PREDECESSOR) == nullptr) ||
            (s_ > road->GetLength() - SMALL_NUMBER && road->GetLink(LinkType::SUCCESSOR) == nullptr))
        {
            status_ |= static_cast<int>(Position::PositionStatusMode::POS_STATUS_END_OF_ROAD);
        }
        else
        {
            status_ &= ~static_cast<int>(Position::PositionStatusMode::POS_STATUS_END_OF_ROAD);
        }
    }

    return ret_val;
}

Position::ReturnCode Position::SetLanePos(id_t track_id, int lane_id, double s, double offset, idx_t lane_section_idx, Layer preferred_layer)
{
    return SetLanePosMode(track_id, lane_id, s, offset, GetMode(PosModeType::UPDATE), lane_section_idx, preferred_layer);
}

Position::ReturnCode
Position::SetLanePosMode(id_t track_id, int lane_id, double s, double offset, int mode, idx_t lane_section_idx, Layer preferred_layer)
{
    int requested_lane_id = lane_id;
    offset_               = offset;
    ReturnCode retvalue   = SetLongitudinalTrackPos(track_id, s);
    double     current_s  = GetS();

    if (retvalue == ReturnCode::ERROR_GENERIC)
    {
        lane_id_ = lane_id;
        offset_  = offset;
        return retvalue;
    }

    Road* road = GetOpenDrive()->GetRoadById(track_id);
    if (road == nullptr)
    {
        LOG_ERROR("Position::Set Error: track {} not available", track_id);
        lane_id_ = lane_id;
        offset_  = offset;
        return ReturnCode::ERROR_GENERIC;
    }

    if (lane_id != lane_id_ && lane_section_idx == IDX_UNDEFINED)
    {
        // New lane ID might indicate a discreet jump to a new, distant position, reset lane section, if not specified in func parameter)
        // Use preferred layer to find the correct lane section
        lane_section_idx = road->GetLaneSectionIdxByS(current_s, preferred_layer);
    }

    LaneSection* lane_section = 0;
    if (lane_section_idx != IDX_UNDEFINED)  // If lane section was specified or reset
    {
        lane_section_idx_ = lane_section_idx;
        lane_section      = road->GetLaneSectionByIdx(lane_section_idx_);

        if (lane_section == nullptr)
        {
            LOG_ERROR("Lane section idx {} does not exist on road {} at s {}", lane_section_idx, road->GetId(), s);
            return ReturnCode::ERROR_GENERIC;
        }

        if (lane_section->GetLaneById(lane_id) == nullptr)  // just to check if lane exists
        {
            LOG_ERROR("Lane id {} does not exist on road {} on laneSection {}", lane_id, road->GetId(), lane_section_idx);
            return ReturnCode::ERROR_GENERIC;
        }

        lane_id_ = lane_id;
    }
    else  // Find LaneSection and info according to s
    {
        // Check if we should look for lane section in the preferred layer
        idx_t preferred_lane_section_idx = road->GetLaneSectionIdxByS(current_s, preferred_layer);

        LaneInfo li;

        int effective_lane_id = lane_id_;
        if (effective_lane_id != 0 && preferred_lane_section_idx != IDX_UNDEFINED)
        {
            LaneSection* preferred_lane_section  = road->GetLaneSectionByIdx(preferred_lane_section_idx);
            LaneSection* transition_lane_section = road->GetLaneSectionByIdx(lane_section_idx_);
            bool         cross_layer_transition  = transition_lane_section != nullptr && preferred_lane_section != nullptr &&
                                          preferred_lane_section->GetLayer() != transition_lane_section->GetLayer();

            if (preferred_lane_section != nullptr && cross_layer_transition)
            {
                Lane* transition_lane  = transition_lane_section != nullptr ? transition_lane_section->GetLaneById(effective_lane_id) : nullptr;
                bool  resolved_by_link = false;

                if (transition_lane != nullptr)
                {
                    LaneLink* transition_link = transition_lane->GetLinkExact(SUCCESSOR, preferred_lane_section->GetLayer());
                    if (transition_link == nullptr || preferred_lane_section->GetLaneById(transition_link->GetId()) == nullptr)
                    {
                        transition_link = transition_lane->GetLinkExact(PREDECESSOR, preferred_lane_section->GetLayer());
                    }

                    if (transition_link != nullptr && preferred_lane_section->GetLaneById(transition_link->GetId()) != nullptr)
                    {
                        LOG_INFO(
                            "SetLanePosMode cross-layer link: road={} s={:.2f} lane={} {} -> lane={} {}",
                            road->GetId(),
                            s,
                            effective_lane_id,
                            transition_lane_section != nullptr && transition_lane_section->GetLayer() == LAYER_TEMPORARY ? "temporary" : "permanent",
                            transition_link->GetId(),
                            preferred_lane_section->GetLayer() == LAYER_TEMPORARY ? "temporary" : "permanent");
                        effective_lane_id = transition_link->GetId();
                        resolved_by_link  = true;
                    }
                }

                if (!resolved_by_link)
                {
                    double fallback_offset = 0.0;
                    double lane_offset     = road->GetLaneOffset(s, preferred_lane_section->GetLayer());
                    idx_t  fallback_lane_idx =
                        preferred_lane_section
                            ->GetClosestLaneIdx(s, GetT(), lane_offset, SIGN(effective_lane_id), fallback_offset, true, snapToLaneTypes_);

                    if (fallback_lane_idx != IDX_UNDEFINED)
                    {
                        int fallback_lane_id = preferred_lane_section->GetLaneByIdx(fallback_lane_idx)->GetId();
                        LOG_WARN(
                            "SetLanePosMode: missing lane link from lane {} layer {} into layer {} at s {:.2f}; geometric fallback chose lane {}",
                            lane_id_,
                            transition_lane_section != nullptr && transition_lane_section->GetLayer() == LAYER_TEMPORARY ? "temporary" : "permanent",
                            preferred_lane_section->GetLayer() == LAYER_TEMPORARY ? "temporary" : "permanent",
                            s,
                            fallback_lane_id);
                        effective_lane_id = fallback_lane_id;
                    }
                    else
                    {
                        LOG_WARN(
                            "SetLanePosMode: missing lane link from lane {} layer {} into layer {} at s {:.2f}; geometric fallback found no lane",
                            lane_id_,
                            transition_lane_section != nullptr && transition_lane_section->GetLayer() == LAYER_TEMPORARY ? "temporary" : "permanent",
                            preferred_lane_section->GetLayer() == LAYER_TEMPORARY ? "temporary" : "permanent",
                            s);
                    }
                }
            }
        }

        // For cross-layer transitions, start from the preferred layer section (we resolved the lane ID above).
        // For same-layer moves, start from the current lane_section_idx_ so that GetLaneInfoByS follows
        // lane links when crossing lane section boundaries (important for lane ID changes like -1 → -2).
        idx_t start_section_idx = (effective_lane_id != lane_id_) ? preferred_lane_section_idx : lane_section_idx_;

        int retval_tmp = road->GetLaneInfoByS(GetS(), start_section_idx, effective_lane_id, li, snapToLaneTypes_, preferred_layer);
        if (retvalue == ReturnCode::OK)
        {
            // previous returncode prevails
            retvalue = static_cast<ReturnCode>(retval_tmp);
        }

        lane_section_idx_ = li.lane_section_idx_;
        lane_id_          = li.lane_id_;

        lane_section = road->GetLaneSectionByIdx(lane_section_idx_);

        if (lane_section != nullptr && lane_id_ != 0 && lane_section->GetLaneById(lane_id_) == nullptr)
        {
            bool resolved_by_link            = false;
            bool found_cross_layer_candidate = false;
            for (idx_t i = 0; i < road->GetNumberOfLaneSections(); i++)
            {
                LaneSection* candidate_lane_section = road->GetLaneSectionByIdx(i);
                if (candidate_lane_section == nullptr || candidate_lane_section == lane_section ||
                    fabs(candidate_lane_section->GetS() - lane_section->GetS()) >= SMALL_NUMBER)
                {
                    continue;
                }

                if (candidate_lane_section->GetLayer() != lane_section->GetLayer())
                {
                    found_cross_layer_candidate = true;
                }

                Lane* candidate_lane = candidate_lane_section->GetLaneById(requested_lane_id);
                if (candidate_lane == nullptr)
                {
                    continue;
                }

                LaneLink* candidate_link = candidate_lane->GetLinkExact(SUCCESSOR, lane_section->GetLayer());
                if (candidate_link == nullptr || lane_section->GetLaneById(candidate_link->GetId()) == nullptr)
                {
                    candidate_link = candidate_lane->GetLinkExact(PREDECESSOR, lane_section->GetLayer());
                }

                if (candidate_link != nullptr && lane_section->GetLaneById(candidate_link->GetId()) != nullptr)
                {
                    LOG_INFO("SetLanePosMode sibling cross-layer link: road={} s={:.2f} requested_lane={} {} -> lane={} {}",
                             road->GetId(),
                             s,
                             requested_lane_id,
                             candidate_lane_section->GetLayer() == LAYER_TEMPORARY ? "temporary" : "permanent",
                             candidate_link->GetId(),
                             lane_section->GetLayer() == LAYER_TEMPORARY ? "temporary" : "permanent");
                    lane_id_         = candidate_link->GetId();
                    resolved_by_link = true;
                    break;
                }
            }

            if (!resolved_by_link && found_cross_layer_candidate)
            {
                double fallback_offset = 0.0;
                double lane_offset     = road->GetLaneOffset(s, lane_section->GetLayer());
                idx_t  fallback_lane_idx =
                    lane_section->GetClosestLaneIdx(s, GetT(), lane_offset, SIGN(requested_lane_id), fallback_offset, true, snapToLaneTypes_);

                if (fallback_lane_idx != IDX_UNDEFINED)
                {
                    lane_id_ = lane_section->GetLaneByIdx(fallback_lane_idx)->GetId();
                    LOG_WARN("SetLanePosMode: no linked lane found for requested lane {} into layer {} at s {:.2f}; geometric fallback chose lane {}",
                             requested_lane_id,
                             lane_section->GetLayer() == LAYER_TEMPORARY ? "temporary" : "permanent",
                             s,
                             lane_id_);
                }
                else
                {
                    LOG_WARN("SetLanePosMode: no linked lane found for requested lane {} into layer {} at s {:.2f}; geometric fallback found no lane",
                             requested_lane_id,
                             lane_section->GetLayer() == LAYER_TEMPORARY ? "temporary" : "permanent",
                             s);
                }
            }
        }
    }

    if (lane_section != nullptr)
    {
        lane_idx_ = lane_section->GetLaneIdxById(lane_id_);
        if (lane_idx_ == IDX_UNDEFINED)
        {
            LOG_ERROR("lane_idx {} fail for lane id {}", lane_idx_, lane_id_);
            return ReturnCode::ERROR_GENERIC;
        }
    }
    else
    {
        LOG_ERROR("Position::Set (lanepos) Error - lanesection NULL lsidx {} rid {} lid {}", lane_section_idx_, road->GetId(), lane_id_);
    }

    Lane2Track();
    Track2XYZ(mode);

    return retvalue;
}

Position::ReturnCode Position::SetLaneBoundaryPos(id_t track_id, int lane_id, double s, idx_t lane_section_idx)
{
    int        old_lane_id  = lane_id_;
    id_t       old_track_id = track_id_;
    ReturnCode retval       = SetLongitudinalTrackPos(track_id, s);

    if (retval < ReturnCode::OK)
    {
        lane_id_ = lane_id;
        return ReturnCode::ERROR_GENERIC;
    }

    Road* road = GetOpenDrive()->GetRoadById(track_id);
    if (road == nullptr)
    {
        LOG_ERROR("Position::Set Error: track {} not available", track_id);
        lane_id_ = lane_id;
        return ReturnCode::ERROR_GENERIC;
    }

    if ((lane_id != lane_id_) && (lane_section_idx == IDX_UNDEFINED))
    {
        // New lane ID might indicate a discreet jump to a new, distant position, reset lane section, if not specified in func parameter)
        lane_section_idx = road->GetLaneSectionIdxByS(s);
    }

    LaneSection* lane_section = 0;
    if (lane_section_idx != IDX_UNDEFINED)  // If lane section was specified or reset
    {
        lane_section_idx_ = lane_section_idx;
        lane_section      = road->GetLaneSectionByIdx(lane_section_idx_);
        lane_id_          = lane_id;
    }
    else  // Find LaneSection and info according to s
    {
        LaneInfo li;
        if (road->GetLaneInfoByS(GetS(), lane_section_idx_, lane_id_, li, snapToLaneTypes_) == 0)
        {
            lane_section_idx_ = li.lane_section_idx_;
            lane_id_          = li.lane_id_;
            lane_section      = road->GetLaneSectionByIdx(lane_section_idx_);
        }
    }

    if (lane_section != nullptr)
    {
        lane_idx_ = lane_section->GetLaneIdxById(lane_id_);
        if (lane_idx_ == IDX_UNDEFINED)
        {
            LOG_ERROR("lane_idx {} fail for lane id {}", lane_idx_, lane_id_);
            lane_idx_ = 0;
        }
        offset_ = SIGN(lane_id_) * lane_section->GetWidth(s_, lane_id_) / 2.0;
    }
    else
    {
        LOG_ERROR("Position::Set (lanepos) Error - lanesection NULL lsidx {} rid {} lid {}", lane_section_idx_, road->GetId(), lane_id_);
    }

    // Check road direction when on new track
    if (old_lane_id != 0 && lane_id_ != 0 && track_id_ != old_track_id && SIGN(lane_id_) != SIGN(old_lane_id))
    {
        h_relative_ = GetAngleSum(h_relative_, M_PI);
    }

    // Lane2Track();
    LaneBoundary2Track();
    Track2XYZ(Position::PosMode::Z_REL | Position::PosMode::H_REL | Position::PosMode::P_REL | Position::PosMode::R_REL);

    return ReturnCode::OK;
}

void Position::SetRoadMarkPos(id_t   track_id,
                              int    lane_id,
                              idx_t  roadmark_idx,
                              idx_t  roadmarktype_idx,
                              idx_t  roadmarkline_idx,
                              double s,
                              double offset,
                              idx_t  lane_section_idx)
{
    offset_ = offset;

    Road* road = GetOpenDrive()->GetRoadById(track_id);
    if (road == nullptr)
    {
        LOG_ERROR("Position::Set Error: track {} not available", track_id);
        lane_id_ = lane_id;
        offset_  = 0.0;
        return;
    }

    s_ = MIN(s, road->GetLength());

    if (SetLongitudinalTrackPos(track_id, s_) < ReturnCode::OK)
    {
        lane_id_          = lane_id;
        offset_           = 0.0;
        roadmark_idx_     = roadmark_idx;
        roadmarktype_idx_ = roadmarktype_idx;
        roadmarkline_idx_ = roadmarkline_idx;
        return;
    }

    if (lane_id != lane_id_ && lane_section_idx == IDX_UNDEFINED)
    {
        // New lane ID might indicate a discreet jump to a new, distant position, reset lane section, if not specified in func parameter)
        lane_section_idx = road->GetLaneSectionIdxByS(s_);
    }

    LaneSection* lane_section = nullptr;
    if (lane_section_idx != IDX_UNDEFINED)  // If lane section was specified or reset
    {
        lane_section_idx_ = lane_section_idx;
        lane_section      = road->GetLaneSectionByIdx(lane_section_idx_);

        lane_id_ = lane_id;
    }
    else  // Find LaneSection and info according to s
    {
        LaneInfo li;
        if (road->GetLaneInfoByS(s_, lane_section_idx_, lane_id_, li, snapToLaneTypes_) == 0)
        {
            lane_section_idx_ = li.lane_section_idx_;
            lane_id_          = li.lane_id_;

            lane_section = road->GetLaneSectionByIdx(lane_section_idx_);
        }
    }

    if (lane_section != nullptr)
    {
        lane_idx_ = lane_section->GetLaneIdxById(lane_id_);
        if (lane_idx_ == IDX_UNDEFINED)
        {
            LOG_ERROR("lane_idx {} fail for lane id {}", lane_idx_, lane_id_);
            lane_idx_ = 0;
        }
        offset_ = SIGN(lane_id_) * lane_section->GetWidth(s_, lane_id_) / 2.0 + offset;
    }
    else
    {
        LOG_ERROR("Position::Set (lanepos) Error - lanesection NULL lsidx {} rid {} lid {}", lane_section_idx_, road->GetId(), lane_id_);
        return;
    }

    Lane* lane = lane_section->GetLaneByIdx(lane_idx_);
    if (lane != nullptr)
    {
        roadmark_idx_               = roadmark_idx;
        LaneRoadMark* lane_roadmark = lane->GetLaneRoadMarkByIdx(roadmark_idx_);
        if (lane_roadmark == nullptr)
        {
            LOG_ERROR("roadmark_idx_ {} fail for lane id {}", roadmark_idx_, lane_idx_);
            roadmark_idx_ = 0;
        }
        else
        {
            if (lane_roadmark->GetNumberOfRoadMarkTypes() != 0)
            {
                roadmarktype_idx_ = roadmarktype_idx;
            }
            else
            {
                roadmarktype_idx_ = 0;
            }

            LaneRoadMarkType* lane_roadmarktype = lane_roadmark->GetLaneRoadMarkTypeByIdx(roadmarktype_idx_);
            if (lane_roadmarktype != nullptr)
            {
                roadmarkline_idx_                           = roadmarkline_idx;
                LaneRoadMarkTypeLine* lane_roadmarktypeline = lane_roadmarktype->GetLaneRoadMarkTypeLineByIdx(roadmarkline_idx_);
                if (lane_roadmarktypeline == nullptr)
                {
                    LOG_ERROR("roadmarktypeline_idx_ {} fail for roadmarktype_idx {}", roadmarkline_idx_, roadmarktype_idx_);
                    roadmarkline_idx_ = 0;
                }
            }
            else
            {
                LOG_ERROR("roadmarktype_idx_ {} fail for roadmark_idx {}", roadmarktype_idx_, roadmark_idx_);
                roadmarkline_idx_ = 0;
            }
        }
    }
    RoadMark2Track();
    Track2XYZ(Position::PosMode::Z_REL | Position::PosMode::H_REL | Position::PosMode::P_REL | Position::PosMode::R_REL);
}

int Position::SetInertiaPos(double x, double y, double z, double h, double p, double r, bool updateTrackPos)
{
    return SetInertiaPosMode(x, y, z, h, p, r, GetMode(PosModeType::SET), updateTrackPos);
}

int Position::SetInertiaPosMode(double x, double y, double z, double h, double p, double r, int mode, bool updateTrackPos)
{
    x = std::isnan(x) ? x_ : x;
    y = std::isnan(y) ? y_ : y;

    if (std::isnan(z))
    {
        if (CheckBitsEqual(mode, PosMode::Z_MASK, PosMode::Z_ABS))
        {
            z = z_;
        }
        else
        {
            z = z_relative_;
        }
    }

    if (updateTrackPos)
    {
        XYZ2TrackPos(x, y, z, mode, false, ID_UNDEFINED, false, CheckBitsEqual(mode, PosMode::SNAP_TO_ROUTE_MASK, PosMode::SNAP_TO_ROUTE_ON));
    }
    else
    {
        // update only the world position coordinates
        SetX(x);
        SetY(y);

        if (mode & PosMode::Z_SET)
        {
            if ((mode & PosMode::Z_MASK) == PosMode::Z_REL)
            {
                SetZRelative(z);
            }
            else if ((mode & PosMode::Z_MASK) == PosMode::Z_ABS)
            {
                SetZ(z);
            }
        }
    }

    // Apply absolute mode as default, i.e. also when only _DEFAULT bit is set
    if ((mode & PosMode::Z_MASK) == PosMode::Z_DEFAULT)
    {
        mode = (mode & ~PosMode::Z_MASK) | PosMode::Z_ABS;
    }

    if ((mode & PosMode::H_MASK) == PosMode::H_DEFAULT)
    {
        mode = (mode & ~PosMode::H_MASK) | PosMode::H_ABS;
    }

    if ((mode & PosMode::P_MASK) == PosMode::P_DEFAULT)
    {
        mode = (mode & ~PosMode::P_MASK) | PosMode::P_ABS;
    }

    if ((mode & PosMode::R_MASK) == PosMode::R_DEFAULT)
    {
        mode = (mode & ~PosMode::R_MASK) | PosMode::R_ABS;
    }

    // Now when road elevation and orientation is known, establish any absolute coordinate values
    // and calculate relative road as a result

    if (!std::isnan(h) && mode & PosMode::H_SET)
    {
        if (CheckBitsEqual(mode, PosMode::H_MASK, PosMode::H_REL))
        {
            SetHeadingRelative(h, false);
        }
        else
        {
            SetHeading(h, false);
        }
    }

    if (!std::isnan(p) && mode & PosMode::P_SET)
    {
        if (CheckBitsEqual(mode, PosMode::P_MASK, PosMode::P_REL))
        {
            SetPitchRelative(p, false);
        }
        else
        {
            SetPitch(p, false);
        }
    }

    if (!std::isnan(r) && mode & PosMode::R_SET)
    {
        if (CheckBitsEqual(mode, PosMode::R_MASK, PosMode::R_REL))
        {
            SetRollRelative(r, false);
        }
        else
        {
            SetRoll(r, false);
        }
    }

    EvaluateHPR(mode);

    return 0;
}

int Position::SetInertiaPos(double x, double y, double h, bool updateTrackPos)
{
    // apply current position align mode - using current SET mode for heading and UPDATE mode for z, pitch, roll and snap
    return SetInertiaPosMode(x,
                             y,
                             h,
                             (GetMode(PosModeType::SET) & (PosMode::H_MASK | PosMode::SNAP_TO_ROUTE_MASK)) |
                                 (GetMode(PosModeType::UPDATE) & (PosMode::Z_MASK | PosMode::P_MASK | PosMode::R_MASK)),
                             updateTrackPos);
}

int Position::SetInertiaPosMode(double x, double y, double h, int mode, bool updateTrackPos)
{
    // Apply zero z, p, r to be aligned according to specified mode
    return SetInertiaPosMode(x, y, 0.0, h, 0.0, 0.0, mode, updateTrackPos);
}

void Position::SetHeading(double heading, bool evaluate)
{
    h_ = heading;
    if (evaluate)
    {
        EvaluateHPR(PosMode::H_ABS);
    }
}

void Position::SetHeadingRelative(double heading, bool evaluate)
{
    h_relative_ = GetAngleInInterval2PI(heading);
    if (evaluate)
    {
        EvaluateHPR(PosMode::H_REL);
    }
}

void Position::SetHeadingRoad(double heading, bool evaluate)
{
    h_road_ = GetAngleInInterval2PI(heading);
    if (evaluate)
    {
        EvaluateHPR();
    }
}

void Position::SetPitchRoad(double pitch, bool evaluate)
{
    p_road_ = GetAngleInInterval2PI(pitch);
    if (evaluate)
    {
        EvaluateHPR();
    }
}

void Position::SetRollRoad(double roll, bool evaluate)
{
    r_road_ = GetAngleInInterval2PI(roll);
    if (evaluate)
    {
        EvaluateHPR();
    }
}

void Position::SetHeadingRelativeRoadDirection(double heading, bool evaluate)
{
    if (h_relative_ > M_PI_2 && h_relative_ < 3 * M_PI_2)
    {
        // Driving towards road direction
        h_relative_ = GetAngleInInterval2PI(heading + M_PI);
    }
    else
    {
        h_relative_ = GetAngleInInterval2PI(heading);
    }

    if (evaluate)
    {
        EvaluateHPR(PosMode::H_REL);
    }
}

void Position::SetRoll(double roll, bool evaluate)
{
    r_ = roll;

    if (evaluate)
    {
        EvaluateHPR(PosMode::R_ABS);
    }
}

void Position::SetRollRelative(double roll, bool evaluate)
{
    r_relative_ = GetAngleInInterval2PI(roll);

    if (evaluate)
    {
        EvaluateHPR(PosMode::R_REL);
    }
}

void Position::SetPitch(double pitch, bool evaluate)
{
    p_ = pitch;

    if (evaluate)
    {
        EvaluateHPR(PosMode::P_ABS);
    }
}

void Position::SetPitchRelative(double pitch, bool evaluate)
{
    p_relative_ = GetAngleInInterval2PI(pitch);

    if (evaluate)
    {
        EvaluateHPR(PosMode::P_REL);
    }
}

void Position::SetZ(double z)
{
    z_          = z;
    z_relative_ = z_ - z_road_;
}

void Position::SetZCenterline(double z)
{
    z_centerline_ = z;
}

void Position::SetZRelative(double z)
{
    z_relative_ = z;
    z_          = z_road_ + z_relative_;
}

void Position::EvaluateHPR()
{
    // use current alignment settings
    EvaluateHPR(GetMode(PosModeType::SET));
}

void Position::EvaluateHPR(int mode)
{
    if (mode & (PosMode::H_SET | PosMode::P_SET | PosMode::R_SET))
    {
        R0R12EulerAngles(GetHRoad(),
                         CheckBitsEqual(mode, PosMode::P_MASK, PosMode::P_ABS) ? 0.0 : GetPRoad(),
                         CheckBitsEqual(mode, PosMode::R_MASK, PosMode::R_ABS) ? 0.0 : GetRRoad(),
                         CheckBitsEqual(mode, PosMode::H_MASK, PosMode::H_ABS) ? GetAngleDifference(h_, GetHRoad()) : GetHRelative() + GetHOffset(),
                         CheckBitsEqual(mode, PosMode::P_MASK, PosMode::P_ABS) ? p_ : GetPRelative() + GetPOffset(),
                         CheckBitsEqual(mode, PosMode::R_MASK, PosMode::R_ABS) ? r_ : GetRRelative(),
                         h_,
                         p_,
                         r_,
                         rot_mat_);

        if (CheckBitsEqual(mode, PosMode::H_MASK, PosMode::H_ABS) || CheckBitsEqual(mode, PosMode::P_MASK, PosMode::P_ABS) ||
            CheckBitsEqual(mode, PosMode::R_MASK, PosMode::R_ABS))
        {
            // at least one orientation component is absolute, calculate relative angles for these
            double h_rel_tmp, p_rel_tmp, r_rel_tmp;
            CalcRelAnglesFromRoadAndAbsAngles(GetHRoad() + GetHOffset(), GetPRoad(), GetRRoad(), h_, p_, r_, h_rel_tmp, p_rel_tmp, r_rel_tmp);

            if (CheckBitsEqual(mode, PosMode::H_MASK, PosMode::H_ABS))
            {
                h_relative_ = h_rel_tmp;
            }
            if (CheckBitsEqual(mode, PosMode::P_MASK, PosMode::P_ABS))
            {
                p_relative_ = p_rel_tmp;
            }
            if (CheckBitsEqual(mode, PosMode::R_MASK, PosMode::R_ABS))
            {
                r_relative_ = r_rel_tmp;
            }
        }
    }
}

double Position::GetCurvature() const
{
    Geometry* geom = GetOpenDrive()->GetGeometryByIdx(track_idx_, geometry_idx_);

    if (geom)
    {
        return geom->EvaluateCurvatureDS(GetS() - geom->GetS());
    }
    else
    {
        return 0;
    }
}

double Position::GetHOffset(Road* road, LaneSection* lane_section) const
{
    if (road != nullptr && lane_section != nullptr)
    {
        return atan(GetTotalLaneWidthPrim(lane_section) + road->GetLaneOffsetPrim(s_, lane_section->GetLayer()));
    }

    return 0.0;
}

double Position::GetHOffset() const
{
    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    if (road != nullptr)
    {
        LaneSection* lane_section = road->GetLaneSectionByIdx(lane_section_idx_);
        return atan(GetTotalLaneWidthPrim() + road->GetLaneOffsetPrim(s_, lane_section != nullptr ? lane_section->GetLayer() : LAYER_PERMANENT));
    }

    return 0.0;
}

double Position::GetPOffset() const
{
    return cos(GetHRelative()) * atan(tan(roadSuperElevationPrim_) * -t_);
}

int Position::GetDrivingDirectionRelativeRoad() const
{
    if (GetTrackId() != ID_UNDEFINED && GetRoadById(GetTrackId()) != nullptr)
    {
        // Consider road rule (left hand or right hand traffic)
        if ((GetLaneId() < 0 && GetRoadById(GetTrackId())->GetRule() == Road::RoadRule::LEFT_HAND_TRAFFIC) ||
            (GetLaneId() > 0 && GetRoadById(GetTrackId())->GetRule() == Road::RoadRule::RIGHT_HAND_TRAFFIC))
        {
            return -1;
        }
        else
        {
            return 1;
        }
    }
    else
    {
        return GetLaneId() > 0 ? -1 : 1;
    }
}

double Position::GetHRoadInDrivingDirection() const
{
    return GetAngleSum(GetHRoad(), GetDrivingDirectionRelativeRoad() < 0 ? M_PI : 0.0);
}

double Position::GetPRoadInDrivingDirection() const
{
    return GetPRoad() * GetDrivingDirectionRelativeRoad();
}

double Position::GetRRoadInDrivingDirection() const
{
    return GetRRoad() * GetDrivingDirectionRelativeRoad();
}

double Position::GetHRelativeDrivingDirection() const
{
    return GetAngleDifference(h_, GetDrivingDirection());
}

double Position::GetSpeedLimit() const
{
    double speed_limit = 70 / 3.6;  // some default speed
    Road*  road        = GetOpenDrive()->GetRoadByIdx(track_idx_);

    if (road)
    {
        speed_limit = road->GetSpeedByS(s_);

        if (speed_limit < SMALL_NUMBER)
        {
            // No speed limit defined, set a value depending on number of lanes
            speed_limit = GetOpenDrive()->GetRoadByIdx(track_idx_)->GetNumberOfDrivingLanesSide(GetS(), SIGN(GetLaneId())) > 1 ? 120 / 3.6 : 60 / 3.6;
        }
    }

    return speed_limit;
}

double Position::GetRoadH() const
{
    double    x, y, h;
    Geometry* geom = GetOpenDrive()->GetGeometryByIdx(track_idx_, geometry_idx_);

    if (!geom)
    {
        return h_;
    }

    geom->EvaluateDS(GetS() - geom->GetS(), &x, &y, &h);

    return h;
}

double Position::GetDrivingDirection() const
{
    double h = GetRoadH();

    // adjust 180 degree according to side of road
    if (GetLaneId() > 0)  // Left side of road reference line
    {
        h = GetAngleSum(h, M_PI);
    }

    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    if (road != nullptr && road->GetRule() == Road::RoadRule::LEFT_HAND_TRAFFIC)
    {
        h = GetAngleSum(h, M_PI);
    }

    return h;
}

double Position::GetVelLat() const
{
    double vlat  = 0.0;
    double vlong = 0.0;
    RotateVec2D(GetVelX(), GetVelY(), -GetH(), vlong, vlat);

    return vlat;
}

double Position::GetVelLong() const
{
    double vlat  = 0.0;
    double vlong = 0.0;
    RotateVec2D(GetVelX(), GetVelY(), -GetH(), vlong, vlat);

    return vlong;
}

void Position::GetVelLatLong(double& vlat, double& vlong) const
{
    RotateVec2D(GetVelX(), GetVelY(), -GetH(), vlong, vlat);
}

double Position::GetAccLat() const
{
    double alat  = 0.0;
    double along = 0.0;
    RotateVec2D(GetAccX(), GetAccY(), -GetH(), along, alat);

    return alat;
}

double Position::GetAccLong() const
{
    double alat  = 0.0;
    double along = 0.0;
    RotateVec2D(GetAccX(), GetAccY(), -GetH(), along, alat);

    return along;
}

void Position::GetAccLatLong(double& alat, double& along) const
{
    RotateVec2D(GetAccX(), GetAccY(), -GetH(), along, alat);
}

double Position::GetVelT() const
{
    double vs = 0.0;
    double vt = 0.0;
    RotateVec2D(GetVelX(), GetVelY(), -GetHRoad(), vs, vt);

    return vt;
}

double Position::GetVelS() const
{
    double vs = 0.0;
    double vt = 0.0;
    RotateVec2D(GetVelX(), GetVelY(), -GetHRoad(), vs, vt);

    return vs;
}

void Position::GetVelTS(double& vt, double& vs) const
{
    RotateVec2D(GetVelX(), GetVelY(), -GetHRoad(), vs, vt);
}

double Position::GetAccT() const
{
    double at = 0.0;
    double as = 0.0;
    RotateVec2D(GetAccX(), GetAccY(), -GetHRoad(), as, at);

    return at;
}

double Position::GetAccS() const
{
    double at = 0.0;
    double as = 0.0;
    RotateVec2D(GetAccX(), GetAccY(), -GetHRoad(), as, at);

    return as;
}

void Position::GetAccTS(double& at, double& as) const
{
    RotateVec2D(GetAccX(), GetAccY(), -GetHRoad(), as, at);
}

void Position::SetModeBits(PosModeType type, int bits)
{
    if (type == PosModeType::ALL)
    {
        mode_set_    = bits;
        mode_update_ = bits;
        mode_init_   = bits;
    }
    else if (type == PosModeType::SET)
    {
        mode_set_ = bits;
    }
    else if (type == PosModeType::UPDATE)
    {
        mode_update_ = bits;
    }
    else if (type == PosModeType::INIT)
    {
        mode_init_ = bits;
    }
    else
    {
        LOG_ERROR("Unexpected Position SetMode type: {}", type);
        return;
    }
}

int Position::GetModeDefault(PosModeType type)
{
    if (type == PosModeType::SET)
    {
        return PosMode::Z_REL | PosMode::H_ABS | PosMode::P_REL | PosMode::R_REL | PosMode::SNAP_TO_ROUTE_OFF;
    }
    else if (type == PosModeType::UPDATE)
    {
        return PosMode::Z_REL | PosMode::H_REL | PosMode::P_REL | PosMode::R_REL | PosMode::SNAP_TO_ROUTE_OFF;
    }
    else if (type == PosModeType::INIT)
    {
        return 0;
    }
    else
    {
        LOG_ERROR("Unexpected position mode type: {}", type);
        return 0;
    }
}

void Position::SetMode(PosModeType type, int mode)
{
    int* mode_ref = nullptr;

    if (type == PosModeType::ALL)
    {
        SetMode(PosModeType::INIT, mode);
        mode_set_    = mode_init_;
        mode_update_ = mode_init_;
        return;
    }

    if (type == PosModeType::SET)
    {
        mode_ref = &mode_set_;
    }
    else if (type == PosModeType::UPDATE)
    {
        mode_ref = &mode_update_;
    }
    else if (type == PosModeType::INIT)
    {
        mode_ref = &mode_init_;
    }
    else
    {
        LOG_ERROR("Unexpected Position SetMode type: {}", type);
        return;
    }

    for (int i = 0; i < 5; i++)
    {
        int mask     = PosMode::Z_MASK << i * 4;
        int set_mask = PosMode::Z_SET << i * 4;
        int def_mask = PosMode::Z_DEFAULT << i * 4;

        if (mode & set_mask)
        {
            if ((mode & mask) == def_mask)
            {
                *mode_ref = (*mode_ref & ~mask) | (GetModeDefault(type) & mask);
            }
            else
            {
                *mode_ref = (*mode_ref & ~mask) | (mode & mask);
            }
        }
    }

    // printf("Mode %s: 0x%X\n", type == PosModeType::SET ? "Set" : "Update", mode);

    return;
}

void Position::SetModes(int types, int mode)
{
    if (types == static_cast<int>(PosModeType::ALL))
    {
        SetMode(PosModeType::ALL, mode);
        return;
    }

    if (types & static_cast<int>(PosModeType::INIT))
    {
        SetMode(PosModeType::INIT, mode);
    }

    if (types & static_cast<int>(PosModeType::SET))
    {
        SetMode(PosModeType::SET, mode);
    }

    if (types & static_cast<int>(PosModeType::UPDATE))
    {
        SetMode(PosModeType::UPDATE, mode);
    }
}

int Position::GetMode(PosModeType type) const
{
    if (type == PosModeType::SET)
    {
        return mode_set_;
    }
    else if (type == PosModeType::UPDATE)
    {
        return mode_update_;
    }
    else if (type == PosModeType::INIT)
    {
        return mode_init_;
    }
    else
    {
        LOG_ERROR("Unknown PosModeType: {} - returning 0", type);
    }

    return 0;
}

double Position::GetAcc() const
{
    // Find out x component of acceleration aligned with object coordinate system
    double x = GetAccX() * cos(-GetH()) - GetAccY() * sin(-GetH());

    // Return magnitude of acceleration signed according to direction of x component
    // i.e. acceleration projected on object heading direction
    return SIGN(x) * sqrt(pow(GetAccX(), 2) + pow(GetAccY(), 2));
}

void Position::PrintTrackPos() const
{
    LOG_INFO("	Track pos: (road_id {}, s {:.2f}, t {:.2f}, h {:.2f})", track_id_, s_, t_, h_);
}

void Position::PrintLanePos() const
{
    LOG_INFO("	Lane pos: (road_id {}, lane_id {}, s {:.2f}, offset {:.2f}, h {:.2f})", track_id_, lane_id_, s_, offset_, h_);
}

void Position::PrintInertialPos() const
{
    LOG_INFO("	Inertial pos: (x {:.2f}, y {:.2f}, z {:.2f}, h {:.2f}, p {:.2f}, r {:.2f})", x_, y_, z_, h_, p_, r_);
}

void Position::Print() const
{
    LOG_INFO("Pos({:.2f}, {:.2f}, {:.2f}) Rot({:.2f}, {:.2f}, {:.2f}) roadId {} laneId {} s {:.2f} offset {:.2f} t {:.2f}",
             GetX(),
             GetY(),
             GetZ(),
             GetH(),
             GetP(),
             GetR(),
             GetTrackId(),
             GetLaneId(),
             GetS(),
             GetOffset(),
             GetT());
}

void Position::PrintXY() const
{
    LOG_INFO("{:.2f}, {:.2f}", x_, y_);
}

bool Position::IsOffRoad() const
{
    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    if (road)
    {
        // Check whether outside road width
        LaneSection* lane_section  = road->GetLaneSectionByIdx(lane_section_idx_);
        double       center_offset = t_ - road->GetLaneOffset(s_, lane_section != nullptr ? lane_section->GetLayer() : LAYER_PERMANENT);
        if (fabs(center_offset) > road->GetWidth(GetS(), SIGN(center_offset), ~Lane::LaneType::LANE_TYPE_NONE))
        {
            return true;
        }
    }

    return false;
}

int Position::GetInLaneType() const
{
    if (!IsOffRoad())
    {
        Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
        if (road)
        {
            // Check whether outside road width
            Position pos;
            pos.SetSnapLaneTypes(Lane::LaneType::LANE_TYPE_ANY);
            pos.SetTrackPos(GetTrackId(), GetS(), GetT());
            LaneSection* lsec = road->GetLaneSectionByS(GetS(), lane_section_idx_);
            if (lsec != nullptr)
            {
                Lane* lane = lsec->GetLaneById(pos.GetLaneId());
                if (lane != nullptr)
                {
                    return lane->GetLaneType();
                }
            }
        }
    }

    return Lane::LaneType::LANE_TYPE_NONE;
}

bool Position::IsInJunction() const
{
    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    if (road)
    {
        return road->GetJunction() != ID_UNDEFINED;
    }

    return false;
}

unsigned int Position::GetNumberOfRoadsOverlapping()
{
    XYZ2TrackPos(GetX(), GetY(), GetZ(), PosMode::UNDEFINED, false, ID_UNDEFINED, true);

    return static_cast<unsigned int>(overlapping_roads.size());
}

id_t Position::GetOverlappingRoadId(idx_t index) const
{
    if (overlapping_roads.empty() || index >= overlapping_roads.size() || index == IDX_UNDEFINED)
    {
        return ID_UNDEFINED;
    }

    return overlapping_roads[index];
}

double Position::getRelativeDistance(double targetX, double targetY, double& x, double& y) const
{
    // Calculate diff vector from current to target
    double diff_x, diff_y;

    diff_x = targetX - GetX();
    diff_y = targetY - GetY();

    // rotate to entity local coordinate system
    RotateVec2D(diff_x, diff_y, -GetH(), x, y);

    // Now just check whether diff vector X-component is less than 0 (behind current)
    int sign = x > 0 ? 1 : -1;

    // Return length of dist vector
    return sign * sqrt((x * x) + (y * y));
}

int Position::CalcRoutePosition()
{
    int retval = -1;

    if (route_ == nullptr || !route_->IsValid())
    {
        return -1;
    }

    if (static_cast<int>(route_->SetTrackS(GetTrackId(), GetS())) >= 0)
    {
        retval = 0;
    }
    else
    {
        // road not found in route, look up closest point along route
        Position pos_tmp(*this);

        // borrow route from main position
        pos_tmp.route_ = route_;

        // find closest point on route
        ReturnCode ret_code = pos_tmp.XYZ2Route();

        // release borrowed route
        pos_tmp.route_ = nullptr;

        if (ret_code != ReturnCode::ERROR_GENERIC)
        {
            // update position along route
            route_->SetTrackS(pos_tmp.GetTrackId(), pos_tmp.GetS(), false);
        }

        retval = -1;  // indicate not on route
    }

    return retval;
}

int Position::SetRoute(Route* route)
{
    if (route_ != route)
    {
        if (route_ != nullptr && route != nullptr)
        {
            LOG_WARN("Warning: Overriding route in position object");
        }
        route_ = route;
    }

    // Also find out current position in terms of route position
    return CalcRoutePosition();
}

void Position::CopyRoute(const Position& position)
{
    if (route_ != nullptr && position.route_ != nullptr)
    {
        LOG_WARN("Warning: Overriding route in position object.");
    }

    if (position.route_ != nullptr)
    {
        route_  = new Route;
        *route_ = *position.route_;
    }
}

RMTrajectory* Position::GetTrajectory() const
{
    return trajectory_;
}

void Position::DeleteTrajectory()
{
    if (trajectory_)
    {
        delete trajectory_;
        trajectory_ = nullptr;
    }
}

void Position::SetTrajectory(RMTrajectory* trajectory)
{
    trajectory_ = trajectory;
}

bool Position::Delta(Position* pos_b, PositionDiff& diff, bool bothDirections, double maxDist) const
{
    double dist = 0;
    bool   found;
    diff.dOppLane = false;

    RoadPath* path = new RoadPath(this, pos_b);
    found          = (path->Calculate(dist, bothDirections, maxDist) == 0 && abs(dist) < maxDist);
    if (found)
    {
        int                              laneIdB         = pos_b->GetLaneId();
        Road*                            road_B          = Position::GetRoadById(pos_b->GetTrackId());
        double                           tB              = pos_b->GetT();
        int                              adjustedLaneIdA = GetLaneId();
        roadmanager::RoadPath::PathNode* last_node       = path->visited_.size() > 0 ? path->visited_.back() : nullptr;

        // Check the angles of the two positions relative to the road direction
        bool pos_a_forward = (IsAngleForward(GetHRelative()));
        bool pos_b_forward = (IsAngleForward(pos_b->GetHRelative()));

        if (last_node != nullptr)
        {
            // Find out corresponding lane ID of connected route up to pos B
            if (last_node->contactPoint == ContactPointType::CONTACT_POINT_START)
            {
                // move to end of the last road in the path leading to the road of pos B
                adjustedLaneIdA = last_node->fromRoad->GetConnectedLaneIdAtS(last_node->fromLaneId, -1.0, 0.0);
                // find out the connecting lane at beginning of road of pos B
                adjustedLaneIdA = last_node->fromRoad->GetConnectingLaneId(last_node->link, adjustedLaneIdA, pos_b->GetTrackId());
                // move to the s location of pos B to find out the lane ID there (possibly another lane section)
                adjustedLaneIdA = road_B->GetConnectedLaneIdAtS(adjustedLaneIdA, 0.0, pos_b->GetS());

                // Check relative heading
                pos_a_forward = true;  // We come in at the start of the road, so we are aligned with the road direction
            }
            else
            {
                // move to start of the last road in the path leading to the road of pos B
                adjustedLaneIdA = last_node->fromRoad->GetConnectedLaneIdAtS(last_node->fromLaneId, 0.0, -1.0);
                // find out the connecting lane at start of road of pos B
                adjustedLaneIdA = last_node->fromRoad->GetConnectingLaneId(last_node->link, adjustedLaneIdA, pos_b->GetTrackId());
                // move to the s location of pos B to find out the lane ID there (possibly another lane section)
                adjustedLaneIdA = road_B->GetConnectedLaneIdAtS(adjustedLaneIdA, -1.0, pos_b->GetS());

                // Check relative heading
                pos_a_forward = false;  // We come in at the end of the road, so we are aligned against the road direction
            }
        }
        // If the relative direction of the two positions is the same, we are driving in the same direction unless the detected path is reversed, then
        // we have to invert the dDirection
        diff.dDirection = (pos_a_forward == pos_b_forward);
        if (bothDirections == true && path->direction_ == -1)
        {
            diff.dDirection = !diff.dDirection;
        }

        // calculate delta lane id and lateral position
        diff.dLaneId = laneIdB - adjustedLaneIdA;
        if (SIGN(laneIdB) != SIGN(adjustedLaneIdA))
        {
            // current and target lanes are on opposite side of reference lane
            // reduce delta by one to disregard the reference lane
            diff.dLaneId  = (abs(diff.dLaneId) - 1) * SIGN(diff.dLaneId);
            diff.dOppLane = true;
        }

        diff.dRoadAligned = SIGN(adjustedLaneIdA) == SIGN(GetLaneId());
        if (diff.dRoadAligned)
        {
            // roads at current and target location are oriented the same way wrt driving direction
            diff.dt = tB - GetT();
        }
        else
        {
            // road at target location is opposite direction, switch sign of t for the relative distance
            diff.dt = tB + GetT();
        }
        diff.ds = dist;

#if 0  // Change to 1 to print some info on stdout - e.g. for debugging
        std::string roadIds = "";
        if (path->visited_.size() > 0)
        {
            std::ostringstream  oss;
            RoadPath::PathNode* node = path->visited_.back();
            while (node)
            {
                if (node->fromRoad != nullptr)
                {
                    oss << " <- " << node->fromRoad->GetId();
                }
                node = node->previous;
            }
            roadIds = oss.str();
        }
        LOG_DEBUG("Dist {:.2f} Path (reversed): {} {}", dist, pos_b->GetTrackId(), roadIds);
#endif
    }
    else  // no valid route found
    {
        diff.dRoadAligned = true;
        diff.dLaneId      = 0;
        diff.ds           = LARGE_NUMBER;
        diff.dt           = LARGE_NUMBER;
    }

    getRelativeDistance(pos_b->GetX(), pos_b->GetY(), diff.dx, diff.dy);

    delete path;

    return found;
}

int Position::Distance(Position* pos_b, CoordinateSystem cs, RelativeDistanceType relDistType, double& dist, double maxDist) const
{
    // Handle/convert depricated value
    if (relDistType == RelativeDistanceType::REL_DIST_CARTESIAN)
    {
        relDistType = RelativeDistanceType::REL_DIST_EUCLIDIAN;
    }

    if (relDistType == RelativeDistanceType::REL_DIST_EUCLIDIAN)
    {
        double dx, dy;
        dist = getRelativeDistance(pos_b->GetX(), pos_b->GetY(), dx, dy);
    }
    else if (relDistType == RelativeDistanceType::REL_DIST_EUCLIDIAN_ABS)
    {
        double dx, dy;
        dist = abs(getRelativeDistance(pos_b->GetX(), pos_b->GetY(), dx, dy));
    }
    else if (relDistType == RelativeDistanceType::REL_DIST_LATERAL || relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL)
    {
        if (cs == CoordinateSystem::CS_LANE)
        {
            LOG_WARN_ONCE("Lane coordinateSystem not supported yet. Falling back to Road coordinate system.");
            cs = CoordinateSystem::CS_ROAD;
        }

        if (cs == CoordinateSystem::CS_ROAD)
        {
            PositionDiff diff;
            bool         routeFound = Delta(pos_b, diff, true, maxDist);
            dist                    = relDistType == RelativeDistanceType::REL_DIST_LATERAL ? diff.dt : diff.ds;
            if (routeFound == false)
            {
                return -1;
            }
        }
        else if (cs == CoordinateSystem::CS_ENTITY)
        {
            double dx, dy;

            getRelativeDistance(pos_b->GetX(), pos_b->GetY(), dx, dy);

            dist = relDistType == RelativeDistanceType::REL_DIST_LATERAL ? dy : dx;
        }
        else if (cs == CoordinateSystem::CS_TRAJECTORY)
        {
            if (GetTrajectory() == nullptr)
            {
                LOG_INFO("Dist warning: No trajectory for pos_a. Measuring Euclidian distance.");
                double dx, dy;
                dist = getRelativeDistance(pos_b->GetX(), pos_b->GetY(), dx, dy);
            }
            else if (pos_b->GetTrajectory() != nullptr && GetTrajectory()->name_ == pos_b->GetTrajectory()->name_)
            {
                // assume same trajectory for both positions
                if (relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL)
                {
                    dist = pos_b->GetTrajectoryS() - GetTrajectoryS();
                }
                else
                {
                    dist = pos_b->GetTrajectoryT() - GetTrajectoryT();
                }
            }
            else
            {
                // treat pos_b as a position outside trajectory, first find it's closest point on trajectory
                TrajVertex v;
                idx_t      index = 0;
                double     dx, dy;
                if (GetTrajectory()->shape_->FindClosestPoint(pos_b->GetX(), pos_b->GetY(), v, index) == 0)
                {
                    if (relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL)
                    {
                        dist = v.s - GetTrajectoryS();
                    }
                    else
                    {
                        // assume distance to closest point on trajectory is the lateral distance
                        // which should be true except when point is outside the endpoints of the trajectory
                        dist = getRelativeDistance(pos_b->GetX(), pos_b->GetY(), dx, dy);
                    }
                }
                else
                {
                    LOG_WARN("Dist warning: No closest point found on trajectory. Measuring Euclidian distance.");
                    dist = getRelativeDistance(pos_b->GetX(), pos_b->GetY(), dx, dy);
                }
            }
        }
    }
    else
    {
        LOG_ERROR("Unhandled case: cs {} reDistType {} freeSpace false", cs, relDistType);
        return -1;
    }

    return 0;
}

int Position::Distance(double x, double y, CoordinateSystem cs, RelativeDistanceType relDistType, double& dist, double maxDist) const
{
    // Handle/convert depricated value
    if (relDistType == RelativeDistanceType::REL_DIST_CARTESIAN)
    {
        relDistType = RelativeDistanceType::REL_DIST_EUCLIDIAN;
    }

    if (relDistType == RelativeDistanceType::REL_DIST_EUCLIDIAN)
    {
        double dx, dy;
        dist = getRelativeDistance(x, y, dx, dy);
    }
    else if (relDistType == RelativeDistanceType::REL_DIST_LATERAL || relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL)
    {
        if (cs == CoordinateSystem::CS_LANE)
        {
            LOG_WARN_ONCE("Lane coordinateSystem not supported yet. Falling back to Road coordinate system.");
            cs = CoordinateSystem::CS_ROAD;
        }

        if (cs == CoordinateSystem::CS_ROAD)
        {
            Position     pos_b(x, y, 0, 0, 0, 0);
            PositionDiff diff;
            bool         routeFound = Delta(&pos_b, diff, true, maxDist);
            dist                    = relDistType == RelativeDistanceType::REL_DIST_LATERAL ? diff.dt : diff.ds;
            if (routeFound == false)
            {
                return -1;
            }
        }
        else if (cs == CoordinateSystem::CS_ENTITY)
        {
            double dx, dy;

            getRelativeDistance(x, y, dx, dy);

            dist = relDistType == RelativeDistanceType::REL_DIST_LATERAL ? dy : dx;
        }
        else if (cs == CoordinateSystem::CS_TRAJECTORY)
        {
            if (GetTrajectory() == nullptr)
            {
                LOG_INFO("Dist warning: No trajectory for pos_a. Measuring Euclidian distance.");
                double dx, dy;
                dist = getRelativeDistance(x, y, dx, dy);
            }
            else
            {
                // treat pos_b as a position outside trajectory, first find it's closest point on trajectory
                TrajVertex v;
                idx_t      index = 0;
                double     dx, dy;
                if (GetTrajectory()->shape_->FindClosestPoint(x, y, v, index) == 0)
                {
                    if (relDistType == RelativeDistanceType::REL_DIST_LONGITUDINAL)
                    {
                        dist = v.s - GetTrajectoryS();
                    }
                    else
                    {
                        // assume distance to closest point on trajectory is the lateral distance
                        // which should be true except when point is outside the endpoints of the trajectory
                        dist = getRelativeDistance(x, y, dx, dy);
                    }
                }
                else
                {
                    LOG_WARN("Dist warning: No closest point found on trajectory. Measuring Euclidian distance.");
                    dist = getRelativeDistance(x, y, dx, dy);
                }
            }
            dist = relDistType == RelativeDistanceType::REL_DIST_LATERAL ? GetTrajectoryT() : GetTrajectoryS();
        }
    }
    else
    {
        LOG_ERROR("Unhandled case: cs {} reDistType {} freeSpace false", cs, relDistType);
        return -1;
    }

    return 0;
}

bool Position::IsAheadOf(Position target_position) const
{
    // Calculate diff vector from current to target
    double diff_x, diff_y;
    double diff_x0;

    diff_x = target_position.GetX() - GetX();
    diff_y = target_position.GetY() - GetY();

    // Compensate for current heading (rotate so that current heading = 0)
    // Only x component needed
    diff_x0 = diff_x * cos(-GetH()) - diff_y * sin(-GetH());

    // Now just check whether diff vector X-component is less than 0 (behind current)
    return (diff_x0 < 0);
}

Position::ReturnCode Position::GetRoadLaneInfo(RoadLaneInfo* data) const
{
    double curvature = GetCurvature();
    if (fabs(curvature) > SMALL_NUMBER)
    {
        double radius = 1.0 / curvature;
        radius -= GetT();  // curvature positive in left curves, lat_offset positive left of reference lane
        data->curvature = (1.0 / radius);
    }
    else
    {
        // curvature close to zero (straight segment), radius infitite - curvature the same in all lanes
        data->curvature = curvature;
    }

    data->pos[0]     = GetX();
    data->pos[1]     = GetY();
    data->pos[2]     = GetZRoad();
    data->heading    = GetHRoad();
    data->pitch      = GetPRoad();
    data->roll       = GetRRoad();
    data->laneId     = GetLaneId();
    data->laneOffset = GetOffset();
    data->roadId     = GetTrackId();
    data->junctionId = GetJunctionId();
    data->t          = GetT();
    data->s          = GetS();

    // Then find out some additional properties of the lane at current s-value
    Road* road = GetRoadById(GetTrackId());
    if (road)
    {
        data->width       = road->GetLaneWidthByS(GetS(), GetLaneId());
        data->speed_limit = road->GetSpeedByS(GetS());
        data->road_type   = road->GetRoadTypeByS(GetS());
        data->road_rule   = road->GetRule();
        Lane::Material* m = road->GetLaneMaterialByS(GetS(), GetLaneId());
        data->friction    = m != nullptr ? m->friction : FRICTION_DEFAULT;
        data->lane_type   = road->GetLaneTypeByS(GetS(), GetLaneId());

        // Object-level friction patch, if present, takes precedence over lane material
        double object_friction = 0.0;
        if (road->GetObjectFriction(GetS(), GetT(), &object_friction))
        {
            data->friction = object_friction;
        }
    }

    return ReturnCode::OK;
}

Position::ReturnCode Position::GetRoadLaneInfo(double lookahead_distance, RoadLaneInfo* data, LookAheadMode lookAheadMode) const
{
    Position target;  // Make a copy of current position
    target.Duplicate(*this);
    ReturnCode ret_val = ReturnCode::OK;

    Route route_backup;
    if (GetRoute())
    {
        route_->CopyTo(route_backup);
    }

    if (lookAheadMode == LookAheadMode::LOOKAHEADMODE_AT_ROAD_CENTER)
    {
        // Look along reference lane requested, move pivot position to t=0 plus a small number in order to
        // fall into the right direction
        target.SetTrackPos(target.GetTrackId(), target.GetS(), SMALL_NUMBER * SIGN(GetT()));
    }
    else if (lookAheadMode == LookAheadMode::LOOKAHEADMODE_AT_LANE_CENTER)
    {
        // Look along current lane center requested, move pivot position accordingly
        target.SetLanePos(target.GetTrackId(), target.GetLaneId(), target.GetS(), 0);
    }

    if (fabs(lookahead_distance) > SMALL_NUMBER)
    {
        ret_val = target.MoveAlongS(lookahead_distance, 0.0, 0.0, true, MoveDirectionMode::HEADING_DIRECTION, true);
    }

    target.GetRoadLaneInfo(data);

    if (GetRoute())
    {
        route_->CopyFrom(route_backup);
    }

    return ret_val;
}

Position::ReturnCode Position::CalcProbeInfo(Position* target, RoadProbeInfo* data) const
{
    ReturnCode retval = target->GetRoadLaneInfo(&data->road_lane_info);

    if (retval == ReturnCode::OK)
    {
        // find out local x, y, z
        double diff_x = target->GetX() - GetX();
        double diff_y = target->GetY() - GetY();
        double diff_z = target->GetZRoad() - GetZRoad();

        data->relative_pos[0] = diff_x * cos(-GetH()) - diff_y * sin(-GetH());
        data->relative_pos[1] = diff_x * sin(-GetH()) + diff_y * cos(-GetH());
        data->relative_pos[2] = diff_z;

#if 0
		// for validation
		data->global_pos[0] = GetX() + data->local_pos[0] * cos(GetH()) - data->local_pos[1] * sin(GetH());
		data->global_pos[1] = GetY() + data->local_pos[0] * sin(GetH()) + data->local_pos[1] * cos(GetH());
		data->global_pos[2] = GetZ() + data->local_pos[2];
#endif

        // Calculate local angle to target in vehicle coordinates.
        if (fabs(data->relative_pos[0]) < SMALL_NUMBER && fabs(data->relative_pos[1]) < SMALL_NUMBER && fabs(data->relative_pos[2]) < SMALL_NUMBER)
        {
            data->relative_h = 0.0;
        }
        else
        {
            data->relative_h = atan2(data->relative_pos[1], data->relative_pos[0]);
        }
    }

    return retval;
}

Position::ReturnCode Position::GetProbeInfo(double lookahead_distance, RoadProbeInfo* data, LookAheadMode lookAheadMode, bool along_route) const
{
    ReturnCode retval = ReturnCode::OK;

    if (GetOpenDrive()->GetNumOfRoads() == 0)
    {
        return ReturnCode::ERROR_GENERIC;
    }
    Position target;  // Make a copy of current position
    Route    route_backup;

    if (route_)
    {
        route_->CopyTo(route_backup);
    }

    target.Duplicate(*this);

    if (along_route && GetRoute() != nullptr && GetRoute()->IsValid())
    {
        // If route is valid, use current point snapped to route as pivot to find the target position
        target.CopyLocation(GetRoute()->currentPos_);
        target.CopyRoute(*this);

        // align heading with route direction
        if (GetRoute()->waypoint_idx_ != IDX_UNDEFINED)
        {
            target.SetHeadingRelative(GetRoute()->GetWaypoint()->GetRouteWaypointDir() < 0 ? M_PI : 0.0);
        }
    }

    if (lookAheadMode == LookAheadMode::LOOKAHEADMODE_AT_LANE_CENTER)
    {
        // Look along current lane center requested, move pivot position accordingly
        retval = target.SetLanePos(target.GetTrackId(), target.GetLaneId(), target.GetS(), 0);
    }

    if (fabs(lookahead_distance) > SMALL_NUMBER)
    {
        retval = target.MoveAlongS(lookahead_distance, 0.0, 0.0, true, Position::MoveDirectionMode::HEADING_DIRECTION, true);
    }

    if (lookAheadMode == LookAheadMode::LOOKAHEADMODE_AT_ROAD_CENTER)
    {
        // Look along center lane requested, adjust offset to end up on center lane
        retval = target.SetLanePos(target.GetTrackId(), target.GetLaneId(), target.GetS(), -target.GetT() + SMALL_NUMBER * SIGN(GetLaneId()));
    }

    if (retval != ReturnCode::ERROR_GENERIC)
    {
        CalcProbeInfo(&target, data);
    }

    if (route_)
    {
        route_->CopyFrom(route_backup);
    }

    return retval;
}

id_t Position::GetTrackId() const
{
    return track_id_;
}

id_t Position::GetJunctionId() const
{
    Road* road = GetOpenDrive()->GetRoadByIdx(track_idx_);
    if (road)
    {
        return road->GetJunction();
    }

    return ID_UNDEFINED;
}

int Position::GetLaneId() const
{
    return lane_id_;
}

id_t Position::GetLaneGlobalId() const
{
    Road* road = GetRoadById(GetTrackId());
    if (road == nullptr)
    {
        // No road
        return ID_UNDEFINED;
    }

    if (road->GetJunction() != ID_UNDEFINED)
    {
        if (GetOpenDrive()->GetJunctionById(road->GetJunction())->IsOsiIntersection())
        {
            return GetOpenDrive()->GetJunctionById(road->GetJunction())->GetGlobalId();
        }
    }

    LaneSection* lane_section = road->GetLaneSectionByIdx(lane_section_idx_);

    if (lane_section == nullptr)
    {
        LOG_WARN("No lane section for idx {} - keeping current lane setting", lane_section_idx_);
        return ID_UNDEFINED;
    }

    double offset;
    double lane_offset = road->GetLaneOffset(s_, lane_section->GetLayer());
    idx_t  lane_idx    = lane_section->GetClosestLaneIdx(s_, t_, lane_offset, 0, offset, false, Lane::LaneType::LANE_TYPE_ANY);

    if (lane_idx == IDX_UNDEFINED)
    {
        LOG_ERROR("Failed to find a valid drivable lane");
        return ID_UNDEFINED;
    }

    // Check if it is not a center lane
    int lane_id = lane_section->GetLaneIdByIdx(lane_idx);
    if (!lane_section->IsOSILaneById(lane_id))
    {
        if (offset >= 0)
        {
            lane_id = 1;
        }
        else
        {
            lane_id = -1;
        }
        lane_idx = lane_section->GetLaneIdxById(lane_id);
    }

    return lane_section->GetLaneGlobalIdByIdx(lane_idx);
}

Layer Position::GetCurrentLaneLayer() const
{
    Road* road = GetRoadById(GetTrackId());
    if (road == nullptr)
    {
        // No road, return default
        return LAYER_PERMANENT;
    }

    LaneSection* lane_section = road->GetLaneSectionByIdx(lane_section_idx_);
    if (lane_section == nullptr)
    {
        // No lane section, return default
        return LAYER_PERMANENT;
    }

    return lane_section->GetLayer();
}

double Position::GetS() const
{
    return s_;
}

double Position::GetT() const
{
    return t_;
}

double Position::GetOffset() const
{
    return offset_;
}

double Position::GetX() const
{
    return x_;
}

double Position::GetY() const
{
    return y_;
}

double Position::GetZ() const
{
    return z_;
}

double Position::GetZRelative() const
{
    return z_relative_;
}

double Position::GetH() const
{
    return h_;
}

double Position::GetHRelative() const
{
    return h_relative_;
}

double Position::GetP() const
{
    return p_;
}

double Position::GetPRelative() const
{
    return p_relative_;
}

double Position::GetR() const
{
    return r_;
}

double Position::GetRRelative() const
{
    return r_relative_;
}

int Position::SetRoutePosition(Position* position)
{
    if (!route_ || !route_->IsValid())
    {
        return -1;
    }

    // Is it a valid position, i.e. is it along the route
    for (size_t i = 0; i < route_->minimal_waypoints_.size(); i++)
    {
        if (route_->minimal_waypoints_[i].GetTrackId() == position->GetTrackId())  // Same road
        {
            // Update current position
            Duplicate(*position);
            return 0;
        }
    }

    return -1;
}

double Position::GetRouteS() const
{
    if (!route_ || !route_->IsValid())
    {
        return 0.0;
    }

    return route_->GetPathS();
}

Position::ReturnCode Position::MoveRouteDS(double ds, bool actualDistance)
{
    Position::ReturnCode retval = ReturnCode::OK;

    if (!route_ || !route_->IsValid())
    {
        return ReturnCode::ERROR_GENERIC;
    }

    // Idea:
    // Calculate adjusted ds for entity actual distance
    // if already in junction:
    //   Move entity first
    //   Move route pos to same % along connecting road as entity
    // else:
    //   Move route position object first
    //   Move entity position object
    //   if both entered junction:
    // 	   Move route pos to same % along connecting road as entity
    //   else if only one entered junction:
    // 	   Sync both to end of incoming road

    Road* entity_road = Position::GetOpenDrive()->GetRoadById(GetTrackId());
    if (entity_road == nullptr)
    {
        return ReturnCode::ERROR_GENERIC;
    }

    if (route_->OnRoute())
    {
        retval = route_->MovePathDS(actualDistance ? route_->currentPos_.DistanceToDS(ds) : ds);
    }

    if (retval == ReturnCode::ERROR_END_OF_ROUTE)
    {
        LOG_INFO("End of route at road_id={}, lane_id={}, s={:.2f}", GetTrackId(), GetLaneId(), GetS());
    }

    return retval;
}

int Position::SetRouteLanePosition(Route* route, double path_s, int lane_id, double lane_offset)
{
    route->SetPathS(path_s);

    int dir = 1;
    if (SE_Env::Inst().GetOptions().GetOptionSet("align_routepositions"))
    {
        const Position* wp = route->GetWaypoint();
        if (wp != nullptr)
        {
            dir = wp->GetRouteWaypointDir();
        }
        else
        {
            LOG_ERROR("SetRouteLanePosition: failed to get current waypoint, using default direction");
        }
    }

    SetLanePos(route->GetTrackId(), SIGN(dir) * lane_id, route->GetTrackS(), SIGN(dir) * lane_offset);
    SetHeadingRelative(dir == 1 ? 0.0 : M_PI);

    return 0;
}

int Position::SetRouteRoadPosition(Route* route, double path_s, double t)
{
    route->SetPathS(path_s);

    int dir = 1;
    if (SE_Env::Inst().GetOptions().GetOptionSet("align_routepositions"))
    {
        const Position* wp = route->GetWaypoint();
        if (wp != nullptr)
        {
            dir = wp->GetRouteWaypointDir();
        }
        else
        {
            LOG_ERROR("SetRouteRoadPosition: failed to get current waypoint, using default direction");
        }
    }

    SetTrackPos(route->GetTrackId(), route->GetTrackS(), SIGN(dir) * t);

    SetHeadingRelative(dir == 1 ? 0.0 : M_PI);

    return 0;
}

int PolyLineBase::EvaluateSegmentByLocalS(idx_t i, double local_s, TrajVertex& pos)
{
    TrajVertex* vp0 = &vertex_[i];

    if (i >= GetNumberOfVertices() - 1)
    {
        pos.s           = vp0->s;
        pos.x           = vp0->x;
        pos.y           = vp0->y;
        pos.z           = vp0->z;
        pos.h           = vp0->h;
        pos.pitch       = vp0->pitch;
        pos.r           = vp0->r;
        pos.road_id     = vp0->road_id;
        pos.time        = vp0->time;
        pos.speed       = vp0->speed;
        pos.acc         = vp0->acc;
        pos.param       = vp0->param;
        pos.pos_mode    = vp0->pos_mode;
        pos.h_true      = vp0->h_true;
        pos.wheel_angle = vp0->wheel_angle;
    }
    else if (i != IDX_UNDEFINED)
    {
        TrajVertex* vp1 = &vertex_[i + 1];

        double length = MAX(vertex_[i + 1].s - vertex_[i].s, SMALL_NUMBER);

        local_s = CLAMP(local_s, 0, length);

        double a = local_s / length;  // a = interpolation factor

        pos.s           = (1 - a) * vp0->s + a * vp1->s;
        pos.x           = (1 - a) * vp0->x + a * vp1->x;
        pos.y           = (1 - a) * vp0->y + a * vp1->y;
        pos.z           = (1 - a) * vp0->z + a * vp1->z;
        pos.road_id     = vp0->road_id;
        pos.time        = (1 - a) * vp0->time + a * vp1->time;
        pos.speed       = (1 - a) * vp0->speed + a * vp1->speed;
        pos.acc         = (1 - a) * vp0->acc + a * vp1->acc;
        pos.param       = (1 - a) * vp0->param + a * vp1->param;
        pos.h_true      = vp0->h_true;
        pos.pos_mode    = vp0->pos_mode;
        pos.wheel_angle = (1 - a) * vp0->wheel_angle + a * vp1->wheel_angle;

        // interpolate orientation
        for (int j = 0; j < 3; j++)
        {
            double  angle_current  = 0.0;
            double  angle_previous = 0.0;
            double  angle_next     = 0.0;
            double* angle          = nullptr;
            if (j == 0)
            {
                angle          = &pos.h;
                angle_current  = vp0->h;
                angle_next     = vp1->h;
                angle_previous = i > 0 ? vertex_[i - 1].h : 0.0;
            }
            else if (j == 1)
            {
                angle          = &pos.pitch;
                angle_current  = vp0->pitch;
                angle_next     = vp1->pitch;
                angle_previous = i > 0 ? vertex_[i - 1].pitch : 0.0;
            }
            else if (j == 2)
            {
                angle          = &pos.r;
                angle_current  = vp0->r;
                angle_next     = vp1->r;
                angle_previous = i > 0 ? vertex_[i - 1].r : 0.0;
            }

            if (angle != nullptr)
            {
                if (j > 0 && vp0->pos_mode != vp1->pos_mode)
                {
                    *angle = GetAngleInInterval2PI(angle_current);
                    LOG_WARN_ONCE("Skipping trajectory pitch and roll interpolation for corner between segments of different position modes");
                    continue;
                }

                if (interpolation_mode_ == InterpolationMode::INTERPOLATE_SEGMENT)
                {
                    // Interpolate angle over the whole segment
                    *angle = GetAngleInInterval2PI(angle_current + a * GetAngleDifference(angle_next, angle_current));
                }
                else
                {
                    *angle = GetAngleInInterval2PI(angle_current);

                    if (interpolation_mode_ == InterpolationMode::INTERPOLATE_CORNER)
                    {
                        // Strategy: Align to line, interpolate only at corners
                        double radius = MIN(2.0, length / 2.0);
                        double a_corner;
                        if (local_s < radius)
                        {
                            // passed a corner
                            a_corner = (radius + local_s) / (2 * radius);
                            if (i > 0)
                            {
                                *angle = GetAngleInInterval2PI(angle_previous + a_corner * GetAngleDifference(angle_current, angle_previous));
                            }
                            else
                            {
                                // No previous value to interpolate
                                *angle = GetAngleInInterval2PI(angle_current);
                            }
                        }
                        else if (local_s > length - radius)
                        {
                            if (i < GetNumberOfVertices() - 2)
                            {
                                // mix orientation of current and next segment
                                a_corner = (radius + (length - local_s)) / (2 * radius);
                            }
                            else
                            {
                                // Last segment, gradually apply orientation of final vertex
                                a_corner = (length - local_s) / radius;
                            }
                            *angle = GetAngleInInterval2PI(angle_current + (1 - a_corner) * GetAngleDifference(angle_next, angle_current));
                        }
                    }
                }
            }
        }
    }
    else
    {
        return -1;
    }

    return 0;
}

void PolyLineBase::AddVertex(TrajVertex v)
{
    if (std::isnan(v.s))
    {
        if (vertex_.size() > 0)
        {
            v.s = vertex_.back().s + PointDistance2D(v.x, v.y, vertex_.back().x, vertex_.back().y);
        }
        else
        {
            v.s = 0.0;
        }
    }

    length_ = v.s;

    vertex_.push_back(v);
}

idx_t PolyLineBase::Evaluate(double s, TrajVertex& pos, idx_t startAtIndex)
{
    double       s_local = 0;
    unsigned int i       = CLAMP(startAtIndex, 0, GetNumberOfVertices() - 1);

    if (GetNumberOfVertices() < 1)
    {
        return IDX_UNDEFINED;
    }

    if (s > GetVertices().back().s - SMALL_NUMBER)
    {
        // end of trajectory
        s       = length_;
        s_local = 0;
        i       = GetNumberOfVertices() - 1;
    }
    else if (s > vertex_[i].s + SMALL_NUMBER)
    {
        for (; i < GetNumberOfVertices() - 1 && s > vertex_[i + 1].s + SMALL_NUMBER; i++)
            ;  // move to the firstmost segment matching the provided s value
    }
    else if (s < vertex_[i].s + SMALL_NUMBER)
    {
        for (; i > 0 && s < vertex_[i].s + SMALL_NUMBER; i--)
            ;  // move to the firstmost segment matching the provided s value
    }

    double s0 = vertex_[i].s;
    s_local   = s - s0;

    if (EvaluateSegmentByLocalS(i, s_local, pos) == 0)
    {
        current_index_ = i;  // update cached index position
    }

    pos.s = s;

    return i;
}

idx_t PolyLineBase::Evaluate(double s, TrajVertex& pos)
{
    return Evaluate(s, pos, 0);
}

idx_t PolyLineBase::Evaluate(double s)
{
    return Evaluate(s, current_val_, current_index_);
}

PolyLineBase::GhostTrailReturnCode PolyLineBase::Time2S(double time, double& s, idx_t& index) const
{
    int direction = 1;

    if (GetNumberOfVertices() < 1)
    {
        s     = 0.0;
        index = IDX_UNDEFINED;
        return GhostTrailReturnCode::GHOST_TRAIL_NO_VERTICES;
    }
    else if (GetNumberOfVertices() == 1)
    {
        s     = 0;
        index = 0;
        return GhostTrailReturnCode::GHOST_TRAIL_OK;
    }
    else if (time < vertex_[0].time + SMALL_NUMBER)
    {
        // snap to first vertex
        s     = 0.0;
        index = 0;

        if (time > vertex_[0].time - SMALL_NUMBER)
        {
            // very close, accepted
            return GhostTrailReturnCode::GHOST_TRAIL_OK;
        }
        else
        {
            // significantly prior, indicate time out of range
            return GhostTrailReturnCode::GHOST_TRAIL_TIME_PRIOR;
        }
    }
    else if (time > vertex_.back().time - SMALL_NUMBER)
    {
        // snap to last vertex
        s     = vertex_.back().s;
        index = static_cast<unsigned int>(vertex_.size()) - 1;

        if (time < vertex_.back().time + SMALL_NUMBER)
        {
            // very close, accepted
            return GhostTrailReturnCode::GHOST_TRAIL_OK;
        }
        else
        {
            // significantly past, indicate time out of range
            return GhostTrailReturnCode::GHOST_TRAIL_TIME_PAST;
        }
    }

    // start looking from current index by default
    idx_t i = current_index_;

    // override with any specified start index
    if (index != IDX_UNDEFINED && index < GetNumberOfVertices())
    {
        i = index;
    }

    // If given time is less than time at current index, its probably more efficient to search backwards
    if (time < vertex_[i].time - SMALL_NUMBER)
    {
        direction = -1;  // Search backwards
        i--;             // since we always interpolate forward, we start on previous vertex (first potential candidate)
    }

    if (direction == 1)
    {
        for (; i < GetNumberOfVertices() - 1; i++)
        {
            if (time < vertex_[i + 1].time - SMALL_NUMBER)
            {
                break;
            }
        }
    }
    else
    {
        for (; i > 0; i--)
        {
            if (time > vertex_[i].time - SMALL_NUMBER)
            {
                break;
            }
        }
    }

    double w = (time - vertex_[i].time) / (vertex_[i + 1].time - vertex_[i].time);
    s        = MAX(0.0, vertex_[i].s + w * (vertex_[i + 1].s - vertex_[i].s));
    index    = i;

    return GhostTrailReturnCode::GHOST_TRAIL_OK;
}

void PolyLineBase::SetInterpolationMode(InterpolationMode mode)
{
    interpolation_mode_ = mode;
}

int PolyLineBase::FindClosestPoint(double xin, double yin, TrajVertex& pos, idx_t& index, idx_t startAtIndex)
{
    if (startAtIndex == IDX_UNDEFINED)
    {
        // treat as 0, look globally
        startAtIndex = 0;
    }

    // look along the line segments
    TrajVertex   tmpPos;
    double       sLocal    = 0.0;
    double       sLocalMin = 0.0;
    idx_t        iMin      = startAtIndex;
    double       distMin   = LARGE_NUMBER;
    unsigned int i         = 0;
    int          direction = 1;

    // If a teleportation is made by the Ghost, a reset of trajectory has been made. Hence, we can't look from the usual point. Set startAtIndex =
    // 0
    if (startAtIndex + 1 > GetNumberOfVertices())
    {
        startAtIndex = 0;
        i            = 0;
    }
    else
    {
        i = startAtIndex;
    }

    // Find closest line segment

    while (i + 1 < GetNumberOfVertices())
    {
        bool inside = false;

        if (ProjectPointOnLine2D(xin, yin, vertex_[i].x, vertex_[i].y, vertex_[i + 1].x, vertex_[i + 1].y, tmpPos.x, tmpPos.y) != 0)
        {
            // failed to project point, probably input points identical and no line could be formed
            inside = false;
            sLocal = 0.0;
        }
        else
        {
            inside = PointInBetweenVectorEndpoints(tmpPos.x, tmpPos.y, vertex_[i].x, vertex_[i].y, vertex_[i + 1].x, vertex_[i + 1].y, sLocal);
        }

        double distTmp = PointDistance2D(xin, yin, tmpPos.x, tmpPos.y);

        if (!inside)
        {
            // Find combined longitudinal and lateral distance to line endpoint
            // sLocal represent now (outside line segment) distance to closest line segment end point
            distTmp = sqrt(distTmp * distTmp + sLocal * sLocal);
            if (sLocal < 0)
            {
                sLocal = 0;
            }
            else
            {
                sLocal = vertex_[i + 1].s - vertex_[i].s;
            }
        }
        else
        {
            // rescale normalized s
            sLocal *= (vertex_[i + 1].s - vertex_[i].s);
        }

        if (distTmp < distMin + SMALL_NUMBER)  // accept moving forward to very close points
        {
            iMin      = i;
            sLocalMin = sLocal;
            distMin   = distTmp;
        }
        else if (startAtIndex > 0)
        {
            // Look for a local minimum distance
            // Distance is increasing
            // After looking in forward direction, go backwards from the start index
            if (direction == 1)
            {
                i         = startAtIndex;  // go back to start index
                direction = -1;            // and continue search in other direction
            }
            else
            {
                break;  // Now give up
            }
        }

        if (direction < 0)
        {
            if (i > 0)
            {
                i--;
            }
            else
            {
                break;
            }
        }
        else
        {
            if (i < GetNumberOfVertices() - 1)
            {
                i++;
            }
            else
            {
                break;
            }
        }
    }

    if (distMin < LARGE_NUMBER)
    {
        EvaluateSegmentByLocalS(iMin, sLocalMin, pos);
        index = iMin;
        return 0;
    }
    else
    {
        return -1;
    }
}

int PolyLineBase::FindPointAhead(double s_start, double distance, TrajVertex& pos, idx_t& index, idx_t startAtIndex)
{
    index = Evaluate(s_start + distance, pos, startAtIndex);

    return s_start + distance > length_ + SMALL_NUMBER ? static_cast<int>(GhostTrailReturnCode::GHOST_TRAIL_DIST_PAST)
                                                       : static_cast<int>(GhostTrailReturnCode::GHOST_TRAIL_OK);
}

int PolyLineBase::FindPointAtTime(double time, TrajVertex& pos, idx_t& index)
{
    double s = 0;

    GhostTrailReturnCode returncode = Time2S(time, s, index);

    if (returncode == GhostTrailReturnCode::GHOST_TRAIL_ERROR)
    {
        return static_cast<int>(returncode);
    }

    index = Evaluate(s, pos, index);

    return static_cast<int>(returncode);
}

int PolyLineBase::FindPointAtTimeRelative(double time, TrajVertex& pos, idx_t& index)
{
    double s = 0;

    GhostTrailReturnCode returncode = Time2S(vertex_[0].time + time, s, index);

    if (returncode == GhostTrailReturnCode::GHOST_TRAIL_ERROR)
    {
        return static_cast<int>(returncode);
    }

    index = Evaluate(s, pos, index);

    return static_cast<int>(returncode);
}

std::vector<TrajVertex>& PolyLineBase::GetVertices()
{
    return vertex_;
}

TrajVertex* PolyLineBase::GetCurrentVertex()
{
    if (GetNumberOfVertices() < 1 || current_index_ == IDX_UNDEFINED || current_index_ >= vertex_.size())
    {
        return nullptr;
    }

    return &vertex_[current_index_];
}

void PolyLineBase::Reset(bool clear_vertices)
{
    if (clear_vertices)
    {
        vertex_.clear();
    }
    current_index_    = 0;
    length_           = 0.0;
    current_val_.time = 0.0;
}

PolyLineShape::~PolyLineShape()
{
    for (auto& v : vertex_)
    {
        if (v.pos_->GetTrajectory() != nullptr)
        {
            delete v.pos_->GetTrajectory();
            v.pos_->SetTrajectory(nullptr);
        }
        delete v.pos_;
    }
    vertex_.clear();
}

bool PolyLineShape::VerticesUnique(const Vertex& a, const Vertex& b, double dist_threshold, double heading_threshold) const
{
    if (a.pos_->GetType() != Position::PositionType::NORMAL || b.pos_->GetType() != Position::PositionType::NORMAL)
    {
        // can't resolve relative positions
        return true;
    }

    if ((PointDistance2D(a.pos_->GetX(), a.pos_->GetY(), b.pos_->GetX(), b.pos_->GetY()) < dist_threshold + SMALL_NUMBER) &&
        (GetAngleDifference(a.pos_->GetH(), b.pos_->GetH()) < heading_threshold + SMALL_NUMBER))
    {
        return false;
    }
    return true;
}

void PolyLineShape::AddVertex(Position* pos, double time)
{
    Position* pos_copy = new Position(*pos);
    pos_copy->SetTrajectory(pos->GetTrajectory());

    // append new point
    vertex_.emplace_back(pos_copy, time);
}

void PolyLineShape::FinalizeVertices()
{
    // Filter strategy:
    //   - keep first and last points as is
    //   - keep only other points that are unique in time, space and heading
    //   - preserve stand-still phases, fixate position and heading

    if (vertex_.size() > 2)  // only apply filter on more than 2 points
    {
        double filter_radius = strtod(SE_Env::Inst().GetOptions().GetOptionValue("traj_filter"));
        if (filter_radius > SMALL_NUMBER)
        {
            unsigned int a_idx          = 0;
            unsigned int b_idx          = 1;
            unsigned int c_idx          = 2;
            double       filter_time    = 1.0;  // seconds
            double       filter_heading = 0.1;  // radians
            while (c_idx < vertex_.size())
            {
                if (!VerticesUnique(vertex_[a_idx], vertex_[b_idx], filter_radius, filter_heading))
                {
                    if (!VerticesUnique(vertex_[a_idx], vertex_[c_idx], filter_radius, filter_heading))
                    {
                        // B and C both close to A, merge B and C
                        delete vertex_[b_idx].pos_;
                        vertex_[b_idx] = vertex_[c_idx++];
                    }
                    else
                    {
                        // C unique
                        if (vertex_[c_idx].time_ - vertex_[a_idx].time_ < filter_time + SMALL_NUMBER)
                        {
                            // no stand-still phase needed, skip B. C is new A.
                            delete vertex_[b_idx].pos_;
                            vertex_[++a_idx] = vertex_[c_idx];
                        }
                        else
                        {
                            // stand-still phase detected, copy pos from A to B. C is new A
                            vertex_[b_idx].pos_->Duplicate(*vertex_[a_idx].pos_);
                            vertex_[++a_idx] = vertex_[b_idx];
                            vertex_[++a_idx] = vertex_[c_idx];
                        }
                        b_idx = c_idx + 1;
                        c_idx = c_idx + 2;
                    }
                }
                else
                {
                    // Keep B as new A
                    vertex_[++a_idx] = vertex_[b_idx++];
                    c_idx++;
                }
            }

            // add final vertex
            if (b_idx < vertex_.size())
            {
                vertex_[++a_idx] = vertex_[b_idx];
            }

            vertex_.erase(vertex_.begin() + a_idx + 1, vertex_.end());
        }
    }

    // make room for common shape polyline vertices
    pline_.vertex_.reserve(vertex_.size());
    for (size_t i = 0; i < vertex_.size(); i++)
    {
        pline_.AddVertex(TrajVertex());
    }
}

void PolyLineShape::CalculatePolyLine()
{
    if (pline_.vertex_.size() == 0)
    {
        LOG_ERROR("Unexpected: No vertices in PolyLineShape polyline");
        return;
    }

    pline_.Reset(false);
    double speed = initial_speed_;

    // Copy data from trajectory vertices to polyline
    for (size_t i = 0; i < vertex_.size(); i++)
    {
        TrajVertex* pv = &pline_.vertex_[i];

        Vertex* v = nullptr;
        if (i < vertex_.size())
        {
            v = &vertex_[i];
        }
        else
        {
            LOG_ERROR("Unexpected too few items in PolyLineShape vertex list");
            return;
        }

        pv->x = v->pos_->GetX();
        pv->y = v->pos_->GetY();
        pv->z = v->pos_->GetZ();
        pv->h = v->pos_->GetH();

        // if next vertex is fixed along z while current is not (relative road), fix current as well to interpolate z along the segment
        if (i < vertex_.size() - 1 &&
            ((vertex_[i + 1].pos_->GetMode(Position::PosModeType::INIT) & Position::PosMode::Z_MASK) == Position::PosMode::Z_ABS) &&
            ((vertex_[i].pos_->GetMode(Position::PosModeType::INIT) & Position::PosMode::Z_MASK) != Position::PosMode::Z_ABS))
        {
            pv->pos_mode = vertex_[i + 1].pos_->GetMode(Position::PosModeType::INIT);
        }
        else
        {
            pv->pos_mode = v->pos_->GetMode(Position::PosModeType::INIT);
        }

        if ((pv->pos_mode & Position::PosMode::Z_MASK) != Position::PosMode::Z_ABS && (pv->pos_mode & Position::PosMode::P_MASK) == 0)
        {
            // if no z or pitch is specified, use calculated values relative the road surface
            pv->pos_mode = (pv->pos_mode & ~Position::PosMode::P_MASK) | Position::PosMode::P_REL;
            pv->pitch    = v->pos_->GetPRelative();
        }
        else
        {
            pv->pitch = v->pos_->GetP();
        }

        if ((pv->pos_mode & Position::PosMode::Z_MASK) != Position::PosMode::Z_ABS && (pv->pos_mode & Position::PosMode::R_MASK) == 0)
        {
            // if no z or roll is specified, use calculated values relative the road surface
            pv->pos_mode = (pv->pos_mode & ~Position::PosMode::R_MASK) | Position::PosMode::R_REL;
            pv->r        = v->pos_->GetRRelative();
        }
        else
        {
            pv->r = v->pos_->GetR();
        }

        pv->road_id = v->pos_->GetTrackId();
        pv->param   = 0.0;  // skip p, s or time is used instead.
        pv->time    = v->time_;
    }

    // calculate true heading of vertices based on delta to next vertex
    double heading_current = pline_.vertex_[0].h;
    double pitch_current   = pline_.vertex_[0].pitch;

    // calculate distance, i.e. s values for each vertex
    for (size_t i = 0; i < vertex_.size(); i++)
    {
        if (i == 0)
        {
            pline_.vertex_[0].s = 0.0;  // start at 0
        }
        else
        {
            TrajVertex* pv      = &pline_.vertex_[i - 1];
            TrajVertex* pvn     = &pline_.vertex_[i];
            pline_.vertex_[i].s = pline_.vertex_[i - 1].s + PointDistance2D(pvn->x, pvn->y, pv->x, pv->y);
        }
    }

    // find the first pair of vertices with some distance enabling calculation of true heading and pitch
    for (unsigned int i = 0; i + 1 < vertex_.size(); i++)
    {
        TrajVertex* pv  = &pline_.vertex_[i];
        TrajVertex* pvn = &pline_.vertex_[i + 1];

        if (pvn->s - pv->s > SMALL_NUMBER)
        {
            heading_current = GetAngleOfVector(pvn->x - pv->x, pvn->y - pv->y);
            if (NEAR_ZERO(pvn->s - pv->s))
            {
                LOG_ERROR("Unexpected: vertex positions differ, but not s values");
                return;
            }
            pitch_current = GetAngleInInterval2PI(-atan2(pvn->z - pv->z, pvn->s - pv->s));
            break;
        }
    }

    // update the heading and pitch values for all vertices
    for (unsigned int i = 0; i < vertex_.size(); i++)
    {
        TrajVertex* pv = &pline_.vertex_[i];

        // calculate true heading of current vertex based on delta to next vertex
        // also set calculated heading and pitch if not specified in the vertices
        pv->h_true = heading_current;

        if ((pv->pos_mode & Position::PosMode::H_MASK) == 0)
        {
            pv->h = heading_current;
        }

        if ((pv->pos_mode & Position::PosMode::P_MASK) == 0)
        {
            pv->pitch = pitch_current;
        }

        if (i < vertex_.size() - 2)
        {
            // calculate next values
            pv              = &pline_.vertex_[i + 1];
            TrajVertex* pvn = &pline_.vertex_[i + 2];

            if (pvn->s - pv->s > SMALL_NUMBER)
            {
                // calculate only when points differ, else re-use previous values
                heading_current = GetAngleOfVector(pvn->x - pv->x, pvn->y - pv->y);
                if (NEAR_ZERO(pvn->s - pv->s))
                {
                    LOG_ERROR("Unexpected: vertex positions differ, but not s values");
                    return;
                }
                pitch_current = GetAngleInInterval2PI(-atan2(pvn->z - pv->z, pvn->s - pv->s));
            }
        }
    }

    // speed and acceleration
    for (size_t i = 0; i < vertex_.size(); i++)
    {
        // apply constant acceleration on the segment from current position
        //  s = v0 * t + 1/2 * acc * t^2
        //  v0 and s (dist) is known, acc and final v1 is unknown
        //  acc = 2 * (s - v0 * t) / t^2
        //  v1 = v0 + acc * t

        if (following_mode_ == FollowingMode::FOLLOW)
        {
            if (i == 0)
            {
                pline_.vertex_[i].speed   = initial_speed_;
                pline_.vertex_.back().acc = 0.0;
            }
            else
            {
                double acc = 0.0;
                double ds  = pline_.vertex_[i].s - pline_.vertex_[i - 1].s;
                double dt  = pline_.vertex_[i].time - pline_.vertex_[i - 1].time;
                if (abs(ds) > SMALL_NUMBER)
                {
                    acc = 2 * (ds - speed * dt) / pow(dt, 2);
                    if (SIGN(speed + acc * dt) != SIGN(speed))
                    {
                        // too much time for constant acceleration towards zero speed
                        // allow arrival at earlier time, add eq v = 0 = v0 + acc * t
                        // acc = -v0^2 / (2 * s)
                        acc   = -pow(speed, 2) / (2 * ds);
                        speed = 0.0;
                    }
                    else
                    {
                        speed = speed + acc * dt;
                    }
                }
                else
                {
                    // no movement, set speed and to zero
                    speed = 0.0;
                }
                pline_.vertex_[i - 1].acc = acc;
                pline_.vertex_[i].speed   = speed;
            }
        }
        else  // position mode
        {
            if (i == pline_.vertex_.size() - 1)
            {
                pline_.vertex_[i - 1].speed = speed;  // last vertex get same speed as second last
            }
            else
            {
                double ds = pline_.vertex_[i + 1].s - pline_.vertex_[i].s;
                double dt = pline_.vertex_[i + 1].time - pline_.vertex_[i].time;
                if (dt > SMALL_NUMBER)
                {
                    speed = ds / dt;
                }
                else
                {
                    speed = 0.0;
                }
                pline_.vertex_[i].speed = speed;
            }
        }
    }

    if (pline_.vertex_.size() > 0)
    {
        pline_.length_ = pline_.vertex_.back().s;
    }
}

int PolyLineShape::Evaluate(double p, TrajectoryParamType ptype, TrajVertex& pos)
{
    double       s = 0;
    unsigned int i = 0;

    if (pline_.GetNumberOfVertices() < 1)
    {
        return -1;
    }

    if ((ptype == TrajectoryParamType::TRAJ_PARAM_TYPE_S && p > pline_.GetVertices().back().s) ||
        (ptype == TrajectoryParamType::TRAJ_PARAM_TYPE_TIME && p > pline_.GetVertices().back().time))
    {
        // end of trajectory
        s = GetLength();
        i = static_cast<unsigned int>(vertex_.size() - 1);
    }
    else
    {
        for (; i < vertex_.size() - 1 && ((ptype == TrajectoryParamType::TRAJ_PARAM_TYPE_S && pline_.vertex_[i + 1].s < p) ||
                                          (ptype == TrajectoryParamType::TRAJ_PARAM_TYPE_TIME && pline_.vertex_[i + 1].time < p));
             i++)
            ;

        if (ptype == TrajectoryParamType::TRAJ_PARAM_TYPE_TIME)
        {
            double dt = MAX(0.0, p - pline_.vertex_[i].time);  // dt never negative for time based parameter

            if (pline_.vertex_[i].acc < 0.0)
            {
                // slowing down, check if need for early stop due to distance too short wrt time
                double max_dt = -pline_.vertex_[i].speed / pline_.vertex_[i].acc;
                dt            = MIN(dt, max_dt);
            }

            //  ds = v0 * t + 1/2 * acc * t^2
            s = pline_.vertex_[i].s + dt * pline_.vertex_[i].speed + 0.5 * pline_.vertex_[i].acc * dt * dt;
        }
        else
        {
            s = p;
        }
    }

    pline_.Evaluate(s, pos, i);

    return 0;
}

int PolyLineShape::Evaluate(double p, TrajectoryParamType ptype)
{
    return Evaluate(p, ptype, current_val_);
}

double PolyLineShape::GetStartTime()
{
    if (vertex_.size() == 0)
    {
        return 0.0;
    }

    return pline_.vertex_[0].time;
}

Shape* PolyLineShape::Copy()
{
    PolyLineShape* shape   = new PolyLineShape();
    shape->following_mode_ = following_mode_;
    shape->initial_speed_  = initial_speed_;
    shape->vertex_.clear();
    for (auto& v : vertex_)
    {
        shape->vertex_.emplace_back(new Position(*v.pos_), v.time_);
    }
    shape->pline_ = pline_;
    shape->pline_.Reset(false);  // Reset polyline, as it is not copied, but recreated in CalculatePolyLine
    shape->CalculatePolyLine();
    return shape;
}

double PolyLineShape::GetDuration()
{
    if (vertex_.size() == 0)
    {
        return 0.0;
    }

    return vertex_.back().time_ - vertex_[0].time_;
}

bool PolyLineShape::IsHSetExplicitly()
{
    return (current_val_.pos_mode & Position::PosMode::H_MASK) != 0;
}

ClothoidSplineShape::~ClothoidSplineShape()
{
    segments_.clear();
}

void ClothoidSplineShape::AddSegment(Position* posStart, double curvStart, double curvEnd, double length, double h_offset, double time)
{
    length_ += length;

    if (segments_.size() > 0)
    {
        if (std::isnan(curvStart))
        {
            curvStart = segments_.back().curvEnd_;
            LOG_WARN("Start curvature of ClothoidSpline segment {} not specified, use end curvature from previous segment({:.2f})",
                     segments_.size(),
                     curvStart);
        }
    }
    else
    {
        if (std::isnan(curvStart))
        {
            LOG_WARN("Start curvature of ClothoidSpline trajectory not specified, using default = 0.0");
            curvStart = 0.0;
        }
    }

    if (std::isnan(curvEnd))
    {
        LOG_WARN("End curvature of ClothoidSpline segment {} not specified, keep start curvature ({:.2f})", segments_.size(), curvStart);
        curvEnd = curvStart;
    }

    segments_.emplace_back(posStart, curvStart, curvEnd, length, h_offset, time);
    spirals_.emplace_back(Spiral());  // Add one spiral per trajectory segment
}

int ClothoidSplineShape::Evaluate(double p, TrajectoryParamType ptype, TrajVertex& pos)
{
    unsigned int i = 0;

    if (segments_.size() < 1)
    {
        LOG_ERROR_AND_QUIT("You need to specify at least 1 segment in a ClothoidSpline shape");
    }

    if (ptype == TrajectoryParamType::TRAJ_PARAM_TYPE_TIME)
    {
        // Find segment including provided timestamp
        if (p >= GetStartTime() && p <= GetEndTime())
        {
            double                        s        = 0.0;
            double                        time_end = 0.0;
            ClothoidSplineShape::Segment* segment  = &segments_[0];

            for (i = 0; i < segments_.size() - 1 && p > segments_[i + 1].time_ - SMALL_NUMBER; i++)
            {
                s += segment->length_;
                segment = &segments_[i + 1];
            }

            if (i == segments_.size() - 1)
            {
                // at last segment, fetch global end time
                time_end = GetEndTime();
            }
            else
            {
                // fetch end time of segment from next segment start timestamp
                time_end = segments_[i + 1].time_;
            }

            double duration = time_end - segment->time_;
            double t        = p - segment->time_;

            // Transform time parameter value into a s value
            p = s + (t / duration) * segment->length_;
        }
        else
        {
            LOG_WARN("ClothoidSplineShape::Evaluate Requested time {:.2f} outside range [{:.2f}, {:.2f}]", p, GetStartTime(), GetEndTime());
            p = GetLength();
        }
    }
    else if (p > GetLength())
    {
        p = GetLength();
    }
    else if (p < 0.0)
    {
        p = 0.0;
    }

    pline_.Evaluate(p, pos, i);

    pos.s = p;

    return 0;
}

int ClothoidSplineShape::Evaluate(double p, TrajectoryParamType ptype)
{
    return Evaluate(p, ptype, current_val_);
}

double ClothoidSplineShape::GetStartTime()
{
    if (segments_.size() == 0)
    {
        return 0.0;
    }

    return segments_.front().time_;
}

double ClothoidSplineShape::GetDuration()
{
    if (segments_.size() == 0)
    {
        return 0.0;
    }

    return GetEndTime() - segments_.front().time_;
}

bool ClothoidSplineShape::IsHSetExplicitly()
{
    return (current_val_.pos_mode & Position::PosMode::H_MASK) != 0;
}

void ClothoidSplineShape::Freeze(Position* ref_pos)
{
    for (size_t i = 0; i < segments_.size(); i++)
    {
        Segment* s = &segments_[i];

        if (s->posStart_ != nullptr)
        {
            s->posStart_->EvaluateRelation(true);
        }
        else if (i > 0)
        {
            // Add a clothoid segment from end of last segment
            s->posStart_ = new Position(segments_[i - 1].posEnd_);
        }
        else
        {
            // First segment, no start position specified, use reference position
            s->posStart_               = new Position();
            s->posStart_->relative_.dx = 0.0;
            s->posStart_->relative_.dy = 0.0;
            s->posStart_->relative_.dz = 0.0;
            s->posStart_->SetRelativePosition(ref_pos, Position::PositionType::RELATIVE_OBJECT);
            s->posStart_->EvaluateRelation(true);
        }

        double x = s->posStart_->GetX();
        double y = s->posStart_->GetY();
        double h = GetAngleInInterval2PI(s->posStart_->GetH() + s->h_offset_);

        const roadmanager::Spiral spiral{0, x, y, h, s->length_, s->curvStart_, s->curvEnd_};
        if (i < segments_.size() - 1 && segments_[i + 1].posStart_ != nullptr)
        {
            spiral.EvaluateDS(s->length_, &x, &y, &h);
            x = segments_[i + 1].posStart_->GetX();
            y = segments_[i + 1].posStart_->GetY();
            h = segments_[i + 1].posStart_->GetH();
        }
        else
        {
            spiral.EvaluateDS(s->length_, &x, &y, &h);
        }
        s->posEnd_.SetInertiaPos(x, y, h);
        spirals_[i] = spiral;
    }
}

void ClothoidSplineShape::CalculatePolyLine()
{
    // Create polyline placeholder representation
    double       stepLen = 1.0;
    unsigned int steps   = static_cast<unsigned int>(length_ / stepLen);
    pline_.Reset(true);
    pline_.interpolation_mode_ = PolyLineBase::InterpolationMode::INTERPOLATE_SEGMENT;
    TrajVertex v;

    if (segments_.size() == 0)
    {
        LOG_WARN("Empty ClothoidSplineShape");
        return;
    }

    unsigned int j          = 0;
    double       length_sum = 0;

    for (unsigned int i = 0; i < steps + 1; i++)
    {
        if (i < steps)
        {
            if (i * stepLen > length_sum + segments_[j].length_ - SMALL_NUMBER)
            {
                // step segment
                length_sum += segments_[j].length_;
                j++;
            }
            EvaluateInternal(i * stepLen - length_sum, j, v);
        }
        else
        {
            // Add endpoint of last clothoid
            EvaluateInternal(length_ - length_sum, static_cast<unsigned int>(segments_.size() - 1), v);
        }

        // Resolve road coordinates to get elevation at point since the clothoid only provides 2D
        Position pos;
        pos.SetInertiaPos(v.x, v.y, v.h, true);
        v.z      = pos.GetZ();
        v.h_true = v.h;

        v.param = v.s = i * stepLen;
        v.time        = segments_.front().time_ + (i * stepLen / length_) * segments_.back().time_;

        pline_.AddVertex(v);
    }
}

int ClothoidSplineShape::EvaluateInternal(double s, idx_t segment_idx, TrajVertex& pos)
{
    if (segment_idx != IDX_UNDEFINED && segment_idx < spirals_.size())
    {
        spirals_[segment_idx].EvaluateDS(s, &pos.x, &pos.y, &pos.h);
    }
    else
    {
        if (spirals_.size() == 0)
        {
            LOG_INFO("ClothoidSplineShape has no segments, freeze trajectory first");
        }
        else
        {
            LOG_INFO("ClothoidSplineShape segment index {} out of range [0, {}]", segment_idx, static_cast<int>(spirals_.size()) - 1);
        }
        return -1;
    }

    return 0;
}

Shape* ClothoidSplineShape::Copy()
{
    ClothoidSplineShape* shape = new ClothoidSplineShape();
    shape->following_mode_     = following_mode_;
    shape->initial_speed_      = initial_speed_;
    shape->segments_.clear();
    for (auto& s : segments_)
    {
        shape->AddSegment(s.posStart_, s.curvStart_, s.curvEnd_, s.length_, s.h_offset_, s.time_);
    }
    shape->spirals_ = spirals_;
    shape->CalculatePolyLine();
    return shape;
}

double NurbsShape::CoxDeBoor(double x, idx_t i, idx_t k, const std::vector<double>& t)
{
    // Inspiration: Nurbs Curve Example @
    // https://nccastaff.bournemouth.ac.uk/jmacey/OldWeb/RobTheBloke/www/opengl_programming.html

    if (k == 1)
    {
        if (t[i] <= x && x < t[i + 1])
        {
            return 1.0;
        }
        return 0.0;
    }

    double den1 = t[i + k - 1] - t[i];
    double den2 = t[i + k] - t[i + 1];
    double eq1  = 0.0;
    double eq2  = 0.0;

    if (den1 > 0)
    {
        eq1 = ((x - t[i]) / den1) * CoxDeBoor(x, i, k - 1, t);
    }

    if (den2 > 0)
    {
        eq2 = (t[i + k] - x) / den2 * CoxDeBoor(x, i + 1, k - 1, t);
    }

    return eq1 + eq2;
}

void NurbsShape::CalculatePolyLine()
{
    if (ctrlPoint_.size() < 1)
    {
        return;
    }
    // Calculate approximate length - to find a reasonable step length

    length_        = 0;
    double steplen = NURBS_STEPLENGTH;  // steplen in meters
    for (size_t i = 0; i < ctrlPoint_.size(); i++)
    {
        ctrlPoint_[i].pos_.EvaluateRelation(true);
        ctrlPoint_[i].t_ = knot_[i + order_ - 1];
        if (i > 0)
        {
            length_ +=
                PointDistance2D(ctrlPoint_[i - 1].pos_.GetX(), ctrlPoint_[i - 1].pos_.GetY(), ctrlPoint_[i].pos_.GetX(), ctrlPoint_[i].pos_.GetY());
        }
    }

    if (length_ < SMALL_NUMBER)
    {
        LOG_ERROR_AND_QUIT("Nurbs zero length - check controlpoints");
    }

    // Calculate arc length
    double       t_max     = knot_.back();
    unsigned int nSteps    = static_cast<unsigned int>(1 + length_ / steplen);
    double       p_steplen = t_max / nSteps;
    TrajVertex   pos;
    TrajVertex   oldpos;
    TrajVertex   tmppos;

    pline_.Reset(true);
    pline_.interpolation_mode_ = PolyLineBase::InterpolationMode::INTERPOLATE_SEGMENT;
    pline_.vertex_.reserve(nSteps);

    for (unsigned int i = 0; i < nSteps + 1; i++)
    {
        double t = i * p_steplen;

        EvaluateInternal(t, pos);

        // Calulate orientation from line segment between this and previous vertices
        if (i < nSteps)
        {
            EvaluateInternal(MIN(t + MIN(0.001, p_steplen), t_max), tmppos);
        }
        else
        {
            EvaluateInternal(MAX(t - MIN(0.001, p_steplen), 0.0), tmppos);
        }

        if (i > 0)
        {
            pos.s    = pline_.vertex_[i - 1].s + PointDistance2D(pos.x, pos.y, oldpos.x, oldpos.y);
            tmppos.s = pline_.vertex_[i - 1].s + PointDistance2D(tmppos.x, tmppos.y, oldpos.x, oldpos.y);
        }

        // When Z has been omitted (indicated by relative mode), project points to road surface
        if (((pos.pos_mode & Position::PosMode::Z_MASK) == 0) || ((pos.pos_mode & Position::PosMode::Z_MASK) == Position::PosMode::Z_REL))
        {
            Position tmpRoadPos;
            tmpRoadPos.SetInertiaPos(pos.x, pos.y, 0.0);
            pos.z = tmpRoadPos.GetZ();
            tmpRoadPos.SetInertiaPos(tmppos.x, tmppos.y, 0.0);
            tmppos.z = tmpRoadPos.GetZ();
        }

        if (PointDistance2D(tmppos.x, tmppos.y, pos.x, pos.y) > SMALL_NUMBER)
        {
            // Calculate heading and pitch from curve
            if (i > 0)
            {
                if ((pos.pos_mode & Position::PosMode::H_MASK) == 0)  // not set
                {
                    // heading not specified -> align pitch with trajectory
                    pos.h =
                        GetAngleInInterval2PI((i < nSteps) ? atan2(tmppos.y - pos.y, tmppos.x - pos.x) : atan2(pos.y - tmppos.y, pos.x - tmppos.x));
                }

                if ((pos.pos_mode & Position::PosMode::Z_MASK) != 0 && (pos.pos_mode & Position::PosMode::P_MASK) == 0)  // not set
                {
                    // detached from ground and pitch not specified -> align pitch with trajectory
                    pos.pitch =
                        GetAngleInInterval2PI(i < nSteps ? -atan2(tmppos.z - pos.z, tmppos.s - pos.s) : -atan2(pos.z - tmppos.z, pos.s - tmppos.s));
                }
            }
            else
            {
                // resolve heading for first segment and pitch later
                if ((pos.pos_mode & Position::PosMode::H_MASK) == 0)  // not set
                {
                    pos.h = std::nan("");
                }

                if ((pos.pos_mode & Position::PosMode::Z_MASK) != 0 && (pos.pos_mode & Position::PosMode::P_MASK) == 0)  // not set
                {
                    pos.pitch = std::nan("");
                }
            }
        }
        else if (i > 0)
        {
            // If points conside, get heading from previous segment, if existing
            if (std::isnan(pline_.vertex_[i - 1].h) && (pos.pos_mode & Position::PosMode::H_MASK) == 0)
            {
                pos.h = pline_.vertex_[i - 1].h;
            }
            if (std::isnan(pline_.vertex_[i - 1].pitch) && (pos.pos_mode & Position::PosMode::Z_MASK) != 0 &&
                (pos.pos_mode & Position::PosMode::P_MASK) == 0)
            {
                pos.pitch = pline_.vertex_[i - 1].pitch;
            }
        }
        else
        {
            // If points conside, calculate heading and pitch from polyline
            if ((pos.pos_mode & Position::PosMode::H_MASK) == 0)
            {
                pos.h = std::nan("");
            }
            if ((pos.pos_mode & Position::PosMode::Z_MASK) != 0 && (pos.pos_mode & Position::PosMode::P_MASK) == 0)
            {
                pos.pitch = std::nan("");
            }
        }

        // Find max contributing controlpoint for time interpolation
        for (unsigned int j = 0; j < ctrlPoint_.size(); j++)
        {
            if (d_[j] > dPeakValue_[j])
            {
                dPeakValue_[j] = d_[j];
                dPeakT_[j]     = t;
            }
        }

        pline_.AddVertex(pos);
        pline_.vertex_[i].param = i * p_steplen;
        oldpos                  = pos;
    }

    // Calculate time interpolations and resolve missing angles
    if (std::isnan(pline_.vertex_.back().h))
    {
        LOG_WARN("No valid heading in nurbs, set to zero");
        pline_.vertex_.back().h = 0.0;
    }
    if (std::isnan(pline_.vertex_.back().pitch))
    {
        LOG_WARN("No valid pitch in nurbs, set to zero");
        pline_.vertex_.back().pitch = 0.0;
    }
    unsigned int currentCtrlPoint = 0;
    for (unsigned int i = 0; i < pline_.vertex_.size(); i++)
    {
        if (pline_.vertex_[i].param >= dPeakT_[currentCtrlPoint + 1])
        {
            currentCtrlPoint = MIN(currentCtrlPoint + 1, static_cast<unsigned int>(MAX(2, ctrlPoint_.size()) - 2));
        }
        double w = (pline_.vertex_[i].param - dPeakT_[currentCtrlPoint]) / (dPeakT_[currentCtrlPoint + 1] - dPeakT_[currentCtrlPoint]);
        pline_.vertex_[i].time =
            ctrlPoint_[currentCtrlPoint].time_ + w * (ctrlPoint_[currentCtrlPoint + 1].time_ - ctrlPoint_[currentCtrlPoint].time_);

        // resolve missing angles, going from end to start
        if (i > 0)
        {
            if (std::isnan(pline_.vertex_[pline_.vertex_.size() - 1 - i].h))
            {
                // Copy heading from successor segment
                pline_.vertex_[pline_.vertex_.size() - 1 - i].h = pline_.vertex_[pline_.vertex_.size() - i].h;
            }

            if (std::isnan(pline_.vertex_[pline_.vertex_.size() - 1 - i].pitch))
            {
                // Copy heading from successor segment
                pline_.vertex_[pline_.vertex_.size() - 1 - i].pitch = pline_.vertex_[pline_.vertex_.size() - i].pitch;
            }
        }
    }

    length_ = pline_.length_ = pline_.vertex_.size() > 0 ? pline_.vertex_.back().s : 0.0;
}

int NurbsShape::EvaluateInternal(double t, TrajVertex& pos)
{
    pos.x = pos.y = 0.0;

    idx_t cur_ctrlp_index = IDX_UNDEFINED;

    // Find knot span
    t = CLAMP(t, knot_[0], knot_.back() - SMALL_NUMBER);

    double rationalWeight = 0.0;

    for (unsigned i = 0; i < ctrlPoint_.size(); i++)
    {
        // calculate the effect of this point on the curve
        d_[i] = CoxDeBoor(t, i, order_, knot_);
        rationalWeight += d_[i] * ctrlPoint_[i].weight_;

        if (cur_ctrlp_index == IDX_UNDEFINED && t > ctrlPoint_[i].t_ - SMALL_NUMBER)
        {
            cur_ctrlp_index = i;
            pos.pos_mode    = ctrlPoint_[i].pos_.GetMode(Position::PosModeType::INIT);
        }
    }

    if ((pos.pos_mode & Position::PosMode::Z_MASK) != 0)
    {
        pos.z = 0.0;
    }
    if ((pos.pos_mode & Position::PosMode::H_MASK) != 0)
    {
        pos.h = 0.0;
    }
    if ((pos.pos_mode & Position::PosMode::P_MASK) != 0)
    {
        pos.pitch = 0.0;
    }
    if ((pos.pos_mode & Position::PosMode::R_MASK) != 0)
    {
        pos.r = 0.0;
    }

    for (unsigned int i = 0; i < ctrlPoint_.size(); i++)
    {
        if (d_[i] > SMALL_NUMBER)
        {
            // sum effect of CV on this part of the curve
            pos.x += d_[i] * ctrlPoint_[i].pos_.GetX() * ctrlPoint_[i].weight_ / rationalWeight;
            pos.y += d_[i] * ctrlPoint_[i].pos_.GetY() * ctrlPoint_[i].weight_ / rationalWeight;

            if ((ctrlPoint_[cur_ctrlp_index].pos_.GetMode(Position::PosModeType::INIT) & Position::PosMode::Z_MASK) != 0)
            {
                pos.z += d_[i] * ctrlPoint_[i].pos_.GetZ() * ctrlPoint_[i].weight_ / rationalWeight;
            }

            if ((ctrlPoint_[cur_ctrlp_index].pos_.GetMode(Position::PosModeType::INIT) & Position::PosMode::H_MASK) != 0)
            {
                pos.h += (d_[i] * ctrlPoint_[i].weight_ / rationalWeight) * GetAngleDifference(ctrlPoint_[i].pos_.GetH(), pos.h);
            }

            if ((ctrlPoint_[cur_ctrlp_index].pos_.GetMode(Position::PosModeType::INIT) & Position::PosMode::P_MASK) != 0)
            {
                pos.pitch += (d_[i] * ctrlPoint_[i].weight_ / rationalWeight) * GetAngleDifference(ctrlPoint_[i].pos_.GetP(), pos.pitch);
            }

            if ((ctrlPoint_[cur_ctrlp_index].pos_.GetMode(Position::PosModeType::INIT) & Position::PosMode::R_MASK) != 0)
            {
                pos.r += (d_[i] * ctrlPoint_[i].weight_ / rationalWeight) * GetAngleDifference(ctrlPoint_[i].pos_.GetR(), pos.r);
            }
        }
    }

    pos.h      = GetAngleInInterval2PI(pos.h);
    pos.h_true = pos.h;
    pos.pitch  = GetAngleInInterval2PI(pos.pitch);
    pos.r      = GetAngleInInterval2PI(pos.r);

    if (ctrlPoint_.size() > 0)
    {
        pos.pos_mode = ctrlPoint_[MAX(0, cur_ctrlp_index)].pos_.GetMode(Position::PosModeType::INIT);
    }

    return 0;
}

NurbsShape::ControlPoint::~ControlPoint()
{
    pos_.Clean();
}

NurbsShape::~NurbsShape()
{
    for (auto& cp : ctrlPoint_)
    {
        cp.pos_.Clean();
    }
}

void NurbsShape::AddControlPoint(Position pos, double time, double weight)
{
    ctrlPoint_.push_back(ControlPoint(pos, time, weight));
    d_.push_back(0);
    dPeakT_.push_back(0);
    dPeakValue_.push_back(0);
}

void NurbsShape::AddKnots(std::vector<double> knots)
{
    knot_ = knots;

    if (knot_.back() < SMALL_NUMBER)
    {
        return;
    }
}

int NurbsShape::Evaluate(double p, TrajectoryParamType ptype, TrajVertex& pos)
{
    if (order_ < 1 || ctrlPoint_.size() < order_ || GetLength() < SMALL_NUMBER)
    {
        return -1;
    }

    double s = p;

    if (ptype == TRAJ_PARAM_TYPE_TIME)
    {
        pline_.Time2S(p, s, pline_.current_index_);
    }

    pline_.Evaluate(s, pos, pline_.current_index_);

    EvaluateInternal(pos.param, pos);

    return 0;
}

int NurbsShape::Evaluate(double p, TrajectoryParamType ptype)
{
    return Evaluate(p, ptype, current_val_);
}

double NurbsShape::GetStartTime()
{
    if (ctrlPoint_.size() == 0)
    {
        return 0.0;
    }

    return ctrlPoint_[0].time_;
}

double NurbsShape::GetDuration()
{
    if (ctrlPoint_.size() == 0)
    {
        return 0.0;
    }

    return ctrlPoint_.back().time_ - ctrlPoint_[0].time_;
}

bool NurbsShape::IsHSetExplicitly()
{
    return (current_val_.pos_mode & Position::PosMode::H_MASK) != 0;
}

Shape* NurbsShape::Copy()
{
    NurbsShape* shape      = new NurbsShape(order_);
    shape->following_mode_ = following_mode_;
    shape->initial_speed_  = initial_speed_;
    shape->knot_           = knot_;
    shape->ctrlPoint_.clear();
    shape->d_          = d_;
    shape->dPeakT_     = dPeakT_;
    shape->dPeakValue_ = dPeakValue_;
    shape->length_     = length_;
    shape->order_      = order_;
    for (auto& cp : ctrlPoint_)
    {
        shape->ctrlPoint_.emplace_back(cp.pos_, cp.time_, cp.weight_);
    }
    shape->CalculatePolyLine();
    return shape;
}

ClothoidShape::ClothoidShape(roadmanager::Position pos, double curv, double curvPrime, double len, double tStart, double tEnd)
    : Shape(ShapeType::CLOTHOID),
      pos_(pos),
      spiral_(0, pos_.GetX(), pos_.GetY(), pos_.GetH(), len, curv, curv + curvPrime * len)
{
    pos_     = pos;
    t_start_ = tStart;
    t_end_   = tEnd;
}
void ClothoidShape::CalculatePolyLine()
{
    // Create polyline representation
    double       stepLen = 1.0;
    unsigned int steps   = static_cast<unsigned int>(spiral_.GetLength() / stepLen);
    pline_.Reset(true);
    pline_.interpolation_mode_ = PolyLineBase::InterpolationMode::INTERPOLATE_SEGMENT;
    pline_.vertex_.reserve(steps);
    double mini_step = 0.001;

    TrajVertex v;
    TrajVertex v_tmp;
    for (unsigned int i = 0; i < steps + 1; i++)
    {
        if (i < steps)
        {
            EvaluateInternal(static_cast<double>(i), v);
        }
        else
        {
            // Add endpoint of spiral
            EvaluateInternal(spiral_.GetLength(), v);
        }

        if (((v.pos_mode & Position::PosMode::Z_MASK) == Position::PosMode::Z_REL) || ((v.pos_mode & Position::PosMode::Z_MASK) == 0))
        {
            // resolve road coordinates to get elevation at point
            Position tmp_pos;
            tmp_pos.SetInertiaPos(v.x, v.y, v.h, true);
            v.z = tmp_pos.GetZ();
        }
        else
        {
            // calculate pitch
            if (i < steps)
            {
                EvaluateInternal(i * stepLen + mini_step, v_tmp);
            }
            else
            {
                EvaluateInternal(spiral_.GetLength() - mini_step, v_tmp);
            }
            if (PointDistance2D(v_tmp.x, v_tmp.y, v.x, v.y) > SMALL_NUMBER)
            {
                // Calculate heading and pitch from curve
                if (i > 0)
                {
                    if ((v.pos_mode & Position::PosMode::P_MASK) == Position::PosMode::P_REL)
                    {
                        v.pitch = GetAngleInInterval2PI(i < steps ? -atan2(v_tmp.z - v.z, mini_step) : -atan2(v.z - v_tmp.z, mini_step));
                    }
                }
            }
        }
        v.param = v.s = i * stepLen;
        v.time        = t_start_ + (i * stepLen / spiral_.GetLength()) * t_end_;
        pline_.AddVertex(v);
    }

    if (pline_.vertex_.size() > 0)
    {
        // Register starting elevation
        pos_.SetZ(pline_.vertex_[0].z);
    }
}

int ClothoidShape::EvaluateInternal(double s, TrajVertex& pos) const
{
    // for spirals, the heading is always aligned with tangent of the curve
    spiral_.EvaluateDS(s, &pos.x, &pos.y, &pos.h);

    pos.pos_mode = pos_.GetMode(Position::PosModeType::INIT);
    pos.h_true   = pos.h;

    return 0;
}

int ClothoidShape::Evaluate(double p, TrajectoryParamType ptype, TrajVertex& pos)
{
    if (ptype == TrajectoryParamType::TRAJ_PARAM_TYPE_TIME)
    {
        if (p >= t_start_ && p <= t_end_)
        {
            double t = p - t_start_;
            // Transform time parameter value into a s value
            p = GetLength() * (t - t_start_) / (t_end_ - t_start_);
        }
        else
        {
            LOG_ERROR("Requested time {:.2f} outside range [{:.2f}, {:.2f}]", p, t_start_, t_end_);
            p = GetLength();
        }
    }
    else if (p > GetLength())
    {
        p = GetLength();
    }

    pline_.Evaluate(p, pos);

    spiral_.EvaluateDS(p, &pos.x, &pos.y, &pos.h);

    pos.pos_mode = pos_.GetMode(Position::PosModeType::INIT);
    pos.s        = p;

    return 0;
}

int ClothoidShape::Evaluate(double p, TrajectoryParamType ptype)
{
    return Evaluate(p, ptype, current_val_);
}

double ClothoidShape::GetStartTime()
{
    return t_start_;
}

double ClothoidShape::GetDuration()
{
    return t_end_ - t_start_;
}

bool ClothoidShape::IsHSetExplicitly()
{
    return false;
}

Shape* ClothoidShape::Copy()
{
    ClothoidShape* shape   = new ClothoidShape(pos_, spiral_.GetCurvStart(), spiral_.GetCDot(), spiral_.GetLength(), t_start_, t_end_);
    shape->following_mode_ = following_mode_;
    shape->initial_speed_  = initial_speed_;
    shape->CalculatePolyLine();
    return shape;
}

int Position::MoveTrajectoryDS(double ds)
{
    if (!trajectory_)
    {
        return -1;
    }

    trajectory_->SetS(trajectory_->GetS() + ds);

    return UpdateTrajectoryPos();
}

int Position::SetTrajectoryPosByTime(double time)
{
    if (!trajectory_)
    {
        return -1;
    }

    trajectory_->shape_->Evaluate(time, Shape::TrajectoryParamType::TRAJ_PARAM_TYPE_TIME);

    return UpdateTrajectoryPos();
}

double Position::GetTrajectoryS() const
{
    return trajectory_ ? trajectory_->GetS() : 0.0;
}

int Position::SetTrajectoryS(double trajectory_s, bool update)
{
    if (!trajectory_)
    {
        return -1;
    }

    trajectory_->SetS(trajectory_s, update);

    if (update)
    {
        return UpdateTrajectoryPos();
    }

    return 0;
}

int Position::SetTrajectoryT(double trajectory_t, bool update)
{
    t_trajectory_ = trajectory_t;

    if (update)
    {
        if (!trajectory_)
        {
            return -1;
        }

        trajectory_->shape_->Evaluate(GetTrajectoryS(), Shape::TrajectoryParamType::TRAJ_PARAM_TYPE_S);

        UpdateTrajectoryPos();
    }
    return 0;
}

int Position::UpdateTrajectoryPos()
{
    if (!trajectory_)
    {
        return -1;
    }

    double x = trajectory_->shape_->current_val_.x;
    double y = trajectory_->shape_->current_val_.y;
    double z = trajectory_->shape_->current_val_.z;

    // First adjust lateral offset
    if (!NEAR_ZERO(t_trajectory_))
    {
        double p[2] = {0.0, 0.0};

        RotateVec2D(0.0, t_trajectory_, trajectory_->shape_->current_val_.h, p[0], p[1]);
        x += p[0];
        y += p[1];
    }

    int pos_mode = trajectory_->shape_->current_val_.pos_mode;

    // Trajectory position mode is handled a bit different
    if ((pos_mode & PosMode::Z_MASK) == PosMode::Z_ABS)
    {
        // absolute z means that z value has been specified and trajectory is detached from the road surface
        // adjust unset pitch and roll to calculated absolute values (while heading is already calculated)
        if ((pos_mode & PosMode::P_MASK) == 0)
        {
            pos_mode = (pos_mode & ~PosMode::P_MASK) | PosMode::P_ABS;
        }

        if ((pos_mode & PosMode::R_MASK) == 0)
        {
            pos_mode = (pos_mode & ~PosMode::R_MASK) | PosMode::R_ABS;
        }
    }
    else
    {
        // unset or relative z means that trajectory will be related to road surface
        // align unset z, pitch and roll to road surface (while heading is already calculated)
        if ((pos_mode & PosMode::Z_MASK) == 0)
        {
            pos_mode = (pos_mode & ~PosMode::Z_MASK) | PosMode::Z_REL;
            z        = 0.0;
        }

        if ((pos_mode & PosMode::P_MASK) == 0)
        {
            pos_mode = (pos_mode & ~PosMode::P_MASK) | PosMode::P_REL;
        }

        if ((pos_mode & PosMode::R_MASK) == 0)
        {
            pos_mode = (pos_mode & ~PosMode::R_MASK) | PosMode::R_REL;
        }
    }

    pos_mode = (pos_mode & ~PosMode::H_MASK) | PosMode::H_ABS;

    SetInertiaPosMode(x,
                      y,
                      z,
                      trajectory_->shape_->current_val_.h,
                      trajectory_->shape_->current_val_.pitch,
                      trajectory_->shape_->current_val_.r,
                      pos_mode,
                      true);

    return 0;
}

Position::ReturnCode Position::SetRouteS(double route_s)
{
    if (!(GetRoute() && GetRoute()->IsValid()))
    {
        return ReturnCode::ERROR_GENERIC;
    }

    Position::ReturnCode retval = route_->SetPathS(route_s);
    if (retval < ReturnCode::OK && retval != ReturnCode::ERROR_END_OF_ROUTE)
    {
        return retval;
    }

    double offset_dir_neutral = offset_ * SIGN(GetLaneId());
    SetLanePos(route_->GetTrackId(), route_->GetLaneId(), route_->GetTrackS(), offset_dir_neutral);

    if (retval == ReturnCode::ERROR_END_OF_ROUTE)
    {
        LOG_INFO("Reached end of route, reset and continue");
        SetRoute(nullptr);
        status_ |= static_cast<int>(PositionStatusMode::POS_STATUS_END_OF_ROUTE);
        return ReturnCode::ERROR_END_OF_ROUTE;
    }

    return ReturnCode::OK;
}

void Position::EvaluateRelation(bool release)
{
    if (trajectory_ != nullptr)
    {
        // evaluate trajectory layout
        trajectory_->Freeze(FollowingMode::POSITION, 0.0);
        // evaluate position along trajectory based on current s-value
        trajectory_->Evaluate();
        // transfer info from trajectory to parent position container
        UpdateTrajectoryPos();
    }

    if (rel_pos_ == nullptr || GetType() == Position::PositionType::NORMAL || GetType() == Position::PositionType::ROUTE)
    {
        // relation not defined or not relevant for the position type
        return;
    }

    if (GetType() == Position::PositionType::RELATIVE_LANE || GetType() == Position::PositionType::RELATIVE_ROAD)
    {
        Position pos_tmp;
        Route    route_backup;

        pos_tmp.Duplicate(*rel_pos_);  // copy referred entity's route as a starting point

        // Prioritize any own route. Secondly, use a route of referred entity
        if (route_)
        {
            pos_tmp.CopyRoute(*this);
        }
        else if (rel_pos_->route_)
        {
            // instead of deep copy, use actual route of referred object and restore it afterwards
            rel_pos_->route_->CopyTo(route_backup);
            pos_tmp.CopyRoute(*rel_pos_);
        }

        Route* route_tmp = pos_tmp.route_;  // save for later deletion

        if (pos_tmp.route_)
        {
            pos_tmp.CalcRoutePosition();
        }

        pos_tmp.MoveAlongS(relative_.ds,
                           0.0,
                           0.0,
                           false,
                           GetDirectionMode() == DirectionMode::ALONG_LANE ? MoveDirectionMode::LANE_DIRECTION : MoveDirectionMode::ROAD_DIRECTION,
                           true);

        CopyLocation(pos_tmp);

        if (!route_ && rel_pos_->route_)
        {
            rel_pos_->route_->CopyFrom(route_backup);  // restore referred entity's route
        }

        // Find out lane Id
        int    new_lane_id = GetLaneId();
        double new_offset  = GetOffset();
        if (type_ == PositionType::RELATIVE_LANE)
        {
            if (GetTrackId() != ID_UNDEFINED)
            {
                Road* road = GetRoadById(GetTrackId());
                if (road != nullptr)
                {
                    if (GetDirectionMode() == DirectionMode::ALONG_LANE)
                    {
                        // Consider road rule (left hand or right hand traffic)
                        if ((IsAngleForward(rel_pos_->GetHRelative()) &&
                             (rel_pos_->GetLaneId() < 0 && road->GetRule() == Road::RoadRule::RIGHT_HAND_TRAFFIC)) ||
                            (!IsAngleForward(rel_pos_->GetHRelative()) &&
                             (rel_pos_->GetLaneId() > 0 && road->GetRule() == Road::RoadRule::LEFT_HAND_TRAFFIC)))
                        {
                            new_lane_id = GetRelativeLaneId(rel_pos_->GetLaneId(), relative_.dLane);  // along road s axis
                            new_offset  = relative_.offset;
                        }
                        else
                        {
                            new_lane_id = GetRelativeLaneId(rel_pos_->GetLaneId(), -relative_.dLane);  // opposite s axis
                            new_offset  = -relative_.offset;
                        }
                    }
                    else
                    {
                        new_lane_id = GetRelativeLaneId(rel_pos_->GetLaneId(), relative_.dLane);  // do not consider driving direction
                        new_offset  = relative_.offset;
                    }
                }
            }
        }

        // Update road or lane position now as a first step, do orientation later in a second step
        if (GetType() == Position::PositionType::RELATIVE_LANE)
        {
            SetLanePos(pos_tmp.GetTrackId(), new_lane_id, pos_tmp.GetS(), new_offset);
        }
        else
        {
            SetTrackPos(pos_tmp.GetTrackId(), pos_tmp.GetS(), pos_tmp.GetT() + relative_.dt);
        }

        if (route_tmp != nullptr)
        {
            delete route_tmp;
            pos_tmp.SetRoute(nullptr);
        }
    }
    else if (GetType() == PositionType::RELATIVE_OBJECT)
    {
        // consider complete orientation, i.e. including heading, pitch and roll
        double v[3];
        int    z_mode = ((GetMode(Position::PosModeType::INIT) & Position::PosMode::Z_MASK) == Position::PosMode::Z_ABS) ? Position::PosMode::Z_ABS
                                                                                                                         : Position::PosMode::Z_REL;

        RotateVec3d(rel_pos_->GetH(), rel_pos_->GetP(), rel_pos_->GetR(), relative_.dx, relative_.dy, relative_.dz, v[0], v[1], v[2]);
        SetInertiaPosMode(rel_pos_->GetX() + v[0],
                          rel_pos_->GetY() + v[1],
                          (z_mode == Position::PosMode::Z_ABS) ? rel_pos_->GetZ() + v[2] : relative_.dz,
                          ((GetMode(Position::PosModeType::INIT) & Position::PosMode::H_MASK) == Position::PosMode::H_ABS)
                              ? relative_.dh
                              : GetAngleSum(relative_.dh, rel_pos_->GetH()),
                          ((GetMode(Position::PosModeType::INIT) & Position::PosMode::P_MASK) == Position::PosMode::P_ABS)
                              ? relative_.dp
                              : GetAngleSum(relative_.dp, rel_pos_->GetP()),
                          ((GetMode(Position::PosModeType::INIT) & Position::PosMode::R_MASK) == Position::PosMode::R_ABS)
                              ? relative_.dr
                              : GetAngleSum(relative_.dr, rel_pos_->GetR()),
                          z_mode | Position::PosMode::H_ABS | Position::PosMode::P_ABS | Position::PosMode::R_ABS,
                          true);
    }
    else if (GetType() == PositionType::RELATIVE_WORLD)
    {
        int z_mode = ((GetMode(Position::PosModeType::INIT) & Position::PosMode::Z_MASK) == Position::PosMode::Z_ABS) ? Position::PosMode::Z_ABS
                                                                                                                      : Position::PosMode::Z_REL;
        // No relation to road or lane, set both position and orientation
        SetInertiaPosMode(rel_pos_->GetX() + relative_.dx,
                          rel_pos_->GetY() + relative_.dy,
                          (z_mode == Position::PosMode::Z_ABS) ? rel_pos_->GetZ() + relative_.dz : relative_.dz,
                          ((GetMode(Position::PosModeType::INIT) & Position::PosMode::H_MASK) == Position::PosMode::H_ABS)
                              ? relative_.dh
                              : GetAngleSum(relative_.dh, rel_pos_->GetH()),
                          ((GetMode(Position::PosModeType::INIT) & Position::PosMode::P_MASK) == Position::PosMode::P_ABS)
                              ? relative_.dp
                              : GetAngleSum(relative_.dp, rel_pos_->GetP()),
                          ((GetMode(Position::PosModeType::INIT) & Position::PosMode::R_MASK) == Position::PosMode::R_ABS)
                              ? relative_.dr
                              : GetAngleSum(relative_.dr, rel_pos_->GetR()),
                          z_mode | Position::PosMode::H_ABS | Position::PosMode::P_ABS | Position::PosMode::R_ABS,
                          true);
    }

    // Now when road orientation and elevation is known, update the position object accordingly
    if (GetType() == Position::PositionType::RELATIVE_LANE || GetType() == Position::PositionType::RELATIVE_ROAD)
    {
        if ((GetMode(Position::PosModeType::INIT) & Position::PosMode::H_MASK) == Position::PosMode::H_REL ||
            (GetMode(Position::PosModeType::INIT) & Position::PosMode::H_MASK) == 0)  // not set
        {
            if (GetType() == Position::PositionType::RELATIVE_LANE && GetDirectionMode() == Position::DirectionMode::ALONG_LANE)
            {
                // ds -> s is along road, dsLane -> s is along road
                // for dsLane, adjust relative heading to the driving direction of the lane
                SetHeadingRelative(GetAngleSum(relative_.dh, GetDrivingDirectionRelativeRoad() < 0 ? M_PI : 0.0));
            }
            else
            {
                SetHeadingRelative(relative_.dh);
            }
        }
        else
        {
            SetHeading(relative_.dh);
        }

        if ((GetMode(Position::PosModeType::INIT) & Position::PosMode::P_MASK) == Position::PosMode::P_REL ||
            (GetMode(Position::PosModeType::INIT) & Position::PosMode::P_MASK) == 0)  // not set
        {
            SetPitchRelative(relative_.dp);
        }
        else
        {
            SetPitch(relative_.dp);
        }

        if ((GetMode(Position::PosModeType::INIT) & Position::PosMode::R_MASK) == Position::PosMode::R_REL ||
            (GetMode(Position::PosModeType::INIT) & Position::PosMode::R_MASK) == 0)  // not set
        {
            SetRollRelative(relative_.dr);
        }
        else
        {
            SetRoll(relative_.dr);
        }
    }

    EvaluateHPR();

    if (release)
    {
        // disconnect relation to another object
        SetRelativePosition(0, PositionType::NORMAL);
    }
}

int Route::AddWaypointInternal(Position& wp, bool scenario_wp, bool route_found)
{
    if (all_waypoints_.size() == 0)
    {
        // first waypoint, no direction can be calculated yet
        all_waypoints_.push_back(wp);

        if (scenario_wp == false)
        {
            LOG_WARN("Route::AddWaypoint Enforce store first wp as scenario wp");
        }
        scenario_waypoints_.push_back(wp);

        if (route_found == false)
        {
            LOG_WARN("Route::AddWaypoint Enforce store first wp as minimal wp");
        }
        minimal_waypoints_.push_back(wp);
    }
    else
    {
        if (all_waypoints_.size() == 1)
        {
            // now we have the second waypoint and hence we can calculate the direction at first wp
            CalculcateWPDirWrtWP(all_waypoints_[0], wp, false);
            scenario_waypoints_[0].SetRouteWaypointDir(all_waypoints_[0].GetRouteWaypointDir());
            minimal_waypoints_[0].SetRouteWaypointDir(all_waypoints_[0].GetRouteWaypointDir());
        }

        // now we can calculate direction of the new waypoint
        CalculcateWPDirWrtWP(wp, all_waypoints_.back(), true);

        all_waypoints_.push_back(wp);

        if (scenario_wp)
        {
            scenario_waypoints_.push_back(wp);
        }

        if (route_found)  // criteria for adding an OpenSCENARIO waypoint
        {
            minimal_waypoints_.push_back(wp);
        }
        else
        {
            LOG_WARN("Route::AddWaypoint Skip waypoint for scenario routes since path not found");
        }
    }

    LOG_INFO("Added route waypoint {}, {:.2f}: road_id {} lane_id {} s {:.2f} ({})",
             all_waypoints_.size() - 1,
             wp.GetRouteWaypointS(),
             wp.GetTrackId(),
             wp.GetLaneId(),
             wp.GetS(),
             scenario_wp ? "scenario" : "intermediate");

    return 0;
}

int Route::AddWaypoint(Position& position)
{
    int retval = 0;

    if (minimal_waypoints_.size() > 0)
    {
        if (minimal_waypoints_.size() > 1)
        {
            // first avoid consecutive waypoints on the same road
            // keep first waypoint, then last wp for each road
            if ((minimal_waypoints_.size() == 2 && minimal_waypoints_[0].GetTrackId() == minimal_waypoints_[1].GetTrackId()) ||
                position.GetTrackId() == minimal_waypoints_.back().GetTrackId())
            {
                LOG_INFO("Removing previous waypoint for same road {} (at s {:.2f})",
                         minimal_waypoints_.back().GetTrackId(),
                         minimal_waypoints_.back().GetS());

                minimal_waypoints_.pop_back();
                length_ = minimal_waypoints_.back().GetRouteWaypointS();

                if (scenario_waypoints_.size() > 1)
                {
                    scenario_waypoints_.pop_back();
                }
            }
        }

        // Check that there is a valid path from previous waypoint
        std::unique_ptr<RoadPath> path = std::make_unique<RoadPath>(&minimal_waypoints_.back(), &position);
        double                    dist = 0;

        // if first waypoint heading is not set explicitly, then set according to driving direction
        if (minimal_waypoints_.size() == 1 && (minimal_waypoints_[0].GetMode(Position::PosModeType::INIT) & Position::PosMode::H_SET) == 0)
        {
            minimal_waypoints_[0].SetHeading(minimal_waypoints_[0].GetDrivingDirection());
        }
        retval = path->Calculate(dist, false);

        if (retval == 0)
        {
            // Path is found by tracing previous nodes
            RoadPath::PathNode*              previous;
            std::vector<RoadPath::PathNode*> nodes;

            if (path->visited_.size() > 0)
            {
                previous = path->visited_.back()->previous;
                nodes.push_back(path->visited_.back());
                while (previous != nullptr)
                {
                    nodes.push_back(previous);
                    previous = previous->previous;
                }
            }

            if (nodes.size() > 1)
            {
                // Add internal waypoints, one for each road along the path
                double length_mid_acc_ = length_;
                for (unsigned int i = static_cast<unsigned int>(nodes.size() - 1); i >= 1; i--)
                {
                    // Find out lane ID of the connecting road and add the waypoint at 1/3 of the road length
                    Position connected_pos;
                    connected_pos.SetLanePos(nodes[i - 1]->fromRoad->GetId(), nodes[i - 1]->fromLaneId, 0.0, 0.0);
                    connected_pos
                        .MoveAlongS(nodes[i - 1]->fromRoad->GetLength() * 0.33, 0.0, 0.0, false, Position::MoveDirectionMode::ROAD_DIRECTION, false);

                    double mid_dist = 0.0;
                    if (all_waypoints_.back().Distance(&connected_pos,
                                                       CoordinateSystem::CS_ROAD,
                                                       RelativeDistanceType::REL_DIST_LONGITUDINAL,
                                                       mid_dist,
                                                       LARGE_NUMBER) == 0)
                    {
                        length_mid_acc_ += fabs(mid_dist);
                        connected_pos.SetRouteWaypointS(length_mid_acc_);
                        AddWaypointInternal(connected_pos, false, retval == 0);
                    }
                    else
                    {
                        LOG_ERROR_AND_QUIT("Invalid waypoint roadId {}", position.GetTrackId());
                    }
                }
            }

            length_ += fabs(dist);
            position.SetRouteWaypointS(length_);
        }
        else if (retval < 0)
        {
            invalid_route_ = true;
        }
    }
    else
    {
        // First waypoint, make it the current position
        currentPos_ = position;
        currentPos_.SetRouteWaypointS(0.0);
    }

    if (retval >= -1)
    {
        AddWaypointInternal(position, true, retval == 0);
    }
    else
    {
        LOG_ERROR("Route::AddWaypoint Failed to add waypoint {}: {}, {}, {:.2f}",
                  minimal_waypoints_.size() - 1,
                  position.GetTrackId(),
                  position.GetLaneId(),
                  position.GetS());
    }

    return 0;
}

int Route::CalculcateWPDirWrtWP(Position& wp, const Position& wp_ref, bool successor)
{
    const Road& road0 = *Position::GetOpenDrive()->GetRoadById(wp_ref.GetTrackId());
    const Road& road1 = *Position::GetOpenDrive()->GetRoadById(wp.GetTrackId());

    if (road0.GetId() == road1.GetId())
    {
        // same road, compare values to find out order
        if ((successor && wp.GetS() > wp_ref.GetS()) || (!successor && wp.GetS() < wp_ref.GetS()))
        {
            // new waypoint is after the previous one
            wp.SetRouteWaypointDir(1);
        }
        else
        {
            // new waypoint is before the previous one
            wp.SetRouteWaypointDir(-1);
        }
    }
    else
    {
        if (road1.IsPredecessor(&road0))
        {
            if (successor)
            {
                // route comes from start of the road
                wp.SetRouteWaypointDir(1);
            }
            else
            {
                // route comes from end of the road
                wp.SetRouteWaypointDir(-1);
            }
        }
        else if (road1.IsSuccessor(&road0))
        {
            if (successor)
            {
                // route comes from end of the road
                wp.SetRouteWaypointDir(-1);
            }
            else
            {
                // route comes from end of the road
                wp.SetRouteWaypointDir(1);
            }
        }
        else
        {
            LOG_ERROR("Invalid waypoint (roadId {}), can't find direction wrt previous wp (rid {})", road1.GetId(), road0.GetId());
        }
    }
    return 0;
}

int Route::ReplaceMinimalWaypoints(std::initializer_list<Position> wps)
{
    if (wps.size() < 2)
    {
        return -1;
    }

    minimal_waypoints_.clear();
    minimal_waypoints_.assign(wps);

    CalculcateWPDirWrtWP(minimal_waypoints_[0], minimal_waypoints_[1], false);

    double    route_s       = 0.0;
    Road*     road_current  = Position::GetOpenDrive()->GetRoadById(minimal_waypoints_[0].GetTrackId());
    Road*     road_previous = nullptr;
    Position* wp_current    = &minimal_waypoints_[0];
    Position* wp_previous   = nullptr;

    for (unsigned int i = 0; i < minimal_waypoints_.size(); i++)
    {
        if (i == 0)
        {
            wp_current->SetRouteWaypointS(0.0);
        }
        else
        {
            wp_previous   = wp_current;
            wp_current    = &minimal_waypoints_[i];
            road_previous = road_current;
            road_current  = Position::GetOpenDrive()->GetRoadById(wp_current->GetTrackId());

            CalculcateWPDirWrtWP(*wp_current, *wp_previous, true);

            // calculate s contribution from previous road, after previous waypoint
            if (wp_previous->GetRouteWaypointDir() == -1)
            {
                route_s += wp_previous->GetS();
            }
            else
            {
                route_s += road_previous->GetLength() - wp_previous->GetS();
            }

            // calculate s contribution from current road, up to current waypoint
            if (wp_current->GetRouteWaypointDir() == -1)
            {
                route_s += road_current->GetLength() - wp_current->GetS();
            }
            else
            {
                route_s += wp_current->GetS();
            }

            wp_current->SetRouteWaypointS(route_s);
        }
    }

    return 0;
}

void Route::CheckValid()
{
    if (invalid_route_)
    {
        LOG_WARN("Warning: Route {} is not valid, will be ignored for the default controller.", getName());
        minimal_waypoints_.clear();
    }
}

Position::ReturnCode Route::SetTrackS(id_t trackId, double s, bool update_state)
{
    // Loop over waypoints - look for current track ID and sum the distance (route s) up to current position
    struct
    {
        idx_t                wp_index;
        double               dist_to_wp;
        double               dist_along_route;
        Position::ReturnCode retval;
        double               s;
    } info_for_closest_wp = {IDX_UNDEFINED, LARGE_NUMBER, 0.0, Position::ReturnCode::ERROR_NOT_ON_ROUTE, 0.0};

    if (minimal_waypoints_.size() == 0)
    {
        path_s_       = 0.0;
        waypoint_idx_ = IDX_UNDEFINED;
        currentPos_.SetTrackPos(ID_UNDEFINED, 0.0, 0.0);

        return Position::ReturnCode::ERROR_END_OF_ROUTE;
    }

    for (unsigned int i = 0; i < minimal_waypoints_.size(); i++)
    {
        if (minimal_waypoints_[i].GetTrackId() == trackId)
        {
            const Position& wp = minimal_waypoints_[i];
            Position        set_pos(trackId, s, 0.0);
            double          distance_to_waypoint = LARGE_NUMBER;
            wp.Distance(&set_pos, CoordinateSystem::CS_ENTITY, RelativeDistanceType::REL_DIST_EUCLIDIAN, distance_to_waypoint);

            if (fabs(distance_to_waypoint) > info_for_closest_wp.dist_to_wp - SMALL_NUMBER)
            {
                // this waypoint is further away, skip it
                continue;
            }

            int wp_dir = minimal_waypoints_[i].GetRouteWaypointDir();

            info_for_closest_wp.s          = s;
            info_for_closest_wp.wp_index   = i;
            info_for_closest_wp.dist_to_wp = fabs(distance_to_waypoint);

            if (wp_dir > 0)
            {
                info_for_closest_wp.dist_along_route = wp.GetRouteWaypointS() + s - wp.GetS();
            }
            else
            {
                info_for_closest_wp.dist_along_route = wp.GetRouteWaypointS() + wp.GetS() - s;
            }

            // passed first or last wp?
            info_for_closest_wp.retval = Position::ReturnCode::OK;
            bool out_of_bounds         = false;
            if (info_for_closest_wp.wp_index == 0)
            {
                if ((wp_dir > 0 && s < wp.GetS()) || (wp_dir < 0 && s > wp.GetS()))
                {
                    // reached the beginning of the route
                    info_for_closest_wp.s = wp.GetS();
                    if (all_waypoints_[0].GetTrackId() == trackId)
                    {
                        // reached the beginning of the route
                        out_of_bounds = true;
                    }
                }
            }
            else if (info_for_closest_wp.wp_index == minimal_waypoints_.size() - 1)
            {
                if ((wp_dir > 0 && s > wp.GetS()) || (wp_dir < 0 && s < wp.GetS()))
                {
                    info_for_closest_wp.s = minimal_waypoints_[i].GetS();
                    if (all_waypoints_.back().GetTrackId() == trackId)
                    {
                        // reached the end of the route
                        out_of_bounds = true;
                    }
                }
            }

            if (out_of_bounds)
            {
                if (!OnRoute())
                {
                    info_for_closest_wp.retval = Position::ReturnCode::ERROR_NOT_ON_ROUTE;
                }
                else
                {
                    info_for_closest_wp.retval = Position::ReturnCode::ERROR_END_OF_ROUTE;
                }
            }
        }
    }

    if (info_for_closest_wp.wp_index != IDX_UNDEFINED)
    {
        path_s_        = CLAMP(info_for_closest_wp.dist_along_route, 0.0, GetLength());
        double local_s = info_for_closest_wp.s;
        waypoint_idx_  = info_for_closest_wp.wp_index;

        currentPos_.SetLanePos(GetWaypoint(waypoint_idx_)->GetTrackId(), GetWaypoint(waypoint_idx_)->GetLaneId(), local_s, 0.0);

        if (info_for_closest_wp.retval == Position::ReturnCode::ERROR_END_OF_ROUTE ||
            info_for_closest_wp.retval == Position::ReturnCode::ERROR_NOT_ON_ROUTE)
        {
            waypoint_idx_ = IDX_UNDEFINED;

            if (update_state)
            {
                if (OnRoute() && info_for_closest_wp.retval == Position::ReturnCode::ERROR_END_OF_ROUTE)
                {
                    LOG_INFO("{}{} moved out of route at roadId={}, s={:.2f} (SetTrackS())",
                             getObjName().empty() ? "Position " : "Entity ",
                             getObjName().empty() ? "" : getObjName().c_str(),
                             trackId,
                             s);
                }

                on_route_ = false;
            }
        }
        else if (update_state)
        {
            if (!OnRoute())
            {
                LOG_INFO("{}{} on route at roadId={}, s={:.2f}",
                         getObjName().empty() ? "Position " : "Entity ",
                         getObjName().empty() ? "" : getObjName(),
                         trackId,
                         s);
            }
            on_route_ = true;
        }
    }
    else
    {
        // Failed to map current position to the current route
        waypoint_idx_ = IDX_UNDEFINED;
        if (update_state)
        {
            if (on_route_)
            {
                LOG_INFO("{}{} moved away from route at roadId={}, s={:.2f}",
                         getObjName().empty() ? "Position " : "Entity ",
                         getObjName().empty() ? "" : getObjName().c_str(),
                         trackId,
                         s);
            }
            on_route_ = false;
        }
    }

    return info_for_closest_wp.retval;
}

Position::ReturnCode Route::MovePathDS(double ds, double* remaining_dist, bool update_state)
{
    if (minimal_waypoints_.size() == 0)
    {
        return Position::ReturnCode::ERROR_GENERIC;
    }

    // Consider route direction
    const Position* wp = GetWaypoint();
    if (wp == nullptr)
    {
        LOG_ERROR("MovePathDS: failed to get current waypoint");
        return Position::ReturnCode::ERROR_GENERIC;
    }
    ds *= wp->GetRouteWaypointDir();
    // printf("moving along path by ds = %.2f (route dir %d), from road %d s %.2f\n", ds, GetWaypoint()->GetRouteWaypointDir(),
    // currentPos_.GetTrackId(), currentPos_.GetS());

    return SetPathS(GetPathS() + ds, remaining_dist, update_state);
}

Position::ReturnCode Route::SetPathS(double s, double* remaining_dist, bool update_state)
{
    // Loop over waypoints - until reaching s meters
    double               local_s = 0.0;
    Position::ReturnCode retval  = Position::ReturnCode::OK;

    if (s > GetLength() || s < 0.0)
    {
        if (remaining_dist)
        {
            *remaining_dist = s < 0.0 ? -s : s - GetLength();
        }

        retval = Position::ReturnCode::ERROR_END_OF_ROUTE;

        if (update_state)
        {
            const Position* wp = GetWaypoint(waypoint_idx_);
            if (wp != nullptr)
            {
                LOG_INFO("{}{} moved out of route at roadId={}, s={:.2f} (SetPathS())",
                         getObjName().empty() ? "Position " : "Entity ",
                         getObjName().empty() ? "" : getObjName(),
                         wp->GetTrackId(),
                         local_s);
            }
            else
            {
                LOG_INFO("{}{} moved out of route (no valid waypoint) (SetPathS())",
                         getObjName().empty() ? "Position " : "Entity ",
                         getObjName().empty() ? "" : getObjName());
            }
            on_route_ = false;
        }

        if (!OnRoute())
        {
            return retval;
        }
    }

    if (minimal_waypoints_.size() == 0)
    {
        path_s_       = 0.0;
        waypoint_idx_ = IDX_UNDEFINED;
        LOG_ERROR("SetPathS called on route with no waypoints");
        return Position::ReturnCode::ERROR_GENERIC;
    }

    const Position* wp = nullptr;
    unsigned int    i  = 0;

    while (i < minimal_waypoints_.size() && s > minimal_waypoints_[i].GetRouteWaypointS() - SMALL_NUMBER)
    {
        i++;
    }

    if (i > 0)
    {
        i--;  // snap to waypoint before current s-value
    }

    // Found waypoint
    wp = &minimal_waypoints_[i];
    if (wp != nullptr)
    {
        int wp_dir = wp->GetRouteWaypointDir();
        if (wp_dir == 0)
        {
            LOG_ERROR("Unexpected lack of connection in route at waypoint {}", i);
            return Position::ReturnCode::ERROR_GENERIC;
        }
        const Road* road = Position::GetOpenDrive()->GetRoadById(wp->GetTrackId());
        waypoint_idx_    = i;

        // position is along the route between waypoint i and i + 1, find out on which road
        double ds = s - wp->GetRouteWaypointS();

        // check if delta s reaches beyond the road of wp(i)
        if ((waypoint_idx_ < minimal_waypoints_.size() - 1 &&
             (wp->GetRouteWaypointDir() == 1 && wp->GetS() + ds > road->GetLength() + SMALL_NUMBER)) ||
            (wp->GetRouteWaypointDir() == -1 && wp->GetS() < ds + SMALL_NUMBER))
        {
            // move to next road
            const Position& next_wp   = minimal_waypoints_[waypoint_idx_ + 1];
            const Road*     next_road = Position::GetOpenDrive()->GetRoadById(next_wp.GetTrackId());
            local_s                   = wp->GetRouteWaypointDir() < 0 ? ds - wp->GetS() : wp->GetS() + ds - road->GetLength();
            if (next_wp.GetRouteWaypointDir() < 0)
            {
                // reverse direction
                local_s = next_road->GetLength() - local_s;
            }
            road = next_road;
            currentPos_.SetLanePos(next_road->GetId(), next_wp.GetLaneId(), local_s, 0.0);
        }
        else
        {
            if (wp->GetRouteWaypointDir() == 1)
            {
                local_s = wp->GetS() + ds;
            }
            else
            {
                local_s = wp->GetS() - ds;
            }
            currentPos_.SetLanePos(road->GetId(), wp->GetLaneId(), local_s, 0.0);
        }

        if (local_s < -SMALL_NUMBER || local_s > road->GetLength() + SMALL_NUMBER)
        {
            LOG_ERROR("Unexpected: local_s {} out of range [0:{}] for wp {} road_id {}", local_s, road->GetLength(), i, road->GetId());
        }

        if (!OnRoute())
        {
            if (update_state)
            {
                LOG_INFO("{}{}on route at roadId={}, s={:.2f}",
                         getObjName().empty() ? "Position " : "Entity ",
                         getObjName().empty() ? "" : getObjName(),
                         GetWaypoint(waypoint_idx_)->GetTrackId(),
                         local_s);
                on_route_ = true;
            }
        }

        return retval;
    }

    return Position::ReturnCode::ERROR_GENERIC;  // not expected
}

const Position* Route::GetWaypoint(idx_t index) const
{
    if (index == IDX_UNDEFINED)  // Get current
    {
        index = waypoint_idx_;
    }

    if (minimal_waypoints_.size() == 0 || index == IDX_UNDEFINED || index >= minimal_waypoints_.size())
    {
        LOG_ERROR("Waypoint index {} out of range ({})", index, minimal_waypoints_.size());
        return 0;
    }

    return &minimal_waypoints_[index];
}

Road* Route::GetRoadAtOtherEndOfIncomingRoad(Junction* junction, Road* incoming_road) const
{
    if (junction == nullptr || incoming_road == nullptr)
    {
        return nullptr;
    }

    for (auto& wp : minimal_waypoints_)
    {
        OpenDrive* odr  = Position::GetOpenDrive();
        Road*      road = odr->GetRoadById(wp.GetTrackId());

        if (road == nullptr)
        {
            continue;
        }
        Junction* junction_tmp = odr->GetJunctionById(road->GetJunction());
        if (junction_tmp != nullptr && junction_tmp == junction)
        {
            // found a connecting road, look for incoming road
            for (auto& connection : junction->GetConnections())
            {
                if (connection->GetIncomingRoad() == incoming_road)
                {
                    if (connection->GetConnectingRoad() == road)
                    {
                        // found connecting road as waypoint, now look for road at other end
                        RoadLink* link = road->GetLink(LinkType::SUCCESSOR);
                        if (link->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_ROAD && link->GetElementId() != incoming_road->GetId())
                        {
                            // found road at other end as successor
                            return odr->GetRoadById(link->GetElementId());
                        }

                        link = road->GetLink(LinkType::PREDECESSOR);
                        if (link->GetElementType() == RoadLink::ElementType::ELEMENT_TYPE_ROAD && link->GetElementId() != incoming_road->GetId())
                        {
                            // found road at other end as predecessor
                            return odr->GetRoadById(link->GetElementId());
                        }
                    }
                }
            }
        }
    }

    return nullptr;
}

Road* Route::GetRoadAtOtherEndOfConnectingRoad(Road* incoming_road) const
{
    Road*     connecting_road = Position::GetOpenDrive()->GetRoadById(GetTrackId());
    Junction* junction        = Position::GetOpenDrive()->GetJunctionById(connecting_road->GetJunction());

    if (junction == nullptr)
    {
        LOG_ERROR("Unexpected: Road {} not a connecting road", connecting_road->GetId());
        return 0;
    }

    return junction->GetRoadAtOtherEndOfConnectingRoad(connecting_road, incoming_road);
}

void Route::setName(const std::string& name)
{
    this->name_ = name;
}

std::string Route::getName() const
{
    return name_;
}

RMTrajectory::~RMTrajectory()
{
    if (shape_ != nullptr)
    {
        delete shape_;
    }
}

void RMTrajectory::Freeze(FollowingMode following_mode, double current_speed, Position* ref_pos)
{
    if (shape_->type_ == Shape::ShapeType::POLYLINE)
    {
        PolyLineShape* pline = static_cast<PolyLineShape*>(shape_);

        double speed = current_speed;

        for (size_t i = 0; i < pline->vertex_.size(); i++)
        {
            Position* pos = pline->vertex_[i].pos_;
            pos->EvaluateRelation(true);
        }

        pline->following_mode_ = following_mode;
        pline->initial_speed_  = speed;

        pline->CalculatePolyLine();
    }
    else if (shape_->type_ == Shape::ShapeType::CLOTHOID)
    {
        ClothoidShape* clothoid = static_cast<ClothoidShape*>(shape_);

        clothoid->pos_.EvaluateRelation(true);

        clothoid->spiral_.SetX(clothoid->pos_.GetX());
        clothoid->spiral_.SetY(clothoid->pos_.GetY());
        clothoid->spiral_.SetHdg(clothoid->pos_.GetH());

        clothoid->CalculatePolyLine();
    }
    else if (shape_->type_ == Shape::ShapeType::CLOTHOID_SPLINE)
    {
        ClothoidSplineShape* clothoid_spline = static_cast<ClothoidSplineShape*>(shape_);

        clothoid_spline->Freeze(ref_pos);
        clothoid_spline->CalculatePolyLine();
    }
    else
    {
        NurbsShape* nurbs = static_cast<NurbsShape*>(shape_);

        nurbs->CalculatePolyLine();
    }
}

double RMTrajectory::GetTime() const
{
    return shape_ ? shape_->current_val_.time : 0.0;
}

double RMTrajectory::GetSpeed() const
{
    return shape_ ? shape_->current_val_.speed : 0.0;
}

int RMTrajectory::GetPosMode() const
{
    return shape_ ? shape_->current_val_.pos_mode : 0;
}

double RMTrajectory::GetS() const
{
    return shape_ ? shape_->current_val_.s : 0.0;
}

void RMTrajectory::SetS(double s, bool evaluate)
{
    if (evaluate)
    {
        shape_->Evaluate(s, Shape::TRAJ_PARAM_TYPE_S);
    }
    else
    {
        shape_->current_val_.s = s;
    }
}

double RMTrajectory::GetStartTime()
{
    return shape_->GetStartTime();
}

double RMTrajectory::GetDuration()
{
    return shape_->GetDuration();
}

double RMTrajectory::GetHTrue() const
{
    return shape_ ? shape_->current_val_.h_true : 0.0;
}

bool RMTrajectory::IsHSetExplicitly()
{
    return shape_->IsHSetExplicitly();
}

double RMTrajectory::GetH() const
{
    return shape_ ? shape_->current_val_.h : 0.0;
}

void RMTrajectory::Evaluate()
{
    shape_->Evaluate();
}

RMTrajectory* RMTrajectory::Copy()
{
    RMTrajectory* traj = new RMTrajectory();
    traj->shape_       = shape_->Copy();

    return traj;
}

int Shape::FindClosestPoint(double xin, double yin, TrajVertex& pos, idx_t& index, idx_t startAtIndex)
{
    if (pline_.vertex_.size() > 0)
    {
        return pline_.FindClosestPoint(xin, yin, pos, index, startAtIndex);
    }

    return -1;
}
