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

#include "ScenarioReader.hpp"
#include "CommonMini.hpp"
#include "OSCParameterDistribution.hpp"
#include "ControllerSloppyDriver.hpp"
#include "ControllerInteractive.hpp"
#include "ControllerFollowGhost.hpp"
#include "ControllerFollowRoute.hpp"
#ifdef _USE_SUMO
#include "ControllerSumo.hpp"
#endif  // _USE_SUMO
#include "ControllerExternal.hpp"
#include "ControllerRel2Abs.hpp"
#include "ControllerACC.hpp"
#include "ControllerNaturalDriver.hpp"
#include "ControllerALKS.hpp"
#include "ControllerUDPDriver.hpp"
#include "ControllerECE_ALKS_RefDriver.hpp"
#include "ControllerALKS_R157SM.hpp"
#include "ControllerLooming.hpp"
#include "ControllerOffroadFollower.hpp"
#include "ControllerHID.hpp"
#include "ControllerFollowReference.hpp"
#include "ControllerFollowRoad.hpp"

#include <cstdlib>

#if __has_include(<filesystem>)
#include <filesystem>
namespace fs = std::filesystem;
#elif __has_include(<experimental/filesystem>)
#include <experimental/filesystem>
namespace fs = std::experimental::filesystem;
#else
#error "Missing <filesystem> header"
#endif

using namespace scenarioengine;

namespace scenarioengine
{
    static ControllerPool controllerPoolStatic;
    ControllerPool        ScenarioReader::controllerPool_ = controllerPoolStatic;

    Parameters ScenarioReader::parameters;
    Parameters ScenarioReader::variables;
}  // namespace scenarioengine

typedef struct
{
    std::string                    element_name;
    StoryBoardElement::ElementType type;
    TrigByState::CondElementState  state;
    StoryBoardElement             *element;
    TrigByState                   *condition;
} StoryBoardElementTriggerInfo;

static std::vector<StoryBoardElementTriggerInfo> storyboard_element_triggers;

ScenarioReader::ScenarioReader(Entities *entities, Catalogs *catalogs, OSCEnvironment *environment, bool disable_controllers)
    : entities_(entities),
      catalogs_(catalogs),
      scenarioEngine_(nullptr),
      environment_(environment),
      disable_controllers_(disable_controllers),
      story_board_(nullptr),
      has_lightstate_action_(false)
{
    parameters.Clear();
}

ScenarioReader::~ScenarioReader()
{
    for (size_t i = 0; i < controller_.size(); i++)
    {
        delete controller_[i];
    }
    controller_.clear();
    parameters.Clear();
    variables.Clear();
}

void ScenarioReader::LoadControllers()
{
    // Register all internal controllers. The user may register custom ones as well before reading the scenario.
    RegisterController(CONTROLLER_SLOPPY_DRIVER_TYPE_NAME, InstantiateControllerSloppyDriver);
    RegisterController(CONTROLLER_INTERACTIVE_TYPE_NAME, InstantiateControllerInteractive);
    RegisterController(CONTROLLER_FOLLOW_GHOST_TYPE_NAME, InstantiateControllerFollowGhost);
    RegisterController(CONTROLLER_FOLLOW_ROUTE_TYPE_NAME, InstantiateControllerFollowRoute);
#ifdef _USE_SUMO
    RegisterController(CONTROLLER_SUMO_TYPE_NAME, InstantiateControllerSumo);
#endif
    RegisterController(CONTROLLER_EXTERNAL_TYPE_NAME, InstantiateControllerExternal);
    RegisterController(CONTROLLER_REL2ABS_TYPE_NAME, InstantiateControllerRel2Abs);
    RegisterController(CONTROLLER_ACC_TYPE_NAME, InstantiateControllerACC);
    RegisterController(CONTROLLER_NATURAL_DRIVER_TYPE_NAME, InstantiateNaturalDriver);
    RegisterController(CONTROLLER_ALKS_TYPE_NAME, InstantiateControllerALKS);
    RegisterController(CONTROLLER_UDP_DRIVER_TYPE_NAME, InstantiateControllerUDPDriver);
    RegisterController(CONTROLLER_ECE_ALKS_REF_DRIVER_TYPE_NAME, InstantiateControllerECE_ALKS_REF_DRIVER);
    RegisterController(CONTROLLER_ALKS_R157SM_TYPE_NAME, InstantiateControllerALKS_R157SM);
    RegisterController(CONTROLLER_LOOMING_TYPE_NAME, InstantiateControllerLooming);
    RegisterController(CONTROLLER_OFFROAD_FOLLOWER_TYPE_NAME, InstantiateControllerOffroadFollower);
    RegisterController(CONTROLLER_HID_TYPE_NAME, InstantiateControllerHID);
    RegisterController(CONTROLLER_FOLLOW_REFERENCE_TYPE_NAME, InstantiateControllerFollowReference);
    RegisterController(CONTROLLER_FOLLOW_ROAD_TYPE_NAME, InstantiateControllerFollowRoad);
}

void ScenarioReader::UnloadControllers()
{
    ScenarioReader::controllerPool_.Clear();
}

int ScenarioReader::RemoveController(Controller *controller)
{
    for (size_t i = 0; i < controller_.size(); i++)
    {
        if (controller_[i] == controller)
        {
            delete controller;
            controller_.erase(controller_.begin() + static_cast<int>(i));
            return 0;
        }
    }

    return -1;
}

const char *scenarioengine::ScenarioReader::GetOSCString()
{
    if (osc_string_.empty())
    {
        std::ostringstream oss;
        doc_.save(oss);
        osc_string_ = oss.str();
    }

    return osc_string_.c_str();
}

int ScenarioReader::loadOSCFile(const char *path)
{
    pugi::xml_parse_result result = doc_.load_file(path);
    if (!result)
    {
        LOG_WARN("{} at offset (character position): {}", result.description(), result.offset);
        return -1;
    }

    osc_root_ = doc_.child("OpenSCENARIO");
    if (!osc_root_)
    {
        // Another try
        osc_root_ = doc_.child("OpenScenario");
    }

    if (!osc_root_)
    {
        throw std::runtime_error("Couldn't find OpenSCENARIO or OpenScenario element - check XML!");
    }

    // Apply parameter values from distributions
    OSCParameterDistribution &dist = OSCParameterDistribution::Inst();
    if (dist.GetNumPermutations() > 0)
    {
        if (doc_)
        {
            if (dist.GetNumPermutations() > 0)
            {
                if (doc_.child("OpenSCENARIO") && doc_.child("OpenSCENARIO").child("ParameterDeclarations"))
                {
                    LOG_INFO("Parameter permutation {}/{}", dist.GetIndex() + 1, dist.GetNumPermutations());

                    for (unsigned int i = 0; i < dist.GetNumParameters(); i++)
                    {
                        pugi::xml_node node = doc_.child("OpenSCENARIO").child("ParameterDeclarations").child("ParameterDeclaration");
                        for (; node; node = node.next_sibling())
                        {
                            std::string param_name = node.attribute("name").value();
                            if (dist.GetParamName(i) == param_name)
                            {
                                node.attribute("value").set_value(dist.GetParamValue(i).c_str());
                                LOG_INFO("   {}: {}", dist.GetParamName(i), dist.GetParamValue(i));
                                break;
                            }
                        }
                        if (!node)
                        {
                            LOG_ERROR("Distribution parameter {} not found in {}", dist.GetParamName(i), path);
                            return -1;
                        }
                    }
                }
            }
        }
    }

    oscFilename_ = path;

    return 0;
}

int ScenarioReader::loadOSCMem(const pugi::xml_document &xml_doc)
{
    LOG_INFO("Loading XML document from memory");

    doc_.reset(xml_doc);

    osc_root_ = doc_.child("OpenSCENARIO");
    if (!osc_root_)
    {
        // Another try
        osc_root_ = doc_.child("OpenScenario");
    }

    if (!osc_root_)
    {
        throw std::runtime_error("Couldn't find OpenSCENARIO or OpenScenario element - check XML!");
    }

    oscFilename_ = "inline";

    return 0;
}

int ScenarioReader::RegisterCatalogDirectory(pugi::xml_node catalogDirChild)
{
    if (strcmp(catalogDirChild.name(), "Directory"))
    {
        // Additional subdirectory level. Expect Directory next.
        if (catalogDirChild.child("Directory") == NULL)
        {
            LOG_WARN("Catalog {} sub element Directory not found - skipping", catalogDirChild.name());
            return -1;
        }

        catalogDirChild = catalogDirChild.child("Directory");
    }

    std::string dirname = parameters.ReadAttribute(catalogDirChild, "path", true);

    if (dirname == "")
    {
        LOG_WARN("Catalog {} missing filename - ignoring", catalogDirChild.name());
        return -1;
    }

    if (FileNameExtOf(dirname) == ".xosc")
    {
        // In case the reference is an actual catalog file, load it now
        // Separate directory and name
        Catalogs::CatalogDirEntry entry = {CatalogType::CATALOG_UNDEFINED, DirNameOf(dirname)};
        catalogs_->catalog_dirs_.push_back(entry);
        if (LoadCatalog(FileNameWithoutExtOf(dirname)) == 0)
        {
            LOG_INFO("Catalog {} loaded", dirname);
        }
    }
    else
    {
        catalogs_->RegisterCatalogDirectory(catalogDirChild.parent().name(), dirname);
    }

    return 0;
}

int ScenarioReader::parseOSCHeader()
{
    pugi::xml_node hdr_node = osc_root_.child("FileHeader");

    versionMajor_ = strtoi(hdr_node.attribute("revMajor").value());
    versionMinor_ = strtoi(hdr_node.attribute("revMinor").value());
    description_  = hdr_node.attribute("description").value();

    return 0;
}

Object *ScenarioReader::ResolveObjectReference(std::string name)
{
    Object *object = entities_->GetObjectByName(name);

    if (object == 0)
    {
        throw std::runtime_error(std::string("Failed to find object: ") + name);
    }

    return object;
}

Catalog *ScenarioReader::LoadCatalog(std::string name)
{
    Catalog *catalog;

    // Check if already loaded
    if ((catalog = catalogs_->FindCatalogByName(name)) != 0)
    {
        // Catalog already loaded
        return catalog;
    }

    // Not found, try to locate it in one the registered catalog directories
    pugi::xml_document     catalog_doc;
    pugi::xml_parse_result result;
    bool                   found = false;

    std::vector<std::string> dirs;
    for (const auto &dir_entry : catalogs_->catalog_dirs_)
    {
        dirs.emplace_back(dir_entry.dir_name_);
        dirs.emplace_back(DirNameOf(SE_Env::Inst().GetOSCFilePath()) + "/" + dir_entry.dir_name_);
        dirs.emplace_back(DirNameOf(SE_Env::Inst().GetEXEFilePath()) + "/../resources/xosc/Catalogs/" + LastDirOfFolderPath(dir_entry.dir_name_));
    }

    std::string file_path = LocateFile(name + ".xosc", {dirs}, "OpenSCENARIO catalog file", found);

    if (!found)
    {
        LOG_ERROR_AND_QUIT("Couldn't locate OpenSCENARIO file {}", FileNameOf(name));
    }
    else if (!catalog_doc.load_file(file_path.c_str()))
    {
        LOG_ERROR_AND_QUIT("Couldn't load catalog file: " + name + ". " + result.description());
    }

    pugi::xml_node osc_node_ = catalog_doc.child("OpenSCENARIO");
    if (!osc_node_)
    {
        osc_node_ = catalog_doc.child("OpenScenario");
        if (!osc_node_)
        {
            throw std::runtime_error("Couldn't find Catalog OpenSCENARIO or OpenScenario element - check XML!");
        }
    }
    pugi::xml_node catalog_node = osc_node_.child("Catalog");

    catalog        = new Catalog();
    catalog->name_ = name;

    for (pugi::xml_node entry_n = catalog_node.first_child(); entry_n; entry_n = entry_n.next_sibling())
    {
        std::string entry_name = parameters.ReadAttribute(entry_n, "name");

        pugi::xml_document root;
        root.append_copy(entry_n);

        catalog->AddEntry(new Entry(entry_name, std::move(root)));
    }

    // Get type by inspecting first entry
    if (catalog->entry_.size() > 0)
    {
        catalog->type_ = catalog->entry_[0]->type_;
    }
    else
    {
        LOG_WARN("Warning: Catalog {} seems to be empty!", catalog->name_);
    }

    catalogs_->AddCatalog(catalog);

    return catalog;
}

void ScenarioReader::parseRoadNetwork(RoadNetwork &roadNetwork)
{
    pugi::xml_node roadNetworkNode = osc_root_.child("RoadNetwork");

    for (pugi::xml_node roadNetworkChild = roadNetworkNode.first_child(); roadNetworkChild; roadNetworkChild = roadNetworkChild.next_sibling())
    {
        std::string roadNetworkChildName(roadNetworkChild.name());

        if (roadNetworkChildName == "LogicFile")
        {
            parseOSCFile(roadNetwork.logicFile, roadNetworkChild);
        }
        else if (roadNetworkChildName == "SceneGraphFile")
        {
            parseOSCFile(roadNetwork.sceneGraphFile, roadNetworkChild);
        }
    }
}

void ScenarioReader::parseTrafficSignalControllers()
{
    pugi::xml_node traffic_signals = osc_root_.child("RoadNetwork").child("TrafficSignals");
    if (!traffic_signals)
    {
        return;
    }

    roadmanager::OpenDrive *odr = roadmanager::Position::GetOpenDrive();
    if (odr == nullptr)
    {
        LOG_ERROR_AND_QUIT("TrafficSignals requires an OpenDRIVE road network");
        return;
    }

    auto parse_indication = [](pugi::xml_node node)
    {
        TrafficSignalController::Indication indication;
        pugi::xml_node                      ref = node.child("SignalIndicationReference");
        if (ref)
        {
            indication.reference = true;
            indication.name      = parameters.ReadAttribute(ref, "name");
        }
        else
        {
            pugi::xml_node inline_indication = node.child("SignalIndication");
            if (!inline_indication)
            {
                LOG_ERROR_AND_QUIT("Traffic signal state must contain SignalIndication or SignalIndicationReference");
                return indication;
            }
            for (pugi::xml_node bulb : inline_indication.children("ActiveBulb"))
            {
                TrafficSignalController::ActiveBulb active_bulb;
                active_bulb.index      = bulb.attribute("index").as_uint();
                active_bulb.duty_cycle = bulb.attribute("dutyCycle").as_double(1.0);
                active_bulb.frequency  = bulb.attribute("frequency").as_double(0.0);
                indication.active_bulbs.push_back(active_bulb);
            }
        }
        return indication;
    };

    for (pugi::xml_node controller_node : traffic_signals.children("TrafficSignalController"))
    {
        std::string              name           = parameters.ReadAttribute(controller_node, "name");
        roadmanager::Controller *odr_controller = nullptr;
        for (unsigned int i = 0; i < odr->GetNumberOfControllers(); ++i)
        {
            roadmanager::Controller *candidate = odr->GetControllerByIdx(i);
            if (candidate != nullptr && candidate->GetName() == name)
            {
                odr_controller = candidate;
                break;
            }
        }
        if (odr_controller == nullptr)
        {
            LOG_ERROR_AND_QUIT("Traffic signal controller '{}' is not defined in OpenDRIVE", name);
            continue;
        }

        auto controller = std::make_unique<TrafficSignalController>(name);
        for (unsigned int i = 0; i < odr_controller->GetNumberOfControls(); ++i)
        {
            roadmanager::Control      *control       = odr_controller->GetControl(i);
            roadmanager::TrafficLight *traffic_light = nullptr;
            for (roadmanager::Signal *signal : odr->GetDynamicSignals())
            {
                if (signal != nullptr && signal->GetId() == control->signalId_)
                {
                    traffic_light = dynamic_cast<roadmanager::TrafficLight *>(signal);
                    break;
                }
            }
            if (traffic_light == nullptr)
            {
                LOG_ERROR_AND_QUIT("OpenDRIVE controller '{}' references missing traffic light {}", name, control->signalId_);
                continue;
            }
            controller->AddSignal(control->signalId_, traffic_light);
        }

        for (pugi::xml_node phase_node : controller_node.children("Phase"))
        {
            TrafficSignalController::Phase phase;
            phase.name     = parameters.ReadAttribute(phase_node, "name");
            phase.duration = strtod(parameters.ReadAttribute(phase_node, "duration"));

            pugi::xml_node group_state = phase_node.child("TrafficSignalGroupState");
            if (group_state)
            {
                phase.has_group_state = true;
                phase.group_state     = parse_indication(group_state);
            }
            for (pugi::xml_node signal_state : phase_node.children("TrafficSignalState"))
            {
                int signal_id = strtoi(parameters.ReadAttribute(signal_state, "trafficSignalId"));
                phase.signal_states.emplace(signal_id, parse_indication(signal_state));
            }
            controller->AddPhase(std::move(phase));
        }

        if (controller->SetPhase(controller_node.child("Phase").attribute("name").value()))
        {
            traffic_signal_controllers_.push_back(std::move(controller));
        }
    }
}

void ScenarioReader::UpdateTrafficSignalControllers(double dt)
{
    for (const auto &controller : traffic_signal_controllers_)
    {
        controller->Step(dt);
    }
}

TrafficSignalController *ScenarioReader::GetTrafficSignalController(const std::string &name) const
{
    auto controller = std::find_if(traffic_signal_controllers_.begin(),
                                   traffic_signal_controllers_.end(),
                                   [&name](const std::unique_ptr<TrafficSignalController> &entry) { return entry->GetName() == name; });
    return controller == traffic_signal_controllers_.end() ? nullptr : controller->get();
}

void ScenarioReader::ParseOSCProperties(OSCProperties &properties, pugi::xml_node &xml_node)
{
    pugi::xml_node properties_node = xml_node.child("Properties");
    if (properties_node != NULL)
    {
        for (pugi::xml_node propertiesChild = properties_node.first_child(); propertiesChild; propertiesChild = propertiesChild.next_sibling())
        {
            if (!strcmp(propertiesChild.name(), "File"))
            {
                properties.file_.filepath_ = parameters.ReadAttribute(propertiesChild, "filepath");
            }
            else if (!strcmp(propertiesChild.name(), "Property"))
            {
                OSCProperties::Property property;
                property.name_  = parameters.ReadAttribute(propertiesChild, "name");
                property.value_ = parameters.ReadAttribute(propertiesChild, "value");
                properties.property_.push_back(property);
            }
            else
            {
                LOG_ERROR("Unexpected property element: {}", propertiesChild.name());
            }
        }
    }
}

Vehicle *ScenarioReader::createRandomOSCVehicle(std::string name)
{
    Vehicle *vehicle = new Vehicle();

    vehicle->name_     = name;
    vehicle->category_ = Vehicle::Category::CAR;
    vehicle->model_id_ = -1;

    // Set some default bounding box just to avoid division-by-zero-problems
    vehicle->boundingbox_                     = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    vehicle->boundingbox_.dimensions_.length_ = 4.0;
    vehicle->boundingbox_.dimensions_.width_  = 2.0;
    vehicle->boundingbox_.dimensions_.height_ = 1.2;

    return vehicle;
}

roadmanager::CoordinateSystem ScenarioReader::ParseCoordinateSystem(pugi::xml_node node, roadmanager::CoordinateSystem defaultValue) const
{
    roadmanager::CoordinateSystem cs = defaultValue;

    std::string str   = parameters.ReadAttribute(node, "coordinateSystem");
    int         major = GetVersionMajor();
    int         minor = GetVersionMinor();
    if (!str.empty())
    {
        if (major == 1 && minor == 0)
        {
            LOG_INFO("coordinateSystem introduced in v1.1. Reading it anyway.");
        }

        if (str == "entity")
        {
            cs = roadmanager::CoordinateSystem::CS_ENTITY;
        }
        else if (str == "lane")
        {
            cs = roadmanager::CoordinateSystem::CS_LANE;
        }
        else if (str == "road")
        {
            cs = roadmanager::CoordinateSystem::CS_ROAD;
        }
        else if (str == "trajectory")
        {
            cs = roadmanager::CoordinateSystem::CS_TRAJECTORY;
        }
        else if (str == "world")
        {
            if (major == 1 && minor < 3)
            {
                LOG_INFO("coordinateSystem 'world' introduced in v1.3. Reading it anyway");
            }
            cs = roadmanager::CoordinateSystem::CS_WORLD;
        }
        else
        {
            LOG_ERROR_AND_QUIT("Unexpected coordinateSytem: {}", str);
        }
    }

    return cs;
}

roadmanager::RelativeDistanceType ScenarioReader::ParseRelativeDistanceType(pugi::xml_node node, roadmanager::RelativeDistanceType defaultValue) const
{
    roadmanager::RelativeDistanceType rdt = defaultValue;

    std::string str = parameters.ReadAttribute(node, "relativeDistanceType");
    if (!str.empty())
    {
        if (str == "lateral")
        {
            rdt = roadmanager::RelativeDistanceType::REL_DIST_LATERAL;
        }
        else if (str == "longitudinal")
        {
            rdt = roadmanager::RelativeDistanceType::REL_DIST_LONGITUDINAL;
        }
        else if (str == "cartesianDistance")
        {
            if (GetVersionMajor() == 1 && GetVersionMinor() == 1)
            {
                LOG_INFO("relativeDistanceType::cartesianDistance depricated in v1.1. Reading it anyway.");
            }

            rdt = roadmanager::RelativeDistanceType::REL_DIST_CARTESIAN;
        }
        else if (str == "euclidianDistance")
        {
            if (GetVersionMajor() == 1 && GetVersionMinor() == 0)
            {
                LOG_INFO("relativeDistanceType::euclidianDistance introduced in v1.1. Reading it anyway.");
            }

            rdt = roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN;
        }
        else
        {
            LOG_ERROR_AND_QUIT("Unexcpected relativeDistanceType: {}", str);
        }
    }

    return rdt;
}

void ScenarioReader::ParseOSCBoundingBox(OSCBoundingBox &boundingbox, pugi::xml_node &xml_node)
{
    pugi::xml_node boundingbox_node = xml_node.child("BoundingBox");
    if (boundingbox_node != NULL)
    {
        for (pugi::xml_node boundingboxChild = boundingbox_node.first_child(); boundingboxChild; boundingboxChild = boundingboxChild.next_sibling())
        {
            std::string boundingboxChildName(boundingboxChild.name());
            if (boundingboxChildName == "Center")
            {
                boundingbox.center_.x_ = std::stof(parameters.ReadAttribute(boundingboxChild, "x"));
                boundingbox.center_.y_ = std::stof(parameters.ReadAttribute(boundingboxChild, "y"));
                boundingbox.center_.z_ = std::stof(parameters.ReadAttribute(boundingboxChild, "z"));
            }
            else if (boundingboxChildName == "Dimensions")
            {
                boundingbox.dimensions_.width_  = std::stof(parameters.ReadAttribute(boundingboxChild, "width"));
                boundingbox.dimensions_.length_ = std::stof(parameters.ReadAttribute(boundingboxChild, "length"));
                boundingbox.dimensions_.height_ = std::stof(parameters.ReadAttribute(boundingboxChild, "height"));
            }
            else
            {
                LOG_ERROR("Not valid boudingbox attribute name:{}", boundingboxChildName);
            }
        }
    }
    else
    {
        // Fill empty values to indicate missing bounding box
        boundingbox.center_.x_          = 0;
        boundingbox.center_.y_          = 0;
        boundingbox.center_.z_          = 0;
        boundingbox.dimensions_.length_ = 0;
        boundingbox.dimensions_.width_  = 0;
        boundingbox.dimensions_.height_ = 0;
    }
}

Vehicle *ScenarioReader::parseOSCVehicle(pugi::xml_node vehicleNode)
{
    if (vehicleNode == 0)
    {
        return 0;
    }

    Vehicle *vehicle = new Vehicle();

    // First check for parameter declaration
    pugi::xml_node paramDecl = vehicleNode.child("ParameterDeclarations");

    parameters.CreateRestorePoint();
    parameters.addParameterDeclarations(paramDecl);

    vehicle->typeName_ = parameters.ReadAttribute(vehicleNode, "name");
    ParseOSCProperties(vehicle->properties_, vehicleNode);

    // Parse 2D shape outline
    Parse2DShapeOutline(static_cast<Object *>(vehicle));

    OSCBoundingBox boundingbox = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    ParseOSCBoundingBox(boundingbox, vehicleNode);
    vehicle->boundingbox_ = boundingbox;

    std::string scaleModeStr = vehicle->properties_.GetValueStr("scaleMode");
    if (!scaleModeStr.empty())
    {
        if (scaleModeStr == "BBToModel")
        {
            vehicle->scaleMode_ = EntityScaleMode::BB_TO_MODEL;
        }
        else if (scaleModeStr == "ModelToBB")
        {
            vehicle->scaleMode_ = EntityScaleMode::MODEL_TO_BB;
        }
        else if (scaleModeStr == "None")
        {
            vehicle->scaleMode_ = EntityScaleMode::NONE;
        }
        else
        {
            delete vehicle;
            LOG_ERROR_AND_QUIT("Unrecognized entity scale mode: {}", scaleModeStr);
            return {};  // This will never be reached, but just to make cppcheck happy
        }
    }

    // Parse Performance element
    pugi::xml_node performance_node = vehicleNode.child("Performance");
    if (performance_node != NULL)
    {
        if (!(performance_node.attribute("maxSpeed").empty()))
        {
            vehicle->SetMaxSpeed(strtod(parameters.ReadAttribute(performance_node, "maxSpeed")));
        }
        else
        {
            LOG_WARN("Info: Missing mandatory Performance maxSpeed for {}, applying default {:.2f}", vehicle->GetTypeName(), vehicle->GetMaxSpeed());
        }

        if (!(performance_node.attribute("maxAcceleration").empty()))
        {
            vehicle->SetMaxAcceleration(strtod(parameters.ReadAttribute(performance_node, "maxAcceleration")));
        }
        else
        {
            LOG_WARN("Info: Missing mandatory Performance maxAcceleration for {}, applying default {:.2f}",
                     vehicle->GetTypeName(),
                     vehicle->GetMaxAcceleration());
        }

        if (!(performance_node.attribute("maxDeceleration").empty()))
        {
            vehicle->SetMaxDeceleration(strtod(parameters.ReadAttribute(performance_node, "maxDeceleration")));
        }
        else
        {
            LOG_WARN("Info: Missing mandatory Performance maxDeceleration for {}, applying default {:.2f}",
                     vehicle->GetTypeName(),
                     vehicle->GetMaxDeceleration());
        }
    }
    else
    {
        LOG_WARN("Info: Missing mandatory Performance element for {}, applying defaults maxspeed {:.2f} maxacc {:.2f} maxdec {:.2f}",
                 vehicle->GetTypeName(),
                 vehicle->GetMaxSpeed(),
                 vehicle->GetMaxAcceleration(),
                 vehicle->GetMaxDeceleration());
    }

    pugi::xml_node axles = vehicleNode.child("Axles");
    if (axles != NULL)
    {
        for (pugi::xml_node axle_node = axles.first_child(); axle_node; axle_node = axle_node.next_sibling())
        {
            std::string    axle_name(axle_node.name());
            Vehicle::Axle *axle = nullptr;

            if (axle_name == "FrontAxle")
            {
                axle = &vehicle->front_axle_;
            }
            else if (axle_name == "RearAxle")
            {
                axle = &vehicle->rear_axle_;
            }

            if (axle != nullptr)
            {
                axle->maxSteering   = std::stof(parameters.ReadAttribute(axle_node, "maxSteering"));
                axle->positionX     = std::stof(parameters.ReadAttribute(axle_node, "positionX"));
                axle->positionZ     = std::stof(parameters.ReadAttribute(axle_node, "positionZ"));
                axle->trackWidth    = std::stof(parameters.ReadAttribute(axle_node, "trackWidth"));
                axle->wheelDiameter = std::stof(parameters.ReadAttribute(axle_node, "wheelDiameter"));
            }
        }

        // if rear axle is not at x=0, then use that offset for shifting 3D model along x-axis
        if (!NEAR_NUMBERS(vehicle->rear_axle_.positionX, 0))
        {
            LOG_INFO("Non zero vehicle rear axle x offset: {:.2f} found for {}. Shift 3D model and adjust axles and bounding box accordingly.",
                     -vehicle->rear_axle_.positionX,
                     vehicle->GetTypeName());
            vehicle->model3d_x_offset_ = -vehicle->rear_axle_.positionX;
            vehicle->boundingbox_.center_.x_ -= vehicle->rear_axle_.positionX;
            vehicle->front_axle_.positionX -= vehicle->rear_axle_.positionX;
            vehicle->rear_axle_.positionX = 0.0;
        }
    }

    vehicle->SetCategory(parameters.ReadAttribute(vehicleNode, "vehicleCategory"));

    if (parameters.ReadAttribute(vehicleNode, "role").empty())
    {
        vehicle->SetRole("none");
    }
    else if (!parameters.ReadAttribute(vehicleNode, "role").empty())
    {
        vehicle->SetRole(parameters.ReadAttribute(vehicleNode, "role"));
    }

    // Prioritize specified 3D models via model3d attribute or filepath property
    pugi::xml_attribute model3d_attr = vehicleNode.attribute("model3d");

    if (model3d_attr)
    {
        if (!std::strlen(model3d_attr.value()) == 0)
        {
            // model3d attribute specified and its value is and not ""
            vehicle->SetModel3DFullPath(parameters.ReadAttribute(vehicleNode, "model3d"));
        }
    }
    else if (vehicle->properties_.file_.filepath_ != "")
    {
        vehicle->SetModel3DFullPath(vehicle->properties_.file_.filepath_, "model3d");
    }
    else
    {
        // No 3D model attribute present. Apply model file based on Category
        if (vehicle->category_ == Vehicle::Category::BICYCLE)
        {
            vehicle->SetModel3DFullPath("cyclist.osgb", DirNameOf(SE_Env::Inst().GetOSCFilePath()) + "/../models");
        }
        else if (vehicle->category_ == Vehicle::Category::MOTORBIKE)
        {
            vehicle->SetModel3DFullPath("mc.osgb", DirNameOf(SE_Env::Inst().GetOSCFilePath()) + "/../models");
        }
        else if (vehicle->category_ == Vehicle::Category::TRAILER)
        {
            vehicle->SetModel3DFullPath("car_trailer.osgb", DirNameOf(SE_Env::Inst().GetOSCFilePath()) + "/../models");
        }
        else
        {
            // magic numbers: If first vehicle make it white, else red
            vehicle->SetModel3DFullPath(entities_->object_pool_.size() == 0 ? "car_white.osgb" : "car_red.osgb",
                                        DirNameOf(SE_Env::Inst().GetOSCFilePath()) + "/../models");
        }
        LOG_INFO("Assigned 3D model {} to vehicle {}", vehicle->GetModel3DFullPath(), vehicle->GetTypeName());
    }

    std::string modelIdStr = vehicle->properties_.GetValueStr("model_id");
    if (!modelIdStr.empty())
    {
        vehicle->model_id_ = strtoi(modelIdStr);
        if (SE_Env::Inst().GetOptions().IsOptionArgumentSet("record"))
        {
            CheckModelId(vehicle);
        }
    }

    auto source_references = vehicle->properties_.GetAllValuesStr("source_reference");
    if (!source_references.empty())
    {
        vehicle->SetSourceReference(source_references);
    }

    std::string color = vehicle->properties_.GetValueStr("color");
    if (!color.empty())
    {
        if (color[0] != '#' || color.size() != 7)
        {
            LOG_ERROR("Property: color format invalid, shall be #RRGGBB, skipping");
        }
        else
        {
            vehicle->SetColor(color);
        }
    }

    std::string refpoint_x_offset = vehicle->properties_.GetValueStr("refpoint_x_offset");
    if (!refpoint_x_offset.empty())
    {
        vehicle->SetRefpointXOffset(strtod(refpoint_x_offset));
        vehicle->boundingbox_.center_.x_ -= vehicle->GetRefpointXOffset();
    }

    // Trailer related elements
    pugi::xml_node trailer_hitch_node = vehicleNode.child("TrailerHitch");
    if (!trailer_hitch_node.empty())
    {
        vehicle->trailer_hitch_      = new Vehicle::TrailerHitch();
        vehicle->trailer_hitch_->dx_ = strtod(parameters.ReadAttribute(trailer_hitch_node, "dx"));
    }

    pugi::xml_node trailer_coupler_node = vehicleNode.child("TrailerCoupler");
    if (!trailer_coupler_node.empty())
    {
        vehicle->trailer_coupler_      = new Vehicle::TrailerCoupler();
        vehicle->trailer_coupler_->dx_ = strtod(parameters.ReadAttribute(trailer_coupler_node, "dx"));
    }

    pugi::xml_node trailer_node = vehicleNode.child("Trailer");
    if (!trailer_node.empty())
    {
        Vehicle *trailer = nullptr;

        for (pugi::xml_node trailer_child_node = trailer_node.first_child(); trailer_child_node && trailer == nullptr;
             trailer_child_node                = trailer_child_node.next_sibling())
        {
            if (!trailer_child_node.empty())
            {
                std::string trailer_child_node_name(trailer_child_node.name());
                Object     *object = nullptr;

                if (trailer_child_node_name == "TrailerRef" || trailer_child_node_name == "EntityRef")  // support legacy EntityRef
                {
                    if (!trailer_child_node.attribute("entityRef").empty())
                    {
                        std::string obj_str = parameters.ReadAttribute(trailer_child_node, "entityRef");
                        if (!obj_str.empty())
                        {
                            object = ResolveObjectReference(obj_str);
                            if (object == nullptr)
                            {
                                LOG_ERROR_AND_QUIT("Error: Trailer {} not found", parameters.ReadAttribute(trailer_node, "entityRef"));
                            }
                            else if (object->type_ != Object::Type::VEHICLE)
                            {
                                LOG_ERROR_AND_QUIT("Error: Trailer {} is not of Vehicle type", parameters.ReadAttribute(trailer_node, "entityRef"));
                            }
                            trailer = static_cast<Vehicle *>(object);
                        }
                    }
                }
                else if (trailer_child_node_name == "Trailer")
                {
                    pugi::xml_node trailer_trailer_chile_node = trailer_child_node.first_child();
                    std::string    trailer_trailer_child_node_name(trailer_trailer_chile_node.name());

                    if (trailer_trailer_child_node_name == "CatalogReference")
                    {
                        Entry *entry = ResolveCatalogReference(trailer_trailer_chile_node);

                        if (entry != nullptr)
                        {
                            if (entry->type_ == CatalogType::CATALOG_VEHICLE)
                            {
                                // Make a new instance from catalog entry
                                trailer = parseOSCVehicle(entry->GetNode());
                            }
                            else
                            {
                                LOG_ERROR("Unexpected catalog type {} for trailer", entry->GetTypeAsStr());
                            }
                        }
                    }
                    else if (trailer_trailer_child_node_name == "Vehicle")
                    {
                        trailer = parseOSCVehicle(trailer_trailer_chile_node);
                    }
                    else
                    {
                        LOG_ERROR("Unexpected Trailer/Trailer child element {}", trailer_trailer_child_node_name);
                    }
                }
                else
                {
                    LOG_ERROR("Unexpected Trailer child element {}", trailer_child_node_name);
                }

                if (trailer != nullptr)
                {
                    if (trailer->trailer_coupler_ == nullptr)
                    {
                        delete trailer;
                        LOG_ERROR_AND_QUIT("Error: Trailer vehicle {} has no coupler", vehicle->GetName());
                    }
                    else
                    {
                        vehicle->ConnectTrailer(trailer);
                    }
                }
            }
        }
    }

    parameters.RestoreParameterDeclarations();

    return vehicle;
}

int ScenarioReader::Parse2DShapeOutline(Object *obj)
{
    std::string point_str = obj->properties_.GetValueStr("outline");

    if (point_str.empty())
    {
        return 1;  // return 1 to indicate no outline defined
    }

    std::stringstream ss(point_str);
    std::string       pair;

    // 1. Split by semicolon to get each "x,y" pair
    while (std::getline(ss, pair, ';'))
    {
        std::stringstream pairStream(pair);
        std::string       x_str, y_str;

        // 2. Split each pair by comma to get x and y
        if (std::getline(pairStream, x_str, ',') && std::getline(pairStream, y_str))
        {
            obj->outline_2d_.push_back({std::stod(x_str), std::stod(y_str)});
        }
    }

    if (obj->outline_2d_.size() < 3)
    {
        LOG_ERROR("Expect at least 3 shape outline points, got {}", obj->outline_2d_.size());
        obj->outline_2d_.clear();
        return -1;  // unexpected
    }

    return 0;
}

Pedestrian *ScenarioReader::parseOSCPedestrian(pugi::xml_node pedestrianNode)
{
    Pedestrian *pedestrian = new Pedestrian();

    if (pedestrianNode == 0)
    {
        return 0;
    }

    // First check for parameter declaration
    pugi::xml_node paramDecl = pedestrianNode.child("ParameterDeclarations");

    parameters.CreateRestorePoint();
    parameters.addParameterDeclarations(paramDecl);

    pedestrian->typeName_ = parameters.ReadAttribute(pedestrianNode, "name");
    pedestrian->SetCategory(parameters.ReadAttribute(pedestrianNode, "pedestrianCategory"));
    pedestrian->mass_ = strtod(parameters.ReadAttribute(pedestrianNode, "mass"));

    // Parse BoundingBox
    OSCBoundingBox boundingbox = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    ParseOSCBoundingBox(boundingbox, pedestrianNode);
    pedestrian->boundingbox_ = boundingbox;

    if (parameters.ReadAttribute(pedestrianNode, "role").empty())
    {
        pedestrian->SetRole("none");
    }
    else if (!parameters.ReadAttribute(pedestrianNode, "role").empty())
    {
        pedestrian->SetRole(parameters.ReadAttribute(pedestrianNode, "role"));
    }

    // Set default model_id, will be overwritten if that property is defined
    if (pedestrian->category_ == Pedestrian::Category::ANIMAL)
    {
        pedestrian->SetModel3DFullPath("moose_cc0.osgb");
    }
    else
    {
        pedestrian->SetModel3DFullPath("walkman.osgb");
    }

    ParseOSCProperties(pedestrian->properties_, pedestrianNode);

    // Parse 2D shape outline
    Parse2DShapeOutline(static_cast<Object *>(pedestrian));

    // Overwrite default values if 3D model specified
    if (!pedestrianNode.attribute("model3d").empty())
    {
        pedestrian->SetModel3DFullPath(parameters.ReadAttribute(pedestrianNode, "model3d"));
    }
    else if (pedestrian->properties_.file_.filepath_ != "")
    {
        pedestrian->SetModel3DFullPath(pedestrian->properties_.file_.filepath_);
    }

    std::string modelIdStr = pedestrian->properties_.GetValueStr("model_id");
    if (!modelIdStr.empty())
    {
        pedestrian->model_id_ = strtoi(modelIdStr);
        if (SE_Env::Inst().GetOptions().IsOptionArgumentSet("record"))
        {
            CheckModelId(pedestrian);
        }
    }

    std::string scaleModeStr = pedestrian->properties_.GetValueStr("scaleMode");
    if (!scaleModeStr.empty())
    {
        if (scaleModeStr == "BBToModel")
        {
            pedestrian->scaleMode_ = EntityScaleMode::BB_TO_MODEL;
        }
        else if (scaleModeStr == "ModelToBB")
        {
            pedestrian->scaleMode_ = EntityScaleMode::MODEL_TO_BB;
        }
        else if (scaleModeStr == "None")
        {
            pedestrian->scaleMode_ = EntityScaleMode::NONE;
        }
        else
        {
            LOG_ERROR_AND_QUIT("Unrecognized entity scale mode: {}", scaleModeStr);
        }
    }

    auto source_references = pedestrian->properties_.GetAllValuesStr("source_reference");
    if (!source_references.empty())
    {
        pedestrian->SetSourceReference(source_references);
    }

    std::string color = pedestrian->properties_.GetValueStr("color");
    if (!color.empty())
    {
        if (color[0] != '#' || color.size() != 7)
        {
            LOG_ERROR("Property: color format invalid, shall be #RRGGBB, skipping");
        }
        else
        {
            pedestrian->SetColor(color);
        }
    }

    parameters.RestoreParameterDeclarations();

    return pedestrian;
}

MiscObject *ScenarioReader::parseOSCMiscObject(pugi::xml_node miscObjectNode)
{
    MiscObject *miscObject = new MiscObject();

    if (miscObjectNode == 0)
    {
        return 0;
    }

    // First check for parameter declaration
    pugi::xml_node paramDecl = miscObjectNode.child("ParameterDeclarations");

    parameters.CreateRestorePoint();
    parameters.addParameterDeclarations(paramDecl);

    miscObject->typeName_ = parameters.ReadAttribute(miscObjectNode, "name");
    miscObject->SetCategory(parameters.ReadAttribute(miscObjectNode, "miscObjectCategory"));
    miscObject->mass_ = strtod(parameters.ReadAttribute(miscObjectNode, "mass"));

    // Parse BoundingBox
    OSCBoundingBox boundingbox = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    ParseOSCBoundingBox(boundingbox, miscObjectNode);
    miscObject->boundingbox_ = boundingbox;

    ParseOSCProperties(miscObject->properties_, miscObjectNode);

    // Parse 2D shape outline
    Parse2DShapeOutline(static_cast<Object *>(miscObject));

    // Overwrite default values if 3D model specified
    if (!miscObjectNode.attribute("model3d").empty())
    {
        miscObject->SetModel3DFullPath(parameters.ReadAttribute(miscObjectNode, "model3d"));
    }
    else if (miscObject->properties_.file_.filepath_ != "")
    {
        miscObject->SetModel3DFullPath(miscObject->properties_.file_.filepath_);
    }

    std::string modelIdStr = miscObject->properties_.GetValueStr("model_id");
    if (!modelIdStr.empty())
    {
        miscObject->model_id_ = strtoi(modelIdStr);
        if (SE_Env::Inst().GetOptions().IsOptionArgumentSet("record"))
        {
            CheckModelId(miscObject);
        }
    }

    std::string scaleModeStr = miscObject->properties_.GetValueStr("scaleMode");
    if (!scaleModeStr.empty())
    {
        if (scaleModeStr == "BBToModel")
        {
            miscObject->scaleMode_ = EntityScaleMode::BB_TO_MODEL;
        }
        else if (scaleModeStr == "ModelToBB")
        {
            miscObject->scaleMode_ = EntityScaleMode::MODEL_TO_BB;
        }
        else if (scaleModeStr == "None")
        {
            miscObject->scaleMode_ = EntityScaleMode::NONE;
        }
        else
        {
            LOG_ERROR_AND_QUIT("Unrecognized entity scale mode: {}", scaleModeStr);
        }
    }

    auto source_references = miscObject->properties_.GetAllValuesStr("source_reference");
    if (!source_references.empty())
    {
        miscObject->SetSourceReference(source_references);
    }

    std::string color = miscObject->properties_.GetValueStr("color");
    if (!color.empty())
    {
        if (color[0] != '#' || color.size() != 7)
        {
            LOG_ERROR("Property: color format invalid, shall be #RRGGBB, skipping");
        }
        else
        {
            miscObject->SetColor(color);
        }
    }

    parameters.RestoreParameterDeclarations();

    return miscObject;
}

Controller *ScenarioReader::parseOSCObjectController(pugi::xml_node controllerNode)
{
    std::string   name       = parameters.ReadAttribute(controllerNode, "name");
    Controller   *controller = 0;
    OSCProperties properties;

    // First check for parameter declaration
    pugi::xml_node paramDecl = controllerNode.child("ParameterDeclarations");

    parameters.CreateRestorePoint();
    parameters.addParameterDeclarations(paramDecl);

    // Then read any properties
    ParseOSCProperties(properties, controllerNode);
    std::string filename = properties.file_.filepath_;

    if (controllerNode == 0)
    {
        LOG_WARN("Warning: Empty controller node");
    }

    if (!properties.file_.filepath_.empty())
    {
        // Localize file
        if (!fs::exists(filename))
        {
            // Then assume relative path to scenario directory - which perhaps should be the expected location
            std::string filename2 = CombineDirectoryPathAndFilepath(DirNameOf(oscFilename_), filename);

            if (!fs::exists(filename2))
            {
                // Give up
                LOG_ERROR("Failed to localize controller file {}, also tried {}", filename, filename2);
            }
            else
            {
                // Update file path
                properties.file_.filepath_ = filename2;
            }
        }
    }

    // Find controller type among registered ones
    std::string ctrlType = properties.GetValueStr("esminiController");
    if (ctrlType.empty())
    {
        LOG_WARN("Missing esminiController property, using controller name: {}", name);
        ctrlType = name;
    }

    ControllerPool::ControllerEntry *ctrl_entry = ScenarioReader::controllerPool_.GetControllerByType(ctrlType);
    if (ctrl_entry)
    {
        Controller::InitArgs args;
        args.name            = name;
        args.type            = ctrlType;
        args.scenario_engine = scenarioEngine_;
        args.parameters      = &parameters;
        args.properties      = &properties;
        controller           = ctrl_entry->instantiateFunction(&args);
    }
    else
    {
        LOG_ERROR("Unsupported controller type: {}. Falling back to default controller", ctrlType);
        controller = 0;
    }

    parameters.RestoreParameterDeclarations();

    return controller;
}

roadmanager::Route *ScenarioReader::parseOSCRoute(pugi::xml_node routeNode)
{
    roadmanager::Route *route = new roadmanager::Route;

    route->setName(parameters.ReadAttribute(routeNode, "name"));

    parameters.CreateRestorePoint();

    // Closed attribute not supported by roadmanager yet
    // std::string closed_str = parameters.ReadAttribute(routeNode, "closed");
    // bool        closed     = false;
    // (void)closed;
    // if (closed_str == "true" || closed_str == "1")
    // {
    //     closed = true;
    // }

    for (pugi::xml_node routeChild = routeNode.first_child(); routeChild; routeChild = routeChild.next_sibling())
    {
        std::string routeChildName(routeChild.name());

        if (routeChildName == "ParameterDeclarations")
        {
            parameters.addParameterDeclarations(routeChild);
        }
        else if (routeChildName == "Waypoint")
        {
            roadmanager::Position::RouteStrategy rs            = roadmanager::Position::RouteStrategy::SHORTEST;
            std::string                          routeStrategy = routeChild.attribute("routeStrategy").value();
            if (routeStrategy == "leastIntersections")
            {
                rs = roadmanager::Position::RouteStrategy::MIN_INTERSECTIONS;
            }
            else if (routeStrategy == "fastest")
            {
                rs = roadmanager::Position::RouteStrategy::FASTEST;
            }

            OSCPosition *pos = parseOSCPosition(routeChild.first_child());
            if (pos != nullptr)
            {
                roadmanager::Position *p = pos->GetRMPos();
                p->SetRouteStrategy(rs);
                route->AddWaypoint(*p);
                delete pos;
            }
            else
            {
                LOG_ERROR("Failed to parse waypoint position");
            }
        }
    }
    route->CheckValid();

    parameters.RestoreParameterDeclarations();

    return route;
}

roadmanager::RMTrajectory *ScenarioReader::parseTrajectoryRef(pugi::xml_node trajNode)
{
    roadmanager::RMTrajectory *traj = 0;

    pugi::xml_node refChild = trajNode.first_child();

    if (!strcmp(refChild.name(), "Trajectory"))
    {
        // Parse inline trajectory
        traj = parseTrajectory(refChild);
    }
    else if (!strcmp(refChild.name(), "CatalogReference"))
    {
        // Find route in catalog
        Entry *entry = ResolveCatalogReference(refChild);

        if (entry == 0)
        {
            throw std::runtime_error("Failed to resolve catalog reference");
        }

        if (entry->type_ == CatalogType::CATALOG_TRAJECTORY)
        {
            // Make a new instance from catalog entry
            traj = parseTrajectory(entry->GetNode());
        }
        else
        {
            LOG_ERROR("Catalog entry of type {} expected - found {}", Entry::GetTypeAsStr_(CatalogType::CATALOG_ROUTE), entry->GetTypeAsStr());
            throw std::runtime_error("Failed to resolve catalog reference");
        }
    }
    else
    {
        LOG_ERROR("Missing TrajectoryRef child element (Trajectory or CatalogReference expected)");
        throw std::runtime_error("Missing TrajectoryRef child element (Trajectory or CatalogReference expected)");
    }

    return traj;
}

void ScenarioReader::parseCatalogs()
{
    pugi::xml_node catalogsNode = osc_root_.child("CatalogLocations");

    for (pugi::xml_node catalogsChild = catalogsNode.first_child(); catalogsChild; catalogsChild = catalogsChild.next_sibling())
    {
        RegisterCatalogDirectory(catalogsChild);
    }
}

void ScenarioReader::parseOSCFile(OSCFile &file, pugi::xml_node fileNode)
{
    file.filepath = parameters.ReadAttribute(fileNode, "filepath");
}

roadmanager::RMTrajectory *ScenarioReader::parseTrajectory(pugi::xml_node node)
{
    roadmanager::RMTrajectory *traj  = new roadmanager::RMTrajectory;
    roadmanager::Shape        *shape = 0;

    parameters.CreateRestorePoint();

    traj->name_   = parameters.ReadAttribute(node, "name");
    traj->closed_ = parameters.ReadAttribute(node, "closed") == "true" ? true : false;

    for (pugi::xml_node childNode = node.first_child(); childNode; childNode = childNode.next_sibling())
    {
        std::string childNodeName(childNode.name());

        if (childNodeName == "ParameterDeclarations")
        {
            parameters.addParameterDeclarations(childNode);
        }
        else if (childNodeName == "Shape")
        {
            pugi::xml_node shapeNode = childNode.first_child();
            if (!shapeNode)
            {
                throw std::runtime_error("Missing Trajectory Shape");
            }

            std::string shapeType = shapeNode.name();
            if (shapeType == "Polyline")
            {
                roadmanager::PolyLineShape *pline = new roadmanager::PolyLineShape();
                for (pugi::xml_node vertexNode = shapeNode.first_child(); vertexNode; vertexNode = vertexNode.next_sibling())
                {
                    pugi::xml_node posNode = vertexNode.child("Position");

                    if (!posNode)
                    {
                        throw std::runtime_error("Missing Trajectory/Polyline/Vertex/Position node");
                    }
                    std::unique_ptr<OSCPosition> pos    = std::unique_ptr<OSCPosition>(parseOSCPosition(posNode));
                    roadmanager::Position       *rm_pos = pos->GetRMPos();
                    double                       time   = strtod(parameters.ReadAttribute(vertexNode, "time"));
                    pline->AddVertex(rm_pos, time);
                }
                pline->FinalizeVertices();
                shape = pline;
            }
            else if (shapeType == "Clothoid")
            {
                pugi::xml_node               posNode = shapeNode.child("Position");
                std::unique_ptr<OSCPosition> pos     = std::unique_ptr<OSCPosition>{parseOSCPosition(posNode)};

                double curvature = strtod(parameters.ReadAttribute(shapeNode, "curvature"));

                double curvaturePrime = 0.0;
                if (!shapeNode.attribute("curvaturePrime").empty())
                {
                    // curvaturePrime introduced in OSC v1.1
                    curvaturePrime = strtod(parameters.ReadAttribute(shapeNode, "curvaturePrime"));
                }
                else if (!shapeNode.attribute("curvatureDot").empty())
                {
                    // curvatureDot depricated in OSC v1.1
                    curvaturePrime = strtod(parameters.ReadAttribute(shapeNode, "curvatureDot"));
                }

                double length    = strtod(parameters.ReadAttribute(shapeNode, "length"));
                double startTime = strtod(parameters.ReadAttribute(shapeNode, "startTime"));
                double stopTime  = strtod(parameters.ReadAttribute(shapeNode, "stopTime"));

                LOG_INFO("Adding clothoid(x={:.2f} y={:.2f} h={:.2f} curv={:.2f} curvDot={:.2f} len={:.2f} startTime={:.2f} stopTime={:.2f})",
                         pos->GetRMPos()->GetX(),
                         pos->GetRMPos()->GetY(),
                         pos->GetRMPos()->GetH(),
                         curvature,
                         curvaturePrime,
                         length,
                         startTime,
                         stopTime);

                roadmanager::ClothoidShape *clothoid =
                    new roadmanager::ClothoidShape(*pos->GetRMPos(), curvature, curvaturePrime, length, startTime, stopTime);

                shape = clothoid;
            }
            else if (shapeType == "ClothoidSpline")
            {
                roadmanager::ClothoidSplineShape *clothoidspline = new roadmanager::ClothoidSplineShape();

                clothoidspline->SetEndTime(shapeNode.attribute("timeEnd").empty() ? 0.0 : strtod(parameters.ReadAttribute(shapeNode, "timeEnd")));

                for (pugi::xml_node segmentNode = shapeNode.first_child(); segmentNode; segmentNode = segmentNode.next_sibling())
                {
                    // allow for both ClothoidSplineSegment and Segment. Segment was the original name in the prototype.
                    if (std::string(segmentNode.name()) == "ClothoidSplineSegment" || std::string(segmentNode.name()) == "Segment")
                    {
                        pugi::xml_node               posNode = segmentNode.child("PositionStart");
                        std::unique_ptr<OSCPosition> pos;
                        roadmanager::Position       *rm_pos = nullptr;

                        if (posNode)
                        {
                            pos    = std::unique_ptr<OSCPosition>(parseOSCPosition(posNode));
                            rm_pos = pos->GetRMPos();
                        }

                        double curvStart  = std::nan("");  // default is to use end curvature of previous segment
                        double curvEnd    = std::nan("");  // default is to use start curvature of current segment
                        double length     = strtod(parameters.ReadAttribute(segmentNode, "length"));
                        double h_offset   = strtod(parameters.ReadAttribute(segmentNode, "hOffset"));
                        double time_start = strtod(parameters.ReadAttribute(segmentNode, "timeStart"));

                        if (!segmentNode.attribute("curvatureStart").empty())
                        {
                            curvStart = strtod(parameters.ReadAttribute(segmentNode, "curvatureStart"));
                        }
                        else if (!segmentNode.attribute("curvStart").empty())
                        {
                            curvStart = strtod(parameters.ReadAttribute(segmentNode, "curvStart"));
                        }

                        if (!segmentNode.attribute("curvatureEnd").empty())
                        {
                            curvEnd = strtod(parameters.ReadAttribute(segmentNode, "curvatureEnd"));
                        }
                        else if (!segmentNode.attribute("curvEnd").empty())
                        {
                            curvEnd = strtod(parameters.ReadAttribute(segmentNode, "curvEnd"));
                        }

                        clothoidspline->AddSegment(rm_pos, curvStart, curvEnd, length, h_offset, time_start);
                    }
                    else
                    {
                        LOG_ERROR_AND_QUIT("Unexpected/unsupported child element in ClothoidSpline: {}", segmentNode.name());
                    }
                }
                shape = clothoidspline;
            }
            else if (shapeType == "Nurbs")
            {
                unsigned int order = static_cast<unsigned int>(strtoi(parameters.ReadAttribute(shapeNode, "order")));

                roadmanager::NurbsShape *nurbs = new roadmanager::NurbsShape(order);
                std::vector<double>      knots;

                // Parse control points and knots
                for (pugi::xml_node nurbsChild = shapeNode.first_child(); nurbsChild; nurbsChild = nurbsChild.next_sibling())
                {
                    std::string nurbsChildName(nurbsChild.name());

                    if (nurbsChildName == "ControlPoint")
                    {
                        pugi::xml_node               posNode = nurbsChild.child("Position");
                        std::unique_ptr<OSCPosition> pos     = std::unique_ptr<OSCPosition>{parseOSCPosition(posNode)};
                        double                       time    = strtod(parameters.ReadAttribute(nurbsChild, "time"));
                        double                       weight  = 1.0;
                        if (!nurbsChild.attribute("weight").empty())
                        {
                            weight = strtod(parameters.ReadAttribute(nurbsChild, "weight"));
                        }
#if 1
                        if (posNode.first_child().child("Orientation"))
                        {
                            pos->GetRMPos()->SetMode(roadmanager::Position::PosModeType::SET, roadmanager::Position::PosMode::H_ABS);
                        }
                        else
                        {
                            pos->GetRMPos()->SetMode(roadmanager::Position::PosModeType::SET, roadmanager::Position::PosMode::H_REL);
                        }
#endif
                        nurbs->AddControlPoint(*pos->GetRMPos(), time, weight);
                    }
                    else if (nurbsChildName == "Knot")
                    {
                        double value = strtod(parameters.ReadAttribute(nurbsChild, "value"));
                        knots.push_back(value);
                    }
                    else
                    {
                        throw std::runtime_error(std::string("Unsupported Nurbs child element: ") + nurbsChildName);
                    }
                }
                if (knots.size() == 0)
                {
                    LOG_INFO("No knot vector provided. Creating a simple one.");
                    for (size_t i = 0; i < nurbs->ctrlPoint_.size() + order; i++)
                    {
                        if (i < order)
                        {
                            knots.push_back(0.0);
                        }
                        else if (i > nurbs->ctrlPoint_.size() - 1)
                        {
                            knots.push_back(1.0);
                        }
                        else
                        {
                            knots.push_back(static_cast<double>(i + 1 - order) / static_cast<double>(nurbs->ctrlPoint_.size() + 1 - order));
                        }
                    }
                }
                nurbs->AddKnots(knots);
                shape = nurbs;
            }
            else
            {
                throw std::runtime_error("Unexpected/unsupported Trajectory type: " + shapeType);
            }
            if (!shape)
            {
                throw std::runtime_error("Missing Trajectory/Shape element");
            }
            traj->shape_ = shape;
        }
    }

    parameters.RestoreParameterDeclarations();

    return traj;
}

Entry *ScenarioReader::ResolveCatalogReference(pugi::xml_node node)
{
    std::string catalog_name;
    std::string entry_name;

    pugi::xml_node parameterAssignmentsNode = node.child("ParameterAssignments");

    // Read any parameter assignments
    for (pugi::xml_node param_n = parameterAssignmentsNode.child("ParameterAssignment"); param_n;
         param_n                = param_n.next_sibling("ParameterAssignment"))
    {
        OSCParameterDeclarations::ParameterStruct param;
        if (param_n.attribute("parameterRef").value()[0] == PARAMETER_PREFIX)
        {
            param.name = &(param_n.attribute("parameterRef").value()[1]);  // Skip prefix character byte
        }
        else
        {
            param.name = param_n.attribute("parameterRef").value();
        }
        param.value._string = parameters.ReadAttribute(param_n, "value");
        parameters.catalog_param_assignments.push_back(param);
    }

    catalog_name = parameters.ReadAttribute(node, "catalogName");
    entry_name   = parameters.ReadAttribute(node, "entryName");

    Catalog *catalog;

    // Make sure the catalog item is loaded
    if ((catalog = LoadCatalog(catalog_name)) == 0)
    {
        LOG_ERROR("Failed to load catalog {}", catalog_name);
        return 0;
    }

    Entry *entry = catalog->FindEntryByName(entry_name);
    if (!entry_name.empty() && entry == 0)
    {
        LOG_ERROR_AND_QUIT("Failed to look up entry {} in catalog {}", entry_name, catalog_name);

        return 0;
    }

    return entry;
}

bool scenarioengine::ScenarioReader::CheckModelId(Object *object)
{
    std::string filename = SE_Env::Inst().GetModelFilenameById(object->model_id_).c_str();
    if (filename != object->GetModelFileName())
    {
        LOG_WARN("Warning: {} {} model_id {} correponds to {}, not specified 3D model {}",
                 Object::Type2String(object->GetType()),
                 object->GetTypeName(),
                 object->model_id_,
                 filename.empty() ? "Unknown" : filename,
                 FileNameOf(object->GetModelFileName()));
        return false;
    }

    return true;
}

int ScenarioReader::parseEntities()
{
    pugi::xml_node enitiesNode = osc_root_.child("Entities");

    for (pugi::xml_node entitiesChild = enitiesNode.first_child(); entitiesChild; entitiesChild = entitiesChild.next_sibling())
    {
        std::string entitiesChildName(entitiesChild.name());
        if (entitiesChildName == "ScenarioObject")
        {
            Object     *obj  = 0;
            Controller *ctrl = 0;

            // First read the object
            pugi::xml_node objectChild;
            if (!(objectChild = entitiesChild.child("CatalogReference")).empty())
            {
                parameters.CreateRestorePoint();
                Entry *entry = ResolveCatalogReference(objectChild);

                if (entry == 0)
                {
                    // Invalid catalog reference - create random vehicle as fall-back
                    LOG_WARN("Could not find catalog vehicle, creating a random car as fall-back");
                    std::string entry_name = parameters.ReadAttribute(objectChild, "entryName");
                    Vehicle    *vehicle    = createRandomOSCVehicle(entry_name);
                    obj                    = vehicle;
                }
                else
                {
                    if (entry->type_ == CatalogType::CATALOG_VEHICLE)
                    {
                        // Make a new instance from catalog entry
                        Vehicle *vehicle = parseOSCVehicle(entry->GetNode());
                        obj              = vehicle;
                    }
                    else if (entry->type_ == CatalogType::CATALOG_PEDESTRIAN)
                    {
                        // Make a new instance from catalog entry
                        Pedestrian *pedestrian = parseOSCPedestrian(entry->GetNode());
                        obj                    = pedestrian;
                    }
                    else if (entry->type_ == CatalogType::CATALOG_MISC_OBJECT)
                    {
                        // Make a new instance from catalog entry
                        MiscObject *miscobj = parseOSCMiscObject(entry->GetNode());
                        obj                 = miscobj;
                    }
                    else
                    {
                        LOG_ERROR("Unexpected catalog type {}", entry->GetTypeAsStr());
                    }
                }

                parameters.RestoreParameterDeclarations();
            }
            else if (!(objectChild = entitiesChild.child("Vehicle")).empty())
            {
                Vehicle *vehicle = parseOSCVehicle(objectChild);
                obj              = vehicle;
            }
            else if (!(objectChild = entitiesChild.child("Pedestrian")).empty())
            {
                Pedestrian *pedestrian = parseOSCPedestrian(objectChild);
                obj                    = pedestrian;
            }
            else if (!(objectChild = entitiesChild.child("MiscObject")).empty())
            {
                MiscObject *miscObject = parseOSCMiscObject(objectChild);
                obj                    = miscObject;
            }
            else if (!(objectChild = entitiesChild.child("ExternalObjectReference")).empty())
            {
                LOG_ERROR("ExternalObjectReference not supported yet");
                return -1;
            }
            else
            {
                LOG_ERROR("Missing EntityObject");
                return -1;
            }

            if (obj == nullptr)
            {
                LOG_ERROR("Error: Failed to resolve entity object");
                return -1;
            }

            // Then read any controllers
            for (pugi::xml_node ctrlNode = entitiesChild.child("ObjectController"); ctrlNode; ctrlNode = ctrlNode.next_sibling("ObjectController"))
            {
                if (!disable_controllers_)
                {
                    // get the sub child under ObjectController (should only be one)
                    pugi::xml_node ctrlChild = ctrlNode.first_child();
                    std::string    ctrlChildName(ctrlChild.name());
                    if (ctrlChildName == "CatalogReference")
                    {
                        Entry *entry = ResolveCatalogReference(ctrlChild);

                        if (entry == 0)
                        {
                            LOG_ERROR("No entry found");
                        }
                        else
                        {
                            if (entry->type_ == CatalogType::CATALOG_CONTROLLER)
                            {
                                ctrl = parseOSCObjectController(entry->GetNode());
                            }
                            else
                            {
                                LOG_ERROR("Unexpected catalog type {}", entry->GetTypeAsStr());
                            }
                        }
                    }
                    else
                    {
                        ctrl = parseOSCObjectController(ctrlChild);
                    }

                    if (ctrl)
                    {
                        // ObjectControllers are assigned automatically
                        if (!ctrlNode.attribute("name").empty())
                        {
                            ctrl->SetName(parameters.ReadAttribute(ctrlNode, "name"));
                        }
                        controller_.push_back(ctrl);
                        obj->AssignController(ctrl);
                        ctrl->LinkObject(obj);

#ifdef _USE_SUMO
                        if (ctrl->GetType() == Controller::Type::CONTROLLER_TYPE_SUMO)
                        {
                            // Set template vehicle to be used for all vehicles spawned from SUMO
                            (static_cast<ControllerSumo *>(ctrl))->SetSumoVehicle(obj);
                            obj->id_ = -1;

                            // SUMO controller is special in the sense that it is always active
                            ctrl->Activate(
                                {ControlActivationMode::ON, ControlActivationMode::ON, ControlActivationMode::OFF, ControlActivationMode::OFF});

                            // SUMO controller is not assigned to any scenario vehicle
                        }
#endif  // _USE_SUMO
                    }
                }
            }

            if (!obj->IsAnyAssignedControllerOfType(Controller::Type::CONTROLLER_TYPE_SUMO))
            {
                // Add all vehicles to the entity collection, except SUMO template vehicles
                if (entitiesChild.attribute("name").empty())
                {
                    obj->name_ = obj->typeName_;
                }
                else
                {
                    obj->name_ = parameters.ReadAttribute(entitiesChild, "name");
                }
                entities_->addObject(obj, false);
            }
        }
        else if (entitiesChildName == "EntitySelection")
        {
            LOG_INFO("INFO: {} is not implemented yet", entitiesChildName);
        }
        else
        {
            LOG_ERROR("Unexpected XML element: {}", entitiesChildName);
        }
    }
    return 0;
}

void ScenarioReader::parseOSCOrientation(OSCOrientation &orientation, pugi::xml_node orientationNode)
{
    if (!(orientationNode.attribute("h").empty()))
    {
        orientation.h_ = strtod(parameters.ReadAttribute(orientationNode, "h"));
    }
    if (!(orientationNode.attribute("p").empty()))
    {
        orientation.p_ = strtod(parameters.ReadAttribute(orientationNode, "p"));
    }
    if (!(orientationNode.attribute("r").empty()))
    {
        orientation.r_ = strtod(parameters.ReadAttribute(orientationNode, "r"));
    }

    std::string type_str = parameters.ReadAttribute(orientationNode, "type");

    if (type_str == "relative")
    {
        orientation.type_ = roadmanager::Position::OrientationType::ORIENTATION_RELATIVE;
    }
    else if (type_str == "absolute")
    {
        orientation.type_ = roadmanager::Position::OrientationType::ORIENTATION_ABSOLUTE;
    }
    else
    {
        std::string msg = (type_str == "") ? "No" : "Invalid";

        if (versionMinor_ <= 2)
        {
            LOG_WARN("{} orientation type specified - using absolute (default for OSC version <= 1.2)", msg);
            orientation.type_ = roadmanager::Position::OrientationType::ORIENTATION_ABSOLUTE;
        }
        else
        {
            LOG_WARN("{} orientation type specified - using relative (default for OSC version >= 1.3)", msg);
            orientation.type_ = roadmanager::Position::OrientationType::ORIENTATION_RELATIVE;
        }
    }
}

static void CheckAndAdjustRoadSValue(const id_t road_id, double &s)
{
    roadmanager::Road *road = roadmanager::Position::GetOpenDrive()->GetRoadById(road_id);

    if (road != nullptr)
    {
        if (s < 0 || s > road->GetLength())
        {
            double new_s = CLAMP(s, 0.0, road->GetLength());
            LOG_ERROR("Invalid s value {:.5f} for road {} of length {:.5f}, truncating to {:.2f}", s, road_id, road->GetLength(), new_s);
            s = new_s;
        }
    }
    else
    {
        LOG_ERROR("Error: Failed to find road {}", road_id);
    }
}

static id_t ResolveRoadIdFromStr(std::string road_id_str)
{
    id_t        road_id           = ID_UNDEFINED;
    double      road_id_as_double = std::nan("");
    std::size_t processed_chars   = 0;

    try
    {
        road_id_as_double = std::stod(road_id_str, &processed_chars);
    }
    catch (const std::exception &e)
    {
        (void)e;  // Suppress unused variable warning
        road_id = roadmanager::Position::GetOpenDrive()->LookupRoadIdFromStr(road_id_str);
    }

    if (processed_chars < road_id_str.length())
    {
        road_id = roadmanager::Position::GetOpenDrive()->LookupRoadIdFromStr(road_id_str);
    }
    else if (!std::isnan(road_id_as_double))
    {
        if (NEAR_NUMBERS(road_id_as_double, static_cast<id_t>(road_id_as_double)))
        {
            // road id is identified as an integer
            road_id = static_cast<id_t>(road_id_as_double);
        }
        else
        {
            // interpret decimal number as string ID
            road_id = roadmanager::Position::GetOpenDrive()->LookupRoadIdFromStr(road_id_str);
        }
    }

    return road_id;
}

OSCPosition *ScenarioReader::parseOSCPosition(pugi::xml_node positionNode, OSCPosition *base_on_pos)
{
    OSCPosition            *pos_return    = 0;
    roadmanager::OpenDrive *odr           = roadmanager::Position::GetOpenDrive();
    pugi::xml_node          positionChild = positionNode.first_child();

    std::string positionChildName(positionChild.name());

    if (positionChildName == "WorldPosition")
    {
        double x = std::nan("");
        double y = std::nan("");
        double z = std::nan("");
        double h = std::nan("");
        double p = std::nan("");
        double r = std::nan("");

        if (positionChild.attribute("x"))
        {
            x = strtod(parameters.ReadAttribute(positionChild, "x", true));
        }

        if (positionChild.attribute("y"))
        {
            y = strtod(parameters.ReadAttribute(positionChild, "y", true));
        }

        if (!SE_Env::Inst().GetOptions().GetOptionSet("ignore_z") && !positionChild.attribute("z").empty())
        {
            z = strtod(parameters.ReadAttribute(positionChild, "z", true));
            if (odr)
            {
                z += odr->GetGeoOffset().z_;
            }
        }

        if (!positionChild.attribute("h").empty())
        {
            h = strtod(parameters.ReadAttribute(positionChild, "h", true));
        }

        if (!SE_Env::Inst().GetOptions().GetOptionSet("ignore_p") && !positionChild.attribute("p").empty())
        {
            p = strtod(parameters.ReadAttribute(positionChild, "p", true));
        }

        if (!SE_Env::Inst().GetOptions().GetOptionSet("ignore_r") && !positionChild.attribute("r").empty())
        {
            r = strtod(parameters.ReadAttribute(positionChild, "r", true));
        }

        if (odr && !SE_Env::Inst().GetOptions().GetOptionSet("ignore_odr_offset"))
        {
            // Apply any global offset specified in the OpenDRIVE file header
            const roadmanager::GeoOffset *geo_offset = &odr->GetGeoOffset();

            double x1 = x + geo_offset->x_;
            double y1 = y + geo_offset->y_;

            RotateVec2D(x1, y1, geo_offset->hdg_, x, y);
            h = GetAngleInInterval2PI(h + geo_offset->hdg_);
        }

        if (std::isnan(x) || std::isnan(y))
        {
            LOG_ERROR_AND_QUIT("Missing x or y attributes!\n");
        }

        pos_return = new OSCPositionWorld(x, y, z, h, p, r, base_on_pos);
    }
    else if (positionChildName == "GeoPosition")
    {
#ifndef _USE_PROJ
        LOG_ERROR_AND_QUIT("GeoPosition is not supported because PROJ library missing. Please enable USE_PROJ in the build.");
#endif  // _USE_PROJ

        double         latitude  = std::nan("");
        double         longitude = std::nan("");
        double         altitude  = std::nan("");
        OSCOrientation orientation;

        if (positionChild.attribute("latitudeDeg"))
        {
            latitude = strtod(parameters.ReadAttribute(positionChild, "latitudeDeg", true));
        }
        else if (positionChild.attribute("latitude"))
        {
            latitude = strtod(parameters.ReadAttribute(positionChild, "latitude", true));
        }
        if (positionChild.attribute("longitudeDeg"))
        {
            longitude = strtod(parameters.ReadAttribute(positionChild, "longitudeDeg", true));
        }
        else if (positionChild.attribute("longitude"))
        {
            longitude = strtod(parameters.ReadAttribute(positionChild, "longitude", true));
        }
        if (!SE_Env::Inst().GetOptions().GetOptionSet("ignore_z") && positionChild.attribute("altitude"))
        {
            altitude = strtod(parameters.ReadAttribute(positionChild, "altitude", true));
        }
        else if (!SE_Env::Inst().GetOptions().GetOptionSet("ignore_z") && positionChild.attribute("height"))
        {
            altitude = strtod(parameters.ReadAttribute(positionChild, "height", true));
        }

        pugi::xml_node orientation_node = positionChild.child("Orientation");
        if (orientation_node)
        {
            parseOSCOrientation(orientation, orientation_node);
        }
        if (SE_Env::Inst().GetOptions().GetOptionSet("ignore_p"))
        {
            orientation.p_ = std::nan("");
        }
        if (SE_Env::Inst().GetOptions().GetOptionSet("ignore_r"))
        {
            orientation.r_ = std::nan("");
        }

        if (std::isnan(latitude) || std::isnan(longitude))
        {
            LOG_ERROR_AND_QUIT("Missing latitude or longitude attributes!\n");
        }

        pos_return = new OSCPositionGeo(latitude,
                                        longitude,
                                        altitude,
                                        orientation,
                                        base_on_pos,
                                        !SE_Env::Inst().GetOptions().GetOptionSet("ignore_odr_offset"));
    }
    else if (positionChildName == "RelativeWorldPosition")
    {
        double dx, dy;
        double dz = std::nan("");

        dx = strtod(parameters.ReadAttribute(positionChild, "dx"));
        dy = strtod(parameters.ReadAttribute(positionChild, "dy"));

        if (positionChild.attribute("dz"))
        {
            dz = strtod(parameters.ReadAttribute(positionChild, "dz", true));
        }

        Object *object = ResolveObjectReference(parameters.ReadAttribute(positionChild, "entityRef"));

        // Check for optional Orientation element
        pugi::xml_node orientation_node = positionChild.child("Orientation");
        OSCOrientation orientation;
        if (orientation_node)
        {
            parseOSCOrientation(orientation, orientation_node);
        }

        pos_return = new OSCPositionRelativeWorld(object, dx, dy, dz, orientation);
    }
    else if (positionChildName == "RelativeObjectPosition")
    {
        double dx, dy;
        double dz = std::nan("");

        dx = strtod(parameters.ReadAttribute(positionChild, "dx"));
        dy = strtod(parameters.ReadAttribute(positionChild, "dy"));

        if (positionChild.attribute("dz"))
        {
            dz = strtod(parameters.ReadAttribute(positionChild, "dz", true));
        }

        Object *object = ResolveObjectReference(parameters.ReadAttribute(positionChild, "entityRef"));

        // Check for optional Orientation element
        pugi::xml_node orientation_node = positionChild.child("Orientation");
        OSCOrientation orientation;
        if (orientation_node)
        {
            parseOSCOrientation(orientation, orientation_node);
        }

        pos_return = new OSCPositionRelativeObject(object, dx, dy, dz, orientation);
    }
    else if (positionChildName == "RelativeLanePosition")
    {
        int                                  dLane          = 0;
        double                               ds             = 0.0;
        double                               offset         = 0.0;
        roadmanager::Position::DirectionMode direction_mode = roadmanager::Position::DirectionMode::ALONG_S;

        dLane          = strtoi(parameters.ReadAttribute(positionChild, "dLane"));
        offset         = strtod(parameters.ReadAttribute(positionChild, "offset"));
        Object *object = ResolveObjectReference(parameters.ReadAttribute(positionChild, "entityRef", true));

        // Check for optional Orientation element
        pugi::xml_node orientation_node = positionChild.child("Orientation");
        OSCOrientation orientation;
        if (orientation_node)
        {
            parseOSCOrientation(orientation, orientation_node);
        }
        else
        {
            // If no orientation specified, assume Relative is preferred
            orientation.type_ = roadmanager::Position::OrientationType::ORIENTATION_RELATIVE;
        }

        if (!positionChild.attribute("ds").empty())
        {
            ds             = strtod(parameters.ReadAttribute(positionChild, "ds"));
            direction_mode = roadmanager::Position::DirectionMode::ALONG_S;
        }
        else if (!positionChild.attribute("dsLane").empty())
        {
            ds             = strtod(parameters.ReadAttribute(positionChild, "dsLane"));
            direction_mode = roadmanager::Position::DirectionMode::ALONG_LANE;
        }

        pos_return = new OSCPositionRelativeLane(object, dLane, ds, offset, orientation, direction_mode);
    }
    else if (positionChildName == "RelativeRoadPosition")
    {
        double ds, dt;

        ds             = strtod(parameters.ReadAttribute(positionChild, "ds"));
        dt             = strtod(parameters.ReadAttribute(positionChild, "dt"));
        Object *object = ResolveObjectReference(parameters.ReadAttribute(positionChild, "entityRef"));

        // Check for optional Orientation element
        pugi::xml_node orientation_node = positionChild.child("Orientation");
        OSCOrientation orientation;
        if (orientation_node)
        {
            parseOSCOrientation(orientation, orientation_node);
        }
        else
        {
            // If no orientation specified, assume Relative is preferred
            orientation.type_ = roadmanager::Position::OrientationType::ORIENTATION_RELATIVE;
        }

        pos_return = new OSCPositionRelativeRoad(object, ds, dt, orientation);
    }
    else if (positionChildName == "RoadPosition")
    {
        std::string road_id_str = parameters.ReadAttribute(positionChild, "roadId");

        id_t road_id = ResolveRoadIdFromStr(road_id_str);

        if (road_id == ID_UNDEFINED)
        {
            LOG_ERROR_AND_QUIT("Failed to resolve road id {}", road_id_str);
        }

        double s = strtod(parameters.ReadAttribute(positionChild, "s"));
        double t = strtod(parameters.ReadAttribute(positionChild, "t"));

        CheckAndAdjustRoadSValue(road_id, s);

        // Check for optional Orientation element
        pugi::xml_node orientation_node = positionChild.child("Orientation");
        OSCOrientation orientation;
        if (orientation_node)
        {
            parseOSCOrientation(orientation, orientation_node);
        }
        else
        {
            // If no orientation specified, assume Relative is preferred
            orientation.type_ = roadmanager::Position::OrientationType::ORIENTATION_RELATIVE;
        }

        pos_return = new OSCPositionRoad(road_id, s, t, orientation);
    }
    else if (positionChildName == "LanePosition")
    {
        std::string road_id_str = parameters.ReadAttribute(positionChild, "roadId");

        id_t road_id = ResolveRoadIdFromStr(road_id_str);

        if (road_id == ID_UNDEFINED)
        {
            LOG_ERROR_AND_QUIT("Failed to resolve road id {}", road_id_str);
        }

        int    lane_id = strtoi(parameters.ReadAttribute(positionChild, "laneId"));
        double s       = strtod(parameters.ReadAttribute(positionChild, "s"));

        CheckAndAdjustRoadSValue(road_id, s);

        double offset = 0;  // Default value of optional parameter
        if (positionChild.attribute("offset"))
        {
            offset = strtod(parameters.ReadAttribute(positionChild, "offset"));
        }

        // Check for optional layer attribute (default: permanent)
        roadmanager::Layer layer = roadmanager::LAYER_PERMANENT;
        if (positionChild.attribute("layer"))
        {
            std::string layer_str = parameters.ReadAttribute(positionChild, "layer");
            if (layer_str == "temporary")
            {
                layer = roadmanager::LAYER_TEMPORARY;
            }
        }

        // Check for optional Orientation element
        pugi::xml_node orientation_node = positionChild.child("Orientation");
        OSCOrientation orientation;
        if (orientation_node)
        {
            parseOSCOrientation(orientation, orientation_node);
        }
        else
        {
            // If no orientation specified, assume Relative is preferred
            orientation.type_ = roadmanager::Position::OrientationType::ORIENTATION_RELATIVE;
        }

        pos_return = new OSCPositionLane(road_id, lane_id, s, offset, orientation, layer);
        if (positionChild.attribute("layer"))
        {
            pos_return->GetRMPos()->SetExplicitLaneLayer(layer);
        }
    }
    else if (positionChildName == "RoutePosition")
    {
        roadmanager::Route *route       = nullptr;
        OSCPositionRoute   *pos         = new OSCPositionRoute;
        OSCOrientation     *orientation = 0;

        for (pugi::xml_node routeChild = positionChild.first_child(); routeChild; routeChild = routeChild.next_sibling())
        {
            if (routeChild.name() == std::string("RouteRef"))
            {
                for (pugi::xml_node routeRefChild = routeChild.first_child(); routeRefChild; routeRefChild = routeRefChild.next_sibling())
                {
                    std::string routeRefChildName(routeRefChild.name());

                    if (routeRefChildName == "Route")
                    {
                        // Parse inline route
                        route = parseOSCRoute(routeRefChild);
                        if (route == nullptr)
                        {
                            LOG_ERROR_AND_QUIT("Failed to resolve inline route");
                        }
                    }
                    else if (routeRefChildName == "CatalogReference")
                    {
                        // Find route in catalog
                        parameters.CreateRestorePoint();
                        Entry *entry = ResolveCatalogReference(routeRefChild);

                        if (entry == 0)
                        {
                            throw std::runtime_error("Failed to resolve catalog reference");
                        }

                        if (entry->type_ == CatalogType::CATALOG_ROUTE)
                        {
                            // Make a new instance from catalog entry
                            route = parseOSCRoute(entry->GetNode());
                            if (route == nullptr)
                            {
                                LOG_ERROR_AND_QUIT("Failed to resolve catalog route");
                            }
                        }
                        else
                        {
                            throw std::runtime_error(std::string("Found catalog entry ") + entry->name_ + ". But wrong type: " +
                                                     entry->GetTypeAsStr() + ". Expected: " + Entry::GetTypeAsStr_(CatalogType::CATALOG_ROUTE) + ".");
                        }

                        parameters.RestoreParameterDeclarations();
                        if (route == nullptr)
                            LOG_ERROR_AND_QUIT("Failed to resolve route");
                    }
                }
            }
            else if (routeChild.name() == std::string("Orientation"))
            {
                if (orientation)
                {
                    delete orientation;
                    orientation = nullptr;
                }
                orientation = new OSCOrientation;
                parseOSCOrientation(*orientation, routeChild);
            }
            else if (routeChild.name() == std::string("InRoutePosition"))
            {
                for (pugi::xml_node rPositionChild = routeChild.first_child(); rPositionChild; rPositionChild = rPositionChild.next_sibling())
                {
                    std::string rPositionChildName(rPositionChild.name());

                    if (rPositionChildName == "FromCurrentEntity")
                    {
                        LOG_ERROR("{} is not implemented", rPositionChildName);
                    }
                    else if (rPositionChildName == "FromRoadCoordinates")
                    {
                        double s = strtod(parameters.ReadAttribute(rPositionChild, "pathS"));
                        int    t = strtoi(parameters.ReadAttribute(rPositionChild, "t"));

                        if (orientation)
                        {
                            pos->SetRouteRefRoadCoord(route, s, t, orientation);
                        }
                        else
                        {
                            pos->SetRouteRefRoadCoord(route, s, t);
                        }
                    }
                    else if (rPositionChildName == "FromLaneCoordinates")
                    {
                        double s           = strtod(parameters.ReadAttribute(rPositionChild, "pathS"));
                        int    lane_id     = strtoi(parameters.ReadAttribute(rPositionChild, "laneId"));
                        double lane_offset = 0;

                        pugi::xml_attribute laneOffsetAttribute = rPositionChild.attribute("laneOffset");
                        if (laneOffsetAttribute != NULL)
                        {
                            lane_offset = strtod(parameters.ReadAttribute(rPositionChild, "laneOffset"));
                        }
                        if (orientation)
                        {
                            pos->SetRouteRefLaneCoord(route, s, lane_id, lane_offset, orientation);
                        }
                        else
                        {
                            pos->SetRouteRefLaneCoord(route, s, lane_id, lane_offset);
                            if (lane_id > 0)
                            {
                                pos->SetRouteRelativeHeading(M_PI);
                            }
                        }
                    }
                }
            }
        }

        if (orientation)
        {
            delete orientation;
        }

        if (route)
        {
            delete route;
        }

        pos_return = pos;
    }
    else if (positionChildName == "TrajectoryPosition")
    {
        pugi::xml_node trajectoryRef = positionChild.child("TrajectoryRef");

        if (trajectoryRef.empty())
        {
            LOG_ERROR("Missing expected TrajectoryRef element");
            throw std::runtime_error("Missing expected TrajectoryRef element");
        }

        roadmanager::RMTrajectory *traj = parseTrajectoryRef(trajectoryRef);

        double s = strtod(parameters.ReadAttribute(positionChild, "s"));
        double t = strtod(parameters.ReadAttribute(positionChild, "t"));

        // Check for optional Orientation element
        pugi::xml_node orientation_node = positionChild.child("Orientation");
        OSCOrientation orientation;
        if (orientation_node)
        {
            parseOSCOrientation(orientation, orientation_node);
        }

        pos_return = new OSCPositionTrajectory(traj, s, t, orientation);
    }

    if (pos_return == 0)
    {
        throw std::runtime_error(std::string("Failed parse position in node ") + positionNode.name());
    }

    return pos_return;
}

OSCPrivateAction::DynamicsShape ParseDynamicsShape(std::string shape)
{
    if (shape == "linear")
    {
        return OSCPrivateAction::DynamicsShape::LINEAR;
    }
    else if (shape == "sinusoidal")
    {
        return OSCPrivateAction::DynamicsShape::SINUSOIDAL;
    }
    else if (shape == "step")
    {
        return OSCPrivateAction::DynamicsShape::STEP;
    }
    else if (shape == "cubic")
    {
        return OSCPrivateAction::DynamicsShape::CUBIC;
    }
    else
    {
        std::string msg = "Dynamics shape " + shape + " unexpected. Supported: linear, sinusoidal, cubic";
        throw std::runtime_error(msg);
    }

    return OSCPrivateAction::DynamicsShape::SHAPE_UNDEFINED;
}

OSCPrivateAction::DynamicsDimension ParseDynamicsDimension(std::string dimension)
{
    if (dimension.empty())
    {
        LOG_WARN("Dynamics dimension missing - fall back to TIME");
        return OSCPrivateAction::DynamicsDimension::TIME;
    }
    else if (dimension == "rate")
    {
        return OSCPrivateAction::DynamicsDimension::RATE;
    }
    else if (dimension == "time")
    {
        return OSCPrivateAction::DynamicsDimension::TIME;
    }
    else if (dimension == "distance")
    {
        return OSCPrivateAction::DynamicsDimension::DISTANCE;
    }
    else
    {
        LOG_WARN("Dynamics dimension {} not supported - fall back to TIME", dimension.c_str());
        return OSCPrivateAction::DynamicsDimension::TIME;
    }
}

int ScenarioReader::ParseTransitionDynamics(pugi::xml_node node, OSCPrivateAction::TransitionDynamics &td)
{
    td.shape_ = ParseDynamicsShape(parameters.ReadAttribute(node, "dynamicsShape", true));

    if (td.shape_ == OSCPrivateAction::DynamicsShape::STEP)
    {
        // dimension and value not used in this case - relax attribute requirement
        td.dimension_ = ParseDynamicsDimension(parameters.ReadAttribute(node, "dynamicsDimension", false));
        // enforce value 0 for step shape
        td.SetParamTargetVal(0.0);
    }
    else
    {
        td.dimension_ = ParseDynamicsDimension(parameters.ReadAttribute(node, "dynamicsDimension", true));
        td.SetParamTargetVal(strtod(parameters.ReadAttribute(node, "value", true)));
    }

    return 0;
}

OSCGlobalAction *ScenarioReader::parseOSCGlobalAction(pugi::xml_node actionNode, Event *parent)
{
    OSCGlobalAction *action = 0;

    if (actionNode.first_child() == 0)
    {
        throw std::runtime_error("Missing action child node");
    }

    for (pugi::xml_node actionChild = actionNode.first_child(); actionChild; actionChild = actionChild.next_sibling())
    {
        if (actionChild.name() == std::string("ParameterAction"))
        {
            for (pugi::xml_node paramChild = actionChild.first_child(); paramChild; paramChild = paramChild.next_sibling())
            {
                if (paramChild.name() == std::string("SetAction"))
                {
                    ParameterSetAction *paramSetAction = new ParameterSetAction(parent);

                    // give user a message about deprecated action.. use variable instead...
                    LOG_WARN("Parameter SetAction deprecated from OSC 1.2. Please use Variable SetAction instead. Accepting for this time.");

                    paramSetAction->name_       = parameters.ReadAttribute(actionChild, "parameterRef");
                    paramSetAction->value_      = parameters.ReadAttribute(paramChild, "value");
                    paramSetAction->parameters_ = &parameters;

                    action = paramSetAction;
                }
                else
                {
                    LOG_WARN("ParameterAction {} not supported yet", paramChild.name());
                }
            }
        }
        else if (actionChild.name() == std::string("VariableAction"))
        {
            for (pugi::xml_node varChild = actionChild.first_child(); varChild; varChild = varChild.next_sibling())
            {
                if (varChild.name() == std::string("SetAction"))
                {
                    VariableSetAction *varSetAction = new VariableSetAction(parent);

                    varSetAction->name_      = variables.ReadAttribute(actionChild, "variableRef");
                    varSetAction->value_     = parameters.ReadAttribute(varChild, "value");
                    varSetAction->variables_ = &variables;

                    action = varSetAction;
                }
                else if (varChild.name() == std::string("ModifyAction"))
                {
                    pugi::xml_node ruleChild  = varChild.first_child();
                    pugi::xml_node valueChild = ruleChild.first_child();
                    if (ruleChild && valueChild)
                    {
                        if (valueChild.name() == std::string("AddValue"))
                        {
                            VariableAddAction *varAddAction = new VariableAddAction(parent);

                            varAddAction->name_      = variables.ReadAttribute(actionChild, "variableRef");
                            varAddAction->value_     = strtod(variables.ReadAttribute(valueChild, "value"));
                            varAddAction->variables_ = &variables;

                            action = varAddAction;
                        }
                        else if (valueChild.name() == std::string("MultiplyByValue"))
                        {
                            VariableMultiplyByAction *varMulAction = new VariableMultiplyByAction(parent);

                            varMulAction->name_      = variables.ReadAttribute(actionChild, "variableRef");
                            varMulAction->value_     = strtod(variables.ReadAttribute(valueChild, "value"));
                            varMulAction->variables_ = &variables;

                            action = varMulAction;
                        }
                    }
                }
                else
                {
                    LOG_WARN("VariableAction {} not supported yet", varChild.name());
                }
            }
        }
        else if (actionChild.name() == std::string("TrafficAction"))
        {
            pugi::xml_node trafficChild = actionChild.first_child();
            if (!strcmp(trafficChild.name(), "TrafficSwarmAction"))
            {
                SwarmTrafficAction *trafficSwarmAction = new SwarmTrafficAction(parent);

                pugi::xml_node childNode = trafficChild.child("CentralObject");
                if (childNode.empty())
                {
                    childNode = trafficChild.child("CentralSwarmObject");
                    if (!childNode.empty())
                    {
                        LOG_WARN("Expected \"CentralObject\", found \"CentralSwarmObject\". Accepted.");
                    }
                }
                if (childNode.empty())
                {
                    LOG_WARN("Warning: Missing swarm CentralObject!");
                }

                trafficSwarmAction->SetCentralObject(entities_->GetObjectByName(parameters.ReadAttribute(childNode, "entityRef")));
                // childNode = trafficChild.child("")

                std::string radius, numberOfVehicles, velocity;

                // Inner radius (Circle)
                radius = parameters.ReadAttribute(trafficChild, "innerRadius");
                trafficSwarmAction->SetInnerRadius(std::stod(radius));

                // Semi major axis
                radius = parameters.ReadAttribute(trafficChild, "semiMajorAxis");
                trafficSwarmAction->SetSemiMajorAxes(std::stod(radius));

                // Semi major axis
                radius = parameters.ReadAttribute(trafficChild, "semiMinorAxis");
                trafficSwarmAction->SetSemiMinorAxes(std::stod(radius));

                trafficSwarmAction->SetScenarioEngine(scenarioEngine_);
                trafficSwarmAction->SetReader(this);

                // Number of vehicles
                numberOfVehicles = parameters.ReadAttribute(trafficChild, "numberOfVehicles");
                trafficSwarmAction->SetNumberOfVehicles(static_cast<int>(std::stoul(numberOfVehicles)));

                // Velocity
                velocity = parameters.ReadAttribute(trafficChild, "velocity");
                trafficSwarmAction->Setvelocity(std::stod(velocity));

                action = trafficSwarmAction;
            }
        }
        else if (actionChild.name() == std::string("EntityAction"))
        {
            Object *entity;

            entity = ResolveObjectReference(parameters.ReadAttribute(actionChild, "entityRef"));
            if (entity == NULL)
            {
                LOG_ERROR_AND_QUIT("AddEntityAction: Failed to resolve entityRef {}", parameters.ReadAttribute(actionChild, "entityRef"));
            }

            for (pugi::xml_node eaChild = actionChild.first_child(); eaChild; eaChild = eaChild.next_sibling())
            {
                if (eaChild.name() == std::string("AddEntityAction"))
                {
                    AddEntityAction *addEntityAction = new AddEntityAction(entity, parent);
                    OSCPosition     *oscPosition     = parseOSCPosition(eaChild.child("Position"));
                    addEntityAction->pos_            = new roadmanager::Position(*oscPosition->GetRMPos());
                    delete oscPosition;
                    addEntityAction->SetEntities(entities_);
                    action = addEntityAction;
                }
                else if (eaChild.name() == std::string("DeleteEntityAction"))
                {
                    DeleteEntityAction *deleteEntityAction = new DeleteEntityAction(entity, parent);
                    deleteEntityAction->SetEntities(entities_);

                    action = deleteEntityAction;
                }
                else
                {
                    LOG_WARN("EntityAction {} not supported yet", eaChild.name());
                }
            }
        }
        else if (actionChild.name() == std::string("EnvironmentAction"))
        {
            EnvironmentAction *envAction = new EnvironmentAction(parent);
            for (pugi::xml_node envChild = actionChild.first_child(); envChild; envChild = envChild.next_sibling())
            {
                if (envChild.name() == std::string("Environment"))
                {
                    parseOSCEnvironment(envChild, envAction->new_environment_);
                }
                else if (envChild.name() == std::string("CatalogReference"))
                {
                    Entry *entry = ResolveCatalogReference(envChild);
                    if (entry == nullptr)
                    {
                        LOG_WARN("Ignoring CatalogReference in environment, Failed to resolve catalog reference");
                        continue;
                    }
                    parseOSCEnvironment(entry->GetNode(), envAction->new_environment_);
                }
                else
                {
                    LOG_WARN("Unsupported EnvironmentAction {}", envChild.name());
                }
            }
            envAction->SetEnvironment(environment_);

            action = envAction;
        }
        else if (actionChild.name() == std::string("InfrastructureAction"))
        {
            pugi::xml_node infraChild = actionChild.first_child();
            if (!strcmp(infraChild.name(), "TrafficSignalAction"))
            {
                // Parse TrafficSignalAction
                pugi::xml_node controllerAction = infraChild.child("TrafficSignalControllerAction");
                pugi::xml_node stateAction      = infraChild.child("TrafficSignalStateAction");

                if (controllerAction && stateAction)
                {
                    LOG_ERROR_AND_QUIT(
                        "TrafficSignalAction contains both TrafficSignalControllerAction and TrafficSignalStateAction — only one is allowed.");
                }
                else if (!controllerAction && !stateAction)
                {
                    LOG_ERROR_AND_QUIT("TrafficSignalAction must contain exactly one of TrafficSignalControllerAction or TrafficSignalStateAction.");
                }
                else if (controllerAction)
                {
                    TrafficSignalStateAction *trafficSignalStateAction = new TrafficSignalStateAction(parent);
                    trafficSignalStateAction->controller_ =
                        GetTrafficSignalController(parameters.ReadAttribute(controllerAction, "trafficSignalControllerRef"));
                    trafficSignalStateAction->phase_ = parameters.ReadAttribute(controllerAction, "phase");
                    if (trafficSignalStateAction->controller_ == nullptr)
                    {
                        LOG_ERROR_AND_QUIT("TrafficSignalControllerAction references unknown controller '{}'",
                                           parameters.ReadAttribute(controllerAction, "trafficSignalControllerRef"));
                        delete trafficSignalStateAction;
                    }
                    else
                    {
                        trafficSignalStateAction->has_controller_phase_ = true;
                        action                                          = trafficSignalStateAction;
                    }
                }
                else if (stateAction)
                {
                    TrafficSignalStateAction *trafficSignalStateAction = new TrafficSignalStateAction(parent);
                    trafficSignalStateAction->name_                    = parameters.ReadAttribute(stateAction, "name");
                    trafficSignalStateAction->value_                   = parameters.ReadAttribute(stateAction, "state");
                    pugi::xml_node indication_node                     = stateAction.child("SignalIndication");
                    if (indication_node)
                    {
                        trafficSignalStateAction->has_inline_indication_ = true;
                        for (pugi::xml_node bulb : indication_node.children("ActiveBulb"))
                        {
                            TrafficSignalController::ActiveBulb active_bulb;
                            active_bulb.index      = bulb.attribute("index").as_uint();
                            active_bulb.duty_cycle = bulb.attribute("dutyCycle").as_double(1.0);
                            active_bulb.frequency  = bulb.attribute("frequency").as_double(0.0);
                            trafficSignalStateAction->active_bulbs_.push_back(active_bulb);
                        }
                    }

                    trafficSignalStateAction->SetSignalState();

                    action = trafficSignalStateAction;
                }
            }
        }
        else
        {
            LOG_WARN("Unsupported global action: {}", actionChild.name());
        }
    }

    if (action != 0)
    {
        if (actionNode.parent().attribute("name"))
        {
            action->SetName(parameters.ReadAttribute(actionNode.parent(), "name"));
        }
        else
        {
            action->SetName("no name");
        }
    }

    return action;
}

OSCUserDefinedAction *ScenarioReader::parseOSCUserDefinedAction(pugi::xml_node actionNode, Event *parent)
{
    OSCUserDefinedAction *action = nullptr;

    pugi::xml_node actionChild = actionNode.first_child();
    if (actionChild && actionChild.name() == std::string("CustomCommandAction"))
    {
        action                    = new OSCUserDefinedAction(parent);
        action->user_action_type_ = parameters.ReadAttribute(actionChild, "type");
        action->content_          = parameters.ResolveParametersInString(actionChild.first_child().value());
    }

    if (action != nullptr)
    {
        std::string action_name = parameters.ReadAttribute(actionNode.parent(), "name");
        if (!action_name.empty())
        {
            action->SetName(action_name);
        }
        else
        {
            action->SetName("No name UserDefinedAction");
        }
    }

    return action;
}

ActivateControllerAction *ScenarioReader::parseActivateControllerAction(pugi::xml_node actionNode, Event *parent)
{
    ControlActivationMode lat_mode   = ControlActivationMode::UNDEFINED;
    ControlActivationMode long_mode  = ControlActivationMode::UNDEFINED;
    ControlActivationMode light_mode = ControlActivationMode::UNDEFINED;
    ControlActivationMode anim_mode  = ControlActivationMode::UNDEFINED;

    std::string lat_str   = parameters.ReadAttribute(actionNode, "lateral");
    std::string long_str  = parameters.ReadAttribute(actionNode, "longitudinal");
    std::string light_str = parameters.ReadAttribute(actionNode, "lighting");
    std::string anim_str  = parameters.ReadAttribute(actionNode, "animation");
    std::string name_str  = parameters.ReadAttribute(actionNode, "controllerRef");

    if (lat_str == "false")
    {
        lat_mode = ControlActivationMode::OFF;
    }
    else if (lat_str == "true")
    {
        lat_mode = ControlActivationMode::ON;
    }

    if (long_str == "false")
    {
        long_mode = ControlActivationMode::OFF;
    }
    else if (long_str == "true")
    {
        long_mode = ControlActivationMode::ON;
    }

    if (light_str == "false")
    {
        light_mode = ControlActivationMode::OFF;
    }
    else if (light_str == "true")
    {
        light_mode = ControlActivationMode::ON;
    }

    if (anim_str == "false")
    {
        anim_mode = ControlActivationMode::OFF;
    }
    else if (anim_str == "true")
    {
        LOG_WARN("Animation activation is not supported yet");
        anim_mode = ControlActivationMode::ON;
    }

    ActivateControllerAction *activateControllerAction = new ActivateControllerAction(name_str, lat_mode, long_mode, light_mode, anim_mode, parent);

    if (GetVersionMinor() >= 3)
    {
        activateControllerAction->ctrl_name_ = parameters.ReadAttribute(actionNode, "objectControllerRef");
    }

    return activateControllerAction;
}

int ScenarioReader::parseDynamicConstraints(pugi::xml_node dynamics_node, DynamicConstraints &dc, Object *obj)
{
    struct value
    {
        double     *variable;
        double      default_value;
        double      performance_value;
        std::string label;
    };

    std::vector<std::string> labels = {"maxSpeed", "maxAcceleration", "maxAccelerationRate", "maxDeceleration", "maxDecelerationRate"};

    value values[] = {
        {&dc.max_speed_, 250.0 / 3.6, obj ? obj->performance_.maxSpeed : LARGE_NUMBER, labels[0]},
        {&dc.max_acceleration_, 5.0, obj ? obj->performance_.maxAcceleration : LARGE_NUMBER, labels[1]},
        {&dc.max_acceleration_rate_, LARGE_NUMBER, dc.max_acceleration_rate_, labels[2]},
        {&dc.max_deceleration_, 10.0, obj ? obj->performance_.maxDeceleration : LARGE_NUMBER, labels[3]},
        {&dc.max_deceleration_rate_, LARGE_NUMBER, dc.max_deceleration_rate_, labels[4]},
    };

    for (pugi::xml_attribute a : dynamics_node.attributes())
    {
        auto it = std::find(labels.begin(), labels.end(), a.name());
        if (it == labels.end())
        {
            LOG_WARN("parseDynamicConstraints: Ignoring unexpected attribute {}. Misspelled?", a.name());
        }
    }

    for (unsigned int i = 0; i < sizeof(values) / sizeof(value); i++)
    {
        if (dynamics_node.attribute(values[i].label.c_str()).empty())
        {
            // If the attribute is not specified, set to any vehicle defined value or last resort default infinity
            LOG_DEBUG("parseDynamicConstraints: {} not specified, use vehicle setting: {}", values[i].label, values[i].performance_value);
            *values[i].variable = values[i].performance_value;
        }
        else
        {
            *values[i].variable = strtod(parameters.ReadAttribute(dynamics_node, values[i].label));

            if (*values[i].variable < SMALL_NUMBER)
            {
                LOG_WARN("parseDynamicConstraints: Unexpected small {} value: {:.5f}, replacing with {} value {:.2f}",
                         values[i].label,
                         *values[i].variable,
                         values[i].default_value < values[i].performance_value ? "default" : "performance",
                         values[i].default_value < values[i].performance_value ? values[i].default_value : values[i].performance_value);
                *values[i].variable = values[i].default_value < values[i].performance_value ? values[i].default_value : values[i].performance_value;
            }
            else if (*values[i].variable > values[i].performance_value)
            {
                LOG_WARN("parseDynamicConstraints: {} value {:.2f} exceeds object performance value: {:.2f}, truncating",
                         values[i].label,
                         *values[i].variable,
                         values[i].performance_value);
                *values[i].variable = values[i].performance_value;
            }
            else
            {
                LOG_DEBUG("parseDynamicConstraints: {} value = {:.2f}", values[i].label, *values[i].variable);
            }
        }
    }

    return 0;
}

OSCPrivateAction *ScenarioReader::parseOSCPrivateAction(pugi::xml_node actionNode, Object *object, Event *parent)
{
    OSCPrivateAction *action = 0;

    for (pugi::xml_node actionChild = actionNode.first_child(); actionChild; actionChild = actionChild.next_sibling())
    {
        if (actionChild.name() == std::string("LongitudinalAction"))
        {
            for (pugi::xml_node longitudinalChild = actionChild.first_child(); longitudinalChild;
                 longitudinalChild                = longitudinalChild.next_sibling())
            {
                if (longitudinalChild.name() == std::string("SpeedAction"))
                {
                    LongSpeedAction *action_speed = new LongSpeedAction(parent);

                    for (pugi::xml_node speedChild = longitudinalChild.first_child(); speedChild; speedChild = speedChild.next_sibling())
                    {
                        if (speedChild.name() == std::string("SpeedActionDynamics"))
                        {
                            ParseTransitionDynamics(speedChild, action_speed->transition_);
                        }
                        else if (speedChild.name() == std::string("SpeedActionTarget"))
                        {
                            for (pugi::xml_node targetChild = speedChild.first_child(); targetChild; targetChild = targetChild.next_sibling())
                            {
                                if (targetChild.name() == std::string("RelativeTargetSpeed"))
                                {
                                    LongSpeedAction::TargetRelative *target_rel = new LongSpeedAction::TargetRelative;

                                    target_rel->value_ = strtod(parameters.ReadAttribute(targetChild, "value"));

                                    target_rel->continuous_ = (parameters.ReadAttribute(targetChild, "continuous") == "true" ||
                                                               parameters.ReadAttribute(targetChild, "continuous") == "1");

                                    target_rel->object_ = ResolveObjectReference(parameters.ReadAttribute(targetChild, "entityRef"));

                                    std::string value_type = parameters.ReadAttribute(targetChild, "speedTargetValueType");
                                    if (value_type == "delta")
                                    {
                                        target_rel->value_type_ = LongSpeedAction::TargetRelative::ValueType::DELTA;
                                    }
                                    else if (value_type == "factor")
                                    {
                                        target_rel->value_type_ = LongSpeedAction::TargetRelative::ValueType::FACTOR;
                                    }
                                    else if (value_type == "")
                                    {
                                        LOG_WARN("Value type missing - falling back to delta");
                                        target_rel->value_type_ = LongSpeedAction::TargetRelative::DELTA;
                                    }
                                    else
                                    {
                                        LOG_ERROR("Value type {} not valid", value_type);
                                    }
                                    action_speed->target_.reset(target_rel);
                                }
                                else if (targetChild.name() == std::string("AbsoluteTargetSpeed"))
                                {
                                    LongSpeedAction::TargetAbsolute *target_abs = new LongSpeedAction::TargetAbsolute;

                                    target_abs->value_ = strtod(parameters.ReadAttribute(targetChild, "value"));
                                    action_speed->target_.reset(target_abs);
                                }
                                else
                                {
                                    LOG_ERROR("Unsupported Target type: {}", targetChild.name());
                                }
                            }
                        }
                    }
                    action = action_speed;
                }
                else if (longitudinalChild.name() == std::string("SpeedProfileAction"))  // v1.2
                {
                    LongSpeedProfileAction *action_speed_profile = new LongSpeedProfileAction(parent);

                    if (longitudinalChild.attribute("followingMode").empty())
                    {
                        LOG_WARN("Missing mandatory SpeedProfileAction attribute followingMode, set to position");
                        action_speed_profile->following_mode_ = FollowingMode::POSITION;  // set as default
                    }
                    else
                    {
                        std::string str = parameters.ReadAttribute(longitudinalChild, "followingMode");
                        if (str == "position")
                        {
                            action_speed_profile->following_mode_ = FollowingMode::POSITION;
                        }
                        else if (str == "follow")
                        {
                            action_speed_profile->following_mode_ = FollowingMode::FOLLOW;
                        }
                        else
                        {
                            LOG_WARN("Unsupported SpeedProfileAction followingMode value: {}, set to position", str);
                            action_speed_profile->following_mode_ = FollowingMode::POSITION;  // set as default
                        }
                    }

                    for (pugi::xml_node child = longitudinalChild.first_child(); child; child = child.next_sibling())
                    {
                        if (!strcmp(child.name(), "DynamicConstraints"))
                        {
                            parseDynamicConstraints(child, action_speed_profile->dynamics_, object);
                        }
                        else if (!strcmp(child.name(), "EntityRef"))
                        {
                            action_speed_profile->entity_ref_ = ResolveObjectReference(parameters.ReadAttribute(child, "entityRef"));
                        }
                        else if (!strcmp(child.name(), "SpeedProfileEntry"))
                        {
                            LongSpeedProfileAction::Entry entry;

                            if (child.attribute("speed").empty())
                            {
                                LOG_WARN("Missing mandatory SpeedProfileAction Entry attribute speed, set to 0");
                                entry.speed_ = 0.0;  // set as default
                            }
                            else
                            {
                                entry.speed_ = strtod(parameters.ReadAttribute(child, "speed"));
                            }

                            if (child.attribute("time").empty())
                            {
                                entry.time_ = -1.0;  // indicate not specified
                            }
                            else
                            {
                                entry.time_ = strtod(parameters.ReadAttribute(child, "time"));
                            }

                            action_speed_profile->entry_.push_back(entry);
                        }
                    }

                    action = action_speed_profile;
                }
                else if (longitudinalChild.name() == std::string("LongitudinalDistanceAction"))
                {
                    LongDistanceAction *action_dist = new LongDistanceAction(parent);

                    pugi::xml_node dynamics_node = longitudinalChild.child("DynamicConstraints");
                    if (dynamics_node != NULL)
                    {
                        parseDynamicConstraints(dynamics_node, action_dist->dynamics_, object);
                    }

                    action_dist->target_object_ = ResolveObjectReference(parameters.ReadAttribute(longitudinalChild, "entityRef"));
                    if (longitudinalChild.attribute("distance"))
                    {
                        action_dist->dist_type_ = LongDistanceAction::DistType::DISTANCE;
                        action_dist->distance_  = strtod(parameters.ReadAttribute(longitudinalChild, "distance"));
                    }
                    else if (longitudinalChild.attribute("timeGap"))
                    {
                        action_dist->dist_type_ = LongDistanceAction::DistType::TIME_GAP;
                        action_dist->distance_  = strtod(parameters.ReadAttribute(longitudinalChild, "timeGap"));
                    }
                    else
                    {
                        LOG_INFO("Need distance or timeGap");
                    }

                    std::string continuous   = parameters.ReadAttribute(longitudinalChild, "continuous");
                    action_dist->continuous_ = continuous == "true" ? true : false;

                    std::string freespace = parameters.ReadAttribute(longitudinalChild, "freespace");
                    if (freespace == "true" || freespace == "1")
                        action_dist->freespace_ = true;
                    else
                        action_dist->freespace_ = false;

                    std::string displacement = parameters.ReadAttribute(longitudinalChild, "displacement");
                    if (GetVersionMajor() <= 1 && GetVersionMinor() >= 1)
                    {
                        if (displacement.empty())
                        {
                            LOG_WARN("displacement attribute missing, setting default trailingReferencedEntity");
                            action_dist->displacement_ = LongDistanceAction::DisplacementType::TRAILING;
                        }
                        else if (displacement == "any")
                        {
                            action_dist->displacement_ = LongDistanceAction::DisplacementType::ANY;
                        }
                        else if (displacement == "trailingReferencedEntity")
                        {
                            action_dist->displacement_ = LongDistanceAction::DisplacementType::TRAILING;
                        }
                        else if (displacement == "leadingReferencedEntity")
                        {
                            action_dist->displacement_ = LongDistanceAction::DisplacementType::LEADING;
                        }
                        else
                        {
                            LOG_ERROR_AND_QUIT("Unsupported displacement type: {}", displacement);
                        }

                        if (action_dist->distance_ < 0.0)
                        {
                            // action_dist->displacement_ != LongDistanceAction::DisplacementType::NONE &&
                            LOG_WARN(
                                "Negative distance or timeGap not supported in OSC version >= 1.1. Using absolute value. Use displacement to specify leading or trailing behavior.");
                            action_dist->distance_ = abs(action_dist->distance_);
                        }
                    }
                    else if (!displacement.empty())
                    {
                        LOG_WARN("LongitudinalDistanceAction displacement not supported in OSC version {}.{}", GetVersionMajor(), GetVersionMinor());
                    }

                    action_dist->cs_ = ParseCoordinateSystem(longitudinalChild, roadmanager::CoordinateSystem::CS_ENTITY);

                    action = action_dist;
                }
            }
        }
        else if (actionChild.name() == std::string("LateralAction"))
        {
            for (pugi::xml_node lateralChild = actionChild.first_child(); lateralChild; lateralChild = lateralChild.next_sibling())
            {
                if (lateralChild.name() == std::string("LaneChangeAction"))
                {
                    LatLaneChangeAction *action_lane = new LatLaneChangeAction(parent);

                    if (!lateralChild.attribute("targetLaneOffset").empty())
                    {
                        action_lane->target_lane_offset_ = strtod(parameters.ReadAttribute(lateralChild, "targetLaneOffset"));
                    }

                    for (pugi::xml_node laneChangeChild = lateralChild.first_child(); laneChangeChild;
                         laneChangeChild                = laneChangeChild.next_sibling())
                    {
                        if (laneChangeChild.name() == std::string("LaneChangeActionDynamics"))
                        {
                            ParseTransitionDynamics(laneChangeChild, action_lane->transition_);
                        }
                        else if (laneChangeChild.name() == std::string("LaneChangeTarget"))
                        {
                            LatLaneChangeAction::Target *target       = 0;
                            roadmanager::Layer           target_layer = roadmanager::LAYER_PERMANENT;  // Default to permanent

                            for (pugi::xml_node targetChild = laneChangeChild.first_child(); targetChild; targetChild = targetChild.next_sibling())
                            {
                                if (targetChild.name() == std::string("RelativeTargetLane"))
                                {
                                    LatLaneChangeAction::TargetRelative *target_rel = new LatLaneChangeAction::TargetRelative;

                                    if ((target_rel->object_ = ResolveObjectReference(parameters.ReadAttribute(targetChild, "entityRef"))) == 0)
                                    {
                                        LOG_ERROR("Failed to find object {}", parameters.ReadAttribute(targetChild, "entityRef"));
                                        return 0;
                                    }
                                    target_rel->value_ = strtoi(parameters.ReadAttribute(targetChild, "value"));

                                    if (!targetChild.attribute("layer").empty())
                                    {
                                        std::string layer_str = parameters.ReadAttribute(targetChild, "layer");
                                        if (layer_str == "temporary")
                                        {
                                            target_layer = roadmanager::LAYER_TEMPORARY;
                                        }
                                        else if (layer_str == "permanent")
                                        {
                                            target_layer = roadmanager::LAYER_PERMANENT;
                                        }
                                        else
                                        {
                                            LOG_WARN("Unknown layer type '{}', defaulting to permanent", layer_str);
                                        }
                                    }

                                    target = target_rel;
                                }
                                else if (targetChild.name() == std::string("AbsoluteTargetLane"))
                                {
                                    LatLaneChangeAction::TargetAbsolute *target_abs = new LatLaneChangeAction::TargetAbsolute;

                                    target_abs->value_ = strtoi(parameters.ReadAttribute(targetChild, "value"));

                                    if (!targetChild.attribute("layer").empty())
                                    {
                                        std::string layer_str = parameters.ReadAttribute(targetChild, "layer");
                                        if (layer_str == "temporary")
                                        {
                                            target_layer = roadmanager::LAYER_TEMPORARY;
                                        }
                                        else if (layer_str == "permanent")
                                        {
                                            target_layer = roadmanager::LAYER_PERMANENT;
                                        }
                                        else
                                        {
                                            LOG_WARN("Unknown layer type '{}', defaulting to permanent", layer_str);
                                        }
                                    }

                                    target = target_abs;
                                }
                                else if (targetChild.name() == std::string("Layer"))
                                {
                                    std::string layer_str = parameters.ReadAttribute(targetChild, "value");
                                    if (layer_str == "temporary")
                                    {
                                        target_layer = roadmanager::LAYER_TEMPORARY;
                                    }
                                    else if (layer_str == "permanent")
                                    {
                                        target_layer = roadmanager::LAYER_PERMANENT;
                                    }
                                    else
                                    {
                                        LOG_WARN("Unknown layer type '{}', defaulting to permanent", layer_str);
                                    }
                                }
                                else
                                {
                                    LOG_WARN("Unsupported LaneChangeTarget element: {}", targetChild.name());
                                }
                            }
                            if (target)
                            {
                                target->layer_       = target_layer;
                                action_lane->target_ = target;
                            }
                        }
                    }
                    action = action_lane;
                }
                else if (lateralChild.name() == std::string("LaneOffsetAction"))
                {
                    LatLaneOffsetAction         *action_lane = new LatLaneOffsetAction(parent);
                    LatLaneOffsetAction::Target *target      = nullptr;
                    for (pugi::xml_node laneOffsetChild = lateralChild.first_child(); laneOffsetChild;
                         laneOffsetChild                = laneOffsetChild.next_sibling())
                    {
                        if (laneOffsetChild.name() == std::string("LaneOffsetActionDynamics"))
                        {
                            if (parameters.ReadAttribute(laneOffsetChild, "maxLateralAcc") != "")
                            {
                                action_lane->max_lateral_acc_ = strtod(parameters.ReadAttribute(laneOffsetChild, "maxLateralAcc"));
                                if (action_lane->max_lateral_acc_ < SMALL_NUMBER)
                                {
                                    action_lane->max_lateral_acc_ = SMALL_NUMBER;
                                }
                            }
                            else
                            {
                                action_lane->max_lateral_acc_ = 0.5;  // Just set some reasonable default value
                                LOG_WARN("Missing optional LaneOffsetAction maxLateralAcc attribute. Using default: {:.2f}",
                                         action_lane->max_lateral_acc_);
                            }

                            action_lane->transition_.shape_ = ParseDynamicsShape(parameters.ReadAttribute(laneOffsetChild, "dynamicsShape"));
                        }
                        else if (laneOffsetChild.name() == std::string("LaneOffsetTarget"))
                        {
                            for (pugi::xml_node targetChild = laneOffsetChild.first_child(); targetChild; targetChild = targetChild.next_sibling())
                            {
                                if (targetChild.name() == std::string("RelativeTargetLaneOffset"))
                                {
                                    LatLaneOffsetAction::TargetRelative *target_rel = new LatLaneOffsetAction::TargetRelative;

                                    target_rel->object_ = ResolveObjectReference(parameters.ReadAttribute(targetChild, "entityRef"));
                                    target_rel->value_  = strtod(parameters.ReadAttribute(targetChild, "value"));
                                    target              = target_rel;
                                }
                                else if (targetChild.name() == std::string("AbsoluteTargetLaneOffset"))
                                {
                                    LatLaneOffsetAction::TargetAbsolute *target_abs = new LatLaneOffsetAction::TargetAbsolute;

                                    target_abs->value_ = strtod(parameters.ReadAttribute(targetChild, "value"));
                                    target             = target_abs;
                                }
                            }
                            action_lane->target_.reset(target);
                        }
                    }
                    if (target == nullptr)
                    {
                        throw std::runtime_error("Missing LaneOffset Target");
                    }
                    action = action_lane;
                }
                else if (lateralChild.name() == std::string("LateralDistanceAction"))
                {
                    LatDistanceAction *action_dist = new LatDistanceAction(parent);

                    pugi::xml_node dynamics_node = lateralChild.child("DynamicConstraints");
                    if (dynamics_node != NULL)
                    {
                        // skip passing object to ignore entity configuration for this action
                        parseDynamicConstraints(dynamics_node, action_dist->dynamics_);
                        if (action_dist->dynamics_.max_acceleration_ < LARGE_NUMBER &&
                            action_dist->dynamics_.max_acceleration_ > object->performance_.maxAcceleration)
                        {
                            LOG_WARN("LateralDistanceAction maxAcceleration {:.2f} exceeds object {} performance value: {:.2f}. Accepted.",
                                     action_dist->dynamics_.max_acceleration_,
                                     object->GetName(),
                                     object->performance_.maxAcceleration);
                        }
                        if (action_dist->dynamics_.max_speed_ < LARGE_NUMBER && action_dist->dynamics_.max_speed_ > object->performance_.maxSpeed)
                        {
                            LOG_WARN("LateralDistanceAction maxSpeed {:.2f} exceeds object {} performance value: {:.2f}. Accepted.",
                                     action_dist->dynamics_.max_speed_,
                                     object->GetName(),
                                     object->performance_.maxSpeed);
                        }
                    }

                    std::string entity_ref = parameters.ReadAttribute(lateralChild, "entityRef");
                    if (entity_ref.empty())
                    {
                        LOG_ERROR_AND_QUIT("LateralDistanceAction: Mandatory attribute entityRef is missing");
                    }
                    action_dist->target_object_ = ResolveObjectReference(entity_ref);

                    std::string continuous = parameters.ReadAttribute(lateralChild, "continuous");
                    if (continuous.empty())
                    {
                        LOG_ERROR_AND_QUIT("LateralDistanceAction: Mandatory attribute continuous is missing");
                    }
                    action_dist->continuous_ = (continuous == "true");

                    std::string freespace = parameters.ReadAttribute(lateralChild, "freespace");
                    if (freespace.empty())
                    {
                        LOG_ERROR_AND_QUIT("LateralDistanceAction: Mandatory attribute freespace is missing");
                    }

                    action_dist->freespace_ = (freespace == "true" || freespace == "1");

                    std::string distance = parameters.ReadAttribute(lateralChild, "distance");
                    if (!distance.empty())
                    {
                        action_dist->distance_ = strtod(distance);
                    }

                    std::string displacement = parameters.ReadAttribute(lateralChild, "displacement");
                    if (GetVersionMajor() <= 1 && GetVersionMinor() >= 1)
                    {
                        if (displacement.empty())
                        {
                            LOG_WARN("displacement attribute missing, setting default 'any'");
                            action_dist->displacement_ = LatDistanceAction::DisplacementType::ANY;
                        }
                        else if (displacement == "leftToReferencedEntity")
                        {
                            action_dist->displacement_ = LatDistanceAction::DisplacementType::LEFT_TO_REFERENCED_ENTITY;
                        }
                        else if (displacement == "rightToReferencedEntity")
                        {
                            action_dist->displacement_ = LatDistanceAction::DisplacementType::RIGHT_TO_REFERENCED_ENTITY;
                        }
                        else
                        {
                            LOG_ERROR_AND_QUIT("Unsupported displacement type: {}", displacement);
                        }

                        if (action_dist->distance_ < 0.0)
                        {
                            LOG_WARN(
                                "Negative distance not supported in OSC version >= 1.1. Using absolute value. Use displacement to specify which lateral axis that applies.");
                            action_dist->distance_ = abs(action_dist->distance_);
                        }
                    }
                    else if (!displacement.empty())  // Is it supported in 1.1??
                    {
                        LOG_WARN("LateralDistanceAction displacement not supported in OSC version {}.{}", GetVersionMajor(), GetVersionMinor());
                    }

                    action_dist->cs_ = ParseCoordinateSystem(lateralChild, roadmanager::CoordinateSystem::CS_ENTITY);

                    action = action_dist;
                }
                else
                {
                    LOG_WARN("Unsupported element type: {}", lateralChild.name());
                }
            }
        }
        else if (actionChild.name() == std::string("SynchronizeAction"))
        {
            SynchronizeAction *action_synch = new SynchronizeAction(parent);

            std::string master_object_str = parameters.ReadAttribute(actionChild, "masterEntityRef");
            action_synch->master_object_  = ResolveObjectReference(master_object_str);

            pugi::xml_node target_position_master_node = actionChild.child("TargetPositionMaster");
            if (!target_position_master_node)
            {
                LOG_ERROR("Missing required element \"TargetPositionMaster\"");
                return 0;
            }
            OSCPosition *pos_osc                  = parseOSCPosition(target_position_master_node);
            action_synch->target_position_master_ = *pos_osc->GetRMPos();
            if (pos_osc->GetRMPos()->GetTrajectory() != nullptr)
            {
                action_synch->target_position_master_.SetTrajectory(pos_osc->GetRMPos()->GetTrajectory());
            }
            delete pos_osc;

            if (parameters.ReadAttribute(actionChild, "targetToleranceMaster") != "")
            {
                action_synch->tolerance_master_ = strtod(parameters.ReadAttribute(actionChild, "targetToleranceMaster"));
            }

            pugi::xml_node target_position_node = actionChild.child("TargetPosition");
            if (!target_position_node)
            {
                LOG_ERROR("Missing required element \"TargetPosition\"");
                return 0;
            }

            pos_osc                        = parseOSCPosition(target_position_node);
            action_synch->target_position_ = *pos_osc->GetRMPos();
            if (pos_osc->GetRMPos()->GetTrajectory() != nullptr)
            {
                action_synch->target_position_.SetTrajectory(pos_osc->GetRMPos()->GetTrajectory());
            }
            delete pos_osc;

            if (parameters.ReadAttribute(actionChild, "targetTolerance") != "")
            {
                action_synch->tolerance_ = strtod(parameters.ReadAttribute(actionChild, "targetTolerance"));
            }

            pugi::xml_node target_speed_node = actionChild.child("FinalSpeed");
            if (target_speed_node)
            {
                pugi::xml_node final_speed_element = target_speed_node.first_child();
                if (final_speed_element.empty())
                {
                    throw std::runtime_error("Unexpected missing FinalSpeed child element");
                }

                if (!strcmp(final_speed_element.name(), "AbsoluteSpeed"))
                {
                    LongSpeedAction::TargetAbsolute *targetSpeedAbs = new LongSpeedAction::TargetAbsolute;
                    targetSpeedAbs->value_                          = strtod(parameters.ReadAttribute(final_speed_element, "value"));
                    action_synch->final_speed_.reset(targetSpeedAbs);
                }
                else if (!strcmp(final_speed_element.name(), "RelativeSpeedToMaster"))
                {
                    LongSpeedAction::TargetRelative *targetSpeedRel = new LongSpeedAction::TargetRelative;

                    targetSpeedRel->value_ = strtod(parameters.ReadAttribute(final_speed_element, "value"));

                    targetSpeedRel->continuous_ = true;  // Continuous adaption needed

                    targetSpeedRel->object_ = action_synch->master_object_;  // Master object is the pivot vehicle

                    std::string value_type = parameters.ReadAttribute(final_speed_element, "speedTargetValueType");
                    if (value_type == "delta")
                    {
                        targetSpeedRel->value_type_ = LongSpeedAction::TargetRelative::ValueType::DELTA;
                    }
                    else if (value_type == "factor")
                    {
                        targetSpeedRel->value_type_ = LongSpeedAction::TargetRelative::ValueType::FACTOR;
                    }
                    else if (value_type == "")
                    {
                        LOG_WARN("Value type missing - falling back to delta");
                        targetSpeedRel->value_type_ = LongSpeedAction::TargetRelative::DELTA;
                    }
                    else
                    {
                        LOG_WARN("Value type {} not valid", value_type);
                    }
                    action_synch->final_speed_.reset(targetSpeedRel);
                }
                else
                {
                    LOG_ERROR("Unexpected FinalSpeed element: {}", final_speed_element.name());
                    throw std::runtime_error("Unexpected FinalSpeed element");
                }

                // Check for optional steady state element
                pugi::xml_node steady_state_node = final_speed_element.first_child();
                if (!steady_state_node.empty())
                {
                    if (GetVersionMajor() <= 1 && GetVersionMinor() < 1)
                    {
                        LOG_INFO("SynchronizeAction::SteadyState introduced in v1.1. Reading anyway.");
                    }
                    if (action_synch->final_speed_->type_ == scenarioengine::LongSpeedAction::Target::TargetType::ABSOLUTE_SPEED &&
                        action_synch->final_speed_->GetValue() < SMALL_NUMBER)
                    {
                        LOG_ERROR("SynchronizeAction steady state with 0 or negative final speed ({:.2f}) is not supported",
                                  action_synch->final_speed_->GetValue());
                        throw std::runtime_error("SynchronizeAction steady state with 0 or negative final speed is not supported");
                    }
                    if (!strcmp(steady_state_node.name(), "TargetDistanceSteadyState"))
                    {
                        action_synch->steadyState_.type_ = SynchronizeAction::SteadyStateType::STEADY_STATE_DIST;
                        action_synch->steadyState_.dist_ = strtod(parameters.ReadAttribute(steady_state_node, "distance"));
                    }
                    else if (!strcmp(steady_state_node.name(), "TargetTimeSteadyState"))
                    {
                        action_synch->steadyState_.type_ = SynchronizeAction::SteadyStateType::STEADY_STATE_TIME;
                        action_synch->steadyState_.time_ = strtod(parameters.ReadAttribute(steady_state_node, "time"));
                    }
                    else if (!strcmp(steady_state_node.name(), "TargetPositionSteadyState"))
                    {
                        pos_osc                         = parseOSCPosition(steady_state_node);
                        action_synch->steadyState_.pos_ = *pos_osc->GetRMPos();
                        if (pos_osc->GetRMPos()->GetTrajectory() != nullptr)
                        {
                            action_synch->steadyState_.pos_.SetTrajectory(pos_osc->GetRMPos()->GetTrajectory());
                        }
                        delete pos_osc;
                        action_synch->steadyState_.type_ = SynchronizeAction::SteadyStateType::STEADY_STATE_POS;
                    }
                    else
                    {
                        LOG_ERROR("Unexpected child element: {}", steady_state_node.name());
                        throw std::runtime_error("Unexpected child element: " + std::string(steady_state_node.name()));
                    }
                }
            }
            action = action_synch;
        }
        else if (actionChild.name() == std::string("TeleportAction"))
        {
            TeleportAction *action_pos = new TeleportAction(parent);
            OSCPosition    *pos        = parseOSCPosition(actionChild.first_child());
            action_pos->position_      = *pos->GetRMPos();
            if (pos->GetRMPos()->GetTrajectory() != nullptr)
            {
                action_pos->position_.SetTrajectory(pos->GetRMPos()->GetTrajectory());
            }
            action = action_pos;
            delete pos;
        }
        else if (actionChild.name() == std::string("TrailerAction"))
        {
            pugi::xml_node trailer_action_node = actionChild.first_child();
            if (trailer_action_node.empty())
            {
                LOG_ERROR("TrailerAction: missing child element");
                return nullptr;
            }

            if (trailer_action_node.name() == std::string("ConnectTrailerAction"))
            {
                ConnectTrailerAction *action_trailer = new ConnectTrailerAction(parent);
                std::string           trailer_ref    = parameters.ReadAttribute(trailer_action_node, "trailerRef");
                if (trailer_ref.empty())
                {
                    // Try with attribute name from old prototype implementation
                    trailer_ref = parameters.ReadAttribute(trailer_action_node, "trailer");
                    if (!trailer_ref.empty())
                    {
                        LOG_WARN("Warning: Accepting trailer ref attribute 'trailer'. Consider use correct 'trailerRef' instead.");
                    }
                }

                if (!trailer_ref.empty())
                {
                    action_trailer->trailer_object_ = ResolveObjectReference(trailer_ref);
                }
                else
                {
                    LOG_ERROR("TrailerAction: Missing mandatory trailer reference, ignoring action");
                    return nullptr;
                }

                action = action_trailer;
            }
            else if (trailer_action_node.name() == std::string("DisconnectTrailerAction"))
            {
                DisconnectTrailerAction *action_trailer = new DisconnectTrailerAction(parent);
                action                                  = action_trailer;
            }
            else
            {
                LOG_ERROR("TrailerAction: Unexpected child element name: {}", trailer_action_node.name());
            }
        }
        else if (actionChild.name() == std::string("RoutingAction"))
        {
            for (pugi::xml_node routingChild = actionChild.first_child(); routingChild; routingChild = routingChild.next_sibling())
            {
                if (routingChild.name() == std::string("AssignRouteAction"))
                {
                    for (pugi::xml_node assignRouteChild = routingChild.first_child(); assignRouteChild;
                         assignRouteChild                = assignRouteChild.next_sibling())
                    {
                        if (assignRouteChild.name() == std::string("Route"))
                        {
                            AssignRouteAction *action_follow_route = new AssignRouteAction(parent);
                            action_follow_route->route_            = parseOSCRoute(assignRouteChild);
                            action                                 = action_follow_route;
                        }
                        else if (assignRouteChild.name() == std::string("CatalogReference"))
                        {
                            AssignRouteAction *action_assign_route = new AssignRouteAction(parent);

                            // Find route in catalog
                            Entry *entry = ResolveCatalogReference(assignRouteChild);

                            if (entry == 0 || entry->root_ == 0)
                            {
                                throw std::runtime_error("Failed to resolve catalog reference");
                            }

                            if (entry->type_ == CatalogType::CATALOG_ROUTE)
                            {
                                // Make a new instance from catalog entry
                                action_assign_route->route_ = parseOSCRoute(entry->GetNode());
                                action                      = action_assign_route;
                                break;
                            }
                            else
                            {
                                throw std::runtime_error(std::string("Found catalog entry ") + entry->name_ +
                                                         ". But wrong type: " + entry->GetTypeAsStr() +
                                                         ". Expected: " + Entry::GetTypeAsStr_(CatalogType::CATALOG_ROUTE) + ".");
                            }
                        }
                    }
                }
                else if (routingChild.name() == std::string("FollowTrajectoryAction"))
                {
                    FollowTrajectoryAction *action_follow_trajectory = new FollowTrajectoryAction(parent);

                    if (!routingChild.attribute("initialDistanceOffset").empty())
                    {
                        action_follow_trajectory->initialDistanceOffset_ = strtod(parameters.ReadAttribute(routingChild, "initialDistanceOffset"));
                    }
                    else
                    {
                        action_follow_trajectory->initialDistanceOffset_ = 0.0;
                    }

                    action_follow_trajectory->following_mode_ = FollowingMode::FOLLOW;
                    pugi::xml_node followingModeNode          = routingChild.child("TrajectoryFollowingMode");
                    if (followingModeNode != NULL)
                    {
                        std::string followingMode = parameters.ReadAttribute(followingModeNode, "followingMode");
                        if (followingMode.empty())
                        {
                            LOG_WARN("trajectoryFollowingMode followingMode attribute missing, applying \"follow\"");
                        }
                        else if (followingMode == "position")
                        {
                            action_follow_trajectory->following_mode_ = FollowingMode::POSITION;
                        }
                        else if (followingMode != "follow")
                        {
                            LOG_WARN("trajectoryFollowingMode {} not supported yet, applying \"follow\"", followingMode);
                        }
                    }
                    else
                    {
                        LOG_WARN("trajectoryFollowingMode missing, applying \"following\"");
                    }

                    for (pugi::xml_node followTrajectoryChild = routingChild.first_child(); followTrajectoryChild;
                         followTrajectoryChild                = followTrajectoryChild.next_sibling())
                    {
                        if (followTrajectoryChild.name() == std::string("TrajectoryRef"))
                        {
                            action_follow_trajectory->traj_ = parseTrajectoryRef(followTrajectoryChild);
                        }
                        else if (followTrajectoryChild.name() == std::string("Trajectory"))
                        {
                            action_follow_trajectory->traj_ = parseTrajectory(followTrajectoryChild);
                        }
                        else if (followTrajectoryChild.name() == std::string("CatalogReference"))
                        {
                            // Find trajectory in catalog
                            Entry *entry = ResolveCatalogReference(followTrajectoryChild);

                            if (entry == 0 || entry->root_ == 0)
                            {
                                throw std::runtime_error("Failed to resolve catalog reference");
                            }

                            if (entry->type_ == CatalogType::CATALOG_TRAJECTORY)
                            {
                                // Make a new instance from catalog entry
                                action_follow_trajectory->traj_ = parseTrajectory(entry->GetNode());
                            }
                            else
                            {
                                throw std::runtime_error(std::string("Found catalog entry ") + entry->name_ +
                                                         ". But wrong type: " + entry->GetTypeAsStr() +
                                                         ". Expected: " + Entry::GetTypeAsStr_(CatalogType::CATALOG_ROUTE) + ".");
                            }
                        }
                        else if (followTrajectoryChild.name() == std::string("TimeReference"))
                        {
                            pugi::xml_node timingNode = followTrajectoryChild.first_child();
                            if (timingNode && std::string(timingNode.name()) == "Timing")
                            {
                                std::string timeDomain = parameters.ReadAttribute(timingNode, "domainAbsoluteRelative");
                                if (timeDomain == "relative")
                                {
                                    action_follow_trajectory->timing_domain_ = FollowTrajectoryAction::TimingDomain::TIMING_RELATIVE;
                                }
                                else if (timeDomain == "absolute")
                                {
                                    action_follow_trajectory->timing_domain_ = FollowTrajectoryAction::TimingDomain::TIMING_ABSOLUTE;
                                }
                                else
                                {
                                    throw std::runtime_error("Unexpected TimeDomain: " + timeDomain);
                                }

                                action_follow_trajectory->timing_scale_  = strtod(parameters.ReadAttribute(timingNode, "scale"));
                                action_follow_trajectory->timing_offset_ = strtod(parameters.ReadAttribute(timingNode, "offset"));
                            }
                            else if (timingNode && std::string(timingNode.name()) == "None")
                            {
                                action_follow_trajectory->timing_domain_ = FollowTrajectoryAction::TimingDomain::NONE;
                            }
                            else
                            {
                                LOG_WARN("Missing TimeReference child element, set to None");
                                action_follow_trajectory->timing_domain_ = FollowTrajectoryAction::TimingDomain::NONE;
                            }
                        }
                    }

                    // Check that trajectory has time duration
                    if (action_follow_trajectory->timing_domain_ != FollowTrajectoryAction::TimingDomain::NONE &&
                        action_follow_trajectory->traj_->GetDuration() < SMALL_NUMBER)
                    {
                        LOG_WARN("Warning: FollowTrajectoryAction {} timeref is != NONE but trajectory duration is 0. Applying timeref=NONE.",
                                 action_follow_trajectory->GetName());
                        action_follow_trajectory->timing_domain_ = FollowTrajectoryAction::TimingDomain::NONE;
                    }

                    // If trajectory contains timestamps and time reference it affects both lateral and longitudinal domains
                    // otherwise only lateral
                    if (action_follow_trajectory->timing_domain_ == FollowTrajectoryAction::TimingDomain::NONE)
                    {
                        action_follow_trajectory->domains_ = static_cast<unsigned int>(ControlDomainMasks::DOMAIN_MASK_LAT);
                    }
                    else
                    {
                        action_follow_trajectory->domains_ = static_cast<unsigned int>(ControlDomainMasks::DOMAIN_MASK_LAT_AND_LONG);
                    }

                    action = action_follow_trajectory;
                }
                else if (routingChild.name() == std::string("AcquirePositionAction"))
                {
                    AcquirePositionAction *acqPosAction = new AcquirePositionAction(parent);

                    OSCPosition *pos               = parseOSCPosition(routingChild.first_child());
                    acqPosAction->target_position_ = *pos->GetRMPos();
                    delete pos;

                    action = acqPosAction;
                }
                else if (routingChild.name() == std::string("RandomRouteAction"))
                {
                    action = new RandomRouteAction(parent);
                }
                else if (routingChild.name() == std::string("PreferredLaneLayerAction"))
                {
                    PreferredLaneLayerAction *preferredLayerAction = new PreferredLaneLayerAction(parent);

                    std::string layer_str = parameters.ReadAttribute(routingChild, "layer");
                    if (layer_str == "temporary")
                    {
                        preferredLayerAction->layer_ = roadmanager::LAYER_TEMPORARY;
                    }
                    else if (layer_str == "permanent")
                    {
                        preferredLayerAction->layer_ = roadmanager::LAYER_PERMANENT;
                    }
                    else
                    {
                        LOG_WARN("Unknown layer type '{}', defaulting to permanent", layer_str);
                        preferredLayerAction->layer_ = roadmanager::LAYER_PERMANENT;
                    }

                    action = preferredLayerAction;
                }
                else
                {
                    throw std::runtime_error("Action is not supported: " + std::string(routingChild.name()));
                }
            }
        }
        else if (actionChild.name() == std::string("ActivateControllerAction"))
        {
            if (disable_controllers_)
            {
                LOG_INFO("Skipping ActivateControllerAction for object {} due to --disable_controllers", object->GetName());
                continue;
            }

            if (GetVersionMajor() == 1 && GetVersionMinor() == 1)
            {
                LOG_WARN("In OSC 1.1 ActivateControllerAction should be placed under ControllerAction. Accepting anyway.");
            }

            ActivateControllerAction *activateControllerAction = parseActivateControllerAction(actionChild, parent);

            action = activateControllerAction;
        }
        else if (actionChild.name() == std::string("ControllerAction"))
        {
            pugi::xml_node controllerChild = actionChild.first_child();

            if (disable_controllers_)
            {
                LOG_INFO("Skipping {} for object {} due to --disable_controllers", controllerChild.name(), object->GetName());
                continue;
            }

            if (controllerChild.name() == std::string("AssignControllerAction"))
            {
                std::string ctrl_name;

                pugi::xml_node controllerDefNode = controllerChild.first_child();  // assume child element is controller definition

                if (GetVersionMinor() >= 3)
                {
                    // expect an "ObjectController" parent umbrella element in between
                    pugi::xml_node objectControllerNode = controllerChild.child("ObjectController");
                    if (objectControllerNode)
                    {
                        controllerDefNode = objectControllerNode.first_child();
                        ctrl_name         = parameters.ReadAttribute(objectControllerNode, "name");
                    }
                }

                Controller *controller = 0;
                if (controllerDefNode.name() == std::string("Controller"))
                {
                    controller = parseOSCObjectController(controllerDefNode);
                }
                else if (controllerDefNode.name() == std::string("CatalogReference"))
                {
                    Entry *entry = ResolveCatalogReference(controllerDefNode);

                    if (entry == 0)
                    {
                        LOG_ERROR("No entry found");
                    }
                    else
                    {
                        if (entry->type_ == CatalogType::CATALOG_CONTROLLER)
                        {
                            controller = parseOSCObjectController(entry->GetNode());
                        }
                        else
                        {
                            LOG_ERROR("Unexpected catalog type {}", entry->GetTypeAsStr());
                        }
                    }
                }
                else
                {
                    LOG_ERROR("Unexpected AssignControllerAction subelement: {}", controllerDefNode.name());
                    return 0;
                }

                if (controller)
                {
                    controller->SetName(ctrl_name);
                    controller_.push_back(controller);
                    controller->LinkObject(object);
                }

                ControlActivationMode lat_mode   = ControlActivationMode::UNDEFINED;
                ControlActivationMode long_mode  = ControlActivationMode::UNDEFINED;
                ControlActivationMode light_mode = ControlActivationMode::UNDEFINED;
                ControlActivationMode anim_mode  = ControlActivationMode::UNDEFINED;

                std::string lat_str   = parameters.ReadAttribute(controllerChild, "activateLateral");
                std::string long_str  = parameters.ReadAttribute(controllerChild, "activateLongitudinal");
                std::string light_str = parameters.ReadAttribute(controllerChild, "activateLighting");
                std::string anim_str  = parameters.ReadAttribute(controllerChild, "activateAnimation");

                if (lat_str == "false")
                {
                    lat_mode = ControlActivationMode::OFF;
                }
                else if (lat_str == "true")
                {
                    lat_mode = ControlActivationMode::ON;
                }

                if (long_str == "false")
                {
                    long_mode = ControlActivationMode::OFF;
                }
                else if (long_str == "true")
                {
                    long_mode = ControlActivationMode::ON;
                }

                if (light_str == "false")
                {
                    light_mode = ControlActivationMode::OFF;
                }
                else if (light_str == "true")
                {
                    light_mode = ControlActivationMode::ON;
                }

                if (anim_str == "false")
                {
                    anim_mode = ControlActivationMode::OFF;
                }
                else if (anim_str == "true")
                {
                    LOG_WARN("Animation activation is not supported yet");
                    anim_mode = ControlActivationMode::ON;
                }

                AssignControllerAction *assignControllerAction =
                    new AssignControllerAction(controller, lat_mode, long_mode, light_mode, anim_mode, parent);

                action = assignControllerAction;
            }
            else if (controllerChild.name() == std::string("OverrideControllerValueAction"))
            {
                OverrideControlAction *override_action = new OverrideControlAction(parent);
                bool                   verFromMinor2   = (GetVersionMajor() == 1 && GetVersionMinor() >= 2);

                for (pugi::xml_node controllerDefNode = controllerChild.first_child(); controllerDefNode;
                     controllerDefNode                = controllerDefNode.next_sibling())
                {
                    Object::OverrideActionStatus overrideStatus;

                    // read active flag
                    overrideStatus.active = parameters.ReadAttribute(controllerDefNode, "active") == "true" ? true : false;

                    if (controllerDefNode.name() == std::string("Throttle"))
                    {
                        double value         = strtod(parameters.ReadAttribute(controllerDefNode, "value"));
                        overrideStatus.type  = static_cast<int>(Object::OverrideType::OVERRIDE_THROTTLE);
                        overrideStatus.value = override_action->RangeCheckAndErrorLog(Object::OverrideType::OVERRIDE_THROTTLE, value);

                        // version 1.2 with throttle attribute
                        if ((verFromMinor2) && (!(controllerDefNode.attribute("maxRate").empty())))
                        {
                            double maxRate         = strtod(parameters.ReadAttribute(controllerDefNode, "maxRate"));
                            overrideStatus.maxRate = maxRate;
                        }
                    }
                    else if (controllerDefNode.name() == std::string("Brake"))
                    {
                        overrideStatus.type             = Object::OverrideType::OVERRIDE_BRAKE;
                        pugi::xml_node brake_input_node = controllerDefNode.first_child();

                        if (brake_input_node.empty())
                        {
                            // No BrakeInput child element
                            double value         = strtod(parameters.ReadAttribute(controllerDefNode, "value"));
                            overrideStatus.value = override_action->RangeCheckAndErrorLog(Object::OverrideType::OVERRIDE_BRAKE, value);
                            if (verFromMinor2)
                            {
                                LOG_WARN("From version 1.2 BrakeInput element should be used instead of value attribute, Accepting anyway");
                            }
                        }
                        else
                        {
                            // BrakeInput child element seems to be present
                            double value = strtod(parameters.ReadAttribute(brake_input_node, "value"));
                            if ((brake_input_node.name() == std::string("BrakeForce")))
                            {
                                overrideStatus.value_type = static_cast<int>(Object::OverrideBrakeType::Force);
                                // No upper limit
                                if (value < 0.0)
                                {
                                    LOG_WARN("Unexpected negative brake force {:.2f} - ignoring, set to 0", value);
                                    overrideStatus.value = 0.0;
                                }
                                else
                                {
                                    overrideStatus.value = value;
                                }
                            }
                            else if ((controllerDefNode.first_child().name() == std::string("BrakePercent")))
                            {
                                overrideStatus.value_type = static_cast<int>(Object::OverrideBrakeType::Percent);
                                overrideStatus.value      = override_action->RangeCheckAndErrorLog(Object::OverrideType::OVERRIDE_BRAKE, value);
                            }
                            else
                            {
                                LOG_ERROR("Unexpected Brake child element: {}", brake_input_node.name());
                                delete override_action;
                                return 0;
                            }

                            // Check for optional maxRate attribute
                            if (!brake_input_node.attribute("maxRate").empty())
                            {
                                overrideStatus.maxRate = strtod(parameters.ReadAttribute(brake_input_node, "maxRate"));
                            }

                            if (!verFromMinor2)
                            {
                                LOG_ERROR("Unexpected BrakeInput element in version {}.{}, introduced in OSC 1.2",
                                          GetVersionMajor(),
                                          GetVersionMinor());
                            }
                        }
                    }
                    else if (controllerDefNode.name() == std::string("Clutch"))
                    {
                        double value         = strtod(parameters.ReadAttribute(controllerDefNode, "value"));
                        overrideStatus.type  = Object::OverrideType::OVERRIDE_CLUTCH;
                        overrideStatus.value = override_action->RangeCheckAndErrorLog(Object::OverrideType::OVERRIDE_CLUTCH, value);

                        // version 1.2 with clutch attribute
                        if ((verFromMinor2) && (!(controllerDefNode.attribute("maxRate").empty())))
                        {
                            double maxRate         = strtod(parameters.ReadAttribute(controllerDefNode, "maxRate"));
                            overrideStatus.maxRate = maxRate;
                        }
                    }
                    else if (controllerDefNode.name() == std::string("ParkingBrake"))
                    {
                        overrideStatus.type                     = Object::OverrideType::OVERRIDE_PARKING_BRAKE;
                        pugi::xml_node parking_brake_input_node = controllerDefNode.first_child();

                        if (parking_brake_input_node.empty())
                        {
                            // No BrakeInput child element
                            double value         = strtod(parameters.ReadAttribute(controllerDefNode, "value"));
                            overrideStatus.value = override_action->RangeCheckAndErrorLog(Object::OverrideType::OVERRIDE_PARKING_BRAKE, value);
                            if (verFromMinor2)
                            {
                                LOG_WARN("From version 1.2 BrakeInput element should be used instead of value attribute, Accepting anyway");
                            }
                        }
                        else
                        {
                            // BrakeInput child element seems to be present
                            double value = strtod(parameters.ReadAttribute(parking_brake_input_node, "value"));
                            if ((parking_brake_input_node.name() == std::string("BrakeForce")))
                            {
                                overrideStatus.value_type = static_cast<int>(Object::OverrideBrakeType::Force);
                                // No upper limit
                                if (value < 0.0)
                                {
                                    LOG_WARN("Unexpected negative brake force {:.2f} - ignoring, set to 0", value);
                                    overrideStatus.value = 0.0;
                                }
                                else
                                {
                                    overrideStatus.value = value;
                                }
                            }
                            else if ((controllerDefNode.first_child().name() == std::string("BrakePercent")))
                            {
                                overrideStatus.value_type = static_cast<int>(Object::OverrideBrakeType::Percent);
                                overrideStatus.value = override_action->RangeCheckAndErrorLog(Object::OverrideType::OVERRIDE_PARKING_BRAKE, value);
                            }
                            else
                            {
                                LOG_ERROR("Unexpected Parking Brake child element: {}", parking_brake_input_node.name());
                                delete override_action;
                                return 0;
                            }

                            // Check for optional maxRate attribute
                            if (!parking_brake_input_node.attribute("maxRate").empty())
                            {
                                overrideStatus.maxRate = strtod(parameters.ReadAttribute(parking_brake_input_node, "maxRate"));
                            }

                            if (!verFromMinor2)
                            {
                                LOG_ERROR("Unexpected BrakeInput element in version {}.{}, introduced in OSC 1.2",
                                          GetVersionMajor(),
                                          GetVersionMinor());
                            }
                        }
                    }

                    else if (controllerDefNode.name() == std::string("SteeringWheel"))
                    {
                        double value        = strtod(parameters.ReadAttribute(controllerDefNode, "value"));
                        overrideStatus.type = Object::OverrideType::OVERRIDE_STEERING_WHEEL;
                        overrideStatus.value =
                            override_action->RangeCheckAndErrorLog(Object::OverrideType::OVERRIDE_STEERING_WHEEL, value, -2 * M_PI, 2 * M_PI);
                        // version 1.2 and steering maxRate attribute
                        if ((verFromMinor2) && (!(controllerDefNode.attribute("maxRate").empty())))
                        {
                            double maxRate         = strtod(parameters.ReadAttribute(controllerDefNode, "maxRate"));
                            overrideStatus.maxRate = maxRate;
                        }
                        // version 1.2 and steering maxTorque attribute
                        if ((verFromMinor2) && (!(controllerDefNode.attribute("maxTorque").empty())))
                        {
                            double maxTorque         = strtod(parameters.ReadAttribute(controllerDefNode, "maxTorque"));
                            overrideStatus.maxTorque = maxTorque;
                        }
                    }
                    else if (controllerDefNode.name() == std::string("Gear"))
                    {
                        overrideStatus.type = Object::OverrideType::OVERRIDE_GEAR;
                        // version < 1.2 or no gear type
                        if (controllerDefNode.first_child().empty())
                        {
                            overrideStatus.value_type = static_cast<int>(Object::OverrideGearType::Manual);
                            if (!(controllerDefNode.attribute("number").empty()))  // version < 1.2 with number attribute
                            {
                                // Skip range check since valid range is [-inf, inf]
                                overrideStatus.number = static_cast<int>(strtod(parameters.ReadAttribute(controllerDefNode, "number")));
                            }
                            else if (!(controllerDefNode.attribute("value").empty()))  // version 1.1.1 with value attribute
                            {
                                // Skip range check since valid range is [-inf, inf]
                                overrideStatus.number = static_cast<int>(strtod(parameters.ReadAttribute(controllerDefNode, "value")));
                                LOG_WARN("Unexpected Gear attribute name, change value to number, Accepting this time");
                            }
                            else
                            {
                                LOG_ERROR("Unexpected OverrideControllerValueAction subelement: {}", controllerDefNode.name());
                                delete override_action;
                                return 0;
                            }
                        }
                        // version 1.2
                        else
                        {
                            if (controllerDefNode.first_child().name() == std::string("AutomaticGear"))
                            {
                                int number;
                                overrideStatus.value_type = static_cast<int>(Object::OverrideGearType::Automatic);
                                std::string number_str    = parameters.ReadAttribute(controllerDefNode.first_child(), "gear");
                                if (number_str == std::string("r"))
                                {
                                    number = -1;
                                }
                                else if (number_str == std::string("p"))
                                {
                                    number = 1;
                                }
                                else if (number_str == std::string("n"))
                                {
                                    number = 0;
                                }
                                else if (number_str == std::string("d"))
                                {
                                    number = 2;
                                }
                                else
                                {
                                    LOG_ERROR("Unexpected AutomaticGear number: {}", number_str);
                                    delete override_action;
                                    return 0;
                                }

                                // Range check was done above
                                overrideStatus.number = number;
                            }
                            // version 1.2 with ManualGear attribute
                            else if (controllerDefNode.first_child().name() == std::string("ManualGear"))
                            {
                                overrideStatus.value_type = static_cast<int>(Object::OverrideGearType::Manual);
                                // Skip range check since valid range is [-inf, inf]
                                overrideStatus.number = strtoi(parameters.ReadAttribute(controllerDefNode.first_child(), "number"));
                            }
                            else
                            {
                                LOG_ERROR("Unexpected Gear child element: {}", controllerDefNode.first_child().name());
                                delete override_action;
                                return 0;
                            }
                            if (!verFromMinor2)
                            {
                                LOG_ERROR("Unexpected Gear element in version {}.{}, introduced in OSC 1.2", GetVersionMajor(), GetVersionMinor());
                            }
                        }
                    }
                    else
                    {
                        LOG_ERROR("Unexpected OverrideControllerValueAction subelement: {}", controllerDefNode.name());
                        delete override_action;
                        return 0;
                    }

                    override_action->AddOverrideStatus(overrideStatus);
                }

                action = override_action;
            }
            else if (controllerChild.name() == std::string("ActivateControllerAction"))
            {
                if (GetVersionMajor() == 1 && GetVersionMinor() == 0)
                {
                    LOG_WARN("In OSC 1.0 ActivateControllerAction should be placed under PrivateAction. Accepting anyway.");
                }

                ActivateControllerAction *activateControllerAction = parseActivateControllerAction(controllerChild, parent);

                action = activateControllerAction;
            }
            else
            {
                LOG_ERROR("Unexpected ControllerAction subelement: {}", controllerChild.name());
            }
        }
        else if (actionChild.name() == std::string("VisibilityAction"))
        {
            bool graphics = true;
            bool traffic  = true;
            bool sensors  = true;

            // Find attributes
            std::string attributeString = parameters.ReadAttribute(actionChild, "graphics");
            if (attributeString == "false" || attributeString == "False")
            {
                graphics = false;
            }

            attributeString = parameters.ReadAttribute(actionChild, "traffic");
            if (attributeString == "false" || attributeString == "False")
            {
                traffic = false;
            }

            attributeString = parameters.ReadAttribute(actionChild, "sensors");
            if (attributeString == "false" || attributeString == "False")
            {
                sensors = false;
            }

            VisibilityAction *visAction = new VisibilityAction(parent);
            visAction->graphics_        = graphics;
            visAction->traffic_         = traffic;
            visAction->sensors_         = sensors;

            action = visAction;
        }
        else if (actionChild.name() == std::string("AppearanceAction"))
        {
            pugi::xml_node appearanceActionChild = actionChild.first_child();
            if (appearanceActionChild.name() == std::string("AnimationAction"))
            {
                LOG_ERROR("AppearanceAction: AnimationAction not supported yet");
                return 0;
            }
            else if (appearanceActionChild.name() != std::string("LightStateAction"))
            {
                LOG_WARN("AppearanceAction: Missing action element");
                return 0;
            }

            LightStateAction *lightStateAction = new LightStateAction(parent);

            if (const auto &val = parameters.ReadAttribute(appearanceActionChild, "transitionTime"); !val.empty())
            {
                lightStateAction->SetTransitionTime(strtod(val));
            }

            bool        ok           = true;
            bool        light_type   = false;
            bool        light_state  = false;
            bool        color_set    = false;
            bool        colorRgbSet  = false;
            bool        colorCmykSet = false;
            std::string color        = "";
            for (pugi::xml_node lightStateActionChild = appearanceActionChild.first_child(); lightStateActionChild;
                 lightStateActionChild                = lightStateActionChild.next_sibling())
            {
                if (lightStateActionChild.name() == std::string("LightType"))
                {
                    light_type = true;
                    for (pugi::xml_node lightTypeChild = lightStateActionChild.first_child(); lightTypeChild;
                         lightTypeChild                = lightTypeChild.next_sibling())
                    {
                        if (lightTypeChild.name() == std::string("VehicleLight"))
                        {
                            auto lightType =
                                lightStateAction->GetVehicleLightTypeFromStr(parameters.ReadAttribute(lightTypeChild, "vehicleLightType"));
                            if (lightType != Object::VehicleLightType::UNDEFINED)
                            {
                                lightStateAction->SetVehicleLightType(lightType);
                                continue;
                            }
                        }
                        else if (lightTypeChild.name() == std::string("UserDefinedLight"))
                        {
                            LOG_WARN("LightStateAction: UserDefinedLight not supported yet, skipping");
                        }
                        else
                        {
                            LOG_WARN("LightStateAction: Missing mandatory field 'VehicleLight', skipping");
                        }

                        ok = false;
                    }
                }
                else if (lightStateActionChild.name() == std::string("LightState"))
                {
                    light_state = true;
                    if (const auto &val = parameters.ReadAttribute(lightStateActionChild, "flashingOffDuration"); !val.empty())
                    {
                        lightStateAction->SetFlashingOffDuration(strtod(val));
                    }

                    if (const auto &val = parameters.ReadAttribute(lightStateActionChild, "flashingOnDuration"); !val.empty())
                    {
                        lightStateAction->SetFlashingOnDuration(strtod(val));
                    }

                    if (const auto &val = parameters.ReadAttribute(lightStateActionChild, "luminousIntensity"); !val.empty())
                    {
                        lightStateAction->SetLuminousIntensity(strtod(val));
                        lightStateAction->SetLuminousitySet(true);
                    }

                    if (const auto &val = parameters.ReadAttribute(lightStateActionChild, "mode"); !val.empty())
                    {
                        auto mode = lightStateAction->GetVehicleLightModeFromStr(val);
                        lightStateAction->SetVehicleLightMode(mode);
                    }
                    else
                    {  // shall be stopped
                        LOG_WARN("LightStateAction: Missing mandatory attriute 'mode' in LightState");
                        ok = false;
                    }

                    for (auto colorChild = lightStateActionChild.first_child(); colorChild; colorChild = colorChild.next_sibling())
                    {
                        if (colorChild.name() != std::string("Color"))
                        {
                            LOG_WARN("LightStateAction: Unknown element {} inside LightState, expected 'Color'", colorChild.name());
                            ok = false;
                            break;
                        }

                        if (const auto &val = parameters.ReadAttribute(colorChild, "colorType"); !val.empty())
                        {
                            color           = val;
                            auto color_enum = lightStateAction->GetVehicleLightColorFromStr(val);
                            lightStateAction->SetVehicleLightColor(color_enum);
                            color_set = true;
                        }

                        for (pugi::xml_node colorDesChild = colorChild.first_child(); colorDesChild; colorDesChild = colorDesChild.next_sibling())
                        {
                            if (colorDesChild.name() == std::string("ColorRgb"))
                            {
                                const std::string r = parameters.ReadAttribute(colorDesChild, "red");
                                const std::string g = parameters.ReadAttribute(colorDesChild, "green");
                                const std::string b = parameters.ReadAttribute(colorDesChild, "blue");

                                if (r.empty() || g.empty() || b.empty())
                                {
                                    LOG_WARN("LighStateAction: All RGB values required, got r:{} g:{} b:{}", r, g, b);
                                    ok = false;
                                    break;
                                }

                                double rgb_arr[3] = {strtod(r), strtod(g), strtod(b)};
                                if (!ArrayZeroToOne(rgb_arr, 3))
                                {
                                    // TODO: Shall we proceed in case someone has given out of range values? If yes, set isModelRgbAccepted in
                                    // LightStateAction and update Start()
                                    LOG_WARN("LightStateAction: RGB values out of valid range (0..1), skipping");
                                    ok = false;
                                    break;
                                }

                                lightStateAction->SetRGB(rgb_arr[0], rgb_arr[1], rgb_arr[2]);
                                colorRgbSet = true;
                            }
                            else if (colorDesChild.name() == std::string("ColorCmyk"))
                            {
                                const std::string c = parameters.ReadAttribute(colorDesChild, "cyan");
                                const std::string m = parameters.ReadAttribute(colorDesChild, "magenta");
                                const std::string y = parameters.ReadAttribute(colorDesChild, "yellow");
                                const std::string k = parameters.ReadAttribute(colorDesChild, "key");

                                if (c.empty() || m.empty() || y.empty() || k.empty())
                                {
                                    LOG_WARN("LighStateAction: All CMYK values required, got c:{} m:{} y:{} k:{}", c, m, y, k);
                                    ok = false;
                                    break;
                                }

                                double cmyk_arr[4] = {strtod(c), strtod(m), strtod(y), strtod(k)};
                                if (!ArrayZeroToOne(cmyk_arr, 4))
                                {
                                    LOG_WARN("LightStateAction: CMYK values out of valid range (0..1), skipping");
                                    ok = false;
                                    break;
                                }

                                lightStateAction->SetCMYK(cmyk_arr[0], cmyk_arr[1], cmyk_arr[2], cmyk_arr[3]);
                                colorCmykSet = true;
                            }
                        }
                    }
                }
            }

            if (!(light_state && light_type))
            {
                LOG_WARN("LightStateAction: Either LightType or LightState missing in: {}", actionChild.name());
                ok = false;
            }

            if (color_set && !(colorRgbSet || colorCmykSet))
            {
                auto rgb = lightStateAction->GetRgbFromColorEnum(lightStateAction->GetVehicleLightColor());
                LOG_WARN("LightStateAction: Color set but colorRgb or colorCmyk not set, setting default for color {} (r:{} g:{} b:{})",
                         color,
                         rgb[0],
                         rgb[1],
                         rgb[2]);
                lightStateAction->SetColorSet(true);
            }

            if (colorRgbSet && colorCmykSet)
            {
                LOG_WARN("LightStateAction: Can't set both colorRgb and colorCmyk, skipping");
                ok = false;
            }

            if (!ok)
            {
                delete lightStateAction;
                return 0;
            }

            if (colorCmykSet)
            {
                lightStateAction->CmykToRgb(lightStateAction->GetCmyk(), lightStateAction->GetRgb());
                lightStateAction->SetColorSet(true);
            }
            else if (colorRgbSet)
            {
                lightStateAction->SetColorSet(true);
            }
            else if (lightStateAction->GetVehicleLightColor() == Object::VehicleLightColor::OTHER ||
                     lightStateAction->GetVehicleLightColor() == Object::VehicleLightColor::UNKNOWN)
            {
                lightStateAction->SetRgbFromTypeEnum(lightStateAction->GetVehicleLightType(), lightStateAction->GetRgb());
                lightStateAction->SetDeducedRgbFromLightType(true);
            }
            else
            {
                lightStateAction->SetRgbFromColorEnum(lightStateAction->GetVehicleLightColor());
            }

            if (lightStateAction->GetVehicleLightType() == Object::VehicleLightType::SPECIAL_PURPOSE_LIGHTS)
            {
                auto rgb = lightStateAction->GetRgb();
                if (lightStateAction->GetVehicleLightColor() != Object::VehicleLightColor::UNKNOWN)
                {
                    // Do nothing
                }
                else if (rgb[0] >= rgb[1] && rgb[0] >= rgb[2])
                {
                    lightStateAction->SetVehicleLightColor(Object::VehicleLightColor::ORANGE);
                }
                else
                {
                    lightStateAction->SetVehicleLightColor(Object::VehicleLightColor::BLUE);
                }
                lightStateAction->SetRgbFromColorEnum(lightStateAction->GetVehicleLightColor());  // Forcing ORANGE or BLUE
            }

            action                 = lightStateAction;
            has_lightstate_action_ = true;
        }
        else
        {
            throw std::runtime_error("Action is not supported: " + std::string(actionChild.name()));
        }
    }

    if (action != 0)
    {
        if (actionNode.parent().attribute("name"))
        {
            action->SetName(parameters.ReadAttribute(actionNode.parent(), "name"));
        }
        else
        {
            action->SetName("no name");
        }
        action->object_ = object;

        action->SetScenarioEngine(scenarioEngine_);
    }

    return action;
}

bool ScenarioReader::moveInitObjectActions(std::vector<OSCPrivateAction *> &actions, Object *object, Object *referred)
{
    std::vector<OSCPrivateAction *> moved_actions;
    std::vector<OSCPrivateAction *> tmp_actions;
    bool                            reference_found = false;

    for (size_t i = 0; i < actions.size(); i++)
    {
        if (actions[i]->object_ == referred)
        {
            reference_found = true;
            if (tmp_actions.size() == 0)
            {
                // no dependent actions to move
                return false;
            }
        }
        else if (actions[i]->object_ == object && !reference_found)
        {
            // move action to temporary list
            tmp_actions.push_back(actions[i]);
            continue;
        }
        else if (reference_found && tmp_actions.size() > 0)
        {
            // passed group of object and reference object actions, insert actions from temporary list
            moved_actions.insert(moved_actions.end(), tmp_actions.begin(), tmp_actions.end());
            tmp_actions.clear();
        }

        moved_actions.push_back(actions[i]);
    }

    // append any remaining actions from temporary list
    if (tmp_actions.size() > 0)
    {
        moved_actions.insert(moved_actions.end(), tmp_actions.begin(), tmp_actions.end());
    }

    std::swap(actions, moved_actions);

    return true;
}

void ScenarioReader::parseInit(Init &init)
{
    pugi::xml_node actionsNode = osc_root_.child("Storyboard").child("Init").child("Actions");

    for (pugi::xml_node actionsChild = actionsNode.first_child(); actionsChild; actionsChild = actionsChild.next_sibling())
    {
        std::string actionsChildName(actionsChild.name());

        if (actionsChildName == "GlobalAction")
        {
            LOG_INFO("Parsing global action {}", actionsChild.first_child().name());
            OSCGlobalAction *action = parseOSCGlobalAction(actionsChild, nullptr);
            if (action != nullptr)
            {
                action->SetName("Init " + std::string(actionsChild.first_child().name()));
                init.global_action_.push_back(action);
            }
        }
        else if (actionsChildName == "UserDefinedAction")
        {
            OSCUserDefinedAction *action = parseOSCUserDefinedAction(actionsChild, nullptr);
            if (action != nullptr)
            {
                action->SetName("Init " + std::string(actionsChild.first_child().name()));
                init.user_defined_action_.push_back(action);
            }
        }
        else if (actionsChildName == "Private")
        {
            Object *entityRef;

            entityRef = ResolveObjectReference(parameters.ReadAttribute(actionsChild, "entityRef"));

            if (entityRef != NULL)
            {
                bool positioning = false;
                for (pugi::xml_node privateChild = actionsChild.first_child(); privateChild; privateChild = privateChild.next_sibling())
                {
                    // Assume children are PrivateActions
                    OSCPrivateAction *action = parseOSCPrivateAction(privateChild, entityRef, nullptr);
                    if (action != 0)
                    {
                        action->SetName("Init " + entityRef->name_ + " " + privateChild.first_child().name());
                        if (action->action_type_ == OSCPrivateAction::ActionType::TELEPORT ||
                            action->action_type_ == OSCPrivateAction::ActionType::FOLLOW_TRAJECTORY)
                        {
                            positioning = true;
                        }
                        else if (action->action_type_ == OSCPrivateAction::ActionType::ACTIVATE_CONTROLLER && positioning == false)
                        {
                            LOG_WARN("WARNING: Controller activated before positioning (TeleportAction) the entity {}", entityRef->GetName());
                        }

                        init.private_action_.push_back(action);
                        entityRef->initActions_.push_back(action);
                    }
                }
                if (entities_->activateObject(entityRef) != 0)
                {
                    LOG_ERROR_AND_QUIT("Failed to activate object {}", entityRef->GetName());
                }
            }
        }
    }

    // Now, potentially the list of init actions needs to be sorted based on dependencies
    // Sort actions group-wise based on object
    bool         done      = false;
    unsigned int counter   = 0;
    size_t       max_loops = 2 * init.private_action_.size();
    while (!done && counter < max_loops)
    {
        done = true;
        for (size_t i = 0; i < init.private_action_.size(); i++)
        {
            // find any relative object in any teleport action
            if (init.private_action_[i]->action_type_ == OSCPrivateAction::ActionType::TELEPORT)
            {
                TeleportAction *action = static_cast<TeleportAction *>(init.private_action_[i]);
                if ((action->position_.GetType() == roadmanager::Position::PositionType::RELATIVE_LANE ||
                     action->position_.GetType() == roadmanager::Position::PositionType::RELATIVE_WORLD ||
                     action->position_.GetType() == roadmanager::Position::PositionType::RELATIVE_OBJECT))
                {
                    for (size_t j = 0; j < entities_->object_.size(); j++)
                    {
                        if (init.private_action_[i]->object_ != entities_->object_[j] &&
                            action->position_.GetRelativePosition() == &entities_->object_[j]->pos_)
                        {
                            if (moveInitObjectActions(init.private_action_, init.private_action_[i]->object_, entities_->object_[j]))
                            {
                                // action list was modified, check further
                                done = false;
                            }
                            break;
                        }
                    }
                }
            }
        }
        counter++;
    }

    if (counter >= max_loops)
    {
        LOG_WARN("Giving up after {} attempts to reorder {} init actions, possible circular dependency", max_loops, init.private_action_.size());
    }
}

static OSCCondition::ConditionEdge ParseConditionEdge(std::string edge)
{
    if (edge == "rising")
    {
        return OSCCondition::ConditionEdge::RISING;
    }
    else if (edge == "falling")
    {
        return OSCCondition::ConditionEdge::FALLING;
    }
    else if (edge == "risingOrFalling")
    {
        return OSCCondition::ConditionEdge::RISING_OR_FALLING;
    }
    else if (edge == "none")
    {
        return OSCCondition::ConditionEdge::NONE;
    }
    else
    {
        LOG_ERROR("Unsupported edge: {}", edge);
    }

    return OSCCondition::ConditionEdge::UNDEFINED;
}

static Rule ParseRule(std::string rule)
{
    if (rule == "greaterThan")
    {
        return Rule::GREATER_THAN;
    }
    else if (rule == "greaterOrEqual")
    {
        return Rule::GREATER_OR_EQUAL;
    }
    else if (rule == "lessThan")
    {
        return Rule::LESS_THAN;
    }
    else if (rule == "lessOrEqual")
    {
        return Rule::LESS_OR_EQUAL;
    }
    else if (rule == "equalTo")
    {
        return Rule::EQUAL_TO;
    }
    else if (rule == "notEqualTo")
    {
        return Rule::NOT_EQUAL_TO;
    }
    else
    {
        LOG_ERROR("Invalid or missing rule {}", rule);
    }

    return Rule::UNDEFINED_RULE;
}

static Direction ParseDirection(std::string direction)
{
    if (direction == "longitudinal")
    {
        return Direction::LONGITUDINAL;
    }
    else if (direction == "lateral")
    {
        return Direction::LATERAL;
    }
    else if (direction == "vertical")
    {
        return Direction::VERTICAL;
    }
    else
    {
        LOG_ERROR("Invalid or missing direction {}", direction);
        return Direction::UNDEFINED_DIRECTION;
    }

    return Direction::UNDEFINED_DIRECTION;
}

static AngleType ParseAngleType(std::string angleType)
{
    if (angleType == "heading")
    {
        return AngleType::HEADING;
    }
    else if (angleType == "pitch")
    {
        return AngleType::PITCH;
    }
    else if (angleType == "roll")
    {
        return AngleType::ROLL;
    }
    else
    {
        LOG_ERROR("Invalid or missing AngleType");
        return AngleType::UNDEFINED_ANGLE;
    }
}

static TrigByState::CondElementState ParseState(std::string state)
{
    if (state == "startTransition")
    {
        return TrigByState::CondElementState::START_TRANSITION;
    }
    else if (state == "endTransition")
    {
        return TrigByState::CondElementState::END_TRANSITION;
    }
    else if (state == "stopTransition")
    {
        return TrigByState::CondElementState::STOP_TRANSITION;
    }
    else if (state == "skipTransition")
    {
        return TrigByState::CondElementState::SKIP_TRANSITION;
    }
    else if (state == "completeState")
    {
        return TrigByState::CondElementState::COMPLETE;
    }
    else if (state == "runningState")
    {
        return TrigByState::CondElementState::RUNNING;
    }
    else if (state == "standbyState")
    {
        return TrigByState::CondElementState::STANDBY;
    }
    else
    {
        LOG_ERROR("Invalid state {}", state);
    }

    return TrigByState::CondElementState::UNDEFINED_ELEMENT_STATE;
}

static StoryBoardElement::ElementType ParseElementType(std::string element_type)
{
    if (element_type == "story")
    {
        return StoryBoardElement::ElementType::STORY;
    }
    else if (element_type == "act")
    {
        return StoryBoardElement::ElementType::ACT;
    }
    else if (element_type == "maneuver")
    {
        return StoryBoardElement::ElementType::MANEUVER;
    }
    else if (element_type == "maneuverGroup")
    {
        return StoryBoardElement::ElementType::MANEUVER_GROUP;
    }
    else if (element_type == "event")
    {
        return StoryBoardElement::ElementType::EVENT;
    }
    else if (element_type == "action")
    {
        return StoryBoardElement::ElementType::ACTION;
    }
    else
    {
        LOG_ERROR("Invalid or unsupported element type {}", element_type);
    }

    return StoryBoardElement::ElementType::UNDEFINED_ELEMENT_TYPE;
}
// ------------------------------------------
OSCCondition *ScenarioReader::parseOSCCondition(pugi::xml_node conditionNode)
{
    std::string condition_type;

    OSCCondition *condition = 0;

    for (pugi::xml_node conditionChild = conditionNode.first_child(); conditionChild; conditionChild = conditionChild.next_sibling())
    {
        std::string conditionChildName(conditionChild.name());
        if (conditionChildName == "ByEntityCondition")
        {
            pugi::xml_node entity_condition = conditionChild.child("EntityCondition");
            if (entity_condition == NULL)
            {
                throw std::runtime_error("Missing EntityCondition");
            }
            else
            {
                for (pugi::xml_node condition_node = entity_condition.first_child(); condition_node; condition_node = condition_node.next_sibling())
                {
                    condition_type = condition_node.name();
                    if (condition_type == "TimeHeadwayCondition")
                    {
                        TrigByTimeHeadway *trigger = new TrigByTimeHeadway;
                        trigger->object_           = ResolveObjectReference(parameters.ReadAttribute(condition_node, "entityRef"));

                        std::string freespace_str = parameters.ReadAttribute(condition_node, "freespace");
                        if ((freespace_str == "true") || (freespace_str == "1"))
                        {
                            trigger->freespace_ = true;
                        }
                        else
                        {
                            trigger->freespace_ = false;
                        }

                        trigger->cs_          = ParseCoordinateSystem(condition_node, roadmanager::CoordinateSystem::CS_UNDEFINED);
                        trigger->relDistType_ = ParseRelativeDistanceType(condition_node, roadmanager::RelativeDistanceType::REL_DIST_UNDEFINED);

                        if (trigger->cs_ == roadmanager::CoordinateSystem::CS_UNDEFINED &&
                            trigger->relDistType_ == roadmanager::RelativeDistanceType::REL_DIST_UNDEFINED)
                        {
                            // look for v1.0 attribute alongroute
                            std::string along_route_str = parameters.ReadAttribute(condition_node, "alongRoute");
                            if (!along_route_str.empty())
                            {
                                if (GetVersionMajor() == 1 && GetVersionMinor() == 1)
                                {
                                    LOG_WARN("alongRoute attribute is depricated from v1.1. Reading it anyway.");
                                }
                                if ((along_route_str == "true") || (along_route_str == "1"))
                                {
                                    trigger->cs_ = roadmanager::CoordinateSystem::CS_ROAD;
                                }
                            }
                        }

                        if (trigger->cs_ == roadmanager::CoordinateSystem::CS_UNDEFINED)
                        {
                            // Set default value
                            trigger->cs_ = roadmanager::CoordinateSystem::CS_ENTITY;
                        }

                        if (trigger->relDistType_ == roadmanager::RelativeDistanceType::REL_DIST_UNDEFINED)
                        {
                            // Set default value
                            trigger->relDistType_ = roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN;
                        }

                        trigger->value_ = strtod(parameters.ReadAttribute(condition_node, "value"));
                        trigger->rule_  = ParseRule(parameters.ReadAttribute(condition_node, "rule"));

                        condition = trigger;
                    }
                    else if (condition_type == "TimeToCollisionCondition")
                    {
                        TrigByTimeToCollision *trigger = new TrigByTimeToCollision;

                        pugi::xml_node target      = condition_node.child("TimeToCollisionConditionTarget");
                        pugi::xml_node targetChild = target.first_child();
                        std::string    targetChildName(targetChild.name());
                        if (targetChildName == "Position")
                        {
                            trigger->position_.reset(parseOSCPosition(targetChild));
                        }
                        else if (targetChildName == "EntityRef")
                        {
                            trigger->object_ = ResolveObjectReference(parameters.ReadAttribute(targetChild, "entityRef"));
                        }
                        else
                        {
                            LOG_ERROR("Unexpected target type: {}", targetChildName);
                            return 0;
                        }

                        std::string freespace_str = parameters.ReadAttribute(condition_node, "freespace");
                        if ((freespace_str == "true") || (freespace_str == "1"))
                        {
                            trigger->freespace_ = true;
                        }
                        else
                        {
                            trigger->freespace_ = false;
                        }

                        trigger->cs_          = ParseCoordinateSystem(condition_node, roadmanager::CoordinateSystem::CS_UNDEFINED);
                        trigger->relDistType_ = ParseRelativeDistanceType(condition_node, roadmanager::RelativeDistanceType::REL_DIST_UNDEFINED);

                        if (trigger->cs_ == roadmanager::CoordinateSystem::CS_UNDEFINED &&
                            trigger->relDistType_ == roadmanager::RelativeDistanceType::REL_DIST_UNDEFINED)
                        {
                            // look for v1.0 attribute alongroute
                            std::string along_route_str = parameters.ReadAttribute(condition_node, "alongRoute");
                            if (!along_route_str.empty())
                            {
                                if (GetVersionMajor() == 1 && GetVersionMinor() == 1)
                                {
                                    LOG_WARN("alongRoute attribute is depricated from v1.1. Reading it anyway.");
                                }
                                if ((along_route_str == "true") || (along_route_str == "1"))
                                {
                                    trigger->cs_ = roadmanager::CoordinateSystem::CS_ROAD;
                                }
                            }
                        }

                        if (trigger->cs_ == roadmanager::CoordinateSystem::CS_UNDEFINED)
                        {
                            // Set default value
                            trigger->cs_ = roadmanager::CoordinateSystem::CS_ENTITY;
                        }

                        if (trigger->relDistType_ == roadmanager::RelativeDistanceType::REL_DIST_UNDEFINED)
                        {
                            // Set default value
                            trigger->relDistType_ = roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN;
                        }

                        trigger->value_ = strtod(parameters.ReadAttribute(condition_node, "value"));
                        trigger->rule_  = ParseRule(parameters.ReadAttribute(condition_node, "rule"));

                        condition = trigger;
                    }
                    else if (condition_type == "ReachPositionCondition")
                    {
                        TrigByReachPosition *trigger = new TrigByReachPosition;

                        trigger->tolerance_ = strtod(parameters.ReadAttribute(condition_node, "tolerance", true));

                        // Read position
                        pugi::xml_node pos_node = condition_node.child("Position");
                        trigger->position_.reset(parseOSCPosition(pos_node));
                        if (trigger->position_ && !pos_node.first_child().child("Orientation").empty())
                        {
                            trigger->checkOrientation_ = true;
                        }

                        condition = trigger;
                    }
                    else if (condition_type == "RelativeDistanceCondition")
                    {
                        TrigByRelativeDistance *trigger = new TrigByRelativeDistance;
                        trigger->object_                = ResolveObjectReference(parameters.ReadAttribute(condition_node, "entityRef"));

                        std::string freespace_str = parameters.ReadAttribute(condition_node, "freespace");
                        if ((freespace_str == "true") || (freespace_str == "1"))
                        {
                            trigger->freespace_ = true;
                        }
                        else
                        {
                            trigger->freespace_ = false;
                        }

                        trigger->cs_          = ParseCoordinateSystem(condition_node, roadmanager::CoordinateSystem::CS_ENTITY);
                        trigger->relDistType_ = ParseRelativeDistanceType(condition_node, roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN);
                        trigger->value_       = strtod(parameters.ReadAttribute(condition_node, "value"));
                        trigger->rule_        = ParseRule(parameters.ReadAttribute(condition_node, "rule"));

                        condition = trigger;
                    }
                    else if (condition_type == "CollisionCondition")
                    {
                        TrigByCollision *trigger = new TrigByCollision;

                        pugi::xml_node by_type = condition_node.child("ByType");
                        if (by_type)
                        {
                            std::string type_str = parameters.ReadAttribute(by_type, "type");
                            if (type_str == "pedestrian")
                            {
                                trigger->objectType_ = Object::Type::PEDESTRIAN;
                            }
                            else if (type_str == "vehicle")
                            {
                                trigger->objectType_ = Object::Type::VEHICLE;
                            }
                            else if (type_str == "miscellaneous")
                            {
                                trigger->objectType_ = Object::Type::MISC_OBJECT;
                            }
                            else
                            {
                                throw std::runtime_error(std::string("Unexpected ObjectType in CollisionCondition: ") + type_str);
                            }
                        }
                        else  // Assume EntityRef
                        {
                            pugi::xml_node target = condition_node.child("EntityRef");
                            trigger->object_      = ResolveObjectReference(parameters.ReadAttribute(target, "entityRef"));
                            trigger->objectType_  = Object::Type::TYPE_NONE;
                        }
                        trigger->storyBoard_ = story_board_;

                        condition = trigger;
                    }
                    else if (condition_type == "DistanceCondition")
                    {
                        TrigByDistance *trigger = new TrigByDistance;

                        // Read position
                        pugi::xml_node pos_node = condition_node.child("Position");

                        trigger->position_.reset(parseOSCPosition(pos_node));

                        std::string freespace_str = parameters.ReadAttribute(condition_node, "freespace");
                        if ((freespace_str == "true") || (freespace_str == "1"))
                        {
                            trigger->freespace_ = true;
                        }
                        else
                        {
                            trigger->freespace_ = false;
                        }

                        trigger->cs_          = ParseCoordinateSystem(condition_node, roadmanager::CoordinateSystem::CS_UNDEFINED);
                        trigger->relDistType_ = ParseRelativeDistanceType(condition_node, roadmanager::RelativeDistanceType::REL_DIST_UNDEFINED);

                        if (trigger->cs_ == roadmanager::CoordinateSystem::CS_UNDEFINED &&
                            trigger->relDistType_ == roadmanager::RelativeDistanceType::REL_DIST_UNDEFINED)
                        {
                            // look for v1.0 attribute alongroute
                            std::string along_route_str = parameters.ReadAttribute(condition_node, "alongRoute");
                            if (!along_route_str.empty())
                            {
                                if (GetVersionMajor() == 1 && GetVersionMinor() == 1)
                                {
                                    LOG_WARN("alongRoute attribute is depricated from v1.1. Reading it anyway.");
                                }
                                if ((along_route_str == "true") || (along_route_str == "1"))
                                {
                                    trigger->cs_ = roadmanager::CoordinateSystem::CS_ROAD;
                                }
                            }
                        }

                        if (trigger->cs_ == roadmanager::CoordinateSystem::CS_UNDEFINED)
                        {
                            // Set default value
                            trigger->cs_ = roadmanager::CoordinateSystem::CS_ENTITY;
                        }

                        if (trigger->relDistType_ == roadmanager::RelativeDistanceType::REL_DIST_UNDEFINED)
                        {
                            // Set default value
                            trigger->relDistType_ = roadmanager::RelativeDistanceType::REL_DIST_EUCLIDIAN;
                        }

                        trigger->value_ = strtod(parameters.ReadAttribute(condition_node, "value"));
                        trigger->rule_  = ParseRule(parameters.ReadAttribute(condition_node, "rule"));

                        condition = trigger;
                    }
                    else if (condition_type == "TraveledDistanceCondition")
                    {
                        TrigByTraveledDistance *trigger = new TrigByTraveledDistance;

                        trigger->value_ = strtod(parameters.ReadAttribute(condition_node, "value"));

                        condition = trigger;
                    }
                    else if (condition_type == "EndOfRoadCondition")
                    {
                        TrigByEndOfRoad *trigger = new TrigByEndOfRoad;

                        trigger->duration_ = strtod(parameters.ReadAttribute(condition_node, "duration"));

                        condition = trigger;
                    }
                    else if (condition_type == "OffroadCondition")
                    {
                        TrigByOffRoad *trigger = new TrigByOffRoad;

                        trigger->duration_ = strtod(parameters.ReadAttribute(condition_node, "duration"));

                        condition = trigger;
                    }
                    else if (condition_type == "StandStillCondition")
                    {
                        TrigByStandStill *trigger = new TrigByStandStill;

                        trigger->duration_ = strtod(parameters.ReadAttribute(condition_node, "duration"));

                        condition = trigger;
                    }
                    else if (condition_type == "AccelerationCondition")
                    {
                        TrigByAcceleration *trigger = new TrigByAcceleration;

                        trigger->value_ = strtod(parameters.ReadAttribute(condition_node, "value"));
                        trigger->rule_  = ParseRule(parameters.ReadAttribute(condition_node, "rule"));
                        if (!condition_node.attribute("direction").empty())
                        {
                            trigger->direction_ = ParseDirection(parameters.ReadAttribute(condition_node, "direction"));
                        }

                        condition = trigger;
                    }
                    else if (condition_type == "AngleCondition")
                    {
                        if (GetVersionMajor() == 1 && GetVersionMinor() < 3)
                        {
                            LOG_WARN("AngleCondition introduced in version 1.3. Reading it anyway");
                        }

                        TrigByAngle *trigger = new TrigByAngle;
                        trigger->value_      = strtod(parameters.ReadAttribute(condition_node, "angle"));
                        trigger->tolerance_  = strtod(parameters.ReadAttribute(condition_node, "angleTolerance"));
                        if (!condition_node.attribute("angleType").empty())
                        {
                            trigger->angle_type_ = ParseAngleType(parameters.ReadAttribute(condition_node, "angleType"));
                        }
                        else
                        {
                            LOG_ERROR_AND_QUIT("AngleCondition: Missing mandatory attribute AngleType, quitting");
                        }
                        trigger->cs_ = ParseCoordinateSystem(condition_node, roadmanager::CoordinateSystem::CS_WORLD);

                        if (trigger->cs_ == roadmanager::CoordinateSystem::CS_TRAJECTORY && trigger->angle_type_ != AngleType::HEADING)
                        {
                            LOG_ERROR("AngleCondition: Only angleType heading supported for coordinateSystem trajectory");
                        }

                        condition = trigger;
                    }
                    else if (condition_type == "SpeedCondition")
                    {
                        TrigBySpeed *trigger = new TrigBySpeed;

                        trigger->value_ = strtod(parameters.ReadAttribute(condition_node, "value"));
                        trigger->rule_  = ParseRule(parameters.ReadAttribute(condition_node, "rule"));
                        if (!condition_node.attribute("direction").empty())
                        {
                            trigger->direction_ = ParseDirection(parameters.ReadAttribute(condition_node, "direction"));
                        }

                        condition = trigger;
                    }
                    else if (condition_type == "RelativeSpeedCondition")
                    {
                        TrigByRelativeSpeed *trigger = new TrigByRelativeSpeed;

                        trigger->object_ = ResolveObjectReference(parameters.ReadAttribute(condition_node, "entityRef"));
                        trigger->value_  = strtod(parameters.ReadAttribute(condition_node, "value"));
                        trigger->rule_   = ParseRule(parameters.ReadAttribute(condition_node, "rule"));
                        if (!condition_node.attribute("direction").empty())
                        {
                            trigger->direction_ = ParseDirection(parameters.ReadAttribute(condition_node, "direction"));
                        }

                        condition = trigger;
                    }
                    else if (condition_type == "RelativeClearanceCondition")
                    {
                        std::string strTemp;

                        TrigByRelativeClearance *trigger = new TrigByRelativeClearance;

                        if (!parameters.ReadAttribute(condition_node, "distanceForward").empty())
                        {  // populate only if available else use default
                            trigger->distanceForward_ = strtod(parameters.ReadAttribute(condition_node, "distanceForward"));
                            if (trigger->distanceForward_ < 0)
                            {
                                trigger->distanceForward_ = abs(trigger->distanceForward_);
                                LOG_WARN("Negative value not allowed as distanceForward in RelativeClearanceCondition. Converted as positive value");
                            }
                        }

                        if (!parameters.ReadAttribute(condition_node, "distanceBackward").empty())
                        {  // populate only if available else use default
                            trigger->distanceBackward_ = strtod(parameters.ReadAttribute(condition_node, "distanceBackward"));
                            if (trigger->distanceBackward_ < 0)
                            {
                                trigger->distanceBackward_ = abs(trigger->distanceBackward_);
                                LOG_WARN("Negative value not allowed as distanceBackward in RelativeClearanceCondition. Converted as positive value");
                            }
                        }

                        if (!parameters.ReadAttribute(condition_node, "freeSpace").empty())
                        {
                            strTemp             = parameters.ReadAttribute(condition_node, "freeSpace");
                            trigger->freeSpace_ = strTemp == "true" ? true : false;
                        }
                        else if (!parameters.ReadAttribute(condition_node, "freespace").empty())
                        {
                            strTemp             = parameters.ReadAttribute(condition_node, "freespace");
                            trigger->freeSpace_ = strTemp == "true" ? true : false;
                        }
                        else
                        {  // Provide warring and use default value
                            LOG_WARN("FreeSpace is mandatory attribute in RelativeClearanceCondition. Anyway setting it false");
                        }

                        if (!parameters.ReadAttribute(condition_node, "oppositeLanes").empty())
                        {
                            strTemp                 = parameters.ReadAttribute(condition_node, "oppositeLanes");
                            trigger->oppositeLanes_ = strTemp == "true" ? true : false;
                        }
                        else
                        {  // Provide warring and use default value
                            LOG_WARN("OppositeLanes is mandatory attribute in RelativeClearanceCondition. Anyway setting it false");
                        }

                        Object *object_;
                        for (pugi::xml_node relClearanceChild = condition_node.first_child(); relClearanceChild;
                             relClearanceChild                = relClearanceChild.next_sibling())
                        {
                            if (std::strcmp(relClearanceChild.name(), "EntityRef") == 0)
                            {  // populate all entity
                                object_ = ResolveObjectReference(parameters.ReadAttribute(relClearanceChild, "entityRef"));
                                trigger->objects_.push_back(object_);
                            }
                            else if (std::strcmp(relClearanceChild.name(), "RelativeLaneRange") == 0)
                            {
                                if (!parameters.ReadAttribute(relClearanceChild, "to").empty())
                                {  // populate only if available else use default
                                    trigger->to_ = strtoi(parameters.ReadAttribute(relClearanceChild, "to"));
                                }

                                if (!parameters.ReadAttribute(relClearanceChild, "from").empty())
                                {  // populate only if available else use default
                                    trigger->from_ = strtoi(parameters.ReadAttribute(relClearanceChild, "from"));
                                }
                            }
                            else
                            {
                                LOG_ERROR("Unexpected element {} in RelativeClearanceCondition ", relClearanceChild.name());
                            }
                        }

                        trigger->storyBoard_ = story_board_;

                        condition = trigger;
                    }
                    else
                    {
                        LOG_ERROR_AND_QUIT("Entity condition {} not supported", condition_type);
                    }
                }
            }

            pugi::xml_node triggering_entities = conditionChild.child("TriggeringEntities");
            if (triggering_entities != NULL)
            {
                TrigByEntity *trigger = static_cast<TrigByEntity *>(condition);

                std::string trig_ent_rule = parameters.ReadAttribute(triggering_entities, "triggeringEntitiesRule");
                if (trig_ent_rule == "any")
                {
                    trigger->triggering_entity_rule_ = TrigByEntity::TriggeringEntitiesRule::ANY;
                }
                else if (trig_ent_rule == "all")
                {
                    trigger->triggering_entity_rule_ = TrigByEntity::TriggeringEntitiesRule::ALL;
                }
                else
                {
                    LOG_ERROR("Invalid triggering entity type: {}", trig_ent_rule);
                }

                for (pugi::xml_node triggeringEntitiesChild = triggering_entities.first_child(); triggeringEntitiesChild;
                     triggeringEntitiesChild                = triggeringEntitiesChild.next_sibling())
                {
                    std::string triggeringEntitiesChildName(triggeringEntitiesChild.name());

                    if (triggeringEntitiesChildName == "EntityRef")
                    {
                        TrigByEntity::Entity entity;
                        entity.object_ = ResolveObjectReference(parameters.ReadAttribute(triggeringEntitiesChild, "entityRef"));
                        if (entity.object_ == 0)
                        {
                            throw std::runtime_error("Failed to find referenced entity - see log");
                        }
                        trigger->triggering_entities_.entity_.push_back(entity);
                    }
                }
            }
            else
            {
                throw std::runtime_error("Missing TriggeringEntities");
            }
        }
        else if (conditionChildName == "ByValueCondition")
        {
            for (pugi::xml_node byValueChild = conditionChild.first_child(); byValueChild; byValueChild = byValueChild.next_sibling())
            {
                condition_type = byValueChild.name();
                if (condition_type == "SimulationTimeCondition")
                {
                    TrigBySimulationTime *trigger = new TrigBySimulationTime;
                    trigger->value_               = strtod(parameters.ReadAttribute(byValueChild, "value"));
                    trigger->rule_                = ParseRule(parameters.ReadAttribute(byValueChild, "rule"));
                    condition                     = trigger;
                }
                else if (condition_type == "ParameterCondition")
                {
                    TrigByParameter *trigger = new TrigByParameter;
                    trigger->parameterRef_   = parameters.ReadAttribute(byValueChild, "parameterRef");
                    trigger->value_          = parameters.ReadAttribute(byValueChild, "value");
                    trigger->rule_           = ParseRule(parameters.ReadAttribute(byValueChild, "rule"));
                    trigger->parameters_     = &parameters;
                    condition                = trigger;
                }
                else if (condition_type == "VariableCondition")
                {
                    TrigByVariable *trigger = new TrigByVariable;
                    trigger->variableRef_   = variables.ReadAttribute(byValueChild, "variableRef");
                    trigger->value_         = variables.ReadAttribute(byValueChild, "value");
                    trigger->rule_          = ParseRule(variables.ReadAttribute(byValueChild, "rule"));
                    trigger->variables_     = &variables;
                    condition               = trigger;
                }
                else if (condition_type == "StoryboardElementStateCondition")
                {
                    TrigByState                 *trigger = new TrigByState();
                    StoryBoardElementTriggerInfo info;

                    info.element_name = parameters.ReadAttribute(byValueChild, "storyboardElementRef");
                    info.type         = ParseElementType(parameters.ReadAttribute(byValueChild, "storyboardElementType"));
                    info.state        = ParseState(parameters.ReadAttribute(byValueChild, "state"));
                    info.element      = nullptr;
                    info.condition    = trigger;

                    // register this trigger for later resolving storyboard element references
                    storyboard_element_triggers.push_back(info);

                    condition = trigger;
                }
                else if (condition_type == "TrafficSignalControllerCondition")
                {
                    TrigByTrafficSignalController *trigger = new TrigByTrafficSignalController;
                    trigger->controller_ = GetTrafficSignalController(parameters.ReadAttribute(byValueChild, "trafficSignalControllerRef"));
                    trigger->phase_      = parameters.ReadAttribute(byValueChild, "phase");
                    if (trigger->controller_ == nullptr)
                    {
                        LOG_ERROR_AND_QUIT("TrafficSignalControllerCondition references unknown controller '{}'",
                                           parameters.ReadAttribute(byValueChild, "trafficSignalControllerRef"));
                        delete trigger;
                    }
                    else
                    {
                        condition = trigger;
                    }
                }
                else if (condition_type == "TrafficSignalCondition")
                {
                    TrigByTrafficSignal *trigger   = new TrigByTrafficSignal;
                    trigger->signalName_           = parameters.ReadAttribute(byValueChild, "name");
                    trigger->signalState_          = parameters.ReadAttribute(byValueChild, "state");
                    pugi::xml_node indication_node = byValueChild.child("SignalIndication");
                    if (indication_node)
                    {
                        trigger->has_indication_ = true;
                        for (pugi::xml_node bulb : indication_node.children("ActiveBulb"))
                        {
                            TrafficSignalController::ActiveBulb active_bulb;
                            active_bulb.index      = bulb.attribute("index").as_uint();
                            active_bulb.duty_cycle = bulb.attribute("dutyCycle").as_double(1.0);
                            active_bulb.frequency  = bulb.attribute("frequency").as_double(0.0);
                            trigger->active_bulbs_.push_back(active_bulb);
                        }
                    }
                    trigger->SetSignal();
                    condition = trigger;
                }
                else
                {
                    LOG_WARN("WARNING: ByValueCondition {} not supported yet. Ignoring.", condition_type);
                }
            }
        }
        else
        {
            throw std::runtime_error("Unsupported condition: " + conditionChildName);
        }
    }

    if (condition == 0)
    {
        return 0;
    }
    condition->name_ = parameters.ReadAttribute(conditionNode, "name");

    if (condition->name_.empty())
    {
        // No name, set a dummy name
        condition->name_ = "no name " + condition_type;
    }

    if (conditionNode.attribute("delay") != NULL)
    {
        condition->delay_ = strtod(parameters.ReadAttribute(conditionNode, "delay"));
    }
    else
    {
        LOG_ERROR("Attribute \"delay\" missing");
    }

    std::string edge_str = parameters.ReadAttribute(conditionNode, "conditionEdge");
    if (edge_str != "")
    {
        condition->edge_ = ParseConditionEdge(edge_str);
    }
    else
    {
        condition->edge_ = OSCCondition::ConditionEdge::NONE;
    }

    return condition;
}

Trigger *ScenarioReader::parseTrigger(pugi::xml_node triggerNode, bool defaultValue)
{
    Trigger *trigger = new Trigger(defaultValue);

    for (pugi::xml_node cgNode = triggerNode.first_child(); cgNode; cgNode = cgNode.next_sibling())
    {
        ConditionGroup *condition_group = new ConditionGroup;

        for (pugi::xml_node cNode = cgNode.first_child(); cNode; cNode = cNode.next_sibling())
        {
            OSCCondition *condition = parseOSCCondition(cNode);
            if (condition != nullptr)
            {
                condition_group->condition_.push_back(condition);
            }
        }

        trigger->conditionGroup_.push_back(condition_group);
    }

    return trigger;
}

void ScenarioReader::parseOSCManeuver(Maneuver *maneuver, pugi::xml_node maneuverNode, ManeuverGroup *mGroup)
{
    maneuver->SetName(parameters.ReadAttribute(maneuverNode, "name"));

    for (pugi::xml_node maneuverChild = maneuverNode.first_child(); maneuverChild; maneuverChild = maneuverChild.next_sibling())
    {
        std::string maneuverChildName(maneuverChild.name());

        if (maneuverChildName == "ParameterDeclarations")
        {
            parameters.addParameterDeclarations(maneuverChild);
        }
        else if (maneuverChildName == "Event")
        {
            Event *event = new Event(maneuver);

            event->SetName(parameters.ReadAttribute(maneuverChild, "name"));

            std::string prio = parameters.ReadAttribute(maneuverChild, "priority");
            if (prio == "overwrite")
            {
                if (GetVersionMajor() == 1 && GetVersionMinor() > 1)
                {
                    LOG_WARN("Info: \"overwrite\" priority deprecated in v1.2. Use \"override\" instead. Accepting it anyway.");
                }
                event->priority_ = Event::Priority::OVERWRITE;
            }
            else if (prio == "override")
            {
                if (GetVersionMajor() == 1 && GetVersionMinor() < 2)
                {
                    LOG_WARN("Info: \"override\" priority was introduced in v1.2. Use \"overwrite\" for earlier versions. Accepting it anyway.");
                }
                event->priority_ = Event::Priority::OVERWRITE;
            }
            else if (prio == "skip")
            {
                event->priority_ = Event::Priority::SKIP;
            }
            else if (prio == "parallel")
            {
                event->priority_ = Event::Priority::PARALLEL;
            }
            else
            {
                LOG_ERROR("Invalid priority: {}", prio);
            }

            if (parameters.ReadAttribute(maneuverChild, "maximumExecutionCount") != "")
            {
                event->max_num_executions_ = strtoi(parameters.ReadAttribute(maneuverChild, "maximumExecutionCount"));
            }
            else
            {
                event->max_num_executions_ = 1;  // 1 is default
            }

            bool event_added_to_objects = false;

            for (pugi::xml_node eventChild = maneuverChild.first_child(); eventChild; eventChild = eventChild.next_sibling())
            {
                std::string childName(eventChild.name());

                if (childName == "Action")
                {
                    for (pugi::xml_node actionChild = eventChild.first_child(); actionChild; actionChild = actionChild.next_sibling())
                    {
                        std::string actionChildName(actionChild.name());

                        if (actionChildName == "GlobalAction")
                        {
                            OSCGlobalAction *action = parseOSCGlobalAction(actionChild, event);
                            if (action != 0)
                            {
                                event->action_.push_back(static_cast<OSCAction *>(action));
                            }
                        }
                        else if (actionChildName == "UserDefinedAction")
                        {
                            OSCUserDefinedAction *action = parseOSCUserDefinedAction(actionChild, event);
                            if (action != nullptr)
                            {
                                event->action_.push_back(static_cast<OSCAction *>(action));
                            }
                        }
                        else if (actionChildName == "PrivateAction")
                        {
                            if (mGroup->actor_.size() == 0)
                            {
                                LOG_ERROR_AND_QUIT(
                                    "PrivateAction {} missing actor(s). SelectTriggeringEntities feature not supported yet. Add actor(s) to ManeuverGroup.",
                                    parameters.ReadAttribute(eventChild, "name"));
                            }

                            for (size_t i = 0; i < mGroup->actor_.size(); i++)
                            {
                                OSCPrivateAction *action = parseOSCPrivateAction(actionChild, mGroup->actor_[i]->object_, event);
                                if (action != 0)
                                {
                                    event->action_.push_back(static_cast<OSCAction *>(action));
                                    if (!event_added_to_objects)
                                    {
                                        mGroup->actor_[i]->object_->addEvent(event);
                                    }
                                }
                            }

                            event_added_to_objects = true;
                        }
                    }
                }
                else if (childName == "StartTrigger")
                {
                    event->start_trigger_ = parseTrigger(eventChild, true);

                    // Check and warn for start trigger with rising edge in combination with simulationTime == 0
                    for (size_t i = 0; i < event->start_trigger_->conditionGroup_.size(); i++)
                    {
                        for (size_t j = 0; j < event->start_trigger_->conditionGroup_[i]->condition_.size(); j++)
                        {
                            OSCCondition *cond = event->start_trigger_->conditionGroup_[i]->condition_[j];
                            if (cond->base_type_ == OSCCondition::ConditionType::BY_VALUE)
                            {
                                TrigByValue *trig = static_cast<TrigByValue *>(cond);
                                if (trig->type_ == TrigByValue::Type::SIMULATION_TIME && trig->edge_ != OSCCondition::NONE &&
                                    fabs((static_cast<TrigBySimulationTime *>((trig)))->value_) < SMALL_NUMBER)
                                {
                                    LOG_WARN(
                                        "Warning: simulationTime = 0 condition used with edge \"{}\" which could be missed. Edge \"none\" is recommended.",
                                        trig->Edge2Str());
                                }
                            }
                        }
                    }
                }
                else
                {
                    LOG_ERROR("{} not supported", childName);
                }
            }

            if (event->start_trigger_ == 0)
            {
                // Add a default (empty) trigger
                event->start_trigger_ = new Trigger(true);
            }
            maneuver->event_.push_back(event);
        }
    }
}

int ScenarioReader::parseStoryBoard(StoryBoard &storyBoard)
{
    story_board_                  = &storyBoard;
    pugi::xml_node storyBoardNode = osc_root_.child("Storyboard");
    pugi::xml_node storyNode      = storyBoardNode.child("Story");

    for (; storyNode; storyNode = storyNode.next_sibling("Story"))
    {
        std::string storyNodeName(storyNode.name());

        if (storyNodeName == "Story")
        {
            std::string name  = parameters.ReadAttribute(storyNode, "name", false);
            Story      *story = new Story(name, &storyBoard);
            storyBoard.story_.push_back(story);

            parameters.CreateRestorePoint();

            if (!strcmp(storyNode.first_child().name(), "ParameterDeclarations"))
            {
                parameters.addParameterDeclarations(storyNode.first_child());
            }

            for (pugi::xml_node storyChild = storyNode.child("Act"); storyChild; storyChild = storyChild.next_sibling("Act"))
            {
                std::string childName(storyChild.name());

                if (childName == "Act")
                {
                    Act *act = new Act(story);
                    story->act_.push_back(act);

                    act->SetName(parameters.ReadAttribute(storyChild, "name"));

                    for (pugi::xml_node actChild = storyChild.first_child(); actChild; actChild = actChild.next_sibling())
                    {
                        std::string actChildName(actChild.name());

                        if (actChildName == "ManeuverGroup")
                        {
                            ManeuverGroup *mGroup = new ManeuverGroup(act);
                            act->maneuverGroup_.push_back(mGroup);

                            if (parameters.ReadAttribute(actChild, "maximumExecutionCount") != "")
                            {
                                mGroup->max_num_executions_ = strtoi(parameters.ReadAttribute(actChild, "maximumExecutionCount"));
                            }
                            else
                            {
                                mGroup->max_num_executions_ = 1;  // 1 is Default
                            }

                            mGroup->SetName(parameters.ReadAttribute(actChild, "name"));

                            pugi::xml_node actors_node = actChild.child("Actors");
                            if (actors_node != NULL)
                            {
                                for (pugi::xml_node actorsChild = actors_node.first_child(); actorsChild; actorsChild = actorsChild.next_sibling())
                                {
                                    ManeuverGroup::Actor *actor = new ManeuverGroup::Actor;

                                    std::string actorsChildName(actorsChild.name());
                                    if (actorsChildName == "EntityRef")
                                    {
                                        if ((actor->object_ = ResolveObjectReference(parameters.ReadAttribute(actorsChild, "entityRef"))) == 0)
                                        {
                                            throw std::runtime_error(std::string("Failed to resolve entityRef ") +
                                                                     parameters.ReadAttribute(actorsChild, "entityRef"));
                                        }
                                    }
                                    else if (actorsChildName == "ByCondition")
                                    {
                                        LOG_WARN("Actor by condition - not implemented");
                                    }
                                    mGroup->actor_.push_back(actor);
                                }
                            }

                            for (pugi::xml_node catalog_n = actChild.child("CatalogReference"); catalog_n;
                                 catalog_n                = catalog_n.next_sibling("CatalogReference"))
                            {
                                // Maneuver catalog reference. The catalog entry is simply the maneuver XML node
                                parameters.CreateRestorePoint();
                                Entry *entry = ResolveCatalogReference(catalog_n);

                                if (entry == 0 || entry->root_ == 0)
                                {
                                    throw std::runtime_error("Failed to resolve catalog reference");
                                }

                                if (entry->type_ == CatalogType::CATALOG_MANEUVER)
                                {
                                    Maneuver *maneuver = new Maneuver(mGroup);
                                    mGroup->maneuver_.push_back(maneuver);

                                    // Make a new instance from catalog entry
                                    parseOSCManeuver(maneuver, entry->GetNode(), mGroup);
                                }
                                else
                                {
                                    throw std::runtime_error(std::string("Unexpected catalog type: ") + entry->GetTypeAsStr());
                                }

                                // Remove temporary parameters used for catalog reference
                                parameters.RestoreParameterDeclarations();
                            }

                            for (pugi::xml_node maneuver_n = actChild.child("Maneuver"); maneuver_n; maneuver_n = maneuver_n.next_sibling("Maneuver"))
                            {
                                if (maneuver_n != NULL)
                                {
                                    Maneuver *maneuver = new Maneuver(mGroup);
                                    mGroup->maneuver_.push_back(maneuver);

                                    parseOSCManeuver(maneuver, maneuver_n, mGroup);
                                }
                            }
                        }
                        else if (actChildName == "StartTrigger")
                        {
                            act->start_trigger_ = parseTrigger(actChild, true);
                        }
                        else if (actChildName == "StopTrigger")
                        {
                            act->stop_trigger_ = parseTrigger(actChild, false);
                        }
                    }
                }
            }
            parameters.RestoreParameterDeclarations();
        }
    }

    pugi::xml_node stopTrigger = storyBoardNode.child("StopTrigger");

    if (!stopTrigger.empty())
    {
        storyBoard.stop_trigger_ = parseTrigger(stopTrigger, false);
    }

    // Log parameter declarations
    parameters.Print("parameters");

    // Now when complete storyboard is parsed, resolve storyboard element triggers
    for (auto trigger_info : storyboard_element_triggers)
    {
        // locate storyboard element
        std::vector<StoryBoardElement *> elements = story_board_->FindChildByTypeAndName(trigger_info.type, trigger_info.element_name);

        if (elements.size() > 0)
        {
            if (elements.size() > 1)
            {
                LOG_WARN("Warning: Non unique element name: {}, picking first occurrence", trigger_info.element_name);
            }
            trigger_info.element                          = elements[0];
            trigger_info.condition->element_              = trigger_info.element;
            trigger_info.condition->target_element_state_ = trigger_info.state;
            trigger_info.element->AddTriggerRef(trigger_info.condition);
        }
        else
        {
            LOG_ERROR_AND_QUIT("Error: StoryboardElement {} not found. Quit.", trigger_info.element_name);
        }
    }

    storyboard_element_triggers.clear();

    return 0;
}

static void SelectCloudState(scenarioengine::CloudState &state, const std::string &cloudStateStr)
{
    // Helper function for parseOSCEnvironment
    using scenarioengine::CloudState;
    std::map<std::string, CloudState> stateMap{
        {"cloudy", CloudState::CLOUDY},
        {"free", CloudState::FREE},
        {"overcast", CloudState::OVERCAST},
        {"rainy", CloudState::RAINY},
        {"skyOff", CloudState::SKYOFF},
    };

    auto it = stateMap.find(cloudStateStr);
    if (it == stateMap.end())
    {
        LOG_WARN("Not valid cloud state name:{}, Set to other", cloudStateStr);
        state = CloudState::OTHER;
    }
    else
    {
        state = stateMap[cloudStateStr];
    }
}

static bool SelectWetness(scenarioengine::WetnessType &wetness, const std::string &wetnessStr)
{
    // Helper function for parseOSCEnvironment
    using scenarioengine::WetnessType;
    std::map<std::string, WetnessType> wetnessMap{
        {"dry", WetnessType::DRY},
        {"moist", WetnessType::MOIST},
        {"wetWithPuddles", WetnessType::WETWITHPUDDLES},
        {"lowFlooded", WetnessType::LOWFLOODED},
        {"highFlooded", WetnessType::HIGHFLOODED},
    };

    auto it = wetnessMap.find(wetnessStr);
    if (it == wetnessMap.end())
    {
        LOG_WARN("Not valid wetness name:{}, ignoring it", wetnessStr);
        return false;
    }

    wetness = it->second;
    return true;
}

void ScenarioReader::parseOSCEnvironment(const pugi::xml_node &xml_node, OSCEnvironment &env)
{
    for (pugi::xml_node envChild : xml_node.children())
    {
        std::string envChildName(envChild.name());
        if (envChildName == "ParameterDeclarations")
        {
            parameters.addParameterDeclarations(envChild);
        }
        else if (envChildName == "TimeOfDay")
        {
            bool animation = (parameters.ReadAttribute(envChild, "animation") == "true") ? true : false;
            if (const auto &val = parameters.ReadAttribute(envChild, "dateTime"); !val.empty())
            {
                if (IsValidDateTimeFormat(val))
                {
                    env.SetTimeOfDay(TimeOfDay{animation, val});
                }
                else
                {
                    LOG_WARN("Ignorning TimeOfDay in envirnoment, attribute {} is not in valid format", envChildName);
                }
            }
            else
            {
                LOG_WARN("Ignorning TimeOfDay in envirnoment, attribute {} is empty or missing", envChildName);
            }
        }
        else if (envChildName == "Weather")
        {
            for (pugi::xml_attribute weatherAttr : envChild.attributes())
            {
                std::string weatherAttrName(weatherAttr.name());
                if (weatherAttrName == "atmosphericPressure")
                {
                    if (const auto &val = parameters.ReadAttribute(envChild, "atmosphericPressure"); !val.empty())
                    {
                        env.SetAtmosphericPressure(strtod(val));
                    }
                }
                else if (weatherAttrName == "cloudState")
                {
                    if (const auto &val = parameters.ReadAttribute(envChild, "cloudState"); !val.empty())
                    {
                        if (GetVersionMajor() == 1 && GetVersionMinor() <= 1)
                        {
                            LOG_WARN("cloudState is deprecated in v1.2. Use fractionalCloudCover instead, Accepting it anyway.");
                        }
                        scenarioengine::CloudState cloudState;
                        SelectCloudState(cloudState, val);
                        env.SetCloudState(cloudState);
                    }
                }
                else if (weatherAttrName == "fractionalCloudCover")
                {
                    if (const auto &val = parameters.ReadAttribute(envChild, "fractionalCloudCover"); !val.empty())
                    {
                        env.SetFractionalCloudState(val);
                    }
                }
                else if (weatherAttrName == "temperature")
                {
                    if (const auto &val = parameters.ReadAttribute(envChild, "temperature"); !val.empty())
                    {
                        env.SetTemperature(strtod(val));
                    }
                }
                else
                {
                    LOG_WARN("Not valid weather property name:{}", weatherAttrName);
                }
            }

            for (pugi::xml_node weatherChild : envChild.children())
            {
                std::string weatherChildName(weatherChild.name());
                if (weatherChildName == "Sun")
                {
                    std::string azimuth        = parameters.ReadAttribute(weatherChild, "azimuth");
                    std::string elevation      = parameters.ReadAttribute(weatherChild, "elevation");
                    std::string intensityStr   = parameters.ReadAttribute(weatherChild, "intensity");
                    std::string illuminanceStr = parameters.ReadAttribute(weatherChild, "illuminance");

                    if (azimuth.empty() || elevation.empty())
                    {
                        LOG_WARN("Ignorning Sun, attribute azimuth or elevation missing");
                        continue;
                    }
                    if (!intensityStr.empty())
                    {
                        if (GetVersionMajor() == 1 && GetVersionMinor() >= 2)
                        {
                            LOG_WARN("In Sun, intensity is deprecated in v1.1. Use illuminance instead, Accepting it anyway.");
                        }
                        env.SetSun(Sun{strtod(azimuth), strtod(elevation), strtod(intensityStr)});
                    }
                    else if (!illuminanceStr.empty())
                    {
                        if (GetVersionMajor() == 1 && GetVersionMinor() < 2)
                        {
                            LOG_WARN("In Sun, illuminance is introduced in v1.2. Use intensity for earlier versions, Accepting it anyway.");
                        }
                        env.SetSun(Sun{strtod(azimuth), strtod(elevation), strtod(illuminanceStr)});
                    }
                    else
                    {
                        env.SetSun(Sun{strtod(azimuth), strtod(elevation), std::nullopt});
                    }
                }
                else if (weatherChildName == "Fog")
                {
                    std::string visualRange = parameters.ReadAttribute(weatherChild, "visualRange");
                    if (visualRange.empty())
                    {
                        LOG_WARN("Ignorning Fog in wheather, mandatory attribute visualRange missing");
                        continue;
                    }
                    if (weatherChild.child("BoundingBox") != NULL)
                    {
                        OSCBoundingBox bb;
                        ParseOSCBoundingBox(bb, weatherChild);
                        env.SetFog(Fog{strtod(visualRange), bb});
                    }
                    else
                    {
                        env.SetFog(strtod(visualRange));
                    }
                }
                else if (weatherChildName == "Precipitation")
                {
                    std::string                       precipTypeStr = parameters.ReadAttribute(weatherChild, "precipitationType");
                    scenarioengine::PrecipitationType precipType    = scenarioengine::PrecipitationType::DRY;
                    if (precipTypeStr == "dry")
                    {
                        precipType = scenarioengine::PrecipitationType::DRY;
                    }
                    else if (precipTypeStr == "rain")
                    {
                        precipType = scenarioengine::PrecipitationType::RAIN;
                    }
                    else if (precipTypeStr == "snow")
                    {
                        precipType = scenarioengine::PrecipitationType::SNOW;
                    }
                    else
                    {
                        LOG_WARN("Ignorning Precipitation in wheather, mandatory attribute precipitationType missing");
                        continue;
                    }

                    if (const auto &intensity = parameters.ReadAttribute(weatherChild, "intensity"); !intensity.empty())
                    {
                        if (GetVersionMajor() == 1 && GetVersionMinor() <= 0)
                        {
                            LOG_WARN("In Precipitation, intensity is deprecated in v1.1. Use precipitationIntensity instead, Accepting it anyway.");
                        }
                        env.SetPrecipitation(Precipitation{strtod(intensity), precipType});
                    }
                    else if (const auto &val = parameters.ReadAttribute(weatherChild, "precipitationIntensity"); !val.empty())
                    {
                        env.SetPrecipitation(Precipitation{strtod(val), precipType});
                    }
                    else
                    {
                        env.SetPrecipitation(Precipitation{std::nullopt, precipType});
                    }
                }
                else if (weatherChildName == "Wind")
                {
                    std::string direction = parameters.ReadAttribute(weatherChild, "direction");
                    std::string speed     = parameters.ReadAttribute(weatherChild, "speed");
                    if (direction.empty() || speed.empty())
                    {
                        LOG_WARN("Ignorning Wind in wheather, mandatory attribute direction or speed missing");
                        continue;
                    }
                    env.SetWind(Wind{strtod(direction), strtod(speed)});
                }
                else
                {
                    LOG_WARN("Not valid weather property name:{}", weatherChildName);
                }
            }
        }
        else if (envChildName == "RoadCondition")
        {
            double friction = 1.0;  // default value if frictionScaleFactor is not provided
            if (envChild.attribute("frictionScaleFactor").empty())
            {
                LOG_WARN("Missing mandatory attribute frictionScaleFactor in Environment {}", envChildName);

                if (envChild.attribute("wetness").empty())
                {
                    continue;  // Skip this RoadCondition if both frictionScaleFactor and wetness are missing
                }
            }
            else
            {
                if (const auto &friction_str = parameters.ReadAttribute(envChild, "frictionScaleFactor"); !friction_str.empty())
                {
                    friction = strtod(friction_str);
                }
            }

            std::optional<scenarioengine::WetnessType> wetness;
            if (const auto &val = parameters.ReadAttribute(envChild, "wetness"); !val.empty())
            {
                scenarioengine::WetnessType wetnessType;
                if (SelectWetness(wetnessType, val))
                {
                    wetness = wetnessType;
                }
            }

            env.SetRoadCondition(RoadCondition{friction, wetness, std::nullopt});
        }
        else
        {
            LOG_WARN("Not valid environment attribute name:{}", envChildName);
        }
    }
}
