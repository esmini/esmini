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

#ifndef ROADGEOM_HPP_
#define ROADGEOM_HPP_

#include <vector>
#include <functional>
#include <osg/PositionAttitudeTransform>
#include <osg/Texture2D>
#include <osg/Group>
#include <osg/Geometry>
#include <osg/Material>
#include "RoadManager.hpp"
#include "trafficlightmodel.hpp"

namespace roadgeom
{
    typedef enum
    {
        NODE_MASK_NONE             = (0),
        NODE_MASK_OBJECT_SENSORS   = (1 << 0),
        NODE_MASK_TRAIL_LINES      = (1 << 1),
        NODE_MASK_TRAIL_DOTS       = (1 << 2),
        NODE_MASK_ODR_FEATURES     = (1 << 3),
        NODE_MASK_OSI_POINTS       = (1 << 4),
        NODE_MASK_OSI_LINES        = (1 << 5),
        NODE_MASK_ENV_MODEL        = (1 << 6),
        NODE_MASK_ENTITY_MODEL     = (1 << 7),
        NODE_MASK_ENTITY_BB        = (1 << 8),
        NODE_MASK_INFO             = (1 << 9),
        NODE_MASK_INFO_PER_OBJ     = (1 << 10),
        NODE_MASK_ROAD_SENSORS     = (1 << 11),
        NODE_MASK_TRAJECTORY_LINES = (1 << 12),
        NODE_MASK_ROUTE_WAYPOINTS  = (1 << 13),
        NODE_MASK_SIGN             = (1 << 14),
        NODE_MASK_WEATHER          = (1 << 15),
        NODE_MASK_OBJ_OUTLINE      = (1 << 16),
        NODE_MASK_AXIS_INDICATOR   = (1 << 17),
        NODE_MASK_ENTITY_BB_FILLED = (1 << 18),
        NODE_MASK_LIGHT_STATE      = (1 << 19),
    } NodeMask;

    uint64_t  GenerateMaterialKey(double r, double g, double b, double a, uint8_t t, uint8_t f);
    osg::Vec4 ODR2OSGColor(roadmanager::RoadMarkColor color);

    class RoadGeom
    {
    public:
        enum class MaterialType : uint8_t
        {
            NONE = 0,
            ASPHALT,
            GRASS,
            ROADMARK,
            CONCRETE,
            BORDER
        };

        const double ground_plane_default_z_offset_ = -1;
        double       ground_plane_z_                = std::nan("");  // height of any added ground plane
        double       flat_scene_z_                  = std::nan("");
        bool         entity_shadow_fallback_        = false;

        static constexpr float FLAT_SCENE_HEIGHT_LIMIT = 0.01f;

        osg::ref_ptr<osg::Group>                                  root_;
        osg::ref_ptr<osg::Group>                                  signal_bounding_boxes_;
        osg::ref_ptr<osg::Vec4Array>                              color_asphalt_ = new osg::Vec4Array;
        std::unordered_map<uint64_t, osg::ref_ptr<osg::Material>> std_materials_ = {};

        osg::ref_ptr<osg::Group> GetSignalBoundingBoxes() const
        {
            return signal_bounding_boxes_;
        }

        /**
            Create 3D model of the road network from OpenDRIVE data
            @param odr Pointer to OpenDRIVE object
            @param environment Pointer to environment model node, parent of the world model
            @param origin Origin offset to apply to all coordinates
            @param generate_road_surface If true, generate road surface geometry
            @param generate_road_objects If true, generate road objects (signs, barriers, etc.)
            @param exe_path Path to executable, used to find resources
        */
        RoadGeom(roadmanager::OpenDrive* odr,
                 osg::Node*              environment,
                 osg::Vec3d              origin,
                 bool                    generate_road_surface,
                 bool                    generate_road_objects,
                 std::string             exe_path);

        int                         AddRoadMarks(roadmanager::Lane* lane, osg::Group* rm_group, const osg::Vec3d& origin, bool is_temporary = false);
        void                        AddRoadMarkGeom(osg::ref_ptr<osg::Vec3Array>        vertices,
                                                    osg::ref_ptr<osg::DrawElementsUInt> indices,
                                                    osg::Group*                         rm_group,
                                                    const roadmanager::LaneRoadMark&    road_mark,
                                                    double                              fade);
        osg::ref_ptr<osg::Material> GetOrCreateMaterial(const std::string& basename, osg::Vec4 color, uint8_t texture_type, uint8_t has_friction = 0);
        osg::ref_ptr<osg::Texture2D> ReadTexture(std::string filename, bool log_missing_file = true);
        osg::Vec4                    GetFrictionColor(const double friction);

        int                                          CreateRoadSignsAndObjects(roadmanager::OpenDrive*  od,
                                                                               const osg::Vec3d&        origin,
                                                                               bool                     stand_in_model,
                                                                               osg::ref_ptr<osg::Group> parent,
                                                                               std::string              exe_path);
        osg::ref_ptr<osg::PositionAttitudeTransform> LoadRoadFeature(roadmanager::Road* road, std::string file_path);
        osg::ref_ptr<osg::Group>                     CreateOutlineObject(roadmanager::Outline*                                         outline,
                                                                         osg::Vec4                                                     color,
                                                                         const osg::Vec3d&                                             origin,
                                                                         const std::function<void(size_t, double&, double&, double&)>& corner_pos_fn = {},
                                                                         double                                                        height_scale = 1.0,
                                                                         osg::Texture2D*                                               texture = nullptr,
                                                                         double                                                        texture_scale = 1.0,
                                                                         const std::function<osg::Vec3d(size_t)>&                      normal_fn = {});
        // Create curvature-aware outline geometry for each instance of a repeated object (separate copies).
        // cornerRoad corners are re-evaluated on the road per instance; cornerLocal corners keep a fixed shape.
        void CreateRepeatedOutlineObjects(roadmanager::RMObject*                          object,
                                          const std::vector<roadmanager::RepeatInstance>& instances,
                                          osg::Vec4                                       color,
                                          const osg::Vec3d&                               origin,
                                          osg::Group*                                     objGroup,
                                          const std::string&                              obj_type,
                                          osg::Texture2D*                                 texture       = nullptr,
                                          double                                          texture_scale = 1.0);
        // Create wireframe (NODE_MASK_ENTITY_BB) and solid (NODE_MASK_ENTITY_BB_FILLED) bounding box
        // representations for a road object, one box per repeated instance, sized from the object's
        // length/width/height. These toggle together with entities via the ',' key / --view_mode option.
        void                     CreateObjectBoundingBoxes(roadmanager::RMObject*                          object,
                                                           roadmanager::Road*                              road,
                                                           const std::vector<roadmanager::RepeatInstance>& instances,
                                                           osg::Vec4                                       color,
                                                           const osg::Vec3d&                               origin,
                                                           osg::Group*                                     objGroup,
                                                           osg::Texture2D*                                 texture       = nullptr,
                                                           double                                          texture_scale = 1.0);
        osg::ref_ptr<osg::Group> CreateObjectMarkings(roadmanager::RMObject*                          object,
                                                      const std::vector<roadmanager::RepeatInstance>& instances,
                                                      const osg::Vec3d&                               origin);
        // Emit a ribbon for a connected chain of marking edges. Consecutive edges whose shared vertex is
        // flagged in 'miter' are joined with a mitered corner (outer lines extrapolated, inner lines
        // trimmed to the intersection); otherwise the vertex is a plain butt joint. The two open ends of
        // the chain are trimmed by start_offset / stop_offset. When 'closed' is true the chain forms a
        // loop (first vertex coincides with last) and the start/end joint is mitered too, so there is no
        // gap where the ribbon closes. Per-edge arrays have size verts.size()-1.
        void CreateObjectMarkingChainGeom(const std::vector<osg::Vec3d>& verts,
                                          const std::vector<double>&     half_w,
                                          const std::vector<double>&     line_length,
                                          const std::vector<double>&     space_length,
                                          const std::vector<bool>&       miter,
                                          double                         start_offset,
                                          double                         stop_offset,
                                          roadmanager::RoadMarkColor     color,
                                          const osg::Vec3d&              origin,
                                          osg::Group*                    group,
                                          bool                           closed = false);
        int  AddGroundSurface(const bool offset_z);
        void SetNodeName(osg::Node& node, const std::string& prefix, id_t id, const std::string& label);

        /**
           Save the entire road model to a file, including hidden nodes
           @param filename Output file name (e.g. "road_model.osgb")
           @return 0 on success, -1 on error
        */
        int SaveToFileAll(const std::string& filename);

        /**
           Save only visible and optionally filtered road model to a file
           @param filename Output file name (e.g. "road_model.osgb")
           @param mask Optional filter node mask to apply, default: ~0u (= 0xffffffff = all visible), see NodeMask enum
           @return 0 on success, negative value on error
        */
        int SaveToFileVisible(const std::string& filename, unsigned int mask = ~0u);

        TrafficLightModel* GetTrafficLightModel(int id);
        void               PruneHiddenNodes(osg::Group* group, osg::Node::NodeMask mask);  // remove masked nodes, for filtering any written osgb file
        std::unordered_map<int, TrafficLightModel> traffic_light_;

    private:
        unsigned int                                                   number_of_materials     = 0;
        std::unordered_map<MaterialType, osg::ref_ptr<osg::Texture2D>> texture_map_            = {};
        double                                                         lane_friction_          = 1.0;
        roadmanager::OpenDrive*                                        odrManager_             = nullptr;
        osg::Node*                                                     environment_            = nullptr;
        osg::Vec3d                                                     origin_                 = {0.0, 0.0, 0.0};
        std::string                                                    exe_dir_                = "";
        int                                                            roadmark_texture_found_ = -1;
        // asciidoc tag::SaveToFile[]
        int SaveToFile(const std::string& filename, bool visible = true, osg::Node::NodeMask mask = ~0u);
        // asciidoc end::SaveToFile[]
    };

}  // namespace roadgeom

#endif  // ROADGEOM_HPP_
