#include <iostream>
#include <gtest/gtest.h>
#include <gmock/gmock.h>
#include <vector>
#include <stdexcept>
#include <algorithm>
#include <iterator>
#include <cmath>
#include <set>
#include <sstream>

#include "playerbase.hpp"

using namespace roadmanager;
using namespace scenarioengine;

#ifdef _USE_OSG

#include <osg/TriangleFunctor>

TEST(ShadowTest, OverallOpacityFadesOnlyWhenBothDimensionsAreBelowCollarMinimum)
{
    constexpr auto       mask = roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL;
    const viewer::Shadow reference("reference", 0.0, 2.0, 0.0, 0.3, 0.3, 6.0, mask, false, nullptr);
    const viewer::Shadow thin("thin", 0.0, 2.0, 0.0, 0.06, 0.1, 6.0, mask, false, nullptr);
    const viewer::Shadow at_threshold("at threshold", 0.0, 2.0, 0.0, 0.2, 0.06, 6.0, mask, false, nullptr);
    const viewer::Shadow wide("wide", 0.0, 2.0, 0.0, 0.06, 0.3, 6.0, mask, false, nullptr);
    const viewer::Shadow zero("zero", 0.0, 2.0, 0.0, 0.0, 0.0, 6.0, mask, false, nullptr);

    ASSERT_EQ(thin.color_->size(), 1u);
    EXPECT_FLOAT_EQ(thin.color_->at(0).a(), 0.5f * reference.color_->at(0).a());
    EXPECT_FLOAT_EQ(at_threshold.color_->at(0).a(), reference.color_->at(0).a());
    EXPECT_FLOAT_EQ(wide.color_->at(0).a(), reference.color_->at(0).a());
    EXPECT_FLOAT_EQ(zero.color_->at(0).a(), 0.0f);
    EXPECT_EQ(zero.pat_->getChild(0)->getNodeMask(), 0u);
}

TEST(ShadowTest, CollarShrinksForThinFootprints)
{
    constexpr auto       mask = roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL;
    const viewer::Shadow reference("reference", 0.0, 2.0, 0.0, 0.3, 0.3, 6.0, mask, false, nullptr);
    const viewer::Shadow thin("thin", 0.0, 2.0, 0.0, 0.06, 0.1, 6.0, mask, false, nullptr);
    const viewer::Shadow at_threshold("at threshold", 0.0, 2.0, 0.0, 0.2, 0.06, 6.0, mask, false, nullptr);
    const viewer::Shadow wide("wide", 0.0, 2.0, 0.0, 0.06, 0.3, 6.0, mask, false, nullptr);
    const viewer::Shadow zero("zero", 0.0, 2.0, 0.0, 0.0, 0.0, 6.0, mask, false, nullptr);
    const viewer::Shadow short_thin("short thin", 0.0, 0.0, 0.0, 0.1, 0.06, 0.1, mask, false, nullptr);

    const float reference_collar = reference.vertices_->at(5).x() - reference.vertices_->at(4).x();
    EXPECT_FLOAT_EQ(thin.vertices_->at(5).x() - thin.vertices_->at(4).x(), 0.5f * reference_collar);
    EXPECT_FLOAT_EQ(thin.vertices_->at(5).y() - thin.vertices_->at(1).y(), 0.5f * reference_collar);
    EXPECT_FLOAT_EQ(at_threshold.vertices_->at(5).x() - at_threshold.vertices_->at(4).x(), reference_collar);
    EXPECT_FLOAT_EQ(wide.vertices_->at(5).x() - wide.vertices_->at(4).x(), reference_collar);
    EXPECT_FLOAT_EQ(zero.vertices_->at(5).x() - zero.vertices_->at(4).x(), 0.0f);
    EXPECT_NEAR(short_thin.vertices_->at(5).x() - short_thin.vertices_->at(4).x(), 0.1, 1e-6);
}

TEST(ShadowTest, RoadShadowStaysVisibleAcrossSmallElevationChanges)
{
    ASSERT_TRUE(Position::LoadOpenDrive("../../../resources/xodr/straight_500m.xodr"));
    Position pos;
    ASSERT_EQ(pos.SetLanePos(1, -1, 10.0, 0.0), Position::ReturnCode::OK);

    constexpr auto mask = roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL;
    viewer::Shadow shadow("pole", 0.0, -0.00645162, 0.0, 0.5, 0.5, 0.6, mask, false, nullptr);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_EQ(shadow.pat_->getNodeMask(), static_cast<osg::Node::NodeMask>(mask));
    EXPECT_DOUBLE_EQ(shadow.z_, 0.0);
    EXPECT_FLOAT_EQ(shadow.color_->at(0).a(), 1.0f);

    pos.SetZRelative(-0.005);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_EQ(shadow.pat_->getNodeMask(), static_cast<osg::Node::NodeMask>(mask));

    pos.SetZRelative(0.005);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_EQ(shadow.pat_->getNodeMask(), static_cast<osg::Node::NodeMask>(mask));

    pos.SetZRelative(0.02);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_NEAR(shadow.color_->at(0).a(), 0.998, 1e-6);

    pos.SetZRelative(-0.01);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_EQ(shadow.pat_->getNodeMask(), static_cast<osg::Node::NodeMask>(mask));

    pos.SetZRelative(-0.011);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_EQ(shadow.pat_->getNodeMask(), 0u);
}

TEST(ShadowTest, GroundPlaneElevationUpdatesShadowAppearance)
{
    Position::GetOpenDrive()->Reset();
    Position       pos;
    constexpr auto mask = roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL;
    viewer::Shadow shadow("pole", 0.0, -0.00645162, 0.0, 0.5, 0.5, 0.6, mask, false, nullptr);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_EQ(shadow.pat_->getNodeMask(), static_cast<osg::Node::NodeMask>(mask));
    EXPECT_DOUBLE_EQ(shadow.z_, 0.0);

    pos.SetZ(2.0);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_NEAR(shadow.color_->at(0).a(), 0.8, 1e-6);
    pos.SetZ(-0.005);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_EQ(shadow.pat_->getNodeMask(), static_cast<osg::Node::NodeMask>(mask));
    EXPECT_DOUBLE_EQ(shadow.pat_->getPosition().z(), 0.0);

    pos.SetZ(-0.02);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_EQ(shadow.pat_->getNodeMask(), 0u);
}

TEST(ShadowTest, FlatSceneFallbackRequiresLessThanOneCentimeter)
{
    auto* odr = Position::GetOpenDrive();
    odr->Reset();
    const osg::ref_ptr<osg::Geode> environment = new osg::Geode;
    constexpr auto                 mask        = roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL;
    Position                       pos;
    pos.SetZ(0.0);

    for (const float height : {0.005f, 0.01f, 0.02f})
    {
        SCOPED_TRACE(height);
        environment->removeDrawables(0, environment->getNumDrawables());
        environment->addDrawable(osg::createTexturedQuadGeometry(osg::Vec3(0, 0, 0), osg::Vec3(10, 0, 0), osg::Vec3(0, 10, height)));
        const roadgeom::RoadGeom mesh(odr, environment.get(), osg::Vec3d(), false, false, "");
        viewer::Shadow           shadow("flat scene", 0.0, 0.0, std::nan(""), 0.5, 0.5, 0.6, mask, false, nullptr, mesh.flat_scene_z_);
        shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);

        if (height == 0.005f)
        {
            EXPECT_EQ(shadow.pat_->getNodeMask(), static_cast<osg::Node::NodeMask>(mask));
            EXPECT_NEAR(shadow.pat_->getPosition().z(), height, 1e-6);
            pos.SetZ(-0.02);
            shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
            EXPECT_EQ(shadow.pat_->getNodeMask(), 0u);
            pos.SetZ(0.0);
        }
        else
        {
            EXPECT_EQ(shadow.pat_->getNodeMask(), 0u);
        }
    }
}

TEST(ShadowTest, ThickSceneFallbackFollowsEntityElevation)
{
    auto* odr = Position::GetOpenDrive();
    odr->Reset();
    const osg::ref_ptr<osg::Geode> environment = new osg::Geode;
    constexpr auto                 mask        = roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL;
    Position                       pos;

    for (const float height : {0.01f, 0.02f, 0.11f})
    {
        SCOPED_TRACE(height);
        environment->removeDrawables(0, environment->getNumDrawables());
        environment->addDrawable(osg::createTexturedQuadGeometry(osg::Vec3(0, 0, 0), osg::Vec3(10, 0, 0), osg::Vec3(0, 10, height)));
        const roadgeom::RoadGeom mesh(odr, environment.get(), osg::Vec3d(), false, false, "");
        viewer::Shadow shadow("entity", 0.0, 0.0, std::nan(""), 4.0, 2.0, 1.5, mask, true, nullptr, mesh.flat_scene_z_, mesh.entity_shadow_fallback_);
        pos.SetZ(2.0);
        shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);

        EXPECT_EQ(shadow.pat_->getNodeMask(), static_cast<osg::Node::NodeMask>(mask));
        EXPECT_DOUBLE_EQ(shadow.pat_->getPosition().z(), 2.0);
        pos.SetZ(-1.0);
        shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
        EXPECT_EQ(shadow.pat_->getNodeMask(), static_cast<osg::Node::NodeMask>(mask));
        EXPECT_DOUBLE_EQ(shadow.pat_->getPosition().z(), -1.0);
        EXPECT_FLOAT_EQ(shadow.color_->at(0).a(), 1.0f);

        viewer::Shadow on_plane("plane", 0.0, 0.0, -2.0, 4.0, 2.0, 1.5, mask, true, nullptr, mesh.flat_scene_z_, mesh.entity_shadow_fallback_);
        on_plane.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
        EXPECT_DOUBLE_EQ(on_plane.pat_->getPosition().z(), -2.0);
    }
}

TEST(ShadowTest, ProjectionUsesWorldOrientationOnBankedAndSlopedRoad)
{
    ASSERT_TRUE(Position::LoadOpenDrive("../../../EnvironmentSimulator/Unittest/xodr/straight_500_superelevation_elevation_curve.xodr"));
    Position pos;
    pos.SetMode(Position::PosModeType::UPDATE, Position::PosMode::P_ABS | Position::PosMode::R_ABS);
    pos.SetPitch(0.0);
    pos.SetRoll(0.0);
    ASSERT_EQ(pos.SetLanePos(1, -1, 150.0, 0.0), Position::ReturnCode::OK);
    ASSERT_NEAR(pos.GetR(), 0.0, 1e-6);
    ASSERT_GT(std::abs(std::sin(pos.GetRRelative())), 0.1);

    constexpr auto mask = roadgeom::NodeMask::NODE_MASK_ENTITY_MODEL;
    viewer::Shadow shadow("pole", 0.0, 0.0, 0.0, 0.1, 0.1, 2.0, mask, false, nullptr);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_NEAR(shadow.scale_x_, 1.0, 1e-6);
    EXPECT_NEAR(shadow.scale_y_, 1.0, 1e-6);
    EXPECT_GT(std::abs((osg::Vec3d(0.0, 1.0, 0.0) * osg::Matrixd::rotate(shadow.pat_->getAttitude())).z()), 0.1);

    ASSERT_EQ(pos.SetLanePos(1, -1, 300.0, 0.0), Position::ReturnCode::OK);
    ASSERT_NEAR(pos.GetP(), 0.0, 1e-6);
    ASSERT_GT(std::abs(std::sin(pos.GetPRelative())), 0.1);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_NEAR(shadow.scale_x_, 1.0, 1e-6);
    EXPECT_NEAR(shadow.scale_y_, 1.0, 1e-6);

    pos.SetPitch(0.3);
    pos.SetRoll(0.25);
    shadow.UpdatePositionAndOrientation(&pos, 0.0, 0.0);
    EXPECT_NEAR(shadow.scale_x_, std::abs(std::cos(pos.GetP())) + 20.0 * std::abs(std::sin(pos.GetP())), 1e-6);
    EXPECT_NEAR(shadow.scale_y_, std::abs(std::cos(pos.GetR())) + 20.0 * std::abs(std::sin(pos.GetR())), 1e-6);
}

TEST(RoadGeomTest, LaneHeightBoundaryBeforeRejectedCandidate)
{
    ASSERT_TRUE(Position::LoadOpenDriveFromXMLString(R"(
        <OpenDRIVE>
            <header revMajor="1" revMinor="4"/>
            <road id="267" length="56" junction="-1">
                <planView>
                    <geometry s="0" x="0" y="0" hdg="0" length="46"><line/></geometry>
                    <geometry s="46" x="46" y="0" hdg="0" length="10"><arc curvature="0.013513513513513514"/></geometry>
                </planView>
                <lanes>
                    <laneSection s="0">
                        <center><lane id="0" type="driving" level="false"/></center>
                        <right>
                            <lane id="-1" type="sidewalk" level="false">
                                <width sOffset="0" a="1.5" b="0" c="0" d="0"/>
                                <height sOffset="0" inner="0.02" outer="0.12"/>
                                <height sOffset="2" inner="0.02" outer="0.12"/>
                            </lane>
                        </right>
                    </laneSection>
                </lanes>
            </road>
        </OpenDRIVE>)"));

    roadgeom::RoadGeom mesh(Position::GetOpenDrive(), nullptr, osg::Vec3d(), true, false, "");
    osg::Group*        roads = mesh.root_->getChild(1)->asGroup();
    ASSERT_NE(roads, nullptr);
    ASSERT_EQ(roads->getNumChildren(), 1u);
    osg::Geode* geode = roads->getChild(0)->asGeode();
    ASSERT_NE(geode, nullptr);
    ASSERT_GT(geode->getNumDrawables(), 0u);
    auto* drawable = geode->getDrawable(0);
    ASSERT_NE(drawable, nullptr);
    osg::Geometry* geometry = drawable->asGeometry();
    ASSERT_NE(geometry, nullptr);
    const auto* vertices = dynamic_cast<const osg::Vec3Array*>(geometry->getVertexArray());
    ASSERT_NE(vertices, nullptr);

    ASSERT_EQ(geometry->getNumPrimitiveSets(), 1u);
    const osg::PrimitiveSet* strip = geometry->getPrimitiveSet(0);
    ASSERT_GE(strip->getNumIndices(), 4u);
    EXPECT_NEAR((*vertices)[strip->index(2)].x(), 2.0, 1e-4);
    struct CheckTriangles
    {
        unsigned int count = 0;
        void         operator()(const osg::Vec3& a, const osg::Vec3& b, const osg::Vec3& c)
        {
            EXPECT_GT(((b - a) ^ (c - a)).z(), 0.0f);
            count++;
        }
    };
    osg::TriangleFunctor<CheckTriangles> triangles;
    geometry->accept(triangles);
    EXPECT_GT(triangles.count, 0u);
}

TEST(RoadGeomTest, ZeroGapOutlineInstancesAndBoundingBoxes)
{
    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_file("../../../EnvironmentSimulator/Unittest/xodr/road_object_zero_gap_repeat.xodr"));
    auto object                         = doc.child("OpenDRIVE").child("road").child("objects").find_child_by_attribute("object", "id", "2");
    auto marking                        = object.append_child("markings").append_child("marking");
    marking.append_attribute("width")   = 0.1;
    marking.append_attribute("zOffset") = 0.01;
    for (int corner_id : {0, 999, 1})
    {
        marking.append_child("cornerReference").append_attribute("id") = corner_id;
    }
    std::ostringstream xml;
    doc.save(xml);
    ASSERT_TRUE(Position::LoadOpenDriveFromXMLString(xml.str().c_str()));
    roadgeom::RoadGeom mesh(Position::GetOpenDrive(), nullptr, osg::Vec3d(), true, true, "");
    struct OutlineVisitor : osg::NodeVisitor
    {
        OutlineVisitor() : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
        {
            setNodeMaskOverride(~0u);
        }
        using osg::NodeVisitor::apply;
        void apply(osg::Node& node) override
        {
            const auto& name = node.getName();
            if (name.find("Road-coordinate outline_") != std::string::npos && name.find("_bb") == std::string::npos)
            {
                road_copies++;
            }
            if (name.find("Scaled local outline_") != std::string::npos && name.find("_markings") == std::string::npos)
            {
                if (name.find("_bb") == std::string::npos)
                {
                    local_copies++;
                }
                else if (node.asGroup() != nullptr)
                {
                    EXPECT_EQ(node.asGroup()->getNumChildren(), 3u);
                    bounding_groups++;
                }
            }
            if (name == "road_object_2_Scaled local outline_markings")
            {
                auto* group = node.asGroup();
                ASSERT_NE(group, nullptr);
                for (unsigned int i = 0; i < group->getNumChildren(); i++)
                {
                    auto* geode = group->getChild(i)->asGeode();
                    ASSERT_NE(geode, nullptr);
                    ASSERT_GT(geode->getNumDrawables(), 0u);
                    auto* drawable = geode->getDrawable(0);
                    ASSERT_NE(drawable, nullptr);
                    auto* geometry = drawable->asGeometry();
                    ASSERT_NE(geometry, nullptr);
                    auto* vertices = dynamic_cast<osg::Vec3Array*>(geometry->getVertexArray());
                    ASSERT_NE(vertices, nullptr);
                    ASSERT_GE(vertices->size(), 2u);
                    marking_starts.push_back((vertices->at(0) + vertices->at(1)) * 0.5f);
                }
            }
            traverse(node);
        }
        unsigned int            road_copies     = 0;
        unsigned int            local_copies    = 0;
        unsigned int            bounding_groups = 0;
        std::vector<osg::Vec3d> marking_starts;
    } visitor;
    mesh.root_->accept(visitor);
    EXPECT_EQ(visitor.road_copies, 4u);
    EXPECT_EQ(visitor.local_copies, 3u);
    EXPECT_EQ(visitor.bounding_groups, 2u);
    ASSERT_EQ(visitor.marking_starts.size(), 3u);
    const double offsets[] = {0.0, 4.0, 9.6};
    for (size_t i = 0; i < visitor.marking_starts.size(); i++)
    {
        const double scale = 1.0 + offsets[i] / 10.0;
        EXPECT_NEAR(visitor.marking_starts[i].x(), 1.0 + offsets[i], 1e-5);
        EXPECT_NEAR(visitor.marking_starts[i].y(), 3.0 - 0.5 * scale, 1e-5);
        EXPECT_NEAR(visitor.marking_starts[i].z(), 0.1 * (1.0 + offsets[i]) + 0.25 + 0.5 + 0.01, 1e-5);
    }
}

TEST(RoadGeomTest, PerpendicularOutlineExtrusion)
{
    ASSERT_TRUE(Position::LoadOpenDrive("../../../EnvironmentSimulator/Unittest/xodr/road_object_perpendicular_outlines.xodr"));
    Road* road = Position::GetOpenDrive()->GetRoadById(1);
    ASSERT_NE(road, nullptr);
    roadgeom::RoadGeom mesh(Position::GetOpenDrive(), nullptr, osg::Vec3d(), true, true, "");
    struct OutlineVisitor : osg::NodeVisitor
    {
        OutlineVisitor() : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
        {
            setNodeMaskOverride(~0u);
        }
        using osg::NodeVisitor::apply;
        void apply(osg::Node& node) override
        {
            if (node.getName() == "road_object_1_local_0" || node.getName() == "road_object_2_repeated_0_0" ||
                node.getName() == "road_object_3_continuous_0")
            {
                auto* group = node.asGroup();
                ASSERT_NE(group, nullptr);
                auto* geode = group->getChild(0)->asGeode();
                ASSERT_NE(geode, nullptr);
                auto* drawable = geode->getDrawable(0);
                ASSERT_NE(drawable, nullptr);
                auto* geometry = drawable->asGeometry();
                ASSERT_NE(geometry, nullptr);
                auto* vertices = dynamic_cast<osg::Vec3Array*>(geometry->getVertexArray());
                ASSERT_NE(vertices, nullptr);
                ASSERT_GE(vertices->size(), 2u);
                normals.push_back((vertices->at(0) - vertices->at(1)) * 0.5f);
                names.push_back(node.getName());
            }
            traverse(node);
        }
        std::vector<osg::Vec3d>  normals;
        std::vector<std::string> names;
    } visitor;
    mesh.root_->accept(visitor);
    ASSERT_EQ(visitor.normals.size(), 3u);
    for (size_t i = 0; i < visitor.normals.size(); i++)
    {
        double s = 4.0;
        if (visitor.names[i] == "road_object_2_repeated_0_0")
            s = 10.0;
        if (visitor.names[i] == "road_object_3_continuous_0")
            s = 20.0;
        Position pos;
        pos.SetTrackPos(1, s, 0.0);
        const double     p = pos.GetPRoad(), r = pos.GetRRoad();
        const osg::Vec3d expected(sin(p) * cos(r), -sin(r), cos(p) * cos(r));
        EXPECT_NEAR((visitor.normals[i] - expected).length(), 0.0, 1e-5);
    }
}

TEST(RoadGeomTest, ObjectStandInsMatchBoundingBoxOrientation)
{
    ASSERT_TRUE(Position::LoadOpenDrive("../../../EnvironmentSimulator/Unittest/xodr/road_object_orientation.xodr"));
    Road* road = Position::GetOpenDrive()->GetRoadById(1);
    ASSERT_NE(road, nullptr);
    roadgeom::RoadGeom mesh(Position::GetOpenDrive(), nullptr, osg::Vec3d(), true, true, "");
    struct ObjectVisitor : osg::NodeVisitor
    {
        ObjectVisitor() : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
        {
            setNodeMaskOverride(~0u);
        }
        using osg::NodeVisitor::apply;
        void apply(osg::Node& node) override
        {
            for (size_t i = 0; i < names.size(); i++)
            {
                if (node.getName() == names[i] + "_bb")
                {
                    auto* group = node.asGroup();
                    ASSERT_NE(group, nullptr);
                    for (unsigned int j = 0; j < group->getNumChildren(); j++)
                    {
                        auto* transform = dynamic_cast<osg::PositionAttitudeTransform*>(group->getChild(j));
                        ASSERT_NE(transform, nullptr);
                        boxes[i].push_back(transform->getAttitude());
                    }
                }
            }
            traverse(node);
        }
        void apply(osg::PositionAttitudeTransform& node) override
        {
            for (size_t i = 0; i < names.size(); i++)
            {
                if (node.getName().find(names[i] + "_") == 0)
                {
                    models[i].push_back(node.getAttitude());
                }
            }
            traverse(node);
        }
        const std::array<std::string, 4>      names = {"road_object_1_upright",
                                                       "road_object_2_explicit",
                                                       "road_object_3_perpendicular",
                                                       "road_object_4_repeated"};
        std::array<std::vector<osg::Quat>, 4> models;
        std::array<std::vector<osg::Quat>, 4> boxes;
    } visitor;
    mesh.root_->accept(visitor);
    for (unsigned int i = 0; i < 4; i++)
    {
        const auto instances = road->GetRoadObject(i)->GetRepeatInstances(road);
        ASSERT_EQ(visitor.models[i].size(), instances.size());
        ASSERT_EQ(visitor.boxes[i].size(), instances.size());
        for (size_t j = 0; j < instances.size(); j++)
        {
            const auto&      ri = instances[j];
            const osg::Quat  expected(ri.r, osg::X_AXIS, ri.p, osg::Y_AXIS, ri.h, osg::Z_AXIS);
            const osg::Vec3d normal(cos(ri.h) * sin(ri.p) * cos(ri.r) + sin(ri.h) * sin(ri.r),
                                    sin(ri.h) * sin(ri.p) * cos(ri.r) - cos(ri.h) * sin(ri.r),
                                    cos(ri.p) * cos(ri.r));
            EXPECT_NEAR((visitor.models[i][j] * osg::Vec3d(0, 0, 1) - normal).length(), 0.0, 1e-6);
            for (const osg::Vec3d& axis : {osg::Vec3d(1, 0, 0), osg::Vec3d(0, 0, 1)})
            {
                EXPECT_NEAR((visitor.models[i][j] * axis - expected * axis).length(), 0.0, 1e-6);
                EXPECT_NEAR((visitor.boxes[i][j] * axis - expected * axis).length(), 0.0, 1e-6);
            }
        }
    }
}

TEST(RoadGeomTest, DiscreteStandInRepeatPlacement)
{
    ASSERT_TRUE(Position::LoadOpenDriveFromXMLString(R"(
        <OpenDRIVE>
            <header revMajor="1" revMinor="6"/>
            <road id="1" length="30" junction="-1">
                <planView><geometry s="0" x="0" y="0" hdg="0" length="30"><arc curvature="0.02"/></geometry></planView>
                <elevationProfile><elevation s="0" a="0" b="0.1" c="0" d="0"/></elevationProfile>
                <lanes><laneSection s="0"><center><lane id="0" type="none" level="false"/></center></laneSection></lanes>
                <objects>
                    <object id="5" name="repeat_standin_test" type="pole" s="1" t="0" length="4" width="2" height="2" hdg="0.2">
                        <repeat s="2" length="8" distance="4" tStart="-1" tEnd="1"
                            lengthStart="4" lengthEnd="8" widthStart="2" widthEnd="4" heightStart="2" heightEnd="4"
                            zOffsetStart="0.25" zOffsetEnd="1.25"/>
                        <markings><marking side="front" width="0.1"/></markings>
                    </object>
                </objects>
            </road>
        </OpenDRIVE>)"));
    roadgeom::RoadGeom mesh(Position::GetOpenDrive(), nullptr, osg::Vec3d(), true, true, "");
    struct InstanceVisitor : osg::NodeVisitor
    {
        InstanceVisitor() : osg::NodeVisitor(osg::NodeVisitor::TRAVERSE_ALL_CHILDREN)
        {
            setNodeMaskOverride(~0u);
        }
        using osg::NodeVisitor::apply;
        void apply(osg::Node& node) override
        {
            if (node.getName() == "road_object_5_repeat_standin_test_markings")
            {
                marking_groups++;
                auto* group = node.asGroup();
                ASSERT_NE(group, nullptr);
                for (unsigned int i = 0; i < group->getNumChildren(); i++)
                {
                    auto* geode = group->getChild(i)->asGeode();
                    ASSERT_NE(geode, nullptr);
                    ASSERT_GT(geode->getNumDrawables(), 0u);
                    auto* drawable = geode->getDrawable(0);
                    ASSERT_NE(drawable, nullptr);
                    auto* geometry = drawable->asGeometry();
                    ASSERT_NE(geometry, nullptr);
                    auto* vertices = dynamic_cast<osg::Vec3Array*>(geometry->getVertexArray());
                    ASSERT_NE(vertices, nullptr);
                    ASSERT_GE(vertices->size(), 2u);
                    marking_starts.push_back((vertices->at(0) + vertices->at(1)) * 0.5f);
                }
            }
            traverse(node);
        }
        void apply(osg::PositionAttitudeTransform& node) override
        {
            if (node.getName().find("road_object_5_repeat_standin_test_") == 0)
            {
                positions.push_back(node.getPosition());
                scales.push_back(node.getScale());
            }
            traverse(node);
        }
        std::vector<osg::Vec3d> positions;
        std::vector<osg::Vec3d> scales;
        std::vector<osg::Vec3d> marking_starts;
        unsigned int            marking_groups = 0;
    } visitor;
    mesh.root_->accept(visitor);
    ASSERT_EQ(visitor.positions.size(), 3u);
    EXPECT_EQ(visitor.marking_groups, 1u);
    ASSERT_EQ(visitor.marking_starts.size(), 3u);
    const double heading_offset = atan2(2.0, 8.0);
    for (size_t i = 0; i < visitor.positions.size(); i++)
    {
        const double factor = static_cast<double>(i) / 2.0;
        Position     expected;
        expected.SetTrackPosMode(1,
                                 2.0 + 4.0 * i,
                                 -1.0 + 2.0 * factor,
                                 Position::PosMode::H_REL | Position::PosMode::Z_REL | Position::PosMode::P_REL | Position::PosMode::R_REL);
        EXPECT_NEAR(visitor.positions[i].x(), expected.GetX(), 1e-5);
        EXPECT_NEAR(visitor.positions[i].y(), expected.GetY(), 1e-5);
        EXPECT_NEAR(visitor.positions[i].z(), expected.GetZ() + 0.25 + factor, 1e-5);
        EXPECT_NEAR(visitor.scales[i].x(), 1.0 + factor, 1e-5);
        EXPECT_NEAR(visitor.scales[i].y(), 1.0 + factor, 1e-5);
        EXPECT_NEAR(visitor.scales[i].z(), 1.0 + factor, 1e-5);
        const double heading = expected.GetHRoad() + heading_offset + 0.2;
        const double u       = 2.0 * (1.0 + factor);
        const double v       = -(1.0 + factor);
        EXPECT_NEAR(visitor.marking_starts[i].x(), expected.GetX() + u * cos(heading) - v * sin(heading), 1e-5);
        EXPECT_NEAR(visitor.marking_starts[i].y(), expected.GetY() + u * sin(heading) + v * cos(heading), 1e-5);
        EXPECT_NEAR(visitor.marking_starts[i].z(), expected.GetZ() + 0.25 + factor, 1e-5);
    }
}

TEST(CustomCameraTest, TestCustomCameraVariants)
{
    const char* args[] =
        {"esmini", "--osc", "../../../resources/xosc/cut-in_cr.xosc", "--headless", "--window", "60", "60", "800", "600", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);

    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    player->AddCustomCamera(-4.0, 1.0, 1.5, 0.0, 0.0, false);
    player->AddCustomCamera(100.0, 50.0, 10.0, 0.5, 0.1, true);
    player->AddCustomCamera(100.0, 50.0, 10.0, true);
    player->AddCustomFixedTopCamera(100.0, 5.0, 10000.0, 0.5);

    osg::Vec3 pos, rot;
    player->viewer_->GetCameraPosAndRot(pos, rot);
    EXPECT_NEAR(pos[0], 125.153, 1E-3);
    EXPECT_NEAR(pos[1], 12.595, 1E-3);
    EXPECT_NEAR(pos[2], 2.937, 1E-3);
    EXPECT_NEAR(rot[0], 0.280, 1E-3);
    EXPECT_NEAR(rot[1], 0.227, 1E-3);
    EXPECT_NEAR(rot[2], 0.000, 1E-3);

    player->viewer_->SetCameraMode(osgGA::RubberbandManipulator::CAMERA_MODE::RB_MODE_CUSTOM + 1);
    player->Frame(0.0);
    player->viewer_->GetCameraPosAndRot(pos, rot);
    EXPECT_NEAR(pos[0], 100.000, 1E-3);
    EXPECT_NEAR(pos[1], 50.000, 1E-3);
    EXPECT_NEAR(pos[2], 10.000, 1E-3);
    EXPECT_NEAR(rot[0], 0.500, 1E-3);
    EXPECT_NEAR(rot[1], 0.100, 1E-3);
    EXPECT_NEAR(rot[2], 0.000, 1E-3);

    player->viewer_->SetCameraMode(osgGA::RubberbandManipulator::CAMERA_MODE::RB_MODE_CUSTOM + 2);
    player->Frame(0.0);
    player->viewer_->GetCameraPosAndRot(pos, rot);
    EXPECT_NEAR(pos[0], 100.000, 1E-3);
    EXPECT_NEAR(pos[1], 50.000, 1E-3);
    EXPECT_NEAR(pos[2], 10.000, 1E-3);
    EXPECT_NEAR(rot[0], 5.720, 1E-3);
    EXPECT_NEAR(rot[1], 0.217, 1E-3);
    EXPECT_NEAR(rot[2], 0.000, 1E-3);

    player->viewer_->SetCameraMode(osgGA::RubberbandManipulator::CAMERA_MODE::RB_MODE_CUSTOM + 3);
    player->Frame(0.0);
    player->viewer_->GetCameraPosAndRot(pos, rot);
    EXPECT_NEAR(pos[0], 100.000, 1E-3);
    EXPECT_NEAR(pos[1], 5.00, 1E-3);
    EXPECT_NEAR(pos[2], 10000.00, 1E-3);
    EXPECT_NEAR(rot[0], 0.500, 1E-3);
    EXPECT_NEAR(rot[1], 1.571, 1E-3);
    EXPECT_NEAR(rot[2], 0.000, 1E-3);

    for (int i = 0; i < 100; i++)
    {
        player->Frame(0.1);
    }
    player->viewer_->SetCameraMode(osgGA::RubberbandManipulator::CAMERA_MODE::RB_MODE_CUSTOM + 0);
    player->Frame(0.0);
    player->viewer_->GetCameraPosAndRot(pos, rot);
    EXPECT_NEAR(pos[0], 217.634, 1E-3);
    EXPECT_NEAR(pos[1], 128.856, 1E-3);
    EXPECT_NEAR(pos[2], 1.601, 1E-3);
    EXPECT_NEAR(rot[0], 1.487, 1E-3);
    EXPECT_NEAR(rot[1], 6.228, 1E-3);
    EXPECT_NEAR(rot[2], 0.000, 1E-3);

    player->viewer_->SetCameraMode(osgGA::RubberbandManipulator::CAMERA_MODE::RB_MODE_CUSTOM + 1);
    player->Frame(0.0);
    player->viewer_->GetCameraPosAndRot(pos, rot);
    EXPECT_NEAR(pos[0], 100.000, 1E-3);
    EXPECT_NEAR(pos[1], 50.000, 1E-3);
    EXPECT_NEAR(pos[2], 10.000, 1E-3);
    EXPECT_NEAR(rot[0], 0.500, 1E-3);
    EXPECT_NEAR(rot[1], 0.100, 1E-3);
    EXPECT_NEAR(rot[2], 0.000, 1E-3);

    player->viewer_->SetCameraMode(osgGA::RubberbandManipulator::CAMERA_MODE::RB_MODE_CUSTOM + 2);
    player->Frame(0.0);
    player->viewer_->GetCameraPosAndRot(pos, rot);
    EXPECT_NEAR(pos[0], 100.000, 1E-3);
    EXPECT_NEAR(pos[1], 50.000, 1E-3);
    EXPECT_NEAR(pos[2], 10.000, 1E-3);
    EXPECT_NEAR(rot[0], 0.609, 1E-3);
    EXPECT_NEAR(rot[1], 0.065, 1E-3);
    EXPECT_NEAR(rot[2], 0.000, 1E-3);

    player->viewer_->SetCameraMode(osgGA::RubberbandManipulator::CAMERA_MODE::RB_MODE_CUSTOM + 3);
    player->Frame(0.0);
    player->viewer_->GetCameraPosAndRot(pos, rot);
    EXPECT_NEAR(pos[0], 100.000, 1E-3);
    EXPECT_NEAR(pos[1], 5.000, 1E-3);
    EXPECT_NEAR(pos[2], 10000.000, 1E-3);
    EXPECT_NEAR(rot[0], 0.500, 1E-3);
    EXPECT_NEAR(rot[1], 1.571, 1E-3);
    EXPECT_NEAR(rot[2], 0.000, 1E-3);

    delete player;
}

#endif  // _USE_OSG

TEST(AlignmentTest, TestPositionAlignmentVariants)
{
    const char*     args[] = {"esmini", "--osc", "../../../resources/xosc/lane_change_crest.xosc", "--headless", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));
    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);
    ScenarioEngine* se = player->scenarioEngine;
    ASSERT_NE(se, nullptr);
    ASSERT_EQ(se->entities_.object_.size(), 3);

    Object* obj = se->entities_.object_[0];
    EXPECT_EQ(obj->pos_.GetMode(roadmanager::Position::PosModeType::UPDATE) & roadmanager::Position::PosMode::Z_MASK,
              roadmanager::Position::PosMode::Z_REL);
    EXPECT_NEAR(obj->pos_.GetZ(), 0.0, 1E-3);

    obj->pos_.SetInertiaPos(164.65, -4.63, 10.0, 6.14, 0.0, 0.0);
    obj->dirty_.SetBits(Object::DirtyBit::LONGITUDINAL | Object::DirtyBit::LATERAL);
    player->Frame(0.0);
    EXPECT_NEAR(obj->pos_.GetZ(), 10.0, 1E-3);
    obj->SetSpeed(15.0);
    while (player->scenarioEngine->getSimulationTime() < 4.0 - SMALL_NUMBER)
    {
        player->Frame(0.1);
    }
    // no change expected since align mode activated
    EXPECT_NEAR(obj->pos_.GetZ(), 11.822, 1E-3);

    // Ignore road, no alignment
    EXPECT_EQ(obj->pos_.GetMode(roadmanager::Position::PosModeType::UPDATE) & roadmanager::Position::PosMode::Z_MASK,
              roadmanager::Position::PosMode::Z_REL);
    // use default z mode = relative
    obj->pos_.SetInertiaPos(221.381, -22.974, 1.0, 5.575, 0.0, 0.0);
    obj->dirty_.SetBits(Object::DirtyBit::LONGITUDINAL | Object::DirtyBit::LATERAL);
    obj->SetSpeed(15.0);
    player->Frame(0.1);
    EXPECT_NEAR(obj->pos_.GetX(), 221.381, 1E-3);
    EXPECT_NEAR(obj->pos_.GetY(), -22.974, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ(), 2.822, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ() - obj->pos_.GetZRoad(), 1.0, 1E-3);
    player->Frame(1.0);
    // z should not have changed, same offset to road
    EXPECT_NEAR(obj->pos_.GetX(), 233.808, 1E-3);
    EXPECT_NEAR(obj->pos_.GetY(), -31.333, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ(), 4.741, 1E-3);
    EXPECT_NEAR(obj->pos_.GetZ() - obj->pos_.GetZRoad(), 1.0, 1E-3);

    // Update with z mode = absolute, ignore road
    obj->pos_.SetInertiaPosMode(221.381, -22.974, 5.0, 5.575, 0.0, 0.0, Position::PosMode::Z_ABS);
    obj->dirty_.SetBits(Object::DirtyBit::LONGITUDINAL | Object::DirtyBit::LATERAL);

    obj->SetSpeed(15.0);
    player->Frame(0.1);
    EXPECT_NEAR(obj->pos_.GetZ(), 5.0, 1E-3);
    player->Frame(1.0);
    // z should now have changed, due to underlying PositionMode = relative
    EXPECT_NEAR(obj->pos_.GetZ(), 6.919, 1E-3);

    // Ensure absolute update mode preserves z level
    obj->pos_.SetMode(roadmanager::Position::PosModeType::UPDATE, roadmanager::Position::PosMode::Z_ABS);
    player->Frame(0.0);
    EXPECT_EQ(obj->pos_.GetMode(roadmanager::Position::PosModeType::UPDATE) & roadmanager::Position::PosMode::Z_MASK,
              roadmanager::Position::PosMode::Z_ABS);

    obj->pos_.SetInertiaPosMode(221.381, -22.974, 3.0, 5.575, 0.0, 0.0, roadmanager::Position::PosMode::Z_ABS);
    obj->dirty_.SetBits(Object::DirtyBit::LONGITUDINAL | Object::DirtyBit::LATERAL);
    obj->SetSpeed(15.0);
    player->Frame(0.1);
    EXPECT_NEAR(obj->pos_.GetZ(), 3.0, 1E-3);
    player->Frame(0.1);
    EXPECT_NEAR(obj->pos_.GetZ(), 3.0, 1E-3);

    // Align to road surface
    obj->pos_.SetInertiaPosMode(221.381, -22.974, 0.0, 0.0, 0.0, 0.0, roadmanager::Position::PosMode::Z_REL);
    obj->dirty_.SetBits(Object::DirtyBit::LONGITUDINAL | Object::DirtyBit::LATERAL);

    obj->pos_.SetMode(roadmanager::Position::PosModeType::UPDATE, roadmanager::Position::PosMode::Z_REL);
    obj->SetSpeed(15.0);

    for (int i = 0; i < 2; i++)  // step twice to move
    {
        player->Frame(0.1);
    }
    EXPECT_NEAR(obj->pos_.GetZ(), 2.006, 1E-3);

    delete player;
}

TEST(SensorTest, TestSensorFunctionsReturnValuesAndCounters)
{
    const char*     args[] = {"esmini", "--osc", "../../../resources/xosc/cut-in.xosc", "--headless", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ASSERT_EQ(player->scenarioEngine->entities_.object_.size(), 2);
    Object* obj0 = player->scenarioEngine->entities_.object_[0];
    Object* obj1 = player->scenarioEngine->entities_.object_[1];

    EXPECT_EQ(player->AddObjectSensor(obj0, 2.0, 0.0, 1.0, 0.0, 1.0, 80.0, 0.7, 10), 0);
    EXPECT_EQ(player->AddObjectSensor(obj0, 1.0, 1.0, 1.0, 0.0, 1.0, 40.0, 0.7, 10), 1);
    EXPECT_EQ(player->AddObjectSensor(obj1, 1.0, 1.0, 1.0, 0.0, 1.0, 40.0, 0.7, 10), 2);
    EXPECT_EQ(player->GetNumberOfSensorsAttachedToObject(obj0), 2);
    EXPECT_EQ(player->GetNumberOfSensorsAttachedToObject(obj1), 1);
    EXPECT_EQ(player->GetNumberOfObjectSensors(), 3);

    delete player;
}

TEST(AlignmentTest, TestPosMode)
{
    const char* args[] = {"esmini", "--headless", "--osc", "../../../EnvironmentSimulator/Unittest/xosc/curve_slope_simple.xosc", "--disable_stdout"};
    int         argc   = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);
    ASSERT_EQ(player->scenarioEngine->entities_.object_.size(), 1);

    Object*                obj  = player->scenarioEngine->entities_.object_[0];
    roadmanager::Position& pos  = obj->pos_;
    roadmanager::Road*     road = player->GetODRManager()->GetRoadByIdx(0);

    EXPECT_EQ(pos.GetMode(Position::PosModeType::SET),
              roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_ABS | roadmanager::Position::PosMode::P_REL |
                  roadmanager::Position::PosMode::R_REL | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::UPDATE), Position::GetModeDefault(Position::PosModeType::UPDATE));

    // Test some operations
    pos.SetLanePos(road->GetId(), -1, 140.0, 0.0);
    obj->SetSpeed(0.0);
    EXPECT_NEAR(pos.GetH(), 1.4019, 1e-3);
    EXPECT_NEAR(pos.GetP(), 0.0036, 1e-3);
    EXPECT_NEAR(pos.GetR(), 0.486, 1e-3);
    player->Frame(0.1);

    pos.SetMode(Position::PosModeType::UPDATE, Position::PosMode::R_REL);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::SET),
              roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_ABS | roadmanager::Position::PosMode::P_REL |
                  roadmanager::Position::PosMode::R_REL | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::UPDATE),
              roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_REL | roadmanager::Position::PosMode::P_REL |
                  roadmanager::Position::PosMode::R_REL | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);
    pos.SetRollRelative(0.1);
    pos.SetLanePos(road->GetId(), -1, 150.0, 0.0);
    obj->SetSpeed(0.0);

    EXPECT_NEAR(pos.GetH(), 1.5, 1e-3);
    EXPECT_NEAR(pos.GetP(), 0.0, 1e-3);
    EXPECT_NEAR(pos.GetR(), 0.6, 1e-3);
    EXPECT_NEAR(pos.GetRRoad(), 0.6 - 0.1, 1e-3);
    player->Frame(0.1);

    pos.SetLanePos(road->GetId(), -1, 140.0, 0.0);
    obj->SetSpeed(0.0);
    EXPECT_NEAR(pos.GetH(), 1.4019, 1e-3);
    EXPECT_NEAR(pos.GetP(), 0.0036, 1e-3);
    EXPECT_NEAR(pos.GetR(), 0.486 + 0.1, 1e-3);
    player->Frame(0.1);

    pos.SetMode(Position::PosModeType::UPDATE, Position::PosMode::R_ABS);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::SET),
              roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_ABS | roadmanager::Position::PosMode::P_REL |
                  roadmanager::Position::PosMode::R_REL | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::UPDATE),
              roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_REL | roadmanager::Position::PosMode::P_REL |
                  roadmanager::Position::PosMode::R_ABS | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);
    pos.SetRoll(0.1);
    pos.SetLanePos(road->GetId(), -1, 150.0, 0.0);
    obj->SetSpeed(0.0);
    EXPECT_NEAR(GetAngleDifference(pos.GetH(), 1.5), 0.0, 1e-3);
    EXPECT_NEAR(GetAngleDifference(pos.GetP(), 0.0), 0.0, 1e-3);
    EXPECT_NEAR(GetAngleDifference(pos.GetR(), 0.1), 0.0, 1e-3);
    player->Frame(0.1);

    pos.SetLanePos(road->GetId(), -1, 140.0, 0.0);
    obj->SetSpeed(0.0);
    EXPECT_NEAR(GetAngleDifference(pos.GetH(), 1.4), 0.0, 1e-3);
    EXPECT_NEAR(GetAngleDifference(pos.GetP(), 0.0041), 0.0, 1e-3);
    EXPECT_NEAR(GetAngleDifference(pos.GetR(), 0.1), 0.0, 1e-3);
    player->Frame(0.1);

    pos.SetLanePos(road->GetId(), -1, 300.0, 0.0);
    obj->SetSpeed(0.0);
    EXPECT_NEAR(pos.GetH(), 3.0, 1e-3);
    EXPECT_NEAR(pos.GetP(), 5.991, 1e-3);
    EXPECT_NEAR(pos.GetR(), 0.1, 1e-3);
    player->Frame(0.1);

    pos.SetMode(Position::PosModeType::UPDATE, Position::PosMode::R_REL);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::SET),
              roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_ABS | roadmanager::Position::PosMode::P_REL |
                  roadmanager::Position::PosMode::R_REL | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::UPDATE),
              roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_REL | roadmanager::Position::PosMode::P_REL |
                  roadmanager::Position::PosMode::R_REL | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);
    pos.SetRollRelative(0.0);
    pos.SetLanePos(road->GetId(), -1, 300.0, 0.0);
    obj->SetSpeed(0.0);
    EXPECT_NEAR(pos.GetH(), 3.0, 1e-3);
    EXPECT_NEAR(pos.GetP(), 5.991, 1e-3);
    EXPECT_NEAR(pos.GetR(), 0.0, 1e-3);

    pos.SetInertiaPos(0.0, 200.0, 0.5);
    obj->SetSpeed(0.0);
    EXPECT_NEAR(pos.GetH(), 0.5156, 1e-3);
    EXPECT_NEAR(pos.GetP(), 0.2356, 1e-3);
    EXPECT_NEAR(pos.GetR(), 0.1315, 1e-3);

    pos.SetInertiaPos(-100.0, 83.0, 0.5);
    obj->SetSpeed(0.0);
    EXPECT_NEAR(pos.GetH(), 0.5, 1e-3);
    EXPECT_NEAR(pos.GetP(), 0.0, 1e-3);
    EXPECT_NEAR(pos.GetR(), 0.0, 1e-3);

    pos.SetModeDefault(Position::PosModeType::SET);
    pos.SetInertiaPos(100.0, 85.0, -10.0, 0.5, 0.0, 0.3);
    obj->SetSpeed(0.0);
    EXPECT_NEAR(pos.GetH(), 0.5615, 1e-3);
    EXPECT_NEAR(pos.GetP(), 0.3853, 1e-3);
    EXPECT_NEAR(pos.GetR(), 0.6127, 1e-3);

    pos.SetMode(Position::PosModeType::SET, Position::PosMode::R_ABS);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::SET),
              roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_ABS | roadmanager::Position::PosMode::P_REL |
                  roadmanager::Position::PosMode::R_ABS | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);
    pos.SetInertiaPos(100.0, 85.0, -10.0, 0.5, 0.0, 0.3);
    obj->SetSpeed(0.0);
    EXPECT_NEAR(pos.GetH(), 0.5, 1e-3);
    EXPECT_NEAR(pos.GetP(), 0.0016, 1e-3);
    EXPECT_NEAR(pos.GetR(), 0.3, 1e-3);

    // Test some settings
    pos.SetMode(Position::PosModeType::UPDATE, Position::PosMode::H_REL | Position::PosMode::Z_ABS);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::UPDATE),
              roadmanager::Position::PosMode::Z_ABS | roadmanager::Position::PosMode::H_REL | roadmanager::Position::PosMode::P_REL |
                  roadmanager::Position::PosMode::R_REL | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);

    pos.SetMode(Position::PosModeType::SET, Position::PosMode::H_REL | Position::PosMode::Z_ABS | Position::PosMode::P_ABS);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::SET),
              roadmanager::Position::PosMode::Z_ABS | roadmanager::Position::PosMode::H_REL | roadmanager::Position::PosMode::P_ABS |
                  roadmanager::Position::PosMode::R_ABS | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);
    pos.SetMode(Position::PosModeType::SET, Position::PosMode::Z_MASK & Position::PosMode::Z_DEFAULT);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::SET),
              roadmanager::Position::PosMode::Z_REL | roadmanager::Position::PosMode::H_REL | roadmanager::Position::PosMode::P_ABS |
                  roadmanager::Position::PosMode::R_ABS | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);
    EXPECT_EQ(pos.GetMode(Position::PosModeType::UPDATE),
              roadmanager::Position::PosMode::Z_ABS | roadmanager::Position::PosMode::H_REL | roadmanager::Position::PosMode::P_REL |
                  roadmanager::Position::PosMode::R_REL | roadmanager::Position::PosMode::SNAP_TO_ROUTE_OFF);

    delete player;
}

TEST(AlignmentTest, TestSetOrientationOnly)
{
    const char* args[] = {
        "esmini",
#if 0  // set to 1 to visualize the test
                          "--window",
                          "60",
                          "60",
                          "800",
                          "400",
#else
        "--headless",
#endif
        "--osc",
        "../../../EnvironmentSimulator/Unittest/xosc/slope_up_slope_down.xosc",
        "--disable_stdout"
    };

    int             argc           = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player         = new ScenarioPlayer(argc, const_cast<char**>(args));
    double          pause_duration = 0.1;  // useful for visualization of the test

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ASSERT_EQ(player->scenarioEngine->entities_.object_.size(), 1);
    roadmanager::Position& pos = player->scenarioEngine->entities_.object_[0]->pos_;

    while (player->scenarioEngine->getSimulationTime() < 1 * pause_duration - SMALL_NUMBER)
    {
        player->Frame(0.01);
    }
    // check initial pose
    EXPECT_NEAR(pos.GetX(), 18.9151, 1e-3);
    EXPECT_NEAR(pos.GetY(), 16.4402, 1e-3);
    EXPECT_NEAR(pos.GetZ(), 12.5, 1e-3);
    EXPECT_NEAR(pos.GetH(), 0.7853, 1e-3);
    EXPECT_NEAR(pos.GetP(), 5.8195, 1e-3);
    EXPECT_NEAR(pos.GetR(), 0.0, 1e-3);

    // set absolute heading quarter of circle left
    pos.SetHeading(M_PI_2);
    while (player->scenarioEngine->getSimulationTime() < 2 * pause_duration - SMALL_NUMBER)
    {
        player->Frame(0.01);
    }
    EXPECT_NEAR(pos.GetX(), 18.9151, 1e-3);
    EXPECT_NEAR(pos.GetY(), 16.4402, 1e-3);
    EXPECT_NEAR(pos.GetZ(), 12.5, 1e-3);
    EXPECT_NEAR(pos.GetH(), 1.6264, 1e-3);
    EXPECT_NEAR(pos.GetP(), 5.9614, 1e-3);
    EXPECT_NEAR(pos.GetR(), 5.9433, 1e-3);

    // set relative (road) heading quarter of circle right
    pos.SetHeadingRelative(2.0 * M_PI * 7.0 / 8.0);  // 7/8 of a full circle
    while (player->scenarioEngine->getSimulationTime() < 3 * pause_duration - SMALL_NUMBER)
    {
        player->Frame(0.01);
    }
    EXPECT_NEAR(pos.GetX(), 18.9151, 1e-3);
    EXPECT_NEAR(pos.GetY(), 16.4402, 1e-3);
    EXPECT_NEAR(pos.GetZ(), 12.5, 1e-3);
    EXPECT_NEAR(pos.GetH(), 6.2275, 1e-3);
    EXPECT_NEAR(pos.GetP(), 5.9614, 1e-3);
    EXPECT_NEAR(pos.GetR(), 0.3398, 1e-3);

    delete player;
}

TEST(Controllers, TestSeparateControllersOnLatLong)
{
    const char* args[] = {"esmini",
                          "--osc",
                          "../../../EnvironmentSimulator/Unittest/xosc/acc_with_interactive_steering.xosc",
                          "--headless",
                          "--window",
                          "60",
                          "60",
                          "800",
                          "600",
                          "--disable_stdout"};
    int         argc   = sizeof(args) / sizeof(char*);
    double      dt     = 0.1;

    SE_Env::Inst().AddPath("../../../resources/models");
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ScenarioEngine* se = player->scenarioEngine;
    ASSERT_EQ(se->entities_.object_.size(), 2);
    EXPECT_EQ(se->entities_.object_[0]->controllers_.size(), 2);

    scenarioengine::Controller* ctrl = se->entities_.object_[0]->controllers_[0];

    // Check expected position and orientation at some specific time stamps
    while (!player->IsQuitRequested() && player->scenarioEngine->getSimulationTime() < 15.0)
    {
        // steer left
        if (fabs(se->getSimulationTime() - 5.0) < 0.1 * dt)
        {
            ctrl->ReportKeyEvent(static_cast<int>(KeyType::KEY_Left), true);
        }
        if (fabs(se->getSimulationTime() - 5.4) < 0.1 * dt)
        {
            ctrl->ReportKeyEvent(static_cast<int>(KeyType::KEY_Left), false);
        }

        // steer right
        if (fabs(se->getSimulationTime() - 6.0) < 0.1 * dt)
        {
            ctrl->ReportKeyEvent(static_cast<int>(KeyType::KEY_Right), true);
        }
        if (fabs(se->getSimulationTime() - 6.6) < 0.1 * dt)
        {
            ctrl->ReportKeyEvent(static_cast<int>(KeyType::KEY_Right), false);
            EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 107.0506, 1e-3);
            EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), 1.4282, 1e-3);
        }

        // steer left
        if (fabs(se->getSimulationTime() - 8.0) < 0.1 * dt)
        {
            ctrl->ReportKeyEvent(static_cast<int>(KeyType::KEY_Left), true);
        }
        if (fabs(se->getSimulationTime() - 8.2) < 0.1 * dt)
        {
            ctrl->ReportKeyEvent(static_cast<int>(KeyType::KEY_Left), false);
            EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 126.5651, 1e-3);
            EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -0.8796, 1e-3);
        }

        if (fabs(se->getSimulationTime() - 14.0) < 0.1 * dt)
        {
            EXPECT_NEAR(se->entities_.object_[0]->pos_.GetX(), 175.5257, 1e-3);
            EXPECT_NEAR(se->entities_.object_[0]->pos_.GetY(), -0.7270, 1e-3);
        }

        player->Frame(dt);
    }

    delete player;
}

TEST(LightState, TestLightStateColors)
{
    const char*     args[] = {"esmini", "--osc", "../../../EnvironmentSimulator/Unittest/xosc/light_test.xosc", "--headless", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    double          dt     = 0.1;
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ScenarioEngine* se = player->scenarioEngine;
    ASSERT_EQ(se->entities_.object_.size(), 2);

    using Type              = Object::VehicleLightType;
    using Mode              = Object::VehicleLightMode;
    using Color             = Object::VehicleLightColor;
    double black[3]         = {0.0, 0.0, 0.0};
    double uninitialized[3] = {-1.0, -1.0, -1.0};

    Object* car_1 = se->entities_.object_[0];
    Object* car_2 = se->entities_.object_[1];

    for (size_t i = 0; i < static_cast<size_t>(Type::VEHICLE_LIGHT_SIZE); i++)
    {
        auto& c1_light = car_1->vehLghtStsList[i];
        auto& c2_light = car_2->vehLghtStsList[i];

        // Car 1
        EXPECT_EQ(c1_light.type, static_cast<Type>(i));
        bool is_black = std::equal(std::begin(c1_light.rgb), std::end(c1_light.rgb), std::begin(black));
        if (static_cast<Type>(i) == Type::FOG_LIGHTS || static_cast<Type>(i) == Type::WARNING_LIGHTS)
        {
            EXPECT_TRUE(is_black);
        }
        else
        {
            EXPECT_FALSE(is_black);
        }
        bool is_uninitialized = std::equal(std::begin(c1_light.emission), std::end(c1_light.emission), std::begin(uninitialized));
        EXPECT_FALSE(is_uninitialized);

        if (c1_light.type == Type::INDICATOR_RIGHT)
        {
            EXPECT_EQ(c1_light.mode, Mode::OFF);
            EXPECT_EQ(c1_light.color, Color::UNKNOWN);
            EXPECT_EQ(c1_light.luminousIntensity, 0.0);
        }
        else if (c1_light.type == Type::FOG_LIGHTS_REAR)
        {
            EXPECT_EQ(c1_light.mode, Mode::OFF);
            EXPECT_EQ(c1_light.color, Color::RED);
            EXPECT_EQ(c1_light.luminousIntensity, 0.0);
        }
        else if (c1_light.type == Type::BRAKE_LIGHTS)
        {
            EXPECT_EQ(c1_light.mode, Mode::ON);
            EXPECT_EQ(c1_light.color, Color::VIOLET);
            EXPECT_EQ(c1_light.luminousIntensity, 6000.0);
        }
        else if (c1_light.type == Type::INDICATOR_LEFT)
        {
            EXPECT_EQ(c1_light.mode, Mode::FLASHING);
            EXPECT_EQ(c1_light.color, Color::UNKNOWN);
            EXPECT_EQ(c1_light.luminousIntensity, 12000.0);
        }

        // Car 2
        EXPECT_EQ(c2_light.type, static_cast<Type>(i));
        is_black = std::equal(std::begin(c2_light.rgb), std::end(c2_light.rgb), std::begin(black));
        if (static_cast<Type>(i) == Type::FOG_LIGHTS || static_cast<Type>(i) == Type::WARNING_LIGHTS)
        {
            EXPECT_TRUE(is_black);
        }
        else
        {
            EXPECT_FALSE(is_black);
        }
        is_uninitialized = std::equal(std::begin(c2_light.emission), std::end(c2_light.emission), std::begin(uninitialized));
        EXPECT_FALSE(is_uninitialized);
    }

    while (se->getSimulationTime() < 0.1 + SMALL_NUMBER)
    {
        player->Frame(dt);
    }

    for (size_t i = 0; i < static_cast<size_t>(Type::VEHICLE_LIGHT_SIZE); i++)
    {
        auto& c1_light = car_1->vehLghtStsList[i];

        // Car 1
        if (c1_light.type == Type::WARNING_LIGHTS)
        {
            EXPECT_EQ(c1_light.mode, Mode::UNKNOWN);
        }
        else if (c1_light.type == Type::INDICATOR_LEFT)
        {
            EXPECT_EQ(c1_light.mode, Mode::FLASHING);
            EXPECT_EQ(c1_light.color, Color::UNKNOWN);
            EXPECT_EQ(c1_light.luminousIntensity, 12000.0);
        }
        else if (c1_light.type == Type::INDICATOR_RIGHT)
        {
            EXPECT_EQ(c1_light.mode, Mode::OFF);
            EXPECT_EQ(c1_light.color, Color::UNKNOWN);
            EXPECT_EQ(c1_light.luminousIntensity, 0.0);
        }
        else if (c1_light.type == Type::BRAKE_LIGHTS)
        {
            EXPECT_EQ(c1_light.mode, Mode::ON);
            EXPECT_EQ(c1_light.color, Color::VIOLET);
            EXPECT_EQ(c1_light.luminousIntensity, 6000.0);
        }
        else if (c1_light.type == Type::FOG_LIGHTS)
        {
            EXPECT_EQ(c1_light.mode, Mode::ON);
        }
        else if (c1_light.type == Type::FOG_LIGHTS_FRONT)
        {
            EXPECT_EQ(c1_light.color, Color::GREEN);
            EXPECT_EQ(c1_light.luminousIntensity, 10000.0);
            EXPECT_EQ(c1_light.mode, Mode::ON);
        }
        else if (c1_light.type == Type::FOG_LIGHTS_REAR)
        {
            EXPECT_EQ(c1_light.color, Color::GREEN);
            EXPECT_EQ(c1_light.luminousIntensity, 10000.0);
            EXPECT_EQ(c1_light.mode, Mode::ON);
        }
        else if (c1_light.type == Type::HIGH_BEAM)
        {
            EXPECT_EQ(c1_light.mode, Mode::UNKNOWN);
            EXPECT_EQ(c1_light.color, Color::UNKNOWN);
            EXPECT_EQ(c1_light.luminousIntensity, 0.0);
        }
        else if (c1_light.type == Type::LOW_BEAM)
        {
            EXPECT_EQ(c1_light.mode, Mode::UNKNOWN);
            EXPECT_EQ(c1_light.color, Color::UNKNOWN);
            EXPECT_EQ(c1_light.luminousIntensity, 0.0);
        }
    }

    while (se->getSimulationTime() < 0.3 + SMALL_NUMBER)
    {
        player->Frame(dt);
    }

    for (size_t i = 0; i < static_cast<size_t>(Type::VEHICLE_LIGHT_SIZE); i++)
    {
        auto& c1_light = car_1->vehLghtStsList[i];

        if (c1_light.type == Type::WARNING_LIGHTS)
        {
            EXPECT_EQ(c1_light.mode, Mode::UNKNOWN);
        }
        else if (c1_light.type == Type::INDICATOR_LEFT)
        {
            EXPECT_EQ(c1_light.mode, Mode::FLASHING);
            EXPECT_EQ(c1_light.color, Color::UNKNOWN);
            EXPECT_EQ(c1_light.luminousIntensity, 12000.0);
        }
        else if (c1_light.type == Type::INDICATOR_RIGHT)
        {
            EXPECT_EQ(c1_light.mode, Mode::OFF);
            EXPECT_EQ(c1_light.color, Color::UNKNOWN);
            EXPECT_EQ(c1_light.luminousIntensity, 0.0);
        }
        else if (c1_light.type == Type::BRAKE_LIGHTS)
        {
            EXPECT_EQ(c1_light.mode, Mode::ON);
            EXPECT_EQ(c1_light.color, Color::VIOLET);
            EXPECT_EQ(c1_light.luminousIntensity, 3600.0);
        }
        else if (c1_light.type == Type::HIGH_BEAM)
        {
            EXPECT_EQ(c1_light.mode, Mode::UNKNOWN);
            EXPECT_EQ(c1_light.color, Color::UNKNOWN);
            EXPECT_EQ(c1_light.luminousIntensity, 4000.0);
        }
        else if (c1_light.type == Type::LOW_BEAM)
        {
            EXPECT_EQ(c1_light.mode, Mode::UNKNOWN);
            EXPECT_EQ(c1_light.color, Color::UNKNOWN);
            EXPECT_EQ(c1_light.luminousIntensity, 4000.0);
        }
    }

    while (se->getSimulationTime() < 0.7 + SMALL_NUMBER)
    {
        player->Frame(dt);
    }

    for (size_t i = 0; i < static_cast<size_t>(Type::VEHICLE_LIGHT_SIZE); i++)
    {
        auto& c1_light = car_1->vehLghtStsList[i];

        if (c1_light.type == Type::WARNING_LIGHTS)
        {
            EXPECT_EQ(c1_light.mode, Mode::FLASHING);
        }
        else if (c1_light.type == Type::INDICATOR_LEFT)
        {
            EXPECT_EQ(c1_light.mode, Mode::FLASHING);
            EXPECT_EQ(c1_light.color, Color::BLUE);
            EXPECT_EQ(c1_light.luminousIntensity, 0.0);
        }
        else if (c1_light.type == Type::INDICATOR_RIGHT)
        {
            EXPECT_EQ(c1_light.mode, Mode::FLASHING);
            EXPECT_EQ(c1_light.color, Color::BLUE);
            EXPECT_EQ(c1_light.luminousIntensity, 0.0);
        }
        else if (c1_light.type == Type::BRAKE_LIGHTS)
        {
            EXPECT_EQ(c1_light.mode, Mode::OFF);
            EXPECT_EQ(c1_light.color, Color::UNKNOWN);
            EXPECT_EQ(c1_light.luminousIntensity, 0.0);
        }
        else if (c1_light.type == Type::HIGH_BEAM)
        {
            EXPECT_EQ(c1_light.mode, Mode::ON);
            EXPECT_EQ(c1_light.color, Color::WHITE);
            EXPECT_EQ(c1_light.luminousIntensity, 10000.0);
        }
        else if (c1_light.type == Type::LOW_BEAM)
        {
            EXPECT_EQ(c1_light.mode, Mode::ON);
            EXPECT_EQ(c1_light.color, Color::WHITE);
            EXPECT_EQ(c1_light.luminousIntensity, 10000.0);
        }
    }

    delete player;
}

TEST(TrafficSignals, TestTrafficSignalActions)
{
    const char*     args[] = {"esmini", "--osc", "../../../resources/xosc/traffic_lights.xosc", "--headless", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    double          dt     = 0.1;
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ScenarioEngine* se = player->scenarioEngine;
    ASSERT_EQ(se->entities_.object_.size(), 3);
    Object* car   = se->entities_.object_[0];
    Object* ped_1 = se->entities_.object_[1];
    Object* ped_2 = se->entities_.object_[2];

    EXPECT_NEAR(car->pos_.GetX(), -84.9608, 1e-3);
    EXPECT_NEAR(car->pos_.GetY(), -20.7175, 1e-3);
    EXPECT_NEAR(ped_1->pos_.GetX(), 17.3177, 1e-3);
    EXPECT_NEAR(ped_1->pos_.GetY(), -8.2833, 1e-3);
    EXPECT_NEAR(ped_2->pos_.GetX(), 13.1006, 1e-3);
    EXPECT_NEAR(ped_2->pos_.GetY(), -0.2101, 1e-3);

    while (se->getSimulationTime() < 9.7)
    {
        player->Frame(dt);
    }

    // Pedestrian lights from red -> green, car waiting at the stoplight
    EXPECT_NEAR(car->pos_.GetX(), 7.3508, 1e-3);
    EXPECT_NEAR(car->pos_.GetY(), -7.1689, 1e-3);

    while (se->getSimulationTime() < 15.7)
    {
        player->Frame(dt);
    }

    // Pedestrian lights from green -> red, pedestrians has crossed the street
    EXPECT_NEAR(ped_1->pos_.GetX(), 12.3541, 1e-3);
    EXPECT_NEAR(ped_1->pos_.GetY(), -0.4353, 1e-3);
    EXPECT_NEAR(ped_2->pos_.GetX(), 12.2388, 1e-3);
    EXPECT_NEAR(ped_2->pos_.GetY(), -10.0395, 1e-3);

    while (se->getSimulationTime() < 21.6)
    {
        player->Frame(dt);
    }

    // Traffic light red off, green on, car has made a left turn
    EXPECT_NEAR(car->pos_.GetX(), 25.4155, 1e-3);
    EXPECT_NEAR(car->pos_.GetY(), 8.1338, 1e-3);

    delete player;
}

#if _RUN_OSI_TESTS

TEST(OSI, TestLightStates)
{
    const char* args[] =
        {"esmini", "--osc", "../../../EnvironmentSimulator/Unittest/xosc/light_test.xosc", "--headless", "--osi_file", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    double          dt     = 0.1;
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ScenarioEngine* se = player->scenarioEngine;

    const osi3::GroundTruth* osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
    ASSERT_NE(osi_gt_ptr, nullptr);
    ASSERT_EQ(osi_gt_ptr->moving_object_size(), 2);

    using Brakes     = osi3::MovingObject_VehicleClassification_LightState_BrakeLightState;
    using Generics   = osi3::MovingObject_VehicleClassification_LightState_GenericLightState;
    using Indicators = osi3::MovingObject_VehicleClassification_LightState_IndicatorState;

    auto* car1_ls = &osi_gt_ptr->moving_object(0).vehicle_classification().light_state();
    auto* car2_ls = &osi_gt_ptr->moving_object(1).vehicle_classification().light_state();

    EXPECT_EQ(car1_ls->indicator_state(), Indicators::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_LEFT);
    EXPECT_EQ(car1_ls->brake_light_state(), Brakes::MovingObject_VehicleClassification_LightState_BrakeLightState_BRAKE_LIGHT_STATE_NORMAL);
    EXPECT_EQ(car1_ls->service_vehicle_illumination(),
              Generics::MovingObject_VehicleClassification_LightState_GenericLightState_GENERIC_LIGHT_STATE_FLASHING_AMBER);
    EXPECT_EQ(car1_ls->license_plate_illumination_rear(),
              Generics::MovingObject_VehicleClassification_LightState_GenericLightState_GENERIC_LIGHT_STATE_ON);
    EXPECT_EQ(car1_ls->reversing_light(), Generics::MovingObject_VehicleClassification_LightState_GenericLightState_GENERIC_LIGHT_STATE_ON);
    EXPECT_EQ(car1_ls->rear_fog_light(), Generics::MovingObject_VehicleClassification_LightState_GenericLightState_GENERIC_LIGHT_STATE_OFF);

    EXPECT_EQ(car2_ls->emergency_vehicle_illumination(),
              Generics::MovingObject_VehicleClassification_LightState_GenericLightState_GENERIC_LIGHT_STATE_FLASHING_BLUE);
    EXPECT_EQ(car2_ls->brake_light_state(), Brakes::MovingObject_VehicleClassification_LightState_BrakeLightState_BRAKE_LIGHT_STATE_STRONG);
    EXPECT_EQ(car2_ls->indicator_state(), Indicators::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_LEFT);
    EXPECT_EQ(car2_ls->head_light(), Generics::MovingObject_VehicleClassification_LightState_GenericLightState_GENERIC_LIGHT_STATE_ON);

    while (se->getSimulationTime() < 0.2 + SMALL_NUMBER)
    {
        player->Frame(dt);
    }

    car1_ls = &osi_gt_ptr->moving_object(0).vehicle_classification().light_state();
    car2_ls = &osi_gt_ptr->moving_object(1).vehicle_classification().light_state();

    EXPECT_EQ(car1_ls->indicator_state(), Indicators::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_LEFT);
    EXPECT_EQ(car1_ls->brake_light_state(), Brakes::MovingObject_VehicleClassification_LightState_BrakeLightState_BRAKE_LIGHT_STATE_NORMAL);
    EXPECT_EQ(car1_ls->front_fog_light(), Generics::MovingObject_VehicleClassification_LightState_GenericLightState_GENERIC_LIGHT_STATE_ON);
    EXPECT_EQ(car1_ls->rear_fog_light(), Generics::MovingObject_VehicleClassification_LightState_GenericLightState_GENERIC_LIGHT_STATE_ON);

    EXPECT_EQ(car2_ls->head_light(), Generics::MovingObject_VehicleClassification_LightState_GenericLightState_GENERIC_LIGHT_STATE_ON);

    while (se->getSimulationTime() < 0.7 + SMALL_NUMBER)
    {
        player->Frame(dt);
    }

    car1_ls = &osi_gt_ptr->moving_object(0).vehicle_classification().light_state();

    EXPECT_EQ(car1_ls->indicator_state(), Indicators::MovingObject_VehicleClassification_LightState_IndicatorState_INDICATOR_STATE_WARNING);
    EXPECT_EQ(car1_ls->high_beam(), Generics::MovingObject_VehicleClassification_LightState_GenericLightState_GENERIC_LIGHT_STATE_ON);
    EXPECT_EQ(car1_ls->head_light(), Generics::MovingObject_VehicleClassification_LightState_GenericLightState_GENERIC_LIGHT_STATE_ON);

    delete player;
}

TEST(OSI, TestTrafficLights)
{
    const char*     args[] = {"esmini", "--osc", "../../../resources/xosc/traffic_lights.xosc", "--headless", "--osi_file", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    double          dt     = 0.1;
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ScenarioEngine* se = player->scenarioEngine;

    const osi3::GroundTruth* osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
    ASSERT_NE(osi_gt_ptr, nullptr);

    // OSI TrafficLights
    ASSERT_EQ(osi_gt_ptr->traffic_light_size(), 7);
    ASSERT_EQ(osi_gt_ptr->traffic_light(0).source_reference_size(), 1);
    ASSERT_EQ(osi_gt_ptr->traffic_light(0).source_reference(0).identifier_size(), 1);

    std::vector<uint64_t> traffic_light_ids = {32, 33, 34, 36, 37, 39, 40};
    ASSERT_EQ(traffic_light_ids.size(), osi_gt_ptr->traffic_light_size());
    for (int i = 0; i < osi_gt_ptr->traffic_light_size(); i++)
    {
        EXPECT_EQ(osi_gt_ptr->traffic_light(i).id().value(), traffic_light_ids[static_cast<size_t>(i)]);
    }

    // TrafficLight for Cars, 3 lamps
    EXPECT_NEAR(osi_gt_ptr->traffic_light(0).base().position().x(), 13.3165, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(0).base().position().y(), -8.5674, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(0).base().position().z(), 4.0666, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(0).base().dimension().width(), 0.4000, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(0).base().dimension().height(), 0.2666, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(0).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(0).base().orientation().roll(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(0).base().orientation().yaw(), -2.9958, 1e-3);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().color(), osi3::TrafficLight_Classification_Color_COLOR_RED);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().icon(), osi3::TrafficLight_Classification_Icon_ICON_NONE);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().assigned_lane_id(0).value(), 29);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).source_reference(0).type(), "net.asam.opendrive");
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).source_reference(0).identifier(0), "traffic_light_id:1");

    EXPECT_NEAR(osi_gt_ptr->traffic_light(1).base().position().x(), 13.3165, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(1).base().position().y(), -8.5674, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(1).base().position().z(), 3.7999, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(1).base().dimension().width(), 0.4000, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(1).base().dimension().height(), 0.2666, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(1).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(1).base().orientation().roll(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(1).base().orientation().yaw(), -2.9958, 1e-3);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().color(), osi3::TrafficLight_Classification_Color_COLOR_YELLOW);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().icon(), osi3::TrafficLight_Classification_Icon_ICON_NONE);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().assigned_lane_id(0).value(), 29);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).source_reference(0).type(), "net.asam.opendrive");
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).source_reference(0).identifier(0), "traffic_light_id:1");

    EXPECT_NEAR(osi_gt_ptr->traffic_light(2).base().position().x(), 13.3165, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(2).base().position().y(), -8.5674, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(2).base().position().z(), 3.5333, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(2).base().dimension().width(), 0.4000, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(2).base().dimension().height(), 0.2666, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(2).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(2).base().orientation().roll(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(2).base().orientation().yaw(), -2.9958, 1e-3);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().color(), osi3::TrafficLight_Classification_Color_COLOR_GREEN);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().icon(), osi3::TrafficLight_Classification_Icon_ICON_NONE);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().assigned_lane_id(0).value(), 29);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).source_reference(0).type(), "net.asam.opendrive");
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).source_reference(0).identifier(0), "traffic_light_id:1");

    // TrafficLight for pedestrians, 2 lamps
    EXPECT_NEAR(osi_gt_ptr->traffic_light(3).base().position().x(), 17.1018, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(3).base().position().y(), 0.0738, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(3).base().position().z(), 2.9125, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(3).base().dimension().width(), 0.4000, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(3).base().dimension().height(), 0.2750, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(3).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(3).base().orientation().roll(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(3).base().orientation().yaw(), -1.4258, 1e-3);
    EXPECT_EQ(osi_gt_ptr->traffic_light(3).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(3).classification().color(), osi3::TrafficLight_Classification_Color_COLOR_RED);
    EXPECT_EQ(osi_gt_ptr->traffic_light(3).classification().icon(), osi3::TrafficLight_Classification_Icon_ICON_DONT_WALK);
    EXPECT_EQ(osi_gt_ptr->traffic_light(3).classification().assigned_lane_id(0).value(), 26);
    EXPECT_EQ(osi_gt_ptr->traffic_light(3).classification().assigned_lane_id(1).value(), 29);
    EXPECT_EQ(osi_gt_ptr->traffic_light(3).source_reference(0).type(), "net.asam.opendrive");
    EXPECT_EQ(osi_gt_ptr->traffic_light(3).source_reference(0).identifier(0), "traffic_light_id:2");

    EXPECT_NEAR(osi_gt_ptr->traffic_light(4).base().position().x(), 17.1018, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(4).base().position().y(), 0.0738, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(4).base().position().z(), 2.6375, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(4).base().dimension().width(), 0.4000, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(4).base().dimension().height(), 0.2750, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(4).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(4).base().orientation().roll(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(4).base().orientation().yaw(), -1.4258, 1e-3);
    EXPECT_EQ(osi_gt_ptr->traffic_light(4).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);
    EXPECT_EQ(osi_gt_ptr->traffic_light(4).classification().color(), osi3::TrafficLight_Classification_Color_COLOR_GREEN);
    EXPECT_EQ(osi_gt_ptr->traffic_light(4).classification().icon(), osi3::TrafficLight_Classification_Icon_ICON_WALK);
    EXPECT_EQ(osi_gt_ptr->traffic_light(4).classification().assigned_lane_id(0).value(), 26);
    EXPECT_EQ(osi_gt_ptr->traffic_light(4).classification().assigned_lane_id(1).value(), 29);
    EXPECT_EQ(osi_gt_ptr->traffic_light(4).source_reference(0).type(), "net.asam.opendrive");
    EXPECT_EQ(osi_gt_ptr->traffic_light(4).source_reference(0).identifier(0), "traffic_light_id:2");

    // TrafficLight for pedestrians, 2 lamps
    EXPECT_NEAR(osi_gt_ptr->traffic_light(5).base().position().x(), 13.3165, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(5).base().position().y(), -8.5674, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(5).base().position().z(), 2.9125, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(5).base().dimension().width(), 0.4000, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(5).base().dimension().height(), 0.2750, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(5).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(5).base().orientation().roll(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(5).base().orientation().yaw(), 1.7173, 1e-3);
    EXPECT_EQ(osi_gt_ptr->traffic_light(5).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(5).classification().color(), osi3::TrafficLight_Classification_Color_COLOR_RED);
    EXPECT_EQ(osi_gt_ptr->traffic_light(5).classification().icon(), osi3::TrafficLight_Classification_Icon_ICON_DONT_WALK);
    EXPECT_EQ(osi_gt_ptr->traffic_light(5).classification().assigned_lane_id(0).value(), 26);
    EXPECT_EQ(osi_gt_ptr->traffic_light(5).classification().assigned_lane_id(1).value(), 29);
    EXPECT_EQ(osi_gt_ptr->traffic_light(5).source_reference(0).type(), "net.asam.opendrive");
    EXPECT_EQ(osi_gt_ptr->traffic_light(5).source_reference(0).identifier(0), "traffic_light_id:3");

    EXPECT_NEAR(osi_gt_ptr->traffic_light(6).base().position().x(), 13.3165, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(6).base().position().y(), -8.5674, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(6).base().position().z(), 2.6375, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(6).base().dimension().width(), 0.4000, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(6).base().dimension().height(), 0.2750, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(6).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(6).base().orientation().roll(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_light(6).base().orientation().yaw(), 1.7173, 1e-3);
    EXPECT_EQ(osi_gt_ptr->traffic_light(6).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);
    EXPECT_EQ(osi_gt_ptr->traffic_light(6).classification().color(), osi3::TrafficLight_Classification_Color_COLOR_GREEN);
    EXPECT_EQ(osi_gt_ptr->traffic_light(6).classification().icon(), osi3::TrafficLight_Classification_Icon_ICON_WALK);
    EXPECT_EQ(osi_gt_ptr->traffic_light(6).classification().assigned_lane_id(0).value(), 26);
    EXPECT_EQ(osi_gt_ptr->traffic_light(6).classification().assigned_lane_id(1).value(), 29);
    EXPECT_EQ(osi_gt_ptr->traffic_light(6).source_reference(0).type(), "net.asam.opendrive");
    EXPECT_EQ(osi_gt_ptr->traffic_light(6).source_reference(0).identifier(0), "traffic_light_id:3");

    while (se->getSimulationTime() < 3.7)
    {
        player->Frame(dt);
    }

    // Green off, yellow on
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);

    while (se->getSimulationTime() < 6.7)
    {
        player->Frame(dt);
    }

    // yellow off, red on
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);

    while (se->getSimulationTime() < 9.7)
    {
        player->Frame(dt);
    }

    // Pedestrian lights from red -> green
    EXPECT_EQ(osi_gt_ptr->traffic_light(3).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);
    EXPECT_EQ(osi_gt_ptr->traffic_light(4).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(5).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);
    EXPECT_EQ(osi_gt_ptr->traffic_light(6).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);

    while (se->getSimulationTime() < 15.7)
    {
        player->Frame(dt);
    }

    // Pedestrian lights from green -> red
    EXPECT_EQ(osi_gt_ptr->traffic_light(3).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(4).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);
    EXPECT_EQ(osi_gt_ptr->traffic_light(5).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(6).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);

    while (se->getSimulationTime() < 16.7)
    {
        player->Frame(dt);
    }

    // red off, green on
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);

    delete player;
}

TEST(OSI, TestTrafficLightStates)
{
    const char* args[] =
        {"esmini", "--osc", "../../../EnvironmentSimulator/Unittest/xosc/traffic_light_tests.xosc", "--headless", "--osi_file", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    double          dt     = 0.1;
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    const osi3::GroundTruth* osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
    ASSERT_NE(osi_gt_ptr, nullptr);

    // OSI TrafficLights
    ASSERT_EQ(osi_gt_ptr->traffic_light_size(), 3);

    std::vector<uint64_t> traffic_light_ids = {12, 13, 14};
    ASSERT_EQ(traffic_light_ids.size(), osi_gt_ptr->traffic_light_size());
    for (int i = 0; i < osi_gt_ptr->traffic_light_size(); i++)
    {
        EXPECT_EQ(osi_gt_ptr->traffic_light(i).id().value(), traffic_light_ids[static_cast<size_t>(i)]);
    }

    // TrafficLights with arrows, 3 lamps
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().color(), osi3::TrafficLight_Classification_Color_COLOR_RED);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().icon(), osi3::TrafficLight_Classification_Icon_ICON_ARROW_LEFT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().is_out_of_service(), false);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().assigned_lane_id(0).value(), 2);

    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().color(), osi3::TrafficLight_Classification_Color_COLOR_YELLOW);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().icon(), osi3::TrafficLight_Classification_Icon_ICON_ARROW_LEFT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().is_out_of_service(), false);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().assigned_lane_id(0).value(), 2);

    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OFF);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().color(), osi3::TrafficLight_Classification_Color_COLOR_GREEN);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().icon(), osi3::TrafficLight_Classification_Icon_ICON_ARROW_LEFT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().is_out_of_service(), false);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().assigned_lane_id(0).value(), 2);

    for (size_t i = 0; i < 1; i++)
    {
        player->Frame(dt);
    }

    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OTHER);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().is_out_of_service(), false);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_FLASHING);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().is_out_of_service(), false);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_COUNTING);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().is_out_of_service(), false);

    player->Frame(dt);

    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OTHER);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().is_out_of_service(), true);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_UNKNOWN);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().is_out_of_service(), false);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_OTHER);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().is_out_of_service(), true);

    player->Frame(dt);

    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(0).classification().is_out_of_service(), false);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(1).classification().is_out_of_service(), false);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().mode(), osi3::TrafficLight_Classification_Mode_MODE_CONSTANT);
    EXPECT_EQ(osi_gt_ptr->traffic_light(2).classification().is_out_of_service(), false);

    delete player;
}

TEST(OSI, TestOrientationAndOutline)
{
    const char* args[] =
        {"esmini", "--osc", "../../../EnvironmentSimulator/Unittest/xosc/curve_slope_simple.xosc", "--headless", "--osi_file", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    double          dt     = 0.1;
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ScenarioEngine* se = player->scenarioEngine;
    ASSERT_EQ(se->entities_.object_.size(), 1);
    Object* obj = se->entities_.object_[0];

    const osi3::GroundTruth* osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
    ASSERT_NE(osi_gt_ptr, nullptr);

    // OpenSCENARIO position
    EXPECT_NEAR(obj->pos_.GetX(), 99.8824, 1e-3);
    EXPECT_NEAR(obj->pos_.GetY(), 82.7725, 1e-3);
    EXPECT_NEAR(obj->pos_.GetZ(), -0.7169, 1e-3);
    EXPECT_NEAR(obj->pos_.GetH(), 1.4019, 1e-3);
    EXPECT_NEAR(obj->pos_.GetP(), 0.0036, 1e-3);
    EXPECT_NEAR(obj->pos_.GetR(), 0.48599, 1e-3);

    // OSI position
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().position().x(), 100.4635, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().position().y(), 84.0961, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().position().z(), -0.0589, 1e-3);
    EXPECT_NEAR(GetAngleDifference(osi_gt_ptr->moving_object(0).base().orientation().yaw(), 1.4019), 0.0, 1e-3);
    EXPECT_NEAR(GetAngleDifference(osi_gt_ptr->moving_object(0).base().orientation().pitch(), 0.0036), 0.0, 1e-3);
    EXPECT_NEAR(GetAngleDifference(osi_gt_ptr->moving_object(0).base().orientation().roll(), 0.4859), 0.0, 1e-3);

    // move forward to the uphill part
    obj->MoveAlongS(170.0);
    player->Frame(dt);

    // OpenSCENARIO position
    EXPECT_NEAR(obj->pos_.GetX(), 6.8274, 1e-3);
    EXPECT_NEAR(obj->pos_.GetY(), 201.3051, 1e-3);
    EXPECT_NEAR(obj->pos_.GetZ(), 12.2125, 1e-3);
    EXPECT_NEAR(obj->pos_.GetH(), 3.0742, 1e-3);
    EXPECT_NEAR(obj->pos_.GetP(), 5.9978, 1e-3);
    EXPECT_NEAR(obj->pos_.GetR(), 0.0, 1e-3);

    // OSI position
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().position().x(), 5.6977, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().position().y(), 201.3813, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().position().z(), 13.3263, 1e-3);
    EXPECT_NEAR(GetAngleDifference(osi_gt_ptr->moving_object(0).base().orientation().yaw(), 3.0742), 0.0, 1e-3);
    EXPECT_NEAR(GetAngleDifference(osi_gt_ptr->moving_object(0).base().orientation().pitch(), 5.9978), 0.0, 1e-3);
    EXPECT_NEAR(GetAngleDifference(osi_gt_ptr->moving_object(0).base().orientation().roll(), 0.0), 0.0, 1e-3);

    // OSI 2D shape outline
    EXPECT_EQ(osi_gt_ptr->moving_object(0).base().base_polygon_size(), 24);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().base_polygon(0).x(), 3.42, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().base_polygon(0).y(), -0.97, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().base_polygon(23).x(), 2.71, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().base_polygon(23).y(), -1.02, 1e-3);

    delete player;
}

TEST(OSI, TestOutlineOfVariousObjectTypes)
{
    const char* args[] =
        {"esmini", "--osc", "../../../EnvironmentSimulator/Unittest/xosc/shape_outlines.xosc", "--headless", "--osi_file", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    const osi3::GroundTruth* osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
    ASSERT_NE(osi_gt_ptr, nullptr);

    // Check number of outline points, and check a few coordinates
    EXPECT_EQ(osi_gt_ptr->moving_object(0).base().base_polygon_size(), 12);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().base_polygon(0).x(), -0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().base_polygon(0).y(), -0.2, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().base_polygon(5).x(), 0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().base_polygon(5).y(), -0.2, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().base_polygon(11).x(), -0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().base_polygon(11).y(), 0.2, 1e-3);

    EXPECT_EQ(osi_gt_ptr->moving_object(1).base().base_polygon_size(), 12);
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).base().base_polygon(0).x(), -0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).base().base_polygon(0).y(), -0.2, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).base().base_polygon(5).x(), 1.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).base().base_polygon(5).y(), -0.2, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).base().base_polygon(11).x(), -0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).base().base_polygon(11).y(), 0.2, 1e-3);

    EXPECT_EQ(osi_gt_ptr->moving_object(2).base().base_polygon_size(), 24);
    EXPECT_NEAR(osi_gt_ptr->moving_object(2).base().base_polygon(0).x(), 3.42, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(2).base().base_polygon(0).y(), -0.97, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(2).base().base_polygon(10).x(), 0.56, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(2).base().base_polygon(10).y(), 0.97, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(2).base().base_polygon(23).x(), 2.71, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(2).base().base_polygon(23).y(), -1.02, 1e-3);

    EXPECT_EQ(osi_gt_ptr->stationary_object(0).base().base_polygon_size(), 8);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon(0).x(), -1.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon(0).y(), -0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon(4).x(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon(4).y(), 0.7, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon(7).x(), -1.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon(7).y(), 0.5, 1e-3);

    delete player;
}

TEST(OSI, TestDirectJunctions)
{
    // const char* args[] =
    //     {"esmini", "--osc", "../../../EnvironmentSimulator/Unittest/xosc/direct_junction.xosc", "--headless", "--osi_file", "--disable_stdout"};
    const char*     args[] = {"esmini", "--osc", "../../../EnvironmentSimulator/Unittest/xosc/direct_junction.xosc", "--headless", "--osi_file"};
    int             argc   = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ScenarioEngine* se = player->scenarioEngine;
    ASSERT_EQ(se->entities_.object_.size(), 1);

    const osi3::GroundTruth* osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
    ASSERT_NE(osi_gt_ptr, nullptr);

    // direct junction connections - both ways
    EXPECT_EQ(osi_gt_ptr->lane(1).id().value(), 3);
    EXPECT_EQ(osi_gt_ptr->lane(1).classification().lane_pairing_size(), 1);
    EXPECT_EQ(osi_gt_ptr->lane(1).classification().lane_pairing(0).has_antecessor_lane_id(), false);
    EXPECT_EQ(osi_gt_ptr->lane(1).classification().lane_pairing(0).has_successor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(1).classification().lane_pairing(0).successor_lane_id().value(), 13);

    EXPECT_EQ(osi_gt_ptr->lane(2).id().value(), 5);
    EXPECT_EQ(osi_gt_ptr->lane(2).classification().lane_pairing_size(), 1);
    EXPECT_EQ(osi_gt_ptr->lane(2).classification().lane_pairing(0).has_antecessor_lane_id(), false);
    EXPECT_EQ(osi_gt_ptr->lane(2).classification().lane_pairing(0).has_successor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(2).classification().lane_pairing(0).successor_lane_id().value(), 15);

    EXPECT_EQ(osi_gt_ptr->lane(3).id().value(), 7);
    EXPECT_EQ(osi_gt_ptr->lane(3).classification().lane_pairing_size(), 1);
    EXPECT_EQ(osi_gt_ptr->lane(3).classification().lane_pairing(0).has_antecessor_lane_id(), false);
    EXPECT_EQ(osi_gt_ptr->lane(3).classification().lane_pairing(0).has_successor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(3).classification().lane_pairing(0).successor_lane_id().value(), 19);

    EXPECT_EQ(osi_gt_ptr->lane(6).id().value(), 13);
    EXPECT_EQ(osi_gt_ptr->lane(6).classification().lane_pairing_size(), 1);
    EXPECT_EQ(osi_gt_ptr->lane(6).classification().lane_pairing(0).has_antecessor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(6).classification().lane_pairing(0).antecessor_lane_id().value(), 3);
    EXPECT_EQ(osi_gt_ptr->lane(6).classification().lane_pairing(0).has_successor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(6).classification().lane_pairing(0).successor_lane_id().value(), 25);

    EXPECT_EQ(osi_gt_ptr->lane(7).id().value(), 15);
    EXPECT_EQ(osi_gt_ptr->lane(7).classification().lane_pairing_size(), 1);
    EXPECT_EQ(osi_gt_ptr->lane(7).classification().lane_pairing(0).has_antecessor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(7).classification().lane_pairing(0).antecessor_lane_id().value(), 5);
    EXPECT_EQ(osi_gt_ptr->lane(7).classification().lane_pairing(0).has_successor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(7).classification().lane_pairing(0).successor_lane_id().value(), 27);

    EXPECT_EQ(osi_gt_ptr->lane(8).id().value(), 19);
    EXPECT_EQ(osi_gt_ptr->lane(8).classification().lane_pairing_size(), 1);
    EXPECT_EQ(osi_gt_ptr->lane(8).classification().lane_pairing(0).has_antecessor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(8).classification().lane_pairing(0).antecessor_lane_id().value(), 7);
    EXPECT_EQ(osi_gt_ptr->lane(8).classification().lane_pairing(0).has_successor_lane_id(), false);

    delete player;
}

// Checks roads being sorted by road ID
TEST(OSI, TestLanePairingJunctionUnorderedRoads)
{
    const char*     args[] = {"esmini",
                              "--osc",
                              "../../../EnvironmentSimulator/Unittest/xosc/junction_simple_unordered_road_elements.xosc",
                              "--headless",
                              "--osi_file"};
    int             argc   = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ScenarioEngine* se = player->scenarioEngine;
    ASSERT_EQ(se->entities_.object_.size(), 0);

    const osi3::GroundTruth* osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
    ASSERT_NE(osi_gt_ptr, nullptr);

    // check all lane pairs
    EXPECT_EQ(osi_gt_ptr->lane(0).id().value(), 9);
    EXPECT_EQ(osi_gt_ptr->lane(0).classification().lane_pairing_size(), 1);
    EXPECT_EQ(osi_gt_ptr->lane(0).classification().lane_pairing(0).has_antecessor_lane_id(), false);
    EXPECT_EQ(osi_gt_ptr->lane(0).classification().lane_pairing(0).has_successor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(0).classification().lane_pairing(0).successor_lane_id().value(), 2);

    EXPECT_EQ(osi_gt_ptr->lane(1).id().value(), 11);
    EXPECT_EQ(osi_gt_ptr->lane(1).classification().lane_pairing_size(), 2);
    EXPECT_EQ(osi_gt_ptr->lane(1).classification().lane_pairing(0).has_antecessor_lane_id(), false);
    EXPECT_EQ(osi_gt_ptr->lane(1).classification().lane_pairing(0).has_successor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(1).classification().lane_pairing(0).successor_lane_id().value(), 5);
    EXPECT_EQ(osi_gt_ptr->lane(1).classification().lane_pairing(1).has_antecessor_lane_id(), false);
    EXPECT_EQ(osi_gt_ptr->lane(1).classification().lane_pairing(1).has_successor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(1).classification().lane_pairing(1).successor_lane_id().value(), 18);

    EXPECT_EQ(osi_gt_ptr->lane(2).id().value(), 15);
    EXPECT_EQ(osi_gt_ptr->lane(2).classification().lane_pairing_size(), 1);
    EXPECT_EQ(osi_gt_ptr->lane(2).classification().lane_pairing(0).has_antecessor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(2).classification().lane_pairing(0).antecessor_lane_id().value(), 2);
    EXPECT_EQ(osi_gt_ptr->lane(2).classification().lane_pairing(0).has_successor_lane_id(), false);

    EXPECT_EQ(osi_gt_ptr->lane(3).id().value(), 2);
    EXPECT_EQ(osi_gt_ptr->lane(3).classification().lane_pairing_size(), 1);
    EXPECT_EQ(osi_gt_ptr->lane(3).classification().lane_pairing(0).has_antecessor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(3).classification().lane_pairing(0).antecessor_lane_id().value(), 9);
    EXPECT_EQ(osi_gt_ptr->lane(3).classification().lane_pairing(0).has_successor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(3).classification().lane_pairing(0).successor_lane_id().value(), 15);

    EXPECT_EQ(osi_gt_ptr->lane(4).id().value(), 5);
    EXPECT_EQ(osi_gt_ptr->lane(4).classification().lane_pairing_size(), 1);
    EXPECT_EQ(osi_gt_ptr->lane(4).classification().lane_pairing(0).has_antecessor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(4).classification().lane_pairing(0).antecessor_lane_id().value(), 11);
    EXPECT_EQ(osi_gt_ptr->lane(4).classification().lane_pairing(0).has_successor_lane_id(), false);

    EXPECT_EQ(osi_gt_ptr->lane(5).id().value(), 18);
    EXPECT_EQ(osi_gt_ptr->lane(5).classification().lane_pairing_size(), 1);
    EXPECT_EQ(osi_gt_ptr->lane(5).classification().lane_pairing(0).has_antecessor_lane_id(), true);
    EXPECT_EQ(osi_gt_ptr->lane(5).classification().lane_pairing(0).antecessor_lane_id().value(), 11);

    delete player;
}

#ifdef _USE_PROJ
TEST(OSI, TestGeoPositionSourceReference)
{
    const char* args[] =
        {"esmini", "--osc", "../../../EnvironmentSimulator/Unittest/xosc/geo_position_test.xosc", "--headless", "--osi_file", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    Object* geo_ego = player->scenarioEngine->entities_.object_[0];
    ASSERT_NE(geo_ego, nullptr);
    EXPECT_NEAR(geo_ego->pos_.GetX(), 1.004651, 1E-3);
    EXPECT_NEAR(geo_ego->pos_.GetY(), -3.750383, 1E-3);
    EXPECT_NEAR(geo_ego->pos_.GetH(), 1.404990, 1E-3);

    while (player->scenarioEngine->getSimulationTime() < 3.0 - SMALL_NUMBER)
    {
        player->Frame(0.1);
    }

    EXPECT_NEAR(geo_ego->pos_.GetX(), 5.956167, 1E-3);
    EXPECT_NEAR(geo_ego->pos_.GetY(), 25.838704, 1E-3);
    EXPECT_NEAR(geo_ego->pos_.GetH(), 1.404990, 1E-3);

    const osi3::GroundTruth* osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
    ASSERT_NE(osi_gt_ptr, nullptr);
    ASSERT_EQ(osi_gt_ptr->moving_object_size(), 1);

    bool found_geo_pos = false;
    for (int i = 0; i < osi_gt_ptr->moving_object(0).source_reference_size(); ++i)
    {
        for (int j = 0; j < osi_gt_ptr->moving_object(0).source_reference(i).identifier_size(); ++j)
        {
            if (osi_gt_ptr->moving_object(0).source_reference(i).identifier(j).find("geo_pos:") == 0)
            {
                found_geo_pos = true;
                break;
            }
        }
    }
    EXPECT_TRUE(found_geo_pos);

    delete player;
}
#endif

TEST(OSI, TestGeoOffset)
{
    const char* args[] =
        {"esmini", "--osc", "../../../EnvironmentSimulator/Unittest/xosc/geo_pos.xosc", "--headless", "--osi_file", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ScenarioEngine* se = player->scenarioEngine;
    ASSERT_EQ(se->entities_.object_.size(), 2);

    const osi3::GroundTruth* osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
    ASSERT_NE(osi_gt_ptr, nullptr);

    // verify that proj_string includes the offset values, and that the missing z value is omitted
    EXPECT_STREQ(osi_gt_ptr->proj_string().c_str(), "offset x=-1000 y=-500 z=0.0 hdg=0.959931");

    // verify correct location of some lane OSI points after offset transformation
    EXPECT_EQ(osi_gt_ptr->lane(1).id().value(), 4);
    EXPECT_EQ(osi_gt_ptr->lane(0).classification().centerline().size(), 3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(0).x(), -139.5333, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(0).y(), -23.0803, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(1).x(), -90.2929, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(1).y(), -14.3979, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(2).x(), -41.0525, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(2).y(), -5.7155, 1e-3);

    // check world position specified for car_offset
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().position().x(), -128.3065, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().position().y(), -21.1007, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(0).base().orientation().yaw(), 0.1745, 1e-3);

    delete player;
}

TEST(OSI, TestGeoOffsetIgnoreODROffset)
{
    const char*     args[] = {"esmini",
                              "--osc",
                              "../../../EnvironmentSimulator/Unittest/xosc/geo_pos.xosc",
                              "--headless",
                              "--osi_file",
                              "--disable_stdout",
                              "--ignore_odr_offset"};
    int             argc   = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ScenarioEngine* se = player->scenarioEngine;
    ASSERT_EQ(se->entities_.object_.size(), 2);

    const osi3::GroundTruth* osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
    ASSERT_NE(osi_gt_ptr, nullptr);

    // verify that proj_string includes the offset values, and that the missing z value is omitted
    EXPECT_STREQ(osi_gt_ptr->proj_string().c_str(), "offset x=-1000 y=-500 z=0.0 hdg=0.959931");

    // verify correct location of some lane OSI points after offset transformation
    EXPECT_EQ(osi_gt_ptr->lane(1).id().value(), 4);
    EXPECT_EQ(osi_gt_ptr->lane(0).classification().centerline().size(), 3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(0).x(), -139.5333, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(0).y(), -23.0803, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(1).x(), -90.2929, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(1).y(), -14.3979, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(2).x(), -41.0525, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->lane(0).classification().centerline(2).y(), -5.7155, 1e-3);

    // check world position specified for car_ignore_offset
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).base().position().x(), -128.3065, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).base().position().y(), -21.1007, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->moving_object(1).base().orientation().yaw(), 0.1745, 1e-3);

    delete player;
}

TEST(OSI, TestStationaryObjects)
{
    const char* args[] =
        {"esmini", "--osc", "../../../EnvironmentSimulator/Unittest/xosc/stationary_objects.xosc", "--headless", "--osi_file", "--disable_stdout"};
    int             argc   = sizeof(args) / sizeof(char*);
    ScenarioPlayer* player = new ScenarioPlayer(argc, const_cast<char**>(args));

    ASSERT_NE(player, nullptr);
    int retval = player->Init();
    ASSERT_EQ(retval, 0);

    ScenarioEngine* se = player->scenarioEngine;
    ASSERT_EQ(se->entities_.object_.size(), 2);

    const osi3::GroundTruth* osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
    ASSERT_NE(osi_gt_ptr, nullptr);

    ASSERT_EQ(osi_gt_ptr->stationary_object().size(), 9);

    // verify correct location of OpenDRIVE stationary object with polygon based on local corners
    EXPECT_EQ(osi_gt_ptr->stationary_object(0).id().value(), 5);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().dimension().length(), 25.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().dimension().width(), 10.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().dimension().height(), 2.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().position().x(), 20.9076, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().position().y(), 3.4454, 1e-3);
    // zOffset 3.0 + cornerLocal z -0.5 + height 2.0 / 2
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().position().z(), 3.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().orientation().yaw(), 0.7, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().orientation().roll(), 0.0, 1e-3);

    EXPECT_EQ(osi_gt_ptr->stationary_object(0).base().base_polygon_size(), 4);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon().at(0).x(), -2.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon().at(0).y(), 2.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon().at(1).x(), -2.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon().at(1).y(), -3.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon().at(2).x(), 8.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon().at(2).y(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon().at(3).x(), 5.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(0).base().base_polygon().at(3).y(), 2.0, 1e-3);

    // verify correct location of OpenDRIVE stationary object with polygon based on road corners
    EXPECT_EQ(osi_gt_ptr->stationary_object(1).id().value(), 6);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().dimension().length(), 25.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().dimension().width(), 10.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().dimension().height(), 2.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().position().x(), 20.9076, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().position().y(), 3.4454, 1e-3);
    // cornerRoad dz 0.5 (relative road reference line, i.e. zOffset not applied) + height 2.0 / 2
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().position().z(), 1.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().orientation().yaw(), 1.7, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().orientation().roll(), 0.0, 1e-3);

    EXPECT_EQ(osi_gt_ptr->stationary_object(1).base().base_polygon_size(), 4);
    // check reported local coordinates, basically:
    // final position relative object center, then counter rotated wrt sum of object and road rotation
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().base_polygon().at(0).x(), -3.2107, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().base_polygon().at(0).y(), -5.5399, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().base_polygon().at(1).x(), -2.4860, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().base_polygon().at(1).y(), -7.4040, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().base_polygon().at(2).x(), 0.3100, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().base_polygon().at(2).y(), -6.3169, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().base_polygon().at(3).x(), -0.4146, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(1).base().base_polygon().at(3).y(), -4.4528, 1e-3);

    // verify correct location of OpenDRIVE second stationary object
    EXPECT_EQ(osi_gt_ptr->stationary_object(2).id().value(), 7);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(2).base().dimension().length(), 4.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(2).base().dimension().width(), 4.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(2).base().dimension().height(), 10.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(2).base().position().x(), 38.4592, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(2).base().position().y(), 13.0339, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(2).base().position().z(), 4.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(2).base().orientation().yaw(), 1.28, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(2).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(2).base().orientation().roll(), 0.0, 1e-3);

    // verify correct location of OpenDRIVE sign pole object
    EXPECT_EQ(osi_gt_ptr->stationary_object(3).id().value(), 8);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(3).base().dimension().length(), 0.06, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(3).base().dimension().width(), 0.06, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(3).base().dimension().height(), 2.35, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(3).base().position().x(), 4.1482, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(3).base().position().y(), 2.8359, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(3).base().position().z(), 0.975, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(3).base().orientation().yaw(), 0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(3).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(3).base().orientation().roll(), 0.0, 1e-3);

    // verify correct parsing of OpenDRIVE parking space object
    EXPECT_EQ(osi_gt_ptr->stationary_object(4).id().value(), 9);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(4).base().dimension().length(), 5.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(4).base().dimension().width(), 3.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(4).base().dimension().height(), 2.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(4).base().position().x(), 8.3004, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(4).base().position().y(), -0.5931, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(4).base().position().z(), 1.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(4).base().orientation().yaw(), 0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(4).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(4).base().orientation().roll(), 0.0, 1e-3);
    ASSERT_EQ(osi_gt_ptr->stationary_object(4).source_reference().size(), 1);
    ASSERT_EQ(osi_gt_ptr->stationary_object(4).source_reference().Get(0).identifier().size(), 3);
    EXPECT_STREQ(osi_gt_ptr->stationary_object(4).source_reference().Get(0).identifier().Get(0).c_str(), "restrictions:5_kalle");

    // verify vertices of barrier outline objects
    EXPECT_EQ(osi_gt_ptr->stationary_object(5).id().value(), 10);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().dimension().length(), 10.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().dimension().width(), 0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().dimension().height(), 1.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().position().x(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().position().y(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().position().z(), 0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().orientation().yaw(), 0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().orientation().roll(), 0.0, 1e-3);
    EXPECT_EQ(osi_gt_ptr->stationary_object(5).base().base_polygon().size(), 8);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(0).x(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(0).y(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(1).x(), 3.83, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(1).y(), 0.76, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(2).x(), 7.07, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(2).y(), 2.93, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(3).x(), 9.24, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(3).y(), 6.17, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(4).x(), 10, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(4).y(), 10.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(5).x(), 9.24, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(5).y(), 6.17, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(6).x(), 7.07, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(6).y(), 2.93, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(7).x(), 3.83, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(5).base().base_polygon().at(7).y(), 0.76, 1e-3);
    ASSERT_EQ(osi_gt_ptr->stationary_object(5).source_reference().size(), 1);
    ASSERT_EQ(osi_gt_ptr->stationary_object(5).source_reference().Get(0).identifier().size(), 2);
    EXPECT_STREQ(osi_gt_ptr->stationary_object(5).source_reference().Get(0).identifier().Get(0).c_str(), "object_type:object");

    EXPECT_EQ(osi_gt_ptr->stationary_object(6).id().value(), 11);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().dimension().length(), 10.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().dimension().width(), 0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().dimension().height(), 1.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().position().x(), -0.0479, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().position().y(), 0.0877, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().position().z(), 0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().orientation().yaw(), 0.6, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().orientation().roll(), 0.0, 1e-3);
    EXPECT_EQ(osi_gt_ptr->stationary_object(6).base().base_polygon().size(), 5);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().base_polygon().at(0).x(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().base_polygon().at(0).y(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().base_polygon().at(1).x(), 3.83, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().base_polygon().at(1).y(), 0.76, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().base_polygon().at(2).x(), 7.07, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().base_polygon().at(2).y(), 2.93, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().base_polygon().at(3).x(), 9.24, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().base_polygon().at(3).y(), 6.17, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().base_polygon().at(4).x(), 10, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(6).base().base_polygon().at(4).y(), 10.0, 1e-3);
    ASSERT_EQ(osi_gt_ptr->stationary_object(6).source_reference().size(), 1);
    ASSERT_EQ(osi_gt_ptr->stationary_object(6).source_reference().Get(0).identifier().size(), 2);
    EXPECT_STREQ(osi_gt_ptr->stationary_object(6).source_reference().Get(0).identifier().Get(0).c_str(), "object_type:object");

    // verify correct location of first OSC box object
    EXPECT_EQ(osi_gt_ptr->stationary_object(7).id().value(), 12);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(7).base().dimension().length(), 2, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(7).base().dimension().width(), 1.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(7).base().dimension().height(), 2.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(7).base().position().x(), 10.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(7).base().position().y(), -5.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(7).base().position().z(), 1.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(7).base().orientation().yaw(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(7).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(7).base().orientation().roll(), 0.0, 1e-3);

    EXPECT_EQ(osi_gt_ptr->stationary_object(7).model_reference(), "");
    ASSERT_EQ(osi_gt_ptr->stationary_object(7).source_reference_size(), 1);
    ASSERT_EQ(osi_gt_ptr->stationary_object(7).source_reference(0).identifier_size(), 4);
    EXPECT_EQ(osi_gt_ptr->stationary_object(7).source_reference(0).identifier(0), "object_type:MiscObject");
    EXPECT_EQ(osi_gt_ptr->stationary_object(7).source_reference(0).identifier(1), "object_name:Box3");
    EXPECT_EQ(osi_gt_ptr->stationary_object(7).source_reference(0).identifier(2), "object_id:0");
    EXPECT_EQ(osi_gt_ptr->stationary_object(7).source_reference(0).identifier(3), "box_123XY");

    // verify correct location of second OSC box object
    ASSERT_EQ(osi_gt_ptr->stationary_object(8).id().value(), 13);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(8).base().dimension().length(), 1.2, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(8).base().dimension().width(), 0.8, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(8).base().dimension().height(), 0.5, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(8).base().position().x(), 8.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(8).base().position().y(), 2.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(8).base().position().z(), 0.25, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(8).base().orientation().yaw(), 0.9, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(8).base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->stationary_object(8).base().orientation().roll(), 0.0, 1e-3);

    EXPECT_EQ(osi_gt_ptr->stationary_object(8).model_reference(), "../models/box_cc_by.osgb");
    ASSERT_EQ(osi_gt_ptr->stationary_object(8).source_reference_size(), 1);
    EXPECT_EQ(osi_gt_ptr->stationary_object(8).source_reference(0).identifier_size(), 4);
    EXPECT_EQ(osi_gt_ptr->stationary_object(8).source_reference(0).identifier(0), "object_type:MiscObject");
    EXPECT_EQ(osi_gt_ptr->stationary_object(8).source_reference(0).identifier(1), "object_name:Box4");
    EXPECT_EQ(osi_gt_ptr->stationary_object(8).source_reference(0).identifier(2), "object_id:1");
    EXPECT_EQ(osi_gt_ptr->stationary_object(8).source_reference(0).identifier(3), "box_123XZ");

    // verify correct location of OpenDRIVE traffic sign
    ASSERT_EQ(osi_gt_ptr->traffic_sign(0).id().value(), 4);
    EXPECT_NEAR(osi_gt_ptr->traffic_sign(0).main_sign().base().dimension().length(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_sign(0).main_sign().base().dimension().width(), 0.6, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_sign(0).main_sign().base().dimension().height(), 0.6, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_sign(0).main_sign().base().position().x(), 4.1482, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_sign(0).main_sign().base().position().y(), 2.8359, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_sign(0).main_sign().base().position().z(), 2.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_sign(0).main_sign().base().orientation().yaw(), -2.6415, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_sign(0).main_sign().base().orientation().pitch(), 0.0, 1e-3);
    EXPECT_NEAR(osi_gt_ptr->traffic_sign(0).main_sign().base().orientation().roll(), 0.0, 1e-3);
    ASSERT_EQ(osi_gt_ptr->traffic_sign(0).source_reference_size(), 1);
    EXPECT_EQ(osi_gt_ptr->traffic_sign(0).source_reference(0).type(), "net.asam.opendrive");
    ASSERT_EQ(osi_gt_ptr->traffic_sign(0).source_reference(0).identifier_size(), 1);
    EXPECT_EQ(osi_gt_ptr->traffic_sign(0).source_reference(0).identifier(0), "traffic_sign_id:1");

    std::vector<const osi3::LaneBoundary*> barriers;
    std::set<uint64_t>                     ids;
    for (const auto& object : osi_gt_ptr->stationary_object())
    {
        ids.insert(object.id().value());
    }
    for (const auto& boundary : osi_gt_ptr->lane_boundary())
    {
        EXPECT_TRUE(ids.insert(boundary.id().value()).second);
        if (boundary.classification().type() == osi3::LaneBoundary_Classification_Type_TYPE_BARRIER)
        {
            barriers.push_back(&boundary);
        }
    }
    ASSERT_EQ(barriers.size(), 2u);
    for (size_t i = 0; i < barriers.size(); i++)
    {
        const auto& boundary = *barriers[i];
        ASSERT_EQ(boundary.source_reference_size(), 1);
        EXPECT_THAT(boundary.source_reference(0).identifier(), ::testing::Contains("object_id:" + std::to_string(11 + i)));
        ASSERT_EQ(boundary.boundary_line_size(), i == 0 ? 5 : 6);
        const auto& base = osi_gt_ptr->stationary_object(5 + static_cast<int>(i)).base();
        for (int j = 0; j < 5; j++)
        {
            const auto& point  = boundary.boundary_line(j);
            const auto& vertex = base.base_polygon(j);
            EXPECT_NEAR(point.position().x(),
                        base.position().x() + vertex.x() * cos(base.orientation().yaw()) - vertex.y() * sin(base.orientation().yaw()),
                        1e-9);
            EXPECT_NEAR(point.position().y(),
                        base.position().y() + vertex.x() * sin(base.orientation().yaw()) + vertex.y() * cos(base.orientation().yaw()),
                        1e-9);
            EXPECT_DOUBLE_EQ(point.position().z(), 0.0);
            EXPECT_DOUBLE_EQ(point.height(), 1.0);
            EXPECT_DOUBLE_EQ(point.width(), 0.5);
        }
        if (i == 1)
        {
            EXPECT_DOUBLE_EQ(boundary.boundary_line(5).position().x(), boundary.boundary_line(0).position().x());
            EXPECT_DOUBLE_EQ(boundary.boundary_line(5).position().y(), boundary.boundary_line(0).position().y());
        }
    }

    delete player;
}

TEST(OSI, TestRepeatedSideMarkings)
{
    ScenarioEngine engine("../../../EnvironmentSimulator/Unittest/xosc/stationary_objects.xosc");
    ASSERT_TRUE(Position::LoadOpenDriveFromXMLString(R"(
        <OpenDRIVE>
            <header revMajor="1" revMinor="6"/>
            <road id="1" length="30" junction="-1">
                <planView><geometry s="0" x="0" y="0" hdg="0" length="30"><line/></geometry></planView>
                <lanes><laneSection s="0"><center><lane id="0" type="none" level="false"/></center></laneSection></lanes>
                <objects>
                    <object id="1" type="parkingSpace" s="10" t="2" length="4" width="2" height="1">
                        <repeat s="10" length="5" distance="5" tStart="2" tEnd="2" zOffsetStart="0.25" zOffsetEnd="0.25"/>
                        <markings>
                            <marking side="front" width="0.1" zOffset="0.01"/>
                            <marking side="rear" width="0.1" zOffset="0.01"/>
                            <marking side="left" width="0.1" zOffset="0.01"/>
                            <marking side="right" width="0.1" zOffset="0.01"/>
                        </markings>
                    </object>
                </objects>
            </road>
        </OpenDRIVE>)"));
    OSIReporter reporter(&engine);
    ASSERT_EQ(reporter.UpdateOSIGroundTruth({}), 0);
    const auto* gt = reinterpret_cast<const osi3::GroundTruth*>(reporter.GetOSIGroundTruthRaw());
    ASSERT_NE(gt, nullptr);
    ASSERT_EQ(gt->road_marking_size(), 8);
    const double u[4][2] = {{2, 2}, {-2, -2}, {2, -2}, {2, -2}};
    const double v[4][2] = {{1, -1}, {1, -1}, {1, 1}, {-1, -1}};
    for (int i = 0; i < 8; i++)
    {
        const auto& base = gt->road_marking(i).base();
        ASSERT_EQ(base.base_polygon_size(), 2);
        EXPECT_NEAR(base.position().z(), 0.26, 1e-9);
        for (int j = 0; j < 2; j++)
        {
            EXPECT_NEAR(base.position().x() + base.base_polygon(j).x(), 10.0 + 5.0 * (i / 4) + u[i % 4][j], 1e-9);
            EXPECT_NEAR(base.position().y() + base.base_polygon(j).y(), 2.0 + v[i % 4][j], 1e-9);
        }
    }
}

TEST(OSI, TestRepeatedOutlineMarkings)
{
    ScenarioEngine     engine("../../../EnvironmentSimulator/Unittest/xosc/stationary_objects.xosc");
    pugi::xml_document doc;
    ASSERT_TRUE(doc.load_file("../../../EnvironmentSimulator/Unittest/xodr/road_object_zero_gap_repeat.xodr"));
    auto objects = doc.child("OpenDRIVE").child("road").child("objects");
    for (const char* id : {"1", "2"})
    {
        auto object                         = objects.find_child_by_attribute("object", "id", id);
        auto marking                        = object.append_child("markings").append_child("marking");
        marking.append_attribute("width")   = 0.1;
        marking.append_attribute("zOffset") = 0.01;
        for (int corner_id : {0, 999, 1})
        {
            marking.append_child("cornerReference").append_attribute("id") = corner_id;
        }
    }
    std::ostringstream xml;
    doc.save(xml);
    ASSERT_TRUE(Position::LoadOpenDriveFromXMLString(xml.str().c_str()));
    OSIReporter reporter(&engine);
    ASSERT_EQ(reporter.UpdateOSIGroundTruth({}), 0);
    const auto* gt = reinterpret_cast<const osi3::GroundTruth*>(reporter.GetOSIGroundTruthRaw());
    ASSERT_NE(gt, nullptr);
    ASSERT_EQ(gt->road_marking_size(), 7);
    const double offsets[] = {0.0, 4.0, 9.6};
    for (int i = 0; i < 7; i++)
    {
        const bool   local  = i >= 4;
        const double offset = local ? offsets[i - 4] : 4.0 * i;
        const double scale  = local ? 1.0 + offset / 10.0 : 1.0;
        const auto&  base   = gt->road_marking(i).base();
        ASSERT_EQ(base.base_polygon_size(), 2);
        for (int j = 0; j < 2; j++)
        {
            const double x = 1.0 + offset + 4.0 * scale * j;
            const double y = local ? 3.0 - 0.5 * scale : 0.0;
            EXPECT_NEAR(base.position().x() + base.base_polygon(j).x(), x, 1e-9);
            EXPECT_NEAR(base.position().y() + base.base_polygon(j).y(), y, 1e-9);
        }
        const double expected_z = local ? 0.1 * (1.0 + offset) + 0.25 + 0.5 + 0.01 : 0.1 * (3.0 + offset) + 0.01;
        EXPECT_NEAR(base.position().z(), expected_z, 1e-9);
    }
}

TEST(OSI, TestRailingLaneBoundaries)
{
    ScenarioEngine engine("../../../EnvironmentSimulator/Unittest/xosc/stationary_objects.xosc");
    ASSERT_TRUE(Position::LoadOpenDriveFromXMLString(R"(
        <OpenDRIVE>
            <header revMajor="1" revMinor="6"/>
            <road id="1" length="100" junction="-1">
                <planView><geometry s="0" x="0" y="0" hdg="0" length="100"><line/></geometry></planView>
                <elevationProfile><elevation s="0" a="0" b="0.1" c="0" d="0"/></elevationProfile>
                <lanes><laneSection s="0">
                    <center><lane id="0" type="none" level="false"/></center>
                    <right><lane id="-1" type="driving" level="false"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane></right>
                </laneSection></lanes>
                <objects>
                    <object id="1" type="railing" s="0" t="0" zOffset="0" orientation="none">
                        <repeat s="0" length="20" distance="0" tStart="4" tEnd="4"
                            widthStart="0.2" widthEnd="0.4" heightStart="0.5" heightEnd="1"
                            zOffsetStart="0.3" zOffsetEnd="0.5"/>
                    </object>
                    <object id="2" type="railing" s="20" t="0" zOffset="0.3" orientation="none"
                        length="2" width="0.4" height="0.8" hdg="1.5707963267948966">
                        <repeat s="20" length="10" distance="5" tStart="-4" tEnd="-4"
                            widthStart="0.4" widthEnd="0.4" heightStart="0.8" heightEnd="0.8"
                            zOffsetStart="0.3" zOffsetEnd="0.3"/>
                    </object>
                    <object id="3" type="barrier" s="40" t="4" zOffset="0" orientation="none" width="0.2">
                        <outlines>
                            <outline id="0" closed="false">
                                <cornerLocal id="0" u="0" v="0" z="0" height="1"/>
                                <cornerLocal id="1" u="2" v="0" z="0.2" height="2"/>
                            </outline>
                            <outline id="1" closed="false">
                                <cornerLocal id="2" u="10" v="0" z="0" height="1"/>
                                <cornerLocal id="3" u="12" v="0" z="0" height="1"/>
                            </outline>
                        </outlines>
                    </object>
                    <object id="4" type="barrier" s="60" t="4" zOffset="0" orientation="none"/>
                    <object id="5" type="pole" s="65" t="4" zOffset="0" orientation="none" length="1" width="1" height="2"/>
                </objects>
            </road>
        </OpenDRIVE>)"));
    OSIReporter reporter(&engine);
    ASSERT_EQ(reporter.UpdateOSIGroundTruth({}), 0);
    const auto* gt = reinterpret_cast<const osi3::GroundTruth*>(reporter.GetOSIGroundTruthRaw());
    ASSERT_NE(gt, nullptr);
    std::set<uint64_t>                     ids;
    std::vector<const osi3::LaneBoundary*> barriers;
    for (const auto& object : gt->stationary_object())
    {
        EXPECT_TRUE(ids.insert(object.id().value()).second);
        if (object.source_reference(0).identifier(1) == "object_id:1" || object.source_reference(0).identifier(1) == "object_id:2")
        {
            EXPECT_EQ(object.classification().type(), osi3::StationaryObject_Classification_Type_TYPE_BARRIER);
        }
    }
    for (const auto& lane : gt->lane())
    {
        EXPECT_TRUE(ids.insert(lane.id().value()).second);
    }
    for (const auto& boundary : gt->lane_boundary())
    {
        EXPECT_TRUE(ids.insert(boundary.id().value()).second);
        if (boundary.classification().type() == osi3::LaneBoundary_Classification_Type_TYPE_BARRIER ||
            boundary.classification().type() == osi3::LaneBoundary_Classification_Type_TYPE_GUARD_RAIL)
        {
            barriers.push_back(&boundary);
        }
    }
    ASSERT_EQ(barriers.size(), 6u);
    const auto& continuous = *barriers.front();
    EXPECT_EQ(continuous.classification().type(), osi3::LaneBoundary_Classification_Type_TYPE_GUARD_RAIL);
    EXPECT_THAT(continuous.source_reference(0).identifier(), ::testing::Contains("object_id:1"));
    ASSERT_EQ(continuous.boundary_line_size(), 3);
    for (int i = 0; i < 3; i++)
    {
        const auto& point = continuous.boundary_line(i);
        EXPECT_NEAR(point.position().x(), 10.0 * i, 1e-9);
        EXPECT_NEAR(point.position().y(), 4.0, 1e-9);
        EXPECT_NEAR(point.position().z(), 0.3 + 1.1 * i, 1e-9);
        EXPECT_NEAR(point.width(), 0.2 + 0.1 * i, 1e-9);
        EXPECT_NEAR(point.height(), 0.5 + 0.25 * i, 1e-9);
    }
    for (unsigned int i = 0; i < 3; i++)
    {
        const auto& boundary = *barriers[1 + i];
        EXPECT_EQ(boundary.classification().type(), osi3::LaneBoundary_Classification_Type_TYPE_GUARD_RAIL);
        EXPECT_THAT(boundary.source_reference(0).identifier(), ::testing::Contains("object_id:2"));
        ASSERT_EQ(boundary.boundary_line_size(), 2);
        for (int j = 0; j < 2; j++)
        {
            const auto& point = boundary.boundary_line(j);
            EXPECT_NEAR(point.position().x(), 20.0 + 5.0 * i, 1e-9);
            EXPECT_NEAR(point.position().y(), -4.0 + (2.0 * j - 1.0), 1e-9);
            EXPECT_NEAR(point.position().z(), 2.3 + 0.5 * i, 1e-9);
            EXPECT_NEAR(point.width(), 0.4, 1e-9);
            EXPECT_NEAR(point.height(), 0.8, 1e-9);
        }
    }
    for (unsigned int i = 0; i < 2; i++)
    {
        const auto& boundary = *barriers[4 + i];
        EXPECT_EQ(boundary.classification().type(), osi3::LaneBoundary_Classification_Type_TYPE_BARRIER);
        EXPECT_THAT(boundary.source_reference(0).identifier(), ::testing::Contains("object_id:3"));
        ASSERT_EQ(boundary.boundary_line_size(), 2);
        EXPECT_NEAR(boundary.boundary_line(0).position().x(), 40.0 + 10.0 * i, 1e-9);
        EXPECT_NEAR(boundary.boundary_line(1).position().x(), 42.0 + 10.0 * i, 1e-9);
    }
    EXPECT_NEAR(barriers[4]->boundary_line(1).position().z(), 4.2, 1e-9);
    EXPECT_DOUBLE_EQ(barriers[4]->boundary_line(1).height(), 2.0);
}

TEST(OSI, GuardRailBarrierLaneBoundaryClassification)
{
    ScenarioEngine engine("../../../EnvironmentSimulator/Unittest/xosc/stationary_objects.xosc");
    ASSERT_TRUE(Position::LoadOpenDriveFromXMLString(R"(
        <OpenDRIVE>
            <header revMajor="1" revMinor="8"/>
            <road id="1" length="30" junction="-1">
                <planView><geometry s="0" x="0" y="0" hdg="0" length="30"><line/></geometry></planView>
                <lanes><laneSection s="0"><center><lane id="0" type="none" level="false"/></center></laneSection></lanes>
                <objects>
                    <object id="1" type="barrier" subtype="guardRail" s="2" t="2" length="2" width="0.5" height="1"/>
                    <object id="2" type="barrier" subtype="concrete" s="6" t="2" length="2" width="0.5" height="1"/>
                    <object id="3" type="barrier" s="10" t="2" length="2" width="0.5" height="1"/>
                    <object id="4" type="railing" s="14" t="2" length="2" width="0.5" height="1"/>
                    <object id="5" type="pole" subtype="guardRail" s="18" t="2" length="2" width="0.5" height="1"/>
                </objects>
            </road>
        </OpenDRIVE>)"));
    OSIReporter reporter(&engine);
    ASSERT_EQ(reporter.UpdateOSIGroundTruth({}), 0);
    const auto* gt = reinterpret_cast<const osi3::GroundTruth*>(reporter.GetOSIGroundTruthRaw());
    ASSERT_NE(gt, nullptr);
    std::set<std::string> object_ids;
    for (const auto& boundary : gt->lane_boundary())
    {
        if (boundary.source_reference_size() == 0 || boundary.source_reference(0).identifier_size() < 2 ||
            boundary.source_reference(0).identifier(0) != "object_type:object")
        {
            continue;
        }
        const auto& id = boundary.source_reference(0).identifier(1);
        EXPECT_TRUE(object_ids.insert(id).second);
        if (id == "object_id:1" || id == "object_id:4")
        {
            EXPECT_EQ(boundary.classification().type(), osi3::LaneBoundary_Classification_Type_TYPE_GUARD_RAIL);
        }
        else
        {
            EXPECT_TRUE(id == "object_id:2" || id == "object_id:3");
            EXPECT_EQ(boundary.classification().type(), osi3::LaneBoundary_Classification_Type_TYPE_BARRIER);
        }
    }
    EXPECT_EQ(object_ids, (std::set<std::string>{"object_id:1", "object_id:2", "object_id:3", "object_id:4"}));
}

TEST(OSI, PerpendicularRailingLaneBoundaryOnSlope)
{
    ScenarioEngine engine("../../../EnvironmentSimulator/Unittest/xosc/stationary_objects.xosc");
    ASSERT_TRUE(Position::LoadOpenDriveFromXMLString(R"(
        <OpenDRIVE>
            <header revMajor="1" revMinor="7"/>
            <road id="1" length="30" junction="-1">
                <planView><geometry s="0" x="0" y="0" hdg="0" length="30"><line/></geometry></planView>
                <elevationProfile><elevation s="0" a="0" b="0.1" c="0" d="0"/></elevationProfile>
                <lanes><laneSection s="0"><center><lane id="0" type="none" level="false"/></center></laneSection></lanes>
                <objects>
                    <object id="1" type="railing" s="20" t="0" zOffset="0.3" length="2" width="0.4" height="0.8" perpToRoad="true">
                        <repeat s="20" length="5" distance="5" tStart="0" tEnd="0" zOffsetStart="0.3" zOffsetEnd="0.3"/>
                    </object>
                </objects>
            </road>
        </OpenDRIVE>)"));
    OSIReporter reporter(&engine);
    ASSERT_EQ(reporter.UpdateOSIGroundTruth({}), 0);
    const auto* gt = reinterpret_cast<const osi3::GroundTruth*>(reporter.GetOSIGroundTruthRaw());
    ASSERT_NE(gt, nullptr);
    int count = 0;
    for (const auto& boundary : gt->lane_boundary())
    {
        if (boundary.classification().type() != osi3::LaneBoundary_Classification_Type_TYPE_GUARD_RAIL)
        {
            continue;
        }
        ASSERT_EQ(boundary.boundary_line_size(), 2);
        for (int j = 0; j < 2; j++)
        {
            const double sign  = 2.0 * j - 1.0;
            const auto&  point = boundary.boundary_line(j);
            EXPECT_NEAR(point.position().x(), 20.0 + 5.0 * count + sign / sqrt(1.01), 1e-9);
            EXPECT_NEAR(point.position().y(), 0.0, 1e-9);
            EXPECT_NEAR(point.position().z(), 2.3 + 0.5 * count + sign * 0.1 / sqrt(1.01), 1e-9);
        }
        count++;
    }
    EXPECT_EQ(count, 2);
}

TEST(OSI, PerpendicularOutlinePolygon)
{
    ScenarioEngine engine("../../../EnvironmentSimulator/Unittest/xosc/stationary_objects.xosc");
    ASSERT_TRUE(Position::LoadOpenDrive("../../../EnvironmentSimulator/Unittest/xodr/road_object_perpendicular_outlines.xodr"));
    Road* road = Position::GetOpenDrive()->GetRoadById(1);
    ASSERT_NE(road, nullptr);
    OSIReporter reporter(&engine);
    ASSERT_EQ(reporter.UpdateOSIGroundTruth({}), 0);
    const auto* gt = reinterpret_cast<const osi3::GroundTruth*>(reporter.GetOSIGroundTruthRaw());
    ASSERT_NE(gt, nullptr);
    int index = 0;
    for (unsigned int i = 0; i < 2; i++)
    {
        const auto instances = road->GetRoadObject(i)->GetRepeatInstances(road);
        for (const auto& ri : instances)
        {
            const auto& base = gt->stationary_object(index++).base();
            ASSERT_GE(base.base_polygon_size(), 1);
            ASSERT_FALSE(ri.outline_corners.empty());
            const auto& corner = ri.outline_corners[0][0];
            double      h, p, r, m[3][3];
            R0R12EulerAngles(base.orientation().yaw(), base.orientation().pitch(), base.orientation().roll(), 0, 0, 0, h, p, r, m);
            const double u = base.base_polygon(0).x(), v = base.base_polygon(0).y();
            const double height = base.dimension().height() / 2.0;
            const double x      = base.position().x() + m[0][0] * u + m[0][1] * v - m[0][2] * height;
            const double y      = base.position().y() + m[1][0] * u + m[1][1] * v - m[1][2] * height;
            const double z      = base.position().z() + m[2][0] * u + m[2][1] * v - m[2][2] * height;
            EXPECT_NEAR(x, ri.x + cos(ri.h) * corner.x - sin(ri.h) * corner.y, 1e-8);
            EXPECT_NEAR(y, ri.y + sin(ri.h) * corner.x + cos(ri.h) * corner.y, 1e-8);
            EXPECT_NEAR(z, corner.z, 1e-8);
            EXPECT_NEAR(m[0][2], corner.nx, 1e-8);
            EXPECT_NEAR(m[1][2], corner.ny, 1e-8);
            EXPECT_NEAR(m[2][2], corner.nz, 1e-8);
            const double local_z = i == 0 ? 0.25 : 0.0;
            EXPECT_NEAR(x, ri.x - m[0][0] - m[0][1] + local_z * m[0][2], 1e-8);
            EXPECT_NEAR(y, ri.y - m[1][0] - m[1][1] + local_z * m[1][2], 1e-8);
            EXPECT_NEAR(z, ri.z - m[2][0] - m[2][1] + local_z * m[2][2], 1e-8);
        }
    }
    ASSERT_GT(gt->stationary_object_size(), index);
    for (; index < gt->stationary_object_size(); index++)
    {
        const auto& base = gt->stationary_object(index).base();
        EXPECT_GT(fabs(base.orientation().pitch()), 0.1);
        EXPECT_GT(fabs(base.orientation().roll()), 0.1);
        EXPECT_GE(base.base_polygon_size(), 4);
    }
}

TEST(OSI, RoadObjectOrientationAndBoxCenter)
{
    ScenarioEngine engine("../../../EnvironmentSimulator/Unittest/xosc/stationary_objects.xosc");
    ASSERT_TRUE(Position::LoadOpenDrive("../../../EnvironmentSimulator/Unittest/xodr/road_object_orientation.xodr"));
    Road* road = Position::GetOpenDrive()->GetRoadById(1);
    ASSERT_NE(road, nullptr);
    OSIReporter reporter(&engine);
    ASSERT_EQ(reporter.UpdateOSIGroundTruth({}), 0);
    const auto* gt = reinterpret_cast<const osi3::GroundTruth*>(reporter.GetOSIGroundTruthRaw());
    ASSERT_NE(gt, nullptr);
    ASSERT_EQ(gt->stationary_object_size(), 5);
    int index = 0;
    for (unsigned int i = 0; i < 4; i++)
    {
        const auto instances = road->GetRoadObject(i)->GetRepeatInstances(road);
        for (const auto& ri : instances)
        {
            const auto& base = gt->stationary_object(index++).base();
            EXPECT_NEAR(GetAngleDifference(base.orientation().yaw(), ri.h), 0.0, 1e-9);
            EXPECT_NEAR(GetAngleDifference(base.orientation().pitch(), ri.p), 0.0, 1e-9);
            EXPECT_NEAR(GetAngleDifference(base.orientation().roll(), ri.r), 0.0, 1e-9);
            EXPECT_NEAR(base.position().x(), ri.x + 2.0 * (cos(ri.h) * sin(ri.p) * cos(ri.r) + sin(ri.h) * sin(ri.r)), 1e-9);
            EXPECT_NEAR(base.position().y(), ri.y + 2.0 * (sin(ri.h) * sin(ri.p) * cos(ri.r) - cos(ri.h) * sin(ri.r)), 1e-9);
            EXPECT_NEAR(base.position().z(), ri.z + 2.0 * cos(ri.p) * cos(ri.r), 1e-9);
        }
    }
}

TEST(OSI, TestStandaloneAndCachedObjectLaneBoundaries)
{
    ScenarioEngine engine("../../../EnvironmentSimulator/Unittest/xosc/stationary_objects.xosc");
    ASSERT_TRUE(Position::LoadOpenDriveFromXMLString(R"(
        <OpenDRIVE>
            <header revMajor="1" revMinor="6"/>
            <road id="1" length="30" junction="-1">
                <planView><geometry s="0" x="0" y="0" hdg="0" length="30"><line/></geometry></planView>
                <lanes><laneSection s="0"><center><lane id="0" type="none" level="false"/></center></laneSection></lanes>
                <objects>
                    <object id="1" type="barrier" s="10" t="2" length="4" width="0.5" height="1"/>
                </objects>
            </road>
        </OpenDRIVE>)"));
    OSIReporter reporter(&engine);
    ASSERT_EQ(reporter.UpdateOSILaneBoundary(), 0);
    ASSERT_EQ(reporter.UpdateOSIGroundTruth({}), 0);
    const auto* gt = reinterpret_cast<const osi3::GroundTruth*>(reporter.GetOSIGroundTruthRaw());
    ASSERT_NE(gt, nullptr);
    std::vector<osi3::LaneBoundary> barriers;
    const auto&                     boundaries = gt->lane_boundary();
    std::copy_if(boundaries.begin(),
                 boundaries.end(),
                 std::back_inserter(barriers),
                 [](const auto& boundary) { return boundary.classification().type() == osi3::LaneBoundary_Classification_Type_TYPE_BARRIER; });
    ASSERT_EQ(barriers.size(), 2u);
    barriers[0].clear_id();
    barriers[1].clear_id();
    EXPECT_EQ(barriers[0].SerializeAsString(), barriers[1].SerializeAsString());
}

TEST(OSI, TestRepeatedClosedOutlineReferenceBoundary)
{
    ScenarioEngine engine("../../../EnvironmentSimulator/Unittest/xosc/stationary_objects.xosc");
    for (const char* type : {"railing", "barrier"})
    {
        for (int distance : {0, 5, 20})
        {
            SCOPED_TRACE(::testing::Message() << type << ", distance " << distance);
            pugi::xml_document doc;
            ASSERT_TRUE(doc.load_file("../../../EnvironmentSimulator/Unittest/xodr/road_object_zero_gap_repeat.xodr"));
            auto road_node = doc.child("OpenDRIVE").child("road");
            auto geometry  = road_node.child("planView").child("geometry");
            geometry.remove_child("line");
            geometry.append_child("arc").append_attribute("curvature") = 0.025;
            auto object_node                                           = road_node.child("objects").find_child_by_attribute("object", "id", "2");
            object_node.attribute("type")                              = type;
            object_node.child("repeat").attribute("distance")          = distance;
            object_node.child("repeat").attribute("tEnd")              = 5.0;
            std::ostringstream xml;
            doc.save(xml);
            ASSERT_TRUE(Position::LoadOpenDriveFromXMLString(xml.str().c_str()));
            Road* road = Position::GetOpenDrive()->GetRoadById(1);
            ASSERT_NE(road, nullptr);
            RMObject* object = road->GetRoadObject(1);
            ASSERT_NE(object, nullptr);
            const auto instances = object->GetRepeatInstances(road);
            ASSERT_EQ(instances.size(), distance == 20 ? 1u : 3u);

            OSIReporter reporter(&engine);
            ASSERT_EQ(reporter.UpdateOSIGroundTruth({}), 0);
            const auto* gt = reinterpret_cast<const osi3::GroundTruth*>(reporter.GetOSIGroundTruthRaw());
            ASSERT_NE(gt, nullptr);
            std::vector<const osi3::LaneBoundary*> boundaries;
            for (const auto& boundary : gt->lane_boundary())
            {
                if (boundary.source_reference_size() > 0 && boundary.source_reference(0).identifier_size() > 1 &&
                    boundary.source_reference(0).identifier(0) == "object_type:object" && boundary.source_reference(0).identifier(1) == "object_id:2")
                {
                    boundaries.push_back(&boundary);
                }
            }
            if (instances.size() == 1)
            {
                EXPECT_TRUE(boundaries.empty());
                continue;
            }
            ASSERT_EQ(boundaries.size(), 1u);
            const auto& boundary = *boundaries.front();
            EXPECT_EQ(boundary.classification().type(),
                      std::string(type) == "railing" ? osi3::LaneBoundary_Classification_Type_TYPE_GUARD_RAIL
                                                     : osi3::LaneBoundary_Classification_Type_TYPE_BARRIER);
            ASSERT_EQ(boundary.boundary_line_size(), static_cast<int>(instances.size()));
            EXPECT_EQ(boundary.source_reference(0).type(), "net.asam.opendrive");
            for (size_t i = 0; i < instances.size(); i++)
            {
                const auto& point = boundary.boundary_line(static_cast<int>(i));
                const auto& ri    = instances[i];
                EXPECT_NEAR(point.position().x(), ri.x, 1e-9);
                EXPECT_NEAR(point.position().y(), ri.y, 1e-9);
                EXPECT_NEAR(point.position().z(), ri.z, 1e-9);
                EXPECT_NEAR(point.width(), ri.inst_wid, 1e-9);
                EXPECT_NEAR(point.height(), ri.inst_hgt, 1e-9);
            }
        }
    }
}

class OSITunnelTestFixture : public ::testing::Test
{
protected:
    OSITunnelTestFixture()
    {
        int argc = sizeof(args) / sizeof(char*);
        player   = new ScenarioPlayer(argc, const_cast<char**>(args));
    }

    ~OSITunnelTestFixture()
    {
        delete player;
    }

    void SetUp() override
    {
        ASSERT_NE(player, nullptr);
        int retval = player->Init();
        ASSERT_EQ(retval, 0);
        ASSERT_EQ(player->scenarioEngine->entities_.object_.size(), 5);

        osi_gt_ptr = reinterpret_cast<const osi3::GroundTruth*>(player->osiReporter->GetOSIGroundTruthRaw());
        ASSERT_NE(osi_gt_ptr, nullptr);
    }

    const char*              args[6]    = {"esmini", "--osc", "../../../resources/xosc/tunnels.xosc", "--headless", "--osi_file", "--disable_stdout"};
    ScenarioPlayer*          player     = nullptr;
    const osi3::GroundTruth* osi_gt_ptr = nullptr;
};

TEST_F(OSITunnelTestFixture, TestOSIBrokenRoadmarkCurve)
{
    // verify that only endpoints of individual roadmarks are reported on OSI
    // in curves roadmanager splits long lines into segments for smooth visualization
    // but OSI only reports the endpoints of the segments
    EXPECT_EQ(osi_gt_ptr->lane_boundary_size(), 29);
    const osi3::LaneBoundary* lane_boundary = &osi_gt_ptr->lane_boundary().Get(5);

    EXPECT_EQ(lane_boundary->classification().type(), osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_DASHED_LINE);
    EXPECT_EQ(lane_boundary->id().value(), 10);
    EXPECT_EQ(lane_boundary->boundary_line_size(), 14);

    EXPECT_NEAR(lane_boundary->boundary_line(0).position().x(), 129.8113, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(0).position().y(), 46.9211, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(1).position().x(), 131.0200, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(1).position().y(), 50.7710, 1e-3);

    EXPECT_NEAR(lane_boundary->boundary_line(8).position().x(), 148.5629, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(8).position().y(), 89.3095, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(9).position().x(), 151.1818, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(9).position().y(), 92.0060, 1e-3);
}

TEST_F(OSITunnelTestFixture, TestOSITunnelBoundary)
{
    // verify existence and position of boundaries of all four tunnels
    const osi3::LaneBoundary* lane_boundary = &osi_gt_ptr->lane_boundary().Get(19);
    EXPECT_EQ(lane_boundary->id().value(), 1);
    EXPECT_EQ(lane_boundary->classification().type(), osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_STRUCTURE);
    EXPECT_EQ(lane_boundary->boundary_line_size(), 22);

    // check lane width taken into consideration
    EXPECT_NEAR(lane_boundary->boundary_line(0).position().x(), 30.0000, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(0).position().y(), -8.0000, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(11).position().x(), 141.6413, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(11).position().y(), 58.4883, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(21).position().x(), 223.3542, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(21).position().y(), 98.5036, 1e-3);

    // check small tunnel
    lane_boundary = &osi_gt_ptr->lane_boundary().Get(21);
    EXPECT_EQ(lane_boundary->id().value(), 2);
    EXPECT_EQ(lane_boundary->classification().type(), osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_STRUCTURE);
    EXPECT_EQ(lane_boundary->boundary_line_size(), 2);

    EXPECT_NEAR(lane_boundary->boundary_line(0).position().x(), 284.7489, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(0).position().y(), 99.6338, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(1).position().x(), 293.6830, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(1).position().y(), 101.1629, 1e-3);

    // check tunnel with generate3DModel=false
    // first point on right side
    lane_boundary = &osi_gt_ptr->lane_boundary().Get(23);
    EXPECT_EQ(lane_boundary->id().value(), 3);
    EXPECT_EQ(lane_boundary->classification().type(), osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_STRUCTURE);
    EXPECT_EQ(lane_boundary->boundary_line_size(), 14);

    EXPECT_NEAR(lane_boundary->boundary_line(0).position().x(), 340.4665, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(0).position().y(), 139.0141, 1e-3);

    // last point on left side
    lane_boundary = &osi_gt_ptr->lane_boundary().Get(24);
    EXPECT_EQ(lane_boundary->id().value(), 3);
    EXPECT_EQ(lane_boundary->classification().type(), osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_STRUCTURE);
    EXPECT_EQ(lane_boundary->boundary_line_size(), 14);

    EXPECT_NEAR(lane_boundary->boundary_line(13).position().x(), 436.7085, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(13).position().y(), 228.0072, 1e-3);

    // check tunnel on separate road
    lane_boundary = &osi_gt_ptr->lane_boundary().Get(25);
    EXPECT_EQ(lane_boundary->id().value(), 4);
    EXPECT_EQ(lane_boundary->classification().type(), osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_STRUCTURE);
    EXPECT_EQ(lane_boundary->boundary_line_size(), 23);

    EXPECT_NEAR(lane_boundary->boundary_line(9).position().x(), 450.0634, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(9).position().y(), -18.2864, 1e-3);
    EXPECT_NEAR(lane_boundary->boundary_line(9).position().z(), 18.7850, 1e-3);

    // verify same nr points on left side
    lane_boundary = &osi_gt_ptr->lane_boundary().Get(26);
    EXPECT_EQ(lane_boundary->id().value(), 4);
    EXPECT_EQ(lane_boundary->classification().type(), osi3::LaneBoundary_Classification_Type::LaneBoundary_Classification_Type_TYPE_STRUCTURE);
    EXPECT_EQ(lane_boundary->boundary_line_size(), 23);
}

TEST_F(OSITunnelTestFixture, TestOSITunnelSegments)
{
    const auto&        objects = osi_gt_ptr->stationary_object();
    std::set<uint64_t> ids;
    for (const auto& object : objects)
    {
        EXPECT_TRUE(ids.insert(object.id().value()).second);
    }

    unsigned int component_count = 0;
    for (auto road_id : {1u, 2u})
    {
        Road* road = Position::GetOpenDrive()->GetRoadById(road_id);
        ASSERT_NE(road, nullptr);
        for (unsigned int i = 0; i < road->GetNumberOfObjects(); i++)
        {
            RMObject* object = road->GetRoadObject(i);
            if (object->GetTunnelComponentType() == RMObject::TunnelComponentType::NO_TUNNEL)
            {
                continue;
            }
            component_count++;
            SCOPED_TRACE(::testing::Message() << "road " << road_id << ", tunnel " << object->GetId() << ", component " << i);
            EXPECT_NE(object->GetId(), 3u);  // generate3DModel=false
            ASSERT_EQ(object->GetNumberOfOutlines(), 1u);
            const auto instances = object->GetRepeatInstances(road);
            ASSERT_EQ(instances.size(), 1u);
            ASSERT_EQ(instances[0].outline_corners.size(), 1u);
            const auto&  corners       = instances[0].outline_corners[0];
            const size_t segment_count = static_cast<size_t>(object->GetLength() / 10.0) + 1;
            ASSERT_EQ(corners.size(), 2 * (segment_count + 1));

            int first = -1;
            for (int j = 0; j < objects.size(); j++)
            {
                if (objects.Get(j).id().value() == object->GetGlobalId())
                {
                    first = j;
                    break;
                }
            }
            ASSERT_GE(first, 0);
            ASSERT_LE(first + static_cast<int>(segment_count), objects.size());
            double min_z = objects.Get(first).base().position().z();
            double max_z = min_z;
            for (size_t j = 0; j < segment_count; j++)
            {
                SCOPED_TRACE(j);
                const auto& base = objects.Get(first + static_cast<int>(j)).base();
                ASSERT_EQ(base.base_polygon_size(), 4);
                EXPECT_DOUBLE_EQ(base.orientation().pitch(), 0.0);
                EXPECT_DOUBLE_EQ(base.orientation().roll(), 0.0);
                const size_t indices[] = {j, j + 1, corners.size() - 2 - j, corners.size() - 1 - j};
                double       z_sum     = 0.0;
                const double ch        = cos(instances[0].h);
                const double sh        = sin(instances[0].h);
                for (int k = 0; k < 4; k++)
                {
                    const auto& corner = corners[indices[k]];
                    const auto& vertex = base.base_polygon(k);
                    EXPECT_NEAR(base.position().x() + vertex.x() * ch - vertex.y() * sh, instances[0].x + corner.x * ch - corner.y * sh, 1e-9);
                    EXPECT_NEAR(base.position().y() + vertex.x() * sh + vertex.y() * ch, instances[0].y + corner.x * sh + corner.y * ch, 1e-9);
                    z_sum += corner.z;
                }
                const double height = object->GetTunnelComponentType() == RMObject::TunnelComponentType::TUNNEL_ROOF ? 2.0 : 4.5;
                EXPECT_NEAR(base.dimension().height(), height, 1e-9);
                EXPECT_NEAR(base.position().z() - height / 2.0, z_sum / 4.0, 1e-9);
                min_z = std::min(min_z, base.position().z());
                max_z = std::max(max_z, base.position().z());
            }
            if (segment_count > 1)
            {
                EXPECT_GT(max_z - min_z, 1.0);
            }
        }
    }
    EXPECT_EQ(component_count, 9u);
}

TEST_F(OSITunnelTestFixture, TestContinuousRepeatSegments)
{
    Road* road = Position::GetOpenDrive()->GetRoadById(1);
    ASSERT_NE(road, nullptr);
    std::set<uint64_t> ids;
    int                instance_index = 0;
    for (unsigned int object_index = 0; object_index < 3; object_index++)
    {
        RMObject* object = road->GetRoadObject(object_index);
        ASSERT_NE(object, nullptr);
        ASSERT_EQ(object->GetNumberOfRepeats(), 1u);
        ASSERT_EQ(object->GetRepeat()->GetDistance(), 0.0);
        ASSERT_EQ(object->GetNumberOfOutlines(), 1u);
        const Outline* outline = object->GetOutline(0);
        ASSERT_NE(outline, nullptr);
        const size_t segment_count = outline->corner_.size() / 2 - 1;
        ASSERT_GT(segment_count, 1u);
        ASSERT_GE(osi_gt_ptr->stationary_object_size(), instance_index + static_cast<int>(segment_count));
        const int first_index = instance_index;

        for (size_t j = 0; j < segment_count; j++, instance_index++)
        {
            SCOPED_TRACE(::testing::Message() << "object " << object->GetId() << ", segment " << j);
            const osi3::StationaryObject& segment = osi_gt_ptr->stationary_object(instance_index);
            const osi3::BaseStationary&   base    = segment.base();
            EXPECT_TRUE(ids.insert(segment.id().value()).second);
            if (j == 0)
            {
                EXPECT_EQ(segment.id().value(), object->GetGlobalId());
            }
            ASSERT_EQ(segment.source_reference_size(), 1);
            EXPECT_THAT(segment.source_reference(0).identifier(), ::testing::Contains("object_id:" + std::to_string(object->GetId())));
            EXPECT_EQ(segment.classification().type(),
                      object_index == 2 ? osi3::StationaryObject_Classification_Type_TYPE_BUILDING
                                        : osi3::StationaryObject_Classification_Type_TYPE_BARRIER);
            ASSERT_EQ(base.base_polygon_size(), 4);
            EXPECT_DOUBLE_EQ(base.orientation().pitch(), 0.0);
            EXPECT_DOUBLE_EQ(base.orientation().roll(), 0.0);

            const size_t indices[]  = {j, j + 1, outline->corner_.size() - 2 - j, outline->corner_.size() - 1 - j};
            double       z_sum      = 0.0;
            double       height_sum = 0.0;
            for (int corner_index = 0; corner_index < 4; corner_index++)
            {
                OutlineCorner* corner = outline->corner_[indices[corner_index]];
                double         x, y, z;
                corner->GetPos(x, y, z);
                const osi3::Vector2d& vertex = base.base_polygon(corner_index);
                const double          ch     = cos(base.orientation().yaw());
                const double          sh     = sin(base.orientation().yaw());
                EXPECT_NEAR(base.position().x() + vertex.x() * ch - vertex.y() * sh, x, 1e-9);
                EXPECT_NEAR(base.position().y() + vertex.x() * sh + vertex.y() * ch, y, 1e-9);
                z_sum += z;
                height_sum += corner->GetHeight();
            }
            EXPECT_NEAR(base.dimension().height(), height_sum / 4.0, 1e-9);
            EXPECT_NEAR(base.position().z() - base.dimension().height() / 2.0, z_sum / 4.0, 1e-9);
        }
        EXPECT_GT(std::abs(osi_gt_ptr->stationary_object(first_index).base().position().z() -
                           osi_gt_ptr->stationary_object(instance_index - 1).base().position().z()),
                  1.0);
    }
}

TEST_F(OSITunnelTestFixture, TestBarrierLaneBoundaries)
{
    std::vector<const osi3::LaneBoundary*> barriers;
    std::set<uint64_t>                     ids;
    for (const auto& object : osi_gt_ptr->stationary_object())
    {
        ids.insert(object.id().value());
    }
    for (const auto& boundary : osi_gt_ptr->lane_boundary())
    {
        if (boundary.classification().type() == osi3::LaneBoundary_Classification_Type_TYPE_BARRIER)
        {
            EXPECT_TRUE(ids.insert(boundary.id().value()).second);
            barriers.push_back(&boundary);
        }
    }
    ASSERT_EQ(barriers.size(), 2u);
    Road* road = Position::GetOpenDrive()->GetRoadById(1);
    ASSERT_NE(road, nullptr);
    for (size_t i = 0; i < barriers.size(); i++)
    {
        const auto& boundary = *barriers[i];
        const auto* outline  = road->GetRoadObject(static_cast<unsigned int>(i))->GetOutline(0);
        ASSERT_NE(outline, nullptr);
        ASSERT_EQ(boundary.boundary_line_size(), static_cast<int>(outline->corner_.size() / 2));
        EXPECT_THAT(boundary.source_reference(0).identifier(), ::testing::Contains("object_id:" + std::to_string(2 + i)));
        for (unsigned int j = 0; j < static_cast<unsigned int>(boundary.boundary_line_size()); j++)
        {
            double rx, ry, rz, lx, ly, lz;
            outline->corner_[j]->GetPos(rx, ry, rz);
            outline->corner_[outline->corner_.size() - 1 - j]->GetPos(lx, ly, lz);
            const auto& point = boundary.boundary_line(static_cast<int>(j));
            EXPECT_NEAR(point.position().x(), (rx + lx) / 2.0, 1e-9);
            EXPECT_NEAR(point.position().y(), (ry + ly) / 2.0, 1e-9);
            EXPECT_NEAR(point.position().z(), (rz + lz) / 2.0, 1e-9);
            EXPECT_NEAR(point.width(), std::hypot(rx - lx, ry - ly), 1e-9);
            EXPECT_NEAR(point.height(), 5.0, 1e-9);
        }
    }
}

#else
TEST(OSI, Tests)
{
    GTEST_SKIP();
}

#endif  // _RUN_OSI_TESTS

int main(int argc, char** argv)
{
    // testing::GTEST_FLAG(filter) = "*TestCustomCameraVariants*";
    testing::InitGoogleTest(&argc, argv);

    if (argc > 1)
    {
        if (!strcmp(argv[1], "--disable_stdout"))
        {
            // disable logging to stdout from the test cases
            SE_Env::Inst().GetOptions().SetOptionValue("disable_stdout", "", false, true);
        }
        else
        {
            printf("Usage: %s [--disable_stout] [google test options...]\n", argv[0]);
            return -1;
        }
    }

    return RUN_ALL_TESTS();
}
