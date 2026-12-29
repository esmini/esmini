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

#include "viewer.hpp"

#include <osgDB/ReadFile>
#include <osg/ComputeBoundsVisitor>
#include <osg/LineWidth>
#include <osg/BlendColor>
#include <osg/Stencil>
#include <osg/Geode>
#include <osg/Group>
#include <osg/CullFace>
#include <osgGA/TrackballManipulator>
#include <osgGA/KeySwitchMatrixManipulator>
#include <osgGA/FlightManipulator>
#include <osgGA/DriveManipulator>
#include <osgGA/TerrainManipulator>
#include <osgGA/SphericalManipulator>
#include <osgGA/StateSetManipulator>
#include <osgDB/Registry>
#include <osgDB/WriteFile>
#include <osgUtil/SmoothingVisitor>
#include <osg/Fog>
#include <osg/PolygonOffset>
#include <osg/LightModel>
#include "OSCEnvironment.hpp"

#if __has_include(<filesystem>)
#include <filesystem>
namespace fs = std::filesystem;
#elif __has_include(<experimental/filesystem>)
#include <experimental/filesystem>
namespace fs = std::experimental::filesystem;
#else
#error "Missing <filesystem> header"
#endif

#define SHADOW_MAX_EXTRUSION    0.5
#define SHADOW_MIN_EXTRUSION    0.05
#define SHADOW_OPACITY          0.45f
#define ARROW_MODEL_FILEPATH    "arrow.osgb"
#define LOD_DIST                3000
#define LOD_SCALE_DEFAULT       1.0
#define DEFAULT_AA_MULTISAMPLES 4
#define OSI_LINE_WIDTH          2.0
#define OSI_LINE_WIDTH_BOLD     4.0
#define OSI_DOT_SIZE            6.0
#define TRAIL_WIDTH             2
#define TRAIL_DOT_SIZE          10
#define TRAIL_DOT3D_SIZE        0.2
#define WAYPOINT_HEIGHT         0.2
#define TRAILDOT3D              1
#define PERSP_FOV               30.0
#define ORTHO_FOV               1.0
#define POLYGON_OFFSET_SHADOW   1.1
#define MAX_SUN_INTENSITY       0.8
#define SUN_WARMTH_FACTOR       0.9  // reduce blue component
#define MAX_AMBIENT_LEVEL       0.45
#define MIN_AMBIENT_LEVEL       0.05

float color_green[3]      = {0.2f, 0.6f, 0.3f};
float color_gray[3]       = {0.7f, 0.7f, 0.7f};
float color_red[3]        = {0.8f, 0.3f, 0.3f};
float color_black[3]      = {0.2f, 0.2f, 0.2f};
float color_shadow[3]     = {0.0f, 0.0f, 0.0f};
float color_blue[3]       = {0.25f, 0.38f, 0.7f};
float color_yellow[3]     = {0.75f, 0.7f, 0.4f};
float color_white[3]      = {1.0f, 1.0f, 0.9f};
float color_background[3] = {0.5f, 0.75f, 1.0f};  // At 0.8 sunIntensity

#define SHADOW_INTERACTION 0

#if SHADOW_INTERACTION
static struct
{
    double height_factor        = 0.35;
    double roundness            = 0.3;
    double collar_min_size      = 0.2;
    double collar_max_size      = 1.0;
    double collar_offset_factor = 0.0;
    double vehicle_z_offset     = 0.5;
    double offset_z_factor      = -0.15;
} shadow_params;
#endif

// cppcheck-suppress unknownMacro
// The following macros are defined by the framework or plugin system and are correctly expanded during compilation.
// Cppcheck cannot resolve them during static analysis, so this warning is false positive.
USE_OSGPLUGIN(osg2)
USE_OSGPLUGIN(jpeg)
USE_OSGPLUGIN(png)
USE_SERIALIZER_WRAPPER_LIBRARY(osg)
USE_SERIALIZER_WRAPPER_LIBRARY(osgSim)
USE_COMPRESSOR_WRAPPER(ZLibCompressor)
USE_GRAPHICSWINDOW()

using namespace viewer;

#ifdef _USE_IMPLOT
struct OsgImGuiHandler::ImGuiNewFrameCallback : public osg::Camera::DrawCallback
{
    ImGuiNewFrameCallback(OsgImGuiHandler& handler) : handler_(handler)
    {
    }

    void operator()(osg::RenderInfo& renderInfo) const override
    {
        handler_.newFrame(renderInfo);
    }

private:
    OsgImGuiHandler& handler_;
};

struct OsgImGuiHandler::ImGuiRenderCallback : public osg::Camera::DrawCallback
{
    ImGuiRenderCallback(OsgImGuiHandler& handler) : handler_(handler)
    {
    }

    void operator()(osg::RenderInfo& renderInfo) const override
    {
        handler_.render(renderInfo);
    }

private:
    OsgImGuiHandler& handler_;
};

OsgImGuiHandler::OsgImGuiHandler() : initialized_(false)
{
    // Compare library linked to with header versions
    IMGUI_CHECKVERSION();

    ImGui::CreateContext();
}

void OsgImGuiHandler::setCameraCallbacks(osg::Camera* camera)
{
    camera->setPreDrawCallback(new ImGuiNewFrameCallback(*this));
    camera->setPostDrawCallback(new ImGuiRenderCallback(*this));
}

void OsgImGuiHandler::newFrame(osg::RenderInfo& renderInfo)
{
    ImGui_ImplOpenGL3_NewFrame();
    ImGuiIO&       io       = ImGui::GetIO();
    osg::Viewport* viewport = renderInfo.getCurrentCamera()->getViewport();
    io.DisplaySize          = ImVec2(viewport->width(), viewport->height());
    ImGui::NewFrame();
}
void OsgImGuiHandler::render(osg::RenderInfo& renderInfo)
{
    drawUi();
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
}

bool OsgImGuiHandler::handle(const osgGA::GUIEventAdapter& ea, osgGA::GUIActionAdapter& aa, osg::Object* obj, osg::NodeVisitor* nv)
{
    (void)obj;
    (void)nv;

    if (!initialized_)
    {
        auto view = aa.asView();
        if (view)
        {
            setCameraCallbacks(view->getCamera());
            initialized_ = true;
        }
    }

    ImGuiIO& io = ImGui::GetIO();

    switch (ea.getEventType())
    {
        case osgGA::GUIEventAdapter::PUSH:
        case osgGA::GUIEventAdapter::RELEASE:
        case osgGA::GUIEventAdapter::MOVE:
        case osgGA::GUIEventAdapter::DRAG:
        {
            io.MousePos = ImVec2(ea.getX(), ea.getWindowHeight() - ea.getY());

            io.MouseDown[0] = (ea.getButtonMask() & osgGA::GUIEventAdapter::LEFT_MOUSE_BUTTON) != 0;
            io.MouseDown[1] = (ea.getButtonMask() & osgGA::GUIEventAdapter::RIGHT_MOUSE_BUTTON) != 0;

            break;
        }
        default:
            break;
    }

    if (io.WantCaptureMouse)
    {
        const_cast<osgGA::GUIEventAdapter&>(ea).setButtonMask(0);
        return true;
    }

    return false;
}

void ImGuiOverlay::Init(const double& time, const double& min_time, const double& max_time)
{
    time_     = static_cast<float>(time);
    min_time_ = static_cast<float>(min_time);
    max_time_ = static_cast<float>(max_time);
}

uint32_t ImGuiOverlay::ConsumeCmdMask()
{
    uint32_t tmp = cmdMask_;
    cmdMask_     = CMD_NONE;
    return tmp;
}

void ImGuiOverlay::drawUi()
{
    if (!draw_ui_)
    {
        return;
    }

    ImGuiIO& io = ImGui::GetIO();

    float height = 80.0f;
    ImGui::SetNextWindowPos(ImVec2(0, io.DisplaySize.y - height));
    ImGui::SetNextWindowSize(ImVec2(io.DisplaySize.x, height));

    ImGui::PushStyleColor(ImGuiCol_FrameBg, ImVec4(0.2f, 0.2f, 0.2f, 1.0f));

    ImGui::Begin("PlaybackControls", nullptr, ImGuiWindowFlags_NoDecoration);

    ImGui::PushItemWidth(-1.0f);  // -1.0f means "use all avail. space"
    slider_changed_ = ImGui::SliderFloat("##Time", &time_, min_time_, max_time_);
    ImGui::PopItemWidth();

    float styleSpacing    = ImGui::GetStyle().ItemSpacing.x;
    float totalAvailWidth = ImGui::GetContentRegionAvail().x;
    float btnWidth        = (totalAvailWidth - (styleSpacing * 8.0f)) / 9.0f;

    if (ImGui::Button("|<", ImVec2(btnWidth, 0)))
    {
        cmdMask_ |= CMD_GOTO_START;
    }
    ImGui::SameLine();
    if (ImGui::Button("<<<", ImVec2(btnWidth, 0)))
    {
        cmdMask_ |= CMD_STEP_BACK_B;
    }
    ImGui::SameLine();
    if (ImGui::Button("<<", ImVec2(btnWidth, 0)))
    {
        cmdMask_ |= CMD_STEP_BACK_S;
    }
    ImGui::SameLine();
    if (ImGui::Button("<", ImVec2(btnWidth, 0)))
    {
        cmdMask_ |= CMD_FRAME_BACK;
    }
    ImGui::SameLine();
    if (ImGui::Button("pause/play", ImVec2(btnWidth, 0)))
    {
        cmdMask_ |= CMD_TOGGLE_PLAY;
    }
    ImGui::SameLine();
    if (ImGui::Button(">", ImVec2(btnWidth, 0)))
    {
        cmdMask_ |= CMD_FRAME_FWD;
    }
    ImGui::SameLine();
    if (ImGui::Button(">>", ImVec2(btnWidth, 0)))
    {
        cmdMask_ |= CMD_STEP_FWD_S;
    }
    ImGui::SameLine();
    if (ImGui::Button(">>>", ImVec2(btnWidth, 0)))
    {
        cmdMask_ |= CMD_STEP_FWD_B;
    }
    ImGui::SameLine();
    if (ImGui::Button(">|", ImVec2(btnWidth, 0)))
    {
        cmdMask_ |= CMD_GOTO_END;
    }
    ImGui::End();
    ImGui::PopStyleColor();
}
#endif  // _USE_IMPLOT

// Derive a class from NodeVisitor to find a node with a  specific name.
class FindNamedNode : public osg::NodeVisitor
{
public:
    FindNamedNode(const std::string& name)
        : osg::NodeVisitor(  // Traverse all children.
              osg::NodeVisitor::TRAVERSE_ALL_CHILDREN),
          _name(name)
    {
    }

    // This method gets called for every node in the scene graph. Check each node
    // to see if its name matches out target. If so, save the node's address.
    using osg::NodeVisitor::apply;
    void apply(osg::Group& node) override
    {
        if (node.getName().find(_name) != std::string::npos)
        {
            _node = &node;
        }
        else
        {
            // Keep traversing the rest of the scene graph.
            traverse(node);
        }
    }

    osg::Node* getNode()
    {
        return _node.get();
    }

protected:
    std::string              _name;
    osg::ref_ptr<osg::Group> _node;
};

class FindNamedNodes : public osg::NodeVisitor
{
public:
    FindNamedNodes(const std::string& name, std::vector<osg::Node*>& nodes)
        : osg::NodeVisitor(  // Traverse all children.
              osg::NodeVisitor::TRAVERSE_ALL_CHILDREN),
          _name(name),
          _nodes(nodes)
    {
    }

    // This method gets called for every node in the scene graph. Check each node
    // to see if its name matches out target. If so, save the node's address.
    using osg::NodeVisitor::apply;
    void apply(osg::Group& node) override
    {
        if (node.getName().find(_name) != std::string::npos)
        {
            _nodes.push_back(&node);
        }

        // Keep traversing the rest of the scene graph.
        traverse(node);
    }

    osg::Node* getNode()
    {
        return _node.get();
    }

protected:
    std::string              _name;
    std::vector<osg::Node*>& _nodes;
    osg::ref_ptr<osg::Group> _node;
};

class FindNamedGeode : public osg::NodeVisitor
{
public:
    FindNamedGeode(const std::string& name, std::vector<osg::Group*>& nodes, bool exact = false)
        : osg::NodeVisitor(  // Traverse all children.
              osg::NodeVisitor::TRAVERSE_ALL_CHILDREN),
          _name(name),
          _nodes(nodes),
          _exact(exact)
    {
    }
    // This method gets called for every node in the scene graph. Check each node
    // to see if its name matches out target. If so, save the node's address.
    using osg::NodeVisitor::apply;
    void apply(osg::Group& node) override
    {
        if (_exact)
        {
            if (node.getName() == _name)
            {
                _nodes.push_back(&node);
            }
        }
        else
        {
            if (node.getName().find(_name) != std::string::npos)
            {
                _nodes.push_back(&node);
            }
        }

        // Keep traversing the rest of the scene graph.
        traverse(node);
    }

    osg::Node* getNode()
    {
        return _node.get();
    }

protected:
    std::string               _name;
    std::vector<osg::Group*>& _nodes;
    osg::ref_ptr<osg::Group>  _node;
    bool                      _exact;
};

osg::ref_ptr<osg::Geode> CreateDotGeometry(double size, osg::Vec4 color, int nrPoints)
{
    nrPoints = MAX(nrPoints, 3);

    osg::ref_ptr<osg::Vec4Array> color_outline = new osg::Vec4Array;
    color_outline->push_back(color);

    osg::ref_ptr<osg::Vec3Array> vertices_sides =
        new osg::Vec3Array((static_cast<unsigned int>(nrPoints) + 1) * 2);                                // one set at bottom and one at top
    osg::ref_ptr<osg::Vec3Array> vertices_top = new osg::Vec3Array(static_cast<unsigned int>(nrPoints));  // one set for roof

    // Set vertices
    double height = 0.5 * size;
    for (size_t i = 0; i < static_cast<unsigned int>(nrPoints); i++)
    {
        double a = static_cast<double>(i) * 2.0 * M_PI / nrPoints;
        double x = size * cos(a);
        double y = size * sin(a);
        (*vertices_sides)[i * 2 + 0].set(static_cast<float>(x), static_cast<float>(y), 0.0f);
        (*vertices_sides)[i * 2 + 1].set(static_cast<float>(x), static_cast<float>(y), static_cast<float>(height));
        (*vertices_top)[i].set(static_cast<float>(x), static_cast<float>(y), static_cast<float>(height));
    }

    // Close geometry
    (*vertices_sides)[2 * (static_cast<unsigned int>(nrPoints) + 1) - 2].set((*vertices_sides)[0]);
    (*vertices_sides)[2 * (static_cast<unsigned int>(nrPoints) + 1) - 1].set((*vertices_sides)[1]);

    // Finally create and add geometry
    osg::ref_ptr<osg::Geode>    geode  = new osg::Geode;
    osg::ref_ptr<osg::Geometry> geom[] = {new osg::Geometry, new osg::Geometry};

    geom[0]->setVertexArray(vertices_sides.get());
    geom[0]->addPrimitiveSet(new osg::DrawArrays(GL_QUAD_STRIP, 0, 2 * (nrPoints + 1)));

    // Add roof
    geom[1]->setVertexArray(vertices_top.get());
    geom[1]->addPrimitiveSet(new osg::DrawArrays(GL_POLYGON, 0, nrPoints));

    for (int i = 0; i < 2; i++)
    {
        osgUtil::SmoothingVisitor::smooth(*geom[i], 10);
        geom[i]->setColorArray(color_outline);
        geom[i]->setColorBinding(osg::Geometry::BIND_OVERALL);
        geom[i]->setDataVariance(osg::Object::STATIC);
        geom[i]->setUseDisplayList(true);
        geode->addDrawable(geom[i]);
    }

    return geode;
}

PolyLine::PolyLine(Viewer*                      viewer,
                   osg::Group*                  parent,
                   osg::ref_ptr<osg::Vec3Array> points,
                   osg::Vec4                    color,
                   double                       width,
                   double                       dotsize,
                   bool                         dots3D)
    : viewer_(viewer),
      dots_geom_(nullptr),
      dot3D_geode_(nullptr),
      dots3D_(dots3D),
      dots_array_(nullptr)
{
    color_ = new osg::Vec4Array;
    color_->push_back(color);

    if (points == 0)
    {
        pline_vertex_data_ = new osg::Vec3Array;
    }
    else
    {
        pline_vertex_data_ = points;
    }

    pline_geom_ = new osg::Geometry;
    pline_geom_->setVertexArray(pline_vertex_data_.get());
    pline_geom_->setColorArray(color_.get());
    pline_geom_->setColorBinding(osg::Geometry::BIND_OVERALL);
    pline_geom_->getOrCreateStateSet()->setAttributeAndModes(new osg::LineWidth(static_cast<float>(width)), osg::StateAttribute::ON);
    pline_geom_->getOrCreateStateSet()->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    pline_array_ = new osg::DrawArrays(GL_LINE_STRIP, 0, static_cast<int>(pline_vertex_data_->size()));
    pline_geom_->addPrimitiveSet(pline_array_);

    if (dotsize > SMALL_NUMBER)
    {
        if (dots3D)
        {
#if 0
			dot3D_shape_ = new osg::ShapeDrawable(new osg::Cylinder(osg::Vec3(0.0, 0.0, 0.25 * dotsize), dotsize, 0.5 * dotsize));
			dot3D_shape_->setColor(color);
			dot3D_geode_ = new osg::Geode;
			dot3D_geode_->addDrawable(dot3D_shape_.get());
#else
            dot3D_geode_ = CreateDotGeometry(dotsize, color, 12);
#endif
            dots3D_group_ = new osg::Group;
            for (size_t i = 0; i < pline_vertex_data_->size(); i++)
            {
                Add3DDot((*pline_vertex_data_)[i]);
            }
        }
        else
        {
            dots_geom_ = new osg::Geometry;
            dots_geom_->setVertexArray(pline_vertex_data_.get());
            dots_geom_->setColorArray(color_.get());
            dots_geom_->setColorBinding(osg::Geometry::BIND_OVERALL);
            dots_geom_->getOrCreateStateSet()->setAttribute(new osg::Point(static_cast<float>(dotsize)));
            dots_geom_->getOrCreateStateSet()->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
            dots_array_ = new osg::DrawArrays(GL_POINTS, 0, static_cast<int>(pline_vertex_data_->size()));
            dots_geom_->addPrimitiveSet(dots_array_);
        }
    }

    parent->addChild(pline_geom_);

    if (dots3D && dots3D_group_ != nullptr)
    {
        parent->addChild(dots3D_group_);
    }
    else if (dots_geom_ != nullptr)
    {
        parent->addChild(dots_geom_);
    }
}

void PolyLine::Redraw()
{
    pline_geom_->dirtyGLObjects();
    pline_geom_->dirtyBound();

    if (!dots3D_ && dots_geom_ != nullptr)
    {
        dots_geom_->dirtyGLObjects();
        dots_geom_->dirtyBound();
    }

    pline_vertex_data_->dirty();
}

void PolyLine::Update()
{
    pline_array_->setCount(static_cast<int>(pline_vertex_data_->size()));

    if (!dots3D_ && dots_array_ != nullptr)
    {
        dots_array_->setCount(static_cast<int>(pline_vertex_data_->size()));
    }

    Redraw();
}

void PolyLine::SetNodeMaskLines(unsigned int nodemask)
{
    pline_geom_->setNodeMask(nodemask);
}

void PolyLine::SetNodeMaskDots(unsigned int nodemask)
{
    if (dot3D_geode_)
        dot3D_geode_->setNodeMask(nodemask);
    if (dots_geom_)
        dots_geom_->setNodeMask(nodemask);
}

void PolyLine::SetPoints(osg::ref_ptr<osg::Vec3Array> points)
{
    pline_vertex_data_->clear();
    pline_vertex_data_ = points;

    if (dots3D_)
    {
        for (size_t i = 0; i < pline_vertex_data_->size(); i++)
        {
            Add3DDot((*pline_vertex_data_)[i]);
        }
    }

    Update();
}

void PolyLine::AddPoint(double x, double y, double z)
{
    osg::Vec3 point(static_cast<float>(x - viewer_->origin_[0]), static_cast<float>(y - viewer_->origin_[1]), static_cast<float>(z));

    pline_vertex_data_->push_back(point);

    if (dots3D_)
    {
        Add3DDot(point);
    }

    Update();
}

void PolyLine::Reset()
{
    pline_vertex_data_->clear();
    dots3D_group_->removeChildren(0, dots3D_group_->getNumChildren());

    Update();
}

void PolyLine::Add3DDot(osg::Vec3 pos)
{
    (void)pos;
    osg::ref_ptr<osg::Geode>           geode2 = dynamic_cast<osg::Geode*>(dot3D_geode_->clone(osg::CopyOp::SHALLOW_COPY));
    osg::ref_ptr<osg::MatrixTransform> tx     = new osg::MatrixTransform;
    tx->setMatrix(osg::Matrix::translate(pline_vertex_data_->back()));
    tx->addChild(geode2);
    dots3D_group_->addChild(tx);
}

SensorViewFrustum::SensorViewFrustum(Viewer* viewer, ObjectSensor* sensor, osg::Group* parent)
{
    sensor_ = sensor;
    txNode_ = new osg::PositionAttitudeTransform;
    txNode_->setNodeMask(NodeMask::NODE_MASK_OBJECT_SENSORS);
    txNode_->setPosition(osg::Vec3(static_cast<float>(sensor_->pos_.x), static_cast<float>(sensor_->pos_.y), static_cast<float>(sensor_->pos_.z)));
    txNode_->setAttitude(osg::Quat(sensor_->pos_.h, osg::Vec3(0, 0, 1)));
    txNode_->setName("txNode");
    parent->addChild(txNode_);

    // Create geometry
    int    numSegments = static_cast<int>(16 * sensor_->fovH_ / M_PI);
    double angleDelta  = sensor_->fovH_ / numSegments;
    double angle       = -sensor_->fovH_ / 2.0;
    double fovV_rate   = 0.2;

    line_group_ = new osg::Group;
    for (size_t i = 0; i < static_cast<unsigned int>(sensor_->maxObj_); i++)
    {
        osg::ref_ptr<osg::Vec3Array> varray = new osg::Vec3Array;
        varray->push_back(osg::Vec3(0.0f, 0.0f, 0.0f));
        varray->push_back(osg::Vec3(1.0f, 0.0f, 0.0f));
        PolyLine* pline = new PolyLine(viewer, line_group_, varray, osg::Vec4(0.8f, 0.8f, 0.8f, 1.0f), 2.0);
        plines_.push_back(pline);
    }

    txNode_->addChild(line_group_);

    osg::ref_ptr<osg::Vec3Array>        vertices = new osg::Vec3Array(4 * (static_cast<unsigned int>(numSegments) + 1) + 1);
    osg::ref_ptr<osg::DrawElementsUInt> indices  = new osg::DrawElementsUInt(GL_QUADS, static_cast<unsigned int>(2 * 4 + 4 * 4 * numSegments));

    osg::ref_ptr<osg::DrawElementsUInt> indicesC0 = new osg::DrawElementsUInt(GL_LINE_STRIP, static_cast<unsigned int>(numSegments + 1));
    osg::ref_ptr<osg::DrawElementsUInt> indicesC1 = new osg::DrawElementsUInt(GL_LINE_STRIP, static_cast<unsigned int>(numSegments + 1));
    osg::ref_ptr<osg::DrawElementsUInt> indicesC2 = new osg::DrawElementsUInt(GL_LINE_STRIP, static_cast<unsigned int>(numSegments + 1));
    osg::ref_ptr<osg::DrawElementsUInt> indicesC3 = new osg::DrawElementsUInt(GL_LINE_STRIP, static_cast<unsigned int>(numSegments + 1));
    osg::ref_ptr<osg::DrawElementsUInt> indicesC4 = new osg::DrawElementsUInt(GL_LINE_LOOP, 4);
    osg::ref_ptr<osg::DrawElementsUInt> indicesC5 = new osg::DrawElementsUInt(GL_LINE_LOOP, 4);
    osg::ref_ptr<osg::DrawElementsUInt> indicesC6 = new osg::DrawElementsUInt(GL_LINES, 8);

    size_t       i;
    unsigned int idx  = 0;
    unsigned int idxC = 0;

    for (i = 0; i < static_cast<unsigned int>(numSegments + 1); ++i, angle += angleDelta)
    {
        float x = cosf(static_cast<float>(angle));
        float y = sinf(static_cast<float>(angle));

        (*vertices)[i * 4 + 0].set(static_cast<float>(sensor_->near_) * x,
                                   static_cast<float>(sensor_->near_) * y,
                                   static_cast<float>(-sensor_->near_ * fovV_rate));  // near bottom
        (*vertices)[i * 4 + 3].set(static_cast<float>(sensor_->far_) * x,
                                   static_cast<float>(sensor_->far_) * y,
                                   static_cast<float>(-sensor_->far_ * fovV_rate));  // far bottom
        (*vertices)[i * 4 + 2].set(static_cast<float>(sensor_->far_) * x,
                                   static_cast<float>(sensor_->far_) * y,
                                   static_cast<float>(sensor_->far_ * fovV_rate));  // far upper
        (*vertices)[i * 4 + 1].set(static_cast<float>(sensor_->near_) * x,
                                   static_cast<float>(sensor_->near_) * y,
                                   static_cast<float>(sensor_->near_ * fovV_rate));  // near upper

        if (i > 0)
        {
            // Bottom face
            (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 0);
            (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 1);
            (*indices)[idx++] = static_cast<unsigned int>((i - 0) * 4 + 1);
            (*indices)[idx++] = static_cast<unsigned int>((i - 0) * 4 + 0);

            // Top face
            (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 3);
            (*indices)[idx++] = static_cast<unsigned int>((i - 0) * 4 + 3);
            (*indices)[idx++] = static_cast<unsigned int>((i - 0) * 4 + 2);
            (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 2);

            // Side facing host entity
            (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 0);
            (*indices)[idx++] = static_cast<unsigned int>((i - 0) * 4 + 0);
            (*indices)[idx++] = static_cast<unsigned int>((i - 0) * 4 + 3);
            (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 3);

            // Side facing away from host entity
            (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 1);
            (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 2);
            (*indices)[idx++] = static_cast<unsigned int>((i - 0) * 4 + 2);
            (*indices)[idx++] = static_cast<unsigned int>((i - 0) * 4 + 1);
        }
        // Countour
        (*indicesC0)[idxC]   = static_cast<unsigned int>(i * 4 + 0);
        (*indicesC1)[idxC]   = static_cast<unsigned int>(i * 4 + 1);
        (*indicesC2)[idxC]   = static_cast<unsigned int>(i * 4 + 2);
        (*indicesC3)[idxC++] = static_cast<unsigned int>(i * 4 + 3);
    }
    (*vertices)[4 * (static_cast<unsigned int>(numSegments) + 1)].set(0.0f, 0.0f, 0.0f);

    (*indicesC4)[0] = (*indices)[idx++] = 0;
    (*indicesC4)[1] = (*indices)[idx++] = 3;
    (*indicesC4)[2] = (*indices)[idx++] = 2;
    (*indicesC4)[3] = (*indices)[idx++] = 1;

    (*indicesC5)[0] = (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 0);
    (*indicesC5)[1] = (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 1);
    (*indicesC5)[2] = (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 2);
    (*indicesC5)[3] = (*indices)[idx++] = static_cast<unsigned int>((i - 1) * 4 + 3);

    // Drawing the lines from sensor mounting position to the near plane to indicate the near blind spot of the sensor
    (*indicesC6)[0] = 4 * (static_cast<unsigned int>(numSegments) + 1);
    (*indicesC6)[1] = 0;
    (*indicesC6)[2] = 4 * (static_cast<unsigned int>(numSegments) + 1);
    (*indicesC6)[3] = 1;
    (*indicesC6)[4] = 4 * (static_cast<unsigned int>(numSegments) + 1);
    (*indicesC6)[5] = 4 * static_cast<unsigned int>(numSegments);
    (*indicesC6)[6] = 4 * (static_cast<unsigned int>(numSegments) + 1);
    (*indicesC6)[7] = 4 * static_cast<unsigned int>(numSegments) + 1;

    // Geometry -> Drawing transparent segments in FOV (between near plane and far plane)
    osg::ref_ptr<osg::Geometry> geom = new osg::Geometry;
    geom->setDataVariance(osg::Object::STATIC);
    geom->setUseDisplayList(true);
    geom->setUseVertexBufferObjects(true);
    geom->setVertexArray(vertices.get());
    geom->addPrimitiveSet(indices.get());
    osgUtil::SmoothingVisitor::smooth(*geom, 0.5);
    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
    geode->addDrawable(geom.release());
    osg::ref_ptr<osg::Material> material = new osg::Material;
    material->setDiffuse(osg::Material::FRONT, osg::Vec4(1.0f, 1.0f, 1.0f, 0.2f));
    material->setAmbient(osg::Material::FRONT, osg::Vec4(1.0f, 1.0f, 1.0f, 0.2f));
    osg::ref_ptr<osg::StateSet> stateset = geode->getOrCreateStateSet();  // Get the StateSet of the group
    stateset->setAttribute(material.get());                               // Set Material
    stateset->setMode(GL_BLEND, osg::StateAttribute::ON);
    stateset->setAttributeAndModes(new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
    stateset->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);
    osg::ref_ptr<osg::CullFace> cull = new osg::CullFace();
    cull->setMode(osg::CullFace::BACK);
    stateset->setAttributeAndModes(cull, osg::StateAttribute::ON);
    osg::ref_ptr<osg::PolygonMode> polygonMode = new osg::PolygonMode;
    polygonMode->setMode(osg::PolygonMode::FRONT_AND_BACK, osg::PolygonMode::LINE);
    stateset->setAttributeAndModes(polygonMode, osg::StateAttribute::OVERRIDE | osg::StateAttribute::ON);
    txNode_->addChild(geode);

    // Geometry2 -> Drawing solid lines representing the boundary of each volume of FOV
    osg::ref_ptr<osg::Geometry>  geom2     = new osg::Geometry;
    osg::ref_ptr<osg::Vec4Array> FOV_color = new osg::Vec4Array(1);
    (*FOV_color)[0].set(SE_Color::Color2RBG(SE_Color::Color::GREEN)[0],
                        SE_Color::Color2RBG(SE_Color::Color::GREEN)[1],
                        SE_Color::Color2RBG(SE_Color::Color::GREEN)[2],
                        1.0);
    geom2->setUseDisplayList(true);
    geom2->setUseVertexBufferObjects(true);
    geom2->setVertexArray(vertices.get());
    geom2->addPrimitiveSet(indicesC0.get());
    geom2->addPrimitiveSet(indicesC1.get());
    geom2->addPrimitiveSet(indicesC2.get());
    geom2->addPrimitiveSet(indicesC3.get());
    geom2->addPrimitiveSet(indicesC4.get());
    geom2->addPrimitiveSet(indicesC5.get());
    geom2->setColorArray(FOV_color.get());
    geom2->setColorBinding(osg::Geometry::BIND_OVERALL);
    osgUtil::SmoothingVisitor::smooth(*geom2, 0.0);
    osg::ref_ptr<osg::Geode> geode2 = new osg::Geode;
    geom2->getOrCreateStateSet()->setAttribute(new osg::LineWidth(2.0f));
    geom2->getOrCreateStateSet()->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    geode2->addDrawable(geom2.release());
    txNode_->addChild(geode2);

    // Geometry3 -> Drawing solid lines representing the boundary of blind spot area between sensor mounting position and near FOV plane
    osg::ref_ptr<osg::Geometry>  geom3            = new osg::Geometry;
    osg::ref_ptr<osg::Vec4Array> blind_spot_color = new osg::Vec4Array(1);
    (*blind_spot_color)[0].set(SE_Color::Color2RBG(SE_Color::Color::RED)[0],
                               SE_Color::Color2RBG(SE_Color::Color::RED)[1],
                               SE_Color::Color2RBG(SE_Color::Color::RED)[2],
                               1.0);
    geom3->setUseDisplayList(true);
    geom3->setUseVertexBufferObjects(true);
    geom3->setVertexArray(vertices.get());
    geom3->addPrimitiveSet(indicesC6.get());
    geom3->setColorArray(blind_spot_color.get());
    geom3->setColorBinding(osg::Geometry::BIND_OVERALL);
    osgUtil::SmoothingVisitor::smooth(*geom3, 0.0);
    osg::ref_ptr<osg::Geode> geode3 = new osg::Geode;
    geom3->getOrCreateStateSet()->setAttribute(new osg::LineWidth(2.0f));
    geom3->getOrCreateStateSet()->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    geode3->addDrawable(geom3.release());
    txNode_->addChild(geode3);

    // Geometry4 -> Drawing a point on desired sensor mounting position
    osg::ref_ptr<osg::Geometry>  geom4            = new osg::Geometry;
    osg::ref_ptr<osg::Vec3Array> mounting_vertice = new osg::Vec3Array(1);
    osg::ref_ptr<osg::Vec4Array> mounting_color   = new osg::Vec4Array(1);
    osg::ref_ptr<osg::Point>     mount_point      = new osg::Point();
    mount_point->setSize(8.0f);
    (*mounting_color)[0].set(SE_Color::Color2RBG(SE_Color::Color::RED)[0],
                             SE_Color::Color2RBG(SE_Color::Color::RED)[1],
                             SE_Color::Color2RBG(SE_Color::Color::RED)[2],
                             1.0);
    (*mounting_vertice)[0].set(0, 0, 0);
    geom4->setUseDisplayList(true);
    geom4->setUseVertexBufferObjects(true);
    geom4->setVertexArray(mounting_vertice.get());
    osg::ref_ptr<osg::DrawElementsUInt> point_element = new osg::DrawElementsUInt(GL_POINTS, 1);
    geom4->addPrimitiveSet(point_element.get());
    geom4->setColorArray(mounting_color.get());
    geom4->setColorBinding(osg::Geometry::BIND_OVERALL);
    osgUtil::SmoothingVisitor::smooth(*geom4, 0.0);
    osg::ref_ptr<osg::Geode> geode4 = new osg::Geode;
    geom4->getOrCreateStateSet()->setAttribute(mount_point);
    geom4->getOrCreateStateSet()->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    txNode_->addChild(geom4);
}

SensorViewFrustum::~SensorViewFrustum()
{
    for (size_t i = 0; i < plines_.size(); i++)
    {
        delete plines_[i];
    }
    plines_.clear();
}

void SensorViewFrustum::Update()
{
    // Visualize hits by a "line of sight"
    for (size_t i = 0; i < static_cast<unsigned int>(sensor_->nObj_); i++)
    {
        (*plines_[i]->pline_vertex_data_)[1][0] = static_cast<float>(sensor_->hitList_[i].x_);
        (*plines_[i]->pline_vertex_data_)[1][1] = static_cast<float>(sensor_->hitList_[i].y_);

        // compensate z for vehicle pitch angle
        double z_add = GetLengthOfLine2D(sensor_->hitList_[i].obj_->pos_.GetX(),
                                         sensor_->hitList_[i].obj_->pos_.GetY(),
                                         sensor_->host_->pos_.GetX(),
                                         sensor_->host_->pos_.GetY()) *
                       tan(sensor_->host_->pos_.GetP());

        (*plines_[i]->pline_vertex_data_)[1][2] = static_cast<float>(sensor_->hitList_[i].z_ + z_add);

        plines_[i]->Redraw();
    }

    // Reset additional lines possibly previously in use
    for (size_t i = static_cast<unsigned int>(sensor_->nObj_); i < static_cast<unsigned int>(sensor_->maxObj_); i++)
    {
        (*plines_[i]->pline_vertex_data_)[1][0] = 0;
        (*plines_[i]->pline_vertex_data_)[1][1] = 0;
        (*plines_[i]->pline_vertex_data_)[1][2] = 0;

        plines_[i]->Redraw();
    }
}

void VisibilityCallback::operator()(osg::Node* sa, osg::NodeVisitor* nv)
{
    (void)sa;
    (void)nv;
    if (object_->dirty_.Check(scenarioengine::Object::DirtyBit::VISIBILITY))
    {
        if (object_->visibilityMask_ & scenarioengine::Object::Visibility::GRAPHICS)
        {
            entity_->parent_of_model_and_shadows_->setNodeMask(NodeMask::NODE_MASK_ENTITY_MODEL | NodeMask::NODE_MASK_ENTITY_BB |
                                                               NodeMask::NODE_MASK_ENTITY_BB_FILLED);
            if (object_->visibilityMask_ & scenarioengine::Object::Visibility::SENSORS)
            {
                entity_->SetTransparency(0.0);
            }
            else
            {
                entity_->SetTransparency(0.6);
            }
        }
        else
        {
            // Must set 0-mask on lod child node, otherwise it will not be traversed...
            entity_->parent_of_model_and_shadows_->setNodeMask(NodeMask::NODE_MASK_NONE);
        }
        object_->dirty_.ClearBits(scenarioengine::Object::DirtyBit::VISIBILITY);
    }
}

Trajectory::Trajectory(osg::Group* parent, Viewer* viewer) : parent_(parent), activeRMTrajectory_(0), viewer_(viewer)
{
    pline_ = std::make_unique<PolyLine>(viewer, parent_, new osg::Vec3Array, osg::Vec4(0.9f, 0.7f, 0.3f, 1.0f), 3.0);
}

void Trajectory::SetActiveRMTrajectory(roadmanager::RMTrajectory* RMTrajectory)
{
    // Trajectory has been activated on the entity, visualize it
    double z_offset = 0.15;

    vertices_.clear();
    pline_->pline_vertex_data_->clear();

    if (RMTrajectory->shape_->pline_.GetNumberOfVertices() < 1)
    {
        return;
    }

    for (unsigned int i = 0; i < RMTrajectory->shape_->pline_.GetNumberOfVertices(); i++)
    {
        roadmanager::TrajVertex& v = RMTrajectory->shape_->pline_.vertex_[static_cast<unsigned int>(i)];

        vertices_.push_back({v.x - viewer_->origin_[0], v.y - viewer_->origin_[1], v.z, v.h});
        pline_->pline_vertex_data_->push_back(osg::Vec3(static_cast<float>(v.x - viewer_->origin_[0]),
                                                        static_cast<float>(v.y - viewer_->origin_[1]),
                                                        static_cast<float>(v.z + z_offset)));
    }

    pline_->Update();
    activeRMTrajectory_ = RMTrajectory;
}

void Trajectory::Disable()
{
    activeRMTrajectory_ = 0;
    pline_->pline_vertex_data_->clear();
    vertices_.clear();

    pline_->Update();
}

RouteWayPoints::RouteWayPoints(osg::ref_ptr<osg::Group> parent, osg::Vec4 color, Viewer* viewer) : parent_(parent)
{
    group_all_wp_      = new osg::Group;
    group_scenario_wp_ = new osg::Group;
    group_minimal_wp_  = new osg::Group;

    group_all_wp_->setNodeMask(NodeMask::NODE_MASK_ROUTE_WAYPOINTS);
    group_scenario_wp_->setNodeMask(NodeMask::NODE_MASK_ROUTE_WAYPOINTS);
    group_minimal_wp_->setNodeMask(NodeMask::NODE_MASK_ROUTE_WAYPOINTS);

    viewer_ = viewer;

    // Finally attach a simple material for shading properties
    osg::ref_ptr<osg::Material> material_ = new osg::Material;
    material_->setDiffuse(osg::Material::FRONT_AND_BACK, color);
    material_->setAmbient(osg::Material::FRONT_AND_BACK, color);
    group_all_wp_->getOrCreateStateSet()->setAttributeAndModes(material_.get());
    group_scenario_wp_->getOrCreateStateSet()->setAttributeAndModes(material_.get());

    osg::ref_ptr<osg::Material> material_dull_ = new osg::Material;
    material_dull_->setDiffuse(osg::Material::FRONT_AND_BACK, color * 0.6);
    material_dull_->setAmbient(osg::Material::FRONT_AND_BACK, color * 0.6);
    group_minimal_wp_->getOrCreateStateSet()->setAttributeAndModes(material_dull_.get());

    parent->addChild(group_all_wp_);
    parent->addChild(group_scenario_wp_);
    parent->addChild(group_minimal_wp_);
}

RouteWayPoints::~RouteWayPoints()
{
    group_all_wp_->removeChildren(0, group_all_wp_->getNumChildren());
    group_scenario_wp_->removeChildren(0, group_scenario_wp_->getNumChildren());
    group_minimal_wp_->removeChildren(0, group_minimal_wp_->getNumChildren());
}

osg::ref_ptr<osg::Geode> RouteWayPoints::CreateWayPointGeometry(double x, double y, double z, double h, double scale)
{
    osg::ref_ptr<osg::Node> node = new osg::Node;

    // Create geometry for route waypoint triangle
    double size = 1.8 * scale;

    osg::ref_ptr<osg::Vec3Array>        vertices     = new osg::Vec3Array(8);
    osg::ref_ptr<osg::DrawElementsUInt> indices_side = new osg::DrawElementsUInt(GL_TRIANGLE_STRIP, 10);
    osg::ref_ptr<osg::DrawElementsUInt> indices_roof = new osg::DrawElementsUInt(GL_TRIANGLE_FAN, 4);

    // Calculate vertices of a rotated arrow
    double p[2] = {0.0, 0.0};
    // Bottom contour
    (*vertices)[0].set(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
    RotateVec2D(size * -0.25, size * -0.5, h, p[0], p[1]);
    (*vertices)[1].set(static_cast<float>(x + p[0]), static_cast<float>(y + p[1]), static_cast<float>(z));
    RotateVec2D(size * 1.0, 0, h, p[0], p[1]);
    (*vertices)[2].set(static_cast<float>(x + p[0]), static_cast<float>(y + p[1]), static_cast<float>(z));
    RotateVec2D(size * -0.25, size * 0.5, h, p[0], p[1]);
    (*vertices)[3].set(static_cast<float>(x + p[0]), static_cast<float>(y + p[1]), static_cast<float>(z));

    // Top contour (copy bottom to z offset)
    (*vertices)[4].set((*vertices)[0][0], (*vertices)[0][1], static_cast<float>(z + WAYPOINT_HEIGHT));
    (*vertices)[5].set((*vertices)[1][0], (*vertices)[1][1], static_cast<float>(z + WAYPOINT_HEIGHT));
    (*vertices)[6].set((*vertices)[2][0], (*vertices)[2][1], static_cast<float>(z + WAYPOINT_HEIGHT));
    (*vertices)[7].set((*vertices)[3][0], (*vertices)[3][1], static_cast<float>(z + WAYPOINT_HEIGHT));

    // Indices, zigzag between top and bottom
    for (int i = 0; i < 4; i++)
    {
        (*indices_side)[static_cast<unsigned int>(i) * 2]     = 4 + static_cast<unsigned int>(i);
        (*indices_side)[static_cast<unsigned int>(i) * 2 + 1] = static_cast<unsigned int>(i);
    }
    // close to first vertices
    (*indices_side)[8] = 4;
    (*indices_side)[9] = 0;

    // Indices of the "roof" of the arrow
    (*indices_roof)[0] = 4;
    (*indices_roof)[1] = 5;
    (*indices_roof)[2] = 6;
    (*indices_roof)[3] = 7;

    // Finally create and add geometry
    osg::ref_ptr<osg::Geode>    geode  = new osg::Geode;
    osg::ref_ptr<osg::Geometry> geom[] = {new osg::Geometry, new osg::Geometry};
    geom[0]->setVertexArray(vertices.get());
    geom[0]->addPrimitiveSet(indices_side.get());
    geom[1]->setVertexArray(vertices.get());  // reuse vertex list from sides
    geom[1]->addPrimitiveSet(indices_roof.get());

    osg::ref_ptr<osg::Vec4Array> colorarray = new osg::Vec4Array;

    for (int i = 0; i < 2; i++)
    {
        geom[i]->setDataVariance(osg::Object::STATIC);
        geom[i]->setUseDisplayList(true);
        osgUtil::SmoothingVisitor::smooth(*geom[i], 0.0);  // calculate normals
        geom[i]->setDataVariance(osg::Object::STATIC);
        geode->addDrawable(geom[i]);
    }

    return geode;
}

void RouteWayPoints::SetWayPoints(roadmanager::Route* route)
{
    if (route == nullptr)
    {
        return;
    }

    group_all_wp_->removeChildren(0, group_all_wp_->getNumChildren());
    group_scenario_wp_->removeChildren(0, group_scenario_wp_->getNumChildren());
    group_minimal_wp_->removeChildren(0, group_minimal_wp_->getNumChildren());

    // First put all waypoints on ground
    for (int i = 0; i < static_cast<int>(route->all_waypoints_.size()); i++)
    {
        group_all_wp_->addChild(CreateWayPointGeometry(route->all_waypoints_[static_cast<unsigned int>(i)].GetX() - viewer_->origin_[0],
                                                       route->all_waypoints_[static_cast<unsigned int>(i)].GetY() - viewer_->origin_[1],
                                                       route->all_waypoints_[static_cast<unsigned int>(i)].GetZ(),
                                                       route->all_waypoints_[static_cast<unsigned int>(i)].GetH(),
                                                       0.75));
    }

    // Then add scenario waypoints
    for (int i = 0; i < static_cast<int>(route->scenario_waypoints_.size()); i++)
    {
        group_scenario_wp_->addChild(CreateWayPointGeometry(route->scenario_waypoints_[static_cast<unsigned int>(i)].GetX() - viewer_->origin_[0],
                                                            route->scenario_waypoints_[static_cast<unsigned int>(i)].GetY() - viewer_->origin_[1],
                                                            route->scenario_waypoints_[static_cast<unsigned int>(i)].GetZ(),
                                                            route->scenario_waypoints_[static_cast<unsigned int>(i)].GetH(),
                                                            1.5));
    }

    // First put all minimal on ground
    for (int i = 0; i < static_cast<int>(route->minimal_waypoints_.size()); i++)
    {
        group_minimal_wp_->addChild(CreateWayPointGeometry(route->minimal_waypoints_[static_cast<unsigned int>(i)].GetX() - viewer_->origin_[0],
                                                           route->minimal_waypoints_[static_cast<unsigned int>(i)].GetY() - viewer_->origin_[1],
                                                           route->minimal_waypoints_[static_cast<unsigned int>(i)].GetZ(),
                                                           route->minimal_waypoints_[static_cast<unsigned int>(i)].GetH(),
                                                           0.75));
    }

#if 0  // Keeping code below in case need arise to visualize minimal wp set on top
       // Then indicate minimal set with a smaller waypoint symbol on top
	for (int i = 0; i < (int)route->minimal_waypoints_.size(); i++)
	{
		group_->addChild(CreateWayPointGeometry(
			route->minimal_waypoints_[i].GetX(),
			route->minimal_waypoints_[i].GetY(),
			route->minimal_waypoints_[i].GetZ() + WAYPOINT_HEIGHT,
			route->minimal_waypoints_[i].GetH(), 0.5));
	}
#endif
}

int CarModel::AddWheel(osg::ref_ptr<osg::Node> carNode, const WheelInfo& wheelInfo)
{
    // Find wheel node
    std::vector<osg::Node*> nodes;
    FindNamedNodes          fnn(wheelInfo.name, nodes);
    carNode->accept(fnn);

    if (nodes.size() == 0)
    {
        return -1;
    }

    for (auto& node : nodes)
    {
        WheelCompound wc;

        osg::Group* group = dynamic_cast<osg::Group*>(node);

        std::string find_str("Grp_Wheel_");
        if (wheelInfo.name.compare(0, find_str.length(), find_str) == 0)
        {
            // Assume OpenMATERIAL3D structure
            if (group->getNumChildren() > 0 && group->getNumChildren() < 3)
            {
                wc.wpos          = new osg::MatrixTransform();
                wc.steering_part = new osg::MatrixTransform();
                wc.rolling_part  = new osg::MatrixTransform();

                // Determine Z offset from the first child's position
                auto wheel_pos    = group->getBound().center();
                wc.wheel_z_offset = wheel_pos.z();

                // Build wheel structure
                if (group->getNumChildren() == 1)
                {
                    wc.rolling_part->addChild(group->getChild(0));
                }
                else
                {
                    wc.steering_part->addChild(group->getChild(0));  // non-rolling parts (e.g., brake)
                    wc.rolling_part->addChild(group->getChild(1));   // rolling geometry
                }

                wc.steering_part->addChild(wc.rolling_part);
                wc.wpos->addChild(wc.steering_part);

                // Apply translation to wpos so we can pitch/roll it later
                wc.wpos->setMatrix(osg::Matrix::translate(wheel_pos));

                // Replace original group node
                osg::Group* parent = group->getParent(0);
                parent->addChild(wc.wpos);
                parent->removeChild(group);
            }
            else
            {
                LOG_WARN("Expected 1 or 2 wheel children of OpenMATERIAL3D wheel structure, found {}", group->getNumChildren());
                return -1;
            }
        }
        else
        {
            // assume esmini native wheel structure
            // create three matrix nodes: Wheel position, Steering, Rolling
            osg::MatrixTransform* mt = dynamic_cast<osg::MatrixTransform*>(node);
            if (mt == nullptr)
            {
                LOG_WARN("Expected osg::MatrixTransform wheel node, found {}", nodes[0]->className());
                return -1;
            }

            // osg::ref_ptr<osg::MatrixTransform> wpos = new osg::MatrixTransform;
            wc.wpos          = new osg::MatrixTransform();
            wc.steering_part = new osg::MatrixTransform();
            wc.rolling_part  = new osg::MatrixTransform();

            // move translation from wheel node to parent position node
            osg::Matrix m = mt->getMatrix();
            wc.wpos->setMatrix(osg::Matrix::translate(m.getTrans()));
            wc.wheel_z_offset = m.getTrans().z();
            m.setTrans(0.0, 0.0, 0.0);
            mt->setMatrix(m);

            wc.rolling_part->addChild(node);
            wc.steering_part->addChild(wc.rolling_part);
            wc.wpos->addChild(wc.steering_part);

            // replace original wheel node with the new structure
            group->getParent(0)->addChild(wc.wpos);
            group->getParent(0)->removeChild(node);
        }

        // Some logic to assure that front/rear wheels are in correct order
        // (left to right when looking forward)
        if (wheelInfo.front_wheel)
        {
            if (front_wheel_.empty())
            {
                front_wheel_.push_back(wc);
            }
            else if (wheelInfo.index == 0)
            {
                front_wheel_.insert(front_wheel_.begin(), wc);
            }
            else
            {
                front_wheel_.push_back(wc);
            }
        }
        else
        {
            if (rear_wheel_.empty())
            {
                rear_wheel_.push_back(wc);
            }
            else if (wheelInfo.index == 0)
            {
                rear_wheel_.insert(rear_wheel_.begin(), wc);
            }
            else
            {
                rear_wheel_.push_back(wc);
            }
        }
    }

    return 0;
}

std::string LightTypeInd2Str(Object::VehicleLightType type)
{
    switch (type)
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

void CarModel::AddLights(osg::ref_ptr<osg::Group> group, bool show_lights)
{
    // Early exit if the group is invalid
    if (!group)
    {
        LOG_WARN("Invalid group provided to AddLights - skipping light addition.");
        return;
    }
    for (size_t j = 0; j < static_cast<size_t>(Object::VehicleLightType::VEHICLE_LIGHT_SIZE); j++)
    {
        std::string lightName = LightTypeInd2Str(static_cast<Object::VehicleLightType>(j));

        if (lightName == LightTypeInd2Str(Object::VehicleLightType::UNDEFINED))
        {
            continue;
        }
        // Skip fog lights and warning lights as they are combinations of other lights
        if (lightName == LightTypeInd2Str(Object::VehicleLightType::FOG_LIGHTS) ||
            lightName == LightTypeInd2Str(Object::VehicleLightType::WARNING_LIGHTS))
        {
            light_material_.push_back(nullptr);
            continue;
        }

        // Find light node
        std::vector<osg::Group*> nodes;
        FindNamedGeode           fnn(lightName, nodes, true);
        group->accept(fnn);

        if (nodes.empty())
        {
            light_material_.push_back(nullptr);
            if (show_lights)
            {
                LOG_WARN("Missing light material node {} itself in vehicle model {} - ignoring visualization", lightName, group->getName());
            }
            continue;
        }

        // Process each found node, assume structure is Geode (with given name) -> Geometry -> StateSet -> Material
        bool materialFound = false;
        for (size_t i = 0; i < nodes.size(); i++)
        {
            if (nodes[i]->asGeode() == nullptr || nodes[i]->getNumChildren() == 0 || nodes[i]->getChild(0)->asGeometry() == nullptr)
            {
                continue;
            }

            osg::Geode*    geode = static_cast<osg::Geode*>(nodes[i]);
            osg::Geometry* geom  = static_cast<osg::Geometry*>(nodes[i]->getChild(0));
            light_material_.push_back(static_cast<osg::Material*>(geom->getOrCreateStateSet()->getAttribute(osg::StateAttribute::MATERIAL)));
            LOG_DEBUG("Found {} material in {}", lightName, group->getName());
            geode->setNodeMask(roadgeom::NodeMask::NODE_MASK_LIGHT_STATE);
            materialFound = true;
            break;  // Stop searching once the correct material is found
        }

        if (!materialFound)
        {
            light_material_.push_back(nullptr);
            LOG_WARN("Missing light material {} in vehicle model {} - ignoring visualization", lightName, group->getName());
        }
    }
}

EntityModel::EntityModel(Viewer*                  viewer,
                         osg::ref_ptr<osg::Group> group,
                         osg::ref_ptr<osg::Group> parent,
                         osg::ref_ptr<osg::Group> trail_parent,
                         osg::ref_ptr<osg::Group> traj_parent,
                         osg::ref_ptr<osg::Node>  dot_node,
                         osg::ref_ptr<osg::Group> route_waypoint_parent,
                         osg::Vec4                trail_color,
                         std::string              name)
{
    (void)dot_node;
    if (!group)
    {
        return;
    }
    name_   = name;
    group_  = group;
    parent_ = parent;
    viewer_ = viewer;

    // Add LevelOfDetail node
    lod_ = new osg::LOD();
    lod_->setRange(0, 0, LOD_DIST);
    lod_->setName(name);
    parent_of_model_and_shadows_ = new osg::Group();
    parent_of_model_and_shadows_->setName(name + "_parent_of_model_and_shadows");
    lod_->addChild(parent_of_model_and_shadows_);

    // Add transform node
    txNode_ = new osg::PositionAttitudeTransform();
    txNode_->addChild(group);
    txNode_->setName(name);
    parent_of_model_and_shadows_->addChild(txNode_);
    parent_->addChild(lod_);

    // Add trajectory placeholder
    trajectory_ = std::make_unique<Trajectory>(traj_parent, viewer_);

    state_set_   = 0;
    blend_color_ = 0;

    // Prepare trail of dots
    trail_ = std::make_unique<PolyLine>(viewer_, trail_parent, nullptr, trail_color, TRAIL_WIDTH, TRAIL_DOT3D_SIZE, true);
    trail_->SetNodeMaskLines(NodeMask::NODE_MASK_TRAIL_LINES);
    trail_->SetNodeMaskDots(NodeMask::NODE_MASK_TRAIL_DOTS);

    routewaypoints_ = std::make_unique<RouteWayPoints>(route_waypoint_parent, trail_color, viewer_);
}

EntityModel::~EntityModel()
{
    if (parent_)
    {
        parent_->removeChild(txNode_);
    }

    if (shadow_model_ != nullptr)
    {
        delete shadow_model_;
        shadow_model_ = nullptr;
    }

    if (shadow_bb_ != nullptr)
    {
        delete shadow_bb_;
        shadow_bb_ = nullptr;
    }
}

MovingModel::MovingModel(Viewer*                  viewer,
                         osg::ref_ptr<osg::Group> group,
                         osg::ref_ptr<osg::Group> parent,
                         osg::ref_ptr<osg::Group> trail_parent,
                         osg::ref_ptr<osg::Group> traj_parent,
                         osg::ref_ptr<osg::Node>  dot_node,
                         osg::ref_ptr<osg::Group> route_waypoint_parent,
                         osg::Vec4                trail_color,
                         std::string              name)
    : EntityModel(viewer, group, parent, trail_parent, traj_parent, dot_node, route_waypoint_parent, trail_color, name)
{
    road_sensor_      = nullptr;
    lane_sensor_      = nullptr;
    route_sensor_     = nullptr;
    trail_sensor_     = nullptr;
    lookahead_sensor_ = nullptr;
}

CarModel::CarModel(Viewer*                  viewer,
                   osg::ref_ptr<osg::Group> group,
                   osg::ref_ptr<osg::Group> parent,
                   osg::ref_ptr<osg::Group> trail_parent,
                   osg::ref_ptr<osg::Group> traj_parent,
                   osg::ref_ptr<osg::Node>  dot_node,
                   osg::ref_ptr<osg::Group> route_waypoint_parent,
                   osg::Vec4                trail_color,
                   std::string              name,
                   bool                     show_lights)
    : MovingModel(viewer, group, parent, trail_parent, traj_parent, dot_node, route_waypoint_parent, trail_color, name)
{
    wheel_angle_ = 0;
    wheel_rot_   = 0;

    const std::vector<std::vector<WheelInfo>> wheel_groups = {
        {{"wheel_fl", true, 0}, {"wheel_fr", true, 1}, {"wheel_rr", false, 1}, {"wheel_rl", false, 0}},
        {{"Grp_Wheel_0_0", true, 1}, {"Grp_Wheel_0_1", true, 0}, {"Grp_Wheel_1_0", false, 1}, {"Grp_Wheel_1_1", false, 0}},
    };
    osg::ref_ptr<osg::Group> retval;
    osg::ref_ptr<osg::Node>  car_node    = txNode_->getChild(0);
    bool                     wheel_found = false;

    for (const auto& wheel_group : wheel_groups)
    {
        for (const auto& wheel : wheel_group)
        {
            if (AddWheel(car_node, wheel) != 0)
            {
                if (wheel_found)
                {
                    LOG_WARN("Failed to find additional wheel {}", wheel.name);
                }
                else
                {
                    LOG_DEBUG("Failed to find first wheel in group {}", wheel.name);
                }
            }
            else
            {
                wheel_found = true;
            }
        }

        if (wheel_found)
        {
            // done when found at least one wheel in group
            break;
        }
    }

    if (!wheel_found)
    {
        LOG_DEBUG("No wheels found on {}. If unexpected, check first wheel element name in model structure", car_node->getName());
    }

    // Add light material
    AddLights(group_, show_lights);
}

CarModel::~CarModel()
{
    front_wheel_.clear();
    rear_wheel_.clear();

    if (road_sensor_)
    {
        delete road_sensor_;
    }
    if (route_sensor_)
    {
        delete route_sensor_;
    }
    if (lane_sensor_)
    {
        delete lane_sensor_;
    }
    if (trail_sensor_)
    {
        delete trail_sensor_;
    }
    if (lookahead_sensor_)
    {
        delete lookahead_sensor_;
    }
    for (auto& sensor : custom_sensor_)
    {
        delete sensor;
    }
}

void EntityModel::UpdatePositionAndOrientation(roadmanager::Position* pos)
{
    txNode_->setPosition(osg::Vec3(static_cast<float>(pos->GetX() - viewer_->origin_[0]),
                                   static_cast<float>(pos->GetY() - viewer_->origin_[1]),
                                   static_cast<float>(pos->GetZ())));

    quat_.makeRotate(pos->GetR(),
                     osg::Vec3(osg::X_AXIS),  // Roll
                     pos->GetP(),
                     osg::Vec3(osg::Y_AXIS),  // Pitch
                     pos->GetH(),
                     osg::Vec3(osg::Z_AXIS)  // Heading
    );

    txNode_->setAttitude(quat_);

    if (shadow_bb_ != nullptr)
    {
        shadow_bb_->UpdatePositionAndOrientation(pos, viewer_->origin_[0], viewer_->origin_[1]);
    }
    if (shadow_model_ != nullptr)
    {
        shadow_model_->UpdatePositionAndOrientation(pos, viewer_->origin_[0], viewer_->origin_[1]);
    }
}

const osg::Vec3d* viewer::EntityModel::GetPosition() const
{
    if (txNode_ != nullptr)
    {
        return &txNode_->getPosition();
    }

    LOG_ERROR("Unexpected missing transform node in EntityModel {}", name_);
    return nullptr;
}

void CarModel::UpdateLight(Object::VehicleLightStatus* vehicle_lights_status)
{
    for (size_t i = 0; i < static_cast<size_t>(Object::VehicleLightType::VEHICLE_LIGHT_SIZE); i++)
    {
        auto& light = vehicle_lights_status[i];

        if (light.type == Object::VehicleLightType::UNDEFINED || light.type == Object::VehicleLightType::WARNING_LIGHTS ||
            light.type == Object::VehicleLightType::FOG_LIGHTS)
        {
            continue;
        }

        osg::Vec4d diffuseRgb(light.rgb[0], light.rgb[1], light.rgb[2], 1.0);
        osg::Vec4d emissionRgb(light.emission[0], light.emission[1], light.emission[2], 1.0);

        UpdateLightMaterial(light.type, diffuseRgb, emissionRgb);
    }
}

void CarModel::UpdateLightMaterial(Object::VehicleLightType light_type, const osg::Vec4d& diffuse_rgb, const osg::Vec4d& emission_rgb)
{
    if (light_material_[static_cast<size_t>(light_type)] != nullptr)
    {
        light_material_[static_cast<size_t>(light_type)]->setDiffuse(osg::Material::FRONT_AND_BACK, diffuse_rgb);
        light_material_[static_cast<size_t>(light_type)]->setEmission(osg::Material::FRONT_AND_BACK, emission_rgb);
        light_material_[static_cast<size_t>(light_type)]->setAmbient(osg::Material::FRONT_AND_BACK, diffuse_rgb);
    }
    else
    {
        LOG_DEBUG("Missing light node - {} - ignoring visualization", LightTypeInd2Str(light_type));
    }
}

void CarModel::UpdateWheels(double wheel_angle, double wheel_rotation, double wheelbase, double wheeltrack, double pitch_angle, double roll_angle)
{
    // Update wheel angles and rotation for front wheels
    wheel_angle_ = wheel_angle;
    wheel_rot_   = wheel_rotation;

    double roll_z_offset = tan(roll_angle) * wheeltrack / 2;

    for (size_t i = 0; i < front_wheel_.size(); i++)
    {
        auto   fw_m           = front_wheel_[i].wpos->getMatrix();
        auto   pos            = fw_m.getTrans();
        double pitch_z_offset = tan(pitch_angle) * wheelbase;

        if (i == 0)
        {
            pos.z() = front_wheel_[i].wheel_z_offset + pitch_z_offset - roll_z_offset;
        }
        else
        {
            pos.z() = front_wheel_[i].wheel_z_offset + pitch_z_offset + roll_z_offset;
        }

        fw_m.setTrans(pos);
        front_wheel_[i].wpos->setMatrix(fw_m);
        front_wheel_[i].steering_part->setMatrix(osg::Matrix::rotate(wheel_angle_, 0, 0, 1));
        front_wheel_[i].rolling_part->setMatrix(osg::Matrix::rotate(wheel_rot_, 0, 1, 0));
    }

    for (size_t i = 0; i < rear_wheel_.size(); i++)
    {
        auto rw_m = rear_wheel_[i].wpos->getMatrix();
        auto pos  = rw_m.getTrans();

        if (i == 0)
        {
            pos.z() = rear_wheel_[i].wheel_z_offset - roll_z_offset;
        }
        else
        {
            pos.z() = rear_wheel_[i].wheel_z_offset + roll_z_offset;
        }

        rw_m.setTrans(pos);
        rear_wheel_[i].wpos->setMatrix(rw_m);
        rear_wheel_[i].rolling_part->setMatrix(osg::Matrix::rotate(wheel_rot_, 0, 1, 0));
    }
}

void CarModel::UpdateWheelsDelta(double wheel_angle, double wheel_rotation_delta)
{
    UpdateWheels(wheel_angle, wheel_rot_ + wheel_rotation_delta);
}

void CarModel::UpdatePitchAndRoll(double pitch, double roll)
{
    txVehicleDynamics_->setAttitude(osg::Quat(roll,
                                              osg::Vec3(osg::X_AXIS),  // Roll
                                              pitch,
                                              osg::Vec3(osg::Y_AXIS),  // Pitch
                                              0,
                                              osg::Vec3(osg::Z_AXIS)));  // Heading
}

void MovingModel::ShowRouteSensor(bool mode)
{
    if (mode == true)
    {
        route_sensor_->group_->setNodeMask(lane_sensor_->group_->getNodeMask());
    }
    else
    {
        route_sensor_->group_->setNodeMask(0x0);
    }
}

void EntityModel::SetTransparency(double factor)
{
    if (factor < 0.0 || factor > 1.0)
    {
        LOG_INFO("Clamping transparency factor {:.2f} to [0:1]", factor);
        factor = CLAMP(factor, 0.0, 1.0);
    }

    if (factor < SMALL_NUMBER)
    {
        blend_func_->setFunction(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }
    else
    {
        blend_func_->setFunction(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
        blend_color_->setConstantColor(osg::Vec4(1.0f, 1.0f, 1.0f, 1.0f - static_cast<float>(factor)));
    }
}

Viewer::FetchImage::FetchImage(Viewer* viewer)
{
    image_                  = new osg::Image;
    viewer_                 = viewer;
    viewer_->capturedImage_ = {0, 0, 0, 0, 0};
}

void Viewer::FetchImage::operator()(osg::RenderInfo& renderInfo) const
{
    if (viewer_ != nullptr && !viewer_->GetQuitRequest() && viewer_->IsOffScreenRequested())
    {
        osg::Camera*   camera   = renderInfo.getCurrentCamera();
        osg::Viewport* viewport = camera ? camera->getViewport() : 0;

        if (viewport && image_.valid())
        {
            viewer_->imageMutex.Lock();

            image_->readPixels(int(viewport->x()),
                               int(viewport->y()),
                               int(viewport->width()),
                               int(viewport->height()),
                               GL_BGR,  // only GL_RGB and GL_BGR supported for now
                               GL_UNSIGNED_BYTE);

            if (image_->getPixelFormat() == GL_RGB || image_->getPixelFormat() == GL_BGR)
            {
                viewer_->capturedImage_.width       = image_->s();
                viewer_->capturedImage_.height      = image_->t();
                viewer_->capturedImage_.pixelSize   = 3;
                viewer_->capturedImage_.pixelFormat = static_cast<int>(image_->getPixelFormat());
                viewer_->capturedImage_.data        = image_->data();

                if (viewer_->GetSaveImagesToFile() != 0)
                {
                    static char filename[64];
                    snprintf(filename, 64, "screen_shot_%05d.tga", viewer_->captureCounter_);
                    SE_WriteTGA(filename,
                                viewer_->capturedImage_.width,
                                viewer_->capturedImage_.height,
                                viewer_->capturedImage_.data,
                                viewer_->capturedImage_.pixelSize,
                                viewer_->capturedImage_.pixelFormat,
                                true);
                    viewer_->captureCounter_++;

                    // If not continuous (-1), decrement frame counter
                    if (viewer_->GetSaveImagesToFile() > 0)
                    {
                        viewer_->SaveImagesToFile(viewer_->GetSaveImagesToFile() - 1);
                    }
                }
            }
            else
            {
                printf("Unsupported pixel format 0x%x\n", image_->getPixelFormat());
                viewer_->capturedImage_ = {0, 0, 0, 0, 0};  // Reset image data
            }

            if (viewer_->imgCallback_.func != nullptr)
            {
                viewer_->imgCallback_.func(&viewer_->capturedImage_, viewer_->imgCallback_.data);
            }

            viewer_->imageMutex.Unlock();
        }
    }
    else
    {
        viewer_->capturedImage_.data = nullptr;
    }

    viewer_->frameCounter_++;

    viewer_->renderSemaphore.Release();  // Lower flag to indicate rendering done
}

int Viewer::InitTraits(osg::ref_ptr<osg::GraphicsContext::Traits> traits,
                       int                                        x,
                       int                                        y,
                       int                                        w,
                       int                                        h,
                       int                                        samples,
                       bool                                       decoration,
                       int                                        screenNum,
                       bool                                       headless)
{
    traits->x             = x;
    traits->y             = y;
    traits->width         = w;
    traits->height        = h;
    traits->stencil       = 8;
    traits->samples       = static_cast<unsigned int>(samples);
    traits->sampleBuffers = (traits->samples > 0) ? 1 : 0;
    traits->sharedContext = 0;
    traits->readDISPLAY();
    traits->screenNum = screenNum;
    traits->setUndefinedScreenDetailsToDefaultScreen();

    osg::GraphicsContext::WindowingSystemInterface* wsi = osg::GraphicsContext::getWindowingSystemInterface();
    unsigned int                                    width, height;
    wsi->getScreenResolution(traits->displayNum, width, height);
    if (traits->width <= 0)
        traits->width = static_cast<int>(width);
    if (traits->height <= 0)
        traits->height = static_cast<int>(height);

    if (headless)
    {
        // Setup off-screen rendering only, no window on screen
        traits->windowDecoration = false;
        traits->doubleBuffer     = false;
        traits->pbuffer          = true;
    }
    else
    {
        traits->windowDecoration = decoration;
        traits->doubleBuffer     = true;
    }

    return 0;
}

Viewer::Viewer(roadmanager::OpenDrive* odrManager,
               const char*             modelFilename,
               const char*             scenarioFilename,
               const char*             exe_path,
               osg::ArgumentParser     arguments,
               SE_Options*             opt,
               bool                    overlay)
{
    (void)scenarioFilename;
    odrManager_ = odrManager;
    std::string arg_str;

    // suppress OSG info messages
    osg::setNotifyLevel(osg::NotifySeverity::WARN);

    lodScale_                     = LOD_SCALE_DEFAULT;
    currentCarInFocus_            = -1;
    keyUp_                        = false;
    keyDown_                      = false;
    keyLeft_                      = false;
    keyRight_                     = false;
    quit_request_                 = false;
    camMode_                      = osgGA::RubberbandManipulator::RB_MODE_ORBIT;
    environment_                  = NULL;
    roadGeom                      = NULL;
    captureCounter_               = 0;
    frameCounter_                 = 0;
    lightCounter_                 = 1;  // one default light in osg viewer
    saveImagesToFile_             = 0;
    osg_screenshot_event_handler_ = false;
    imgCallback_                  = {nullptr, nullptr};
    winDim_                       = {-1, -1, -1, -1};
    time_                         = 0.0;
    frictionScaleFactor_          = 1.0;                    // default friction scale factor
    fogColor_                     = {0.75f, 0.75f, 0.75f};  // Default fog color, average of color_background
    showLights_                   = false;
    clearColorSet_                = false;
#ifdef _USE_IMPLOT
    imguiOverlay_ = nullptr;
#endif  // _USE_IMPLOT

    bool decoration = true;
    int  screenNum  = -1;

    int aa_mode = DEFAULT_AA_MULTISAMPLES;
    if (opt && (arg_str = opt->GetOptionValue("aa_mode")) != "")
    {
        aa_mode = atoi(arg_str.c_str());
    }

    while (arguments.read("--window", winDim_.x, winDim_.y, winDim_.w, winDim_.h))
    {
    }

    while (arguments.read("--borderless-window", winDim_.x, winDim_.y, winDim_.w, winDim_.h))
    {
        decoration = false;
    }

    while (arguments.read("--screen", screenNum))
    {
    }

    arguments.getApplicationUsage()->addCommandLineOption("--lodScale <number>", "LOD Scale");
    arguments.read("--lodScale", lodScale_);

    // set the scene to render
    rootnode_ = new osg::MatrixTransform;

    // Instantiate the window
    osg::ref_ptr<osg::GraphicsContext::Traits> traits = new osg::GraphicsContext::Traits;
    InitTraits(traits, winDim_.x, winDim_.y, winDim_.w, winDim_.h, aa_mode, decoration, screenNum, opt->GetOptionSet("headless"));

    osg::ref_ptr<osg::GraphicsContext> gc = osg::GraphicsContext::createGraphicsContext(traits.get());

    if (!gc.valid())
    {
        // Viewer failed to create graphics context. Probably Anti Aliasing is not supported on executing platform.
        // Make another attempt without AA
        LOG_ERROR(
            "Failed to create window {} {} {} {}. Maybe the Anti Aliasing setting ({} multisamples) is not supported. Making another attempt without Anti-Alias and on first screen.",
            winDim_.x,
            winDim_.y,
            winDim_.w,
            winDim_.h,
            aa_mode);

        InitTraits(traits, winDim_.x, winDim_.y, winDim_.w, winDim_.h, 0, decoration, 0, opt->GetOptionSet("headless"));

        gc = osg::GraphicsContext::createGraphicsContext(traits.get());

        if (!gc.valid())
        {
            LOG_ERROR("Failed 2nd attempt to create viewer, giving up. Try --headless option to run without viewer");
            return;
        }
    }

    osgViewer::GraphicsWindow* gw = dynamic_cast<osgViewer::GraphicsWindow*>(gc.get());
    if (!opt->GetOptionSet("headless") && gw == nullptr)
    {
        LOG_ERROR("Failed to create viewer window {} {} {} {}. Try --headless option to run without window",
                  winDim_.x,
                  winDim_.y,
                  winDim_.w,
                  winDim_.h);
        return;
    }

    LOG_INFO("Window created at {},{} with size {},{}", MAX(0, traits->x), MAX(0, traits->y), traits->width, traits->height);

    osgViewer_ = new osgViewer::Viewer;
    if (osgViewer_ == nullptr)
    {
        LOG_ERROR("Failed to initialize OSG viewer");
        return;
    }

    osg::ref_ptr<osg::Camera> camera = osgViewer_->getCamera();

    camera->setGraphicsContext(gc);
    camera->setClearMask(GL_DEPTH_BUFFER_BIT | GL_COLOR_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    camera->setComputeNearFarMode(osg::CullSettings::DO_NOT_COMPUTE_NEAR_FAR);
    camera->setProjectionMatrixAsPerspective(30.0f, static_cast<double>(traits->width) / static_cast<double>(traits->height), 0.5, 1E5);
    camera->setViewport(new osg::Viewport(0, 0, traits->width, traits->height));
    camera->getOrCreateStateSet()->setMode(GL_DEPTH_TEST, osg::StateAttribute::ON);
    camera->setLODScale(lodScale_);

    osgViewer_->setCamera(camera.get());

    envGroup_ = new osg::Group;
    envGroup_->setNodeMask(NodeMask::NODE_MASK_ENV_MODEL);
    env_origin2odr_ = new osg::MatrixTransform;
    envGroup_->addChild(env_origin2odr_);  // add a subnode for all elements translated from OpenDRIVE origin
    rootnode_->addChild(envGroup_);
    root_origin2odr_ = new osg::MatrixTransform;
    rootnode_->addChild(root_origin2odr_);

    ClearNodeMaskBits(NodeMask::NODE_MASK_TRAIL_LINES);  // hide trails per default
    ClearNodeMaskBits(NodeMask::NODE_MASK_TRAIL_DOTS);
    ClearNodeMaskBits(NodeMask::NODE_MASK_OSI_LINES);
    ClearNodeMaskBits(NodeMask::NODE_MASK_OSI_POINTS);
    ClearNodeMaskBits(NodeMask::NODE_MASK_OBJECT_SENSORS);
    ClearNodeMaskBits(NodeMask::NODE_MASK_ODR_FEATURES);
    ClearNodeMaskBits(NodeMask::NODE_MASK_ENTITY_BB);
    ClearNodeMaskBits(NodeMask::NODE_MASK_ENTITY_BB_FILLED);
    ClearNodeMaskBits(NodeMask::NODE_MASK_INFO_PER_OBJ);
    SetNodeMaskBits(NodeMask::NODE_MASK_ENTITY_MODEL);
    SetNodeMaskBits(NodeMask::NODE_MASK_INFO);
    SetNodeMaskBits(NodeMask::NODE_MASK_TRAJECTORY_LINES);
    SetNodeMaskBits(NodeMask::NODE_MASK_ROUTE_WAYPOINTS);
    SetNodeMaskBits(NodeMask::NODE_MASK_OBJ_OUTLINE);

    ClearNodeMaskBits(NodeMask::NODE_MASK_LIGHT_STATE);

    roadSensors_ = new osg::Group;
    roadSensors_->setNodeMask(NodeMask::NODE_MASK_ODR_FEATURES);
    root_origin2odr_->addChild(roadSensors_);
    trails_ = new osg::Group;
    root_origin2odr_->addChild(trails_);
    odrLines_ = new osg::Group;
    root_origin2odr_->addChild(odrLines_);
    osiFeatures_ = new osg::Group;
    root_origin2odr_->addChild(osiFeatures_);
    trajectoryLines_ = new osg::Group;
    trajectoryLines_->setNodeMask(NodeMask::NODE_MASK_TRAJECTORY_LINES);
    root_origin2odr_->addChild(trajectoryLines_);
    routewaypoints_ = new osg::Group;
    routewaypoints_->setNodeMask(NodeMask::NODE_MASK_ROUTE_WAYPOINTS);
    root_origin2odr_->addChild(routewaypoints_);

    exe_path_ = exe_path;

    // establish origin of the road network, pick coordinates of the first lane OSI point
    if (odrManager_->GetNumOfRoads() > 0)
    {
        if (odrManager_->GetRoadByIdx(0))
        {
            if (odrManager_->GetRoadByIdx(0)->GetLaneSectionByIdx(0))
            {
                if (odrManager_->GetRoadByIdx(0)->GetLaneSectionByIdx(0)->GetLaneByIdx(0))
                {
                    origin_[0] = odrManager_->GetRoadByIdx(0)->GetLaneSectionByIdx(0)->GetLaneByIdx(0)->GetOSIPoints()->GetXfromIdx(0);
                    origin_[1] = odrManager_->GetRoadByIdx(0)->GetLaneSectionByIdx(0)->GetLaneByIdx(0)->GetOSIPoints()->GetYfromIdx(0);
                }
            }
        }
    }

    // add environment
    if (modelFilename != 0 && strcmp(modelFilename, ""))
    {
        bool        found     = false;
        std::string file_path = LocateFile(modelFilename, {}, "Environment 3D model", found);
        if (found)
        {
            if (LoadEnvironment(file_path.c_str()) == 0)
            {
                LOG_INFO("Loaded scenegraph: {}", file_path);
                envGroup_->addChild(environment_);
            }
            else
            {
                LOG_ERROR("Environment 3D model file {} found, but failed to load", file_path);
            }
        }
    }

    bool gen_road_surface = (environment_ == nullptr || opt->GetOptionSet("enforce_generate_model")) && odrManager->GetNumOfRoads() > 0;
    bool gen_road_objects = !(opt && opt->GetOptionSet("generate_no_road_objects"));
    roadGeom              = std::make_unique<RoadGeom>(odrManager, environment_, origin_, gen_road_surface, gen_road_objects, exe_path_);

    if (roadGeom->root_ != nullptr)
    {
        // Refer to generated road model as environment
        environment_ = roadGeom->root_;
        env_origin2odr_->addChild(environment_);
    }
    if (roadGeom->GetSignalBoundingBoxes() != nullptr)
    {
        root_origin2odr_->addChild(roadGeom->GetSignalBoundingBoxes());
    }

    // Since the generated 3D model is based on OSI features, let's hide those
    ClearNodeMaskBits(NodeMask::NODE_MASK_ODR_FEATURES);
    ClearNodeMaskBits(NodeMask::NODE_MASK_OSI_LINES);

    env_origin2odr_->setMatrix(osg::Matrix::translate(origin_));
    root_origin2odr_->setMatrix(osg::Matrix::translate(origin_));

    if (odrManager->GetNumOfRoads() > 0 && !CreateRoadLines(this, odrManager))
    {
        LOG_ERROR("Viewer::Viewer Failed to create road lines!");
    }

    if (odrManager->GetNumOfRoads() > 0 && !CreateRoadMarkLines(odrManager))
    {
        LOG_ERROR("Viewer::Viewer Failed to create road mark lines!");
    }

    if (roadGeom && opt && (opt->GetOptionSet("save_generated_model")))
    {
        // If road model was generated AND user want to save it
        if (SE_Env::Inst().GetOptions().GetOptionSet("save_generated_model"))
        {
            roadGeom->SaveToFileAll("generated_road.osgb");
        }
    }

    if (roadGeom && opt && (opt->GetOptionSet("save_generated_model_visible")))
    {
        // If road model was generated AND user want to save it
        if (SE_Env::Inst().GetOptions().GetOptionSet("save_generated_model_visible"))
        {
            roadGeom->SaveToFileVisible("generated_road_visible.osgb", GetNodeMask());
        }
    }

    osgViewer_->setSceneData(rootnode_);

    osgViewer_->addEventHandler(new ViewerEventHandler(this));

    // add the window size toggle handler
    osgViewer_->addEventHandler(new osgViewer::WindowSizeHandler);

    // add the stats handler
    osgViewer_->addEventHandler(new osgViewer::StatsHandler);

#if 1
    // add the thread model handler
    osgViewer_->addEventHandler(new osgViewer::ThreadingHandler);
#else
    // If we see problem with chrashes when manipulating graphic nodes or states, in spite of
    // trying to use callback mechanisms, then locking to single thread might be a solution.

    // Hard code single thread model. Can't get setDataVariance(DYNAMIC)
    // to work with some state changes. And callbacks for all possible
    // nodes would be too much overhead. Solve when needed.
    osgViewer_->setThreadingModel(osgViewer::ViewerBase::SingleThreaded);
#endif

    // add the help handler
    osgViewer_->addEventHandler(new osgViewer::HelpHandler(arguments.getApplicationUsage()));

    // add the record camera path handler
    osgViewer_->addEventHandler(new osgViewer::RecordCameraPathHandler);

    // add the LOD Scale handler
    osgViewer_->addEventHandler(new osgViewer::LODScaleHandler);

    osgViewer_->setReleaseContextAtEndOfFrameHint(false);

    // Handle arguments
    // Copy argument handling from osgViewer. Unfortunately we can't use osgViewer(arguments) constructor
    // since it will create the window without checking compatibility, e.g. antialias support
    while (arguments.read("--SingleThreaded"))
        osgViewer_->setThreadingModel(osgViewer::ViewerBase::ThreadingModel::SingleThreaded);
    while (arguments.read("--CullDrawThreadPerContext"))
        osgViewer_->setThreadingModel(osgViewer::ViewerBase::ThreadingModel::CullDrawThreadPerContext);
    while (arguments.read("--DrawThreadPerContext"))
        osgViewer_->setThreadingModel(osgViewer::ViewerBase::ThreadingModel::DrawThreadPerContext);
    while (arguments.read("--CullThreadPerCameraDrawThreadPerContext"))
        osgViewer_->setThreadingModel(osgViewer::ViewerBase::ThreadingModel::CullThreadPerCameraDrawThreadPerContext);

    std::string colorStr;
    clearColorSet_ = arguments.read("--clear-color", colorStr);
    if (clearColorSet_)
    {
        float r, g, b;
        float a   = 1.0f;
        int   cnt = sscanf(colorStr.c_str(), "%f,%f,%f,%f", &r, &g, &b, &a);
        if (cnt == 3 || cnt == 4)
        {
            camera->setClearColor(osg::Vec4(r, g, b, a));
        }
        else
        {
            LOG_WARN("Invalid clear color \"{}\" - setting some default", colorStr);
            clearColorSet_ = false;
        }
    }

    // Setup the camera models
    nodeTrackerManipulator_ = new osgGA::NodeTrackerManipulator;
    nodeTrackerManipulator_->setTrackerMode(osgGA::NodeTrackerManipulator::NODE_CENTER);
    nodeTrackerManipulator_->setRotationMode(osgGA::NodeTrackerManipulator::ELEVATION_AZIM);
    nodeTrackerManipulator_->setVerticalAxisFixed(true);
    nodeTrackerManipulator_->setWheelZoomFactor(-1 * nodeTrackerManipulator_->getWheelZoomFactor());  // inverse scroll wheel

    osg::ref_ptr<osgGA::TrackballManipulator> trackBallManipulator;
    trackBallManipulator = new osgGA::TrackballManipulator;
    trackBallManipulator->setVerticalAxisFixed(true);
    trackBallManipulator->setWheelZoomFactor(-1 * trackBallManipulator->getWheelZoomFactor());  // inverse scroll wheel

    osg::ref_ptr<osgGA::OrbitManipulator> orbitManipulator;
    orbitManipulator = new osgGA::OrbitManipulator;
    orbitManipulator->setVerticalAxisFixed(true);
    orbitManipulator->setWheelZoomFactor(-1 * orbitManipulator->getWheelZoomFactor());  // inverse scroll wheel

    osg::ref_ptr<osgGA::TerrainManipulator> terrainManipulator;
    terrainManipulator = new osgGA::TerrainManipulator();
    terrainManipulator->setWheelZoomFactor(-1 * terrainManipulator->getWheelZoomFactor());  // inverse scroll wheel

    rubberbandManipulator_ = new osgGA::RubberbandManipulator(static_cast<unsigned int>(camMode_), origin_, time_);
    SetCameraTrackNode(envGroup_, true);

    {
        osg::ref_ptr<osgGA::KeySwitchMatrixManipulator> keyswitchManipulator = new osgGA::KeySwitchMatrixManipulator;

        keyswitchManipulator->addMatrixManipulator('1', "Rubberband", rubberbandManipulator_.get());
        keyswitchManipulator->addMatrixManipulator('2', "Flight", new osgGA::FlightManipulator());
        keyswitchManipulator->addMatrixManipulator('3', "Drive", new osgGA::DriveManipulator());
        keyswitchManipulator->addMatrixManipulator('4', "Terrain", terrainManipulator.get());
        keyswitchManipulator->addMatrixManipulator('5', "Orbit", orbitManipulator.get());
        keyswitchManipulator->addMatrixManipulator('6', "FirstPerson", new osgGA::FirstPersonManipulator());
        keyswitchManipulator->addMatrixManipulator('7', "Spherical", new osgGA::SphericalManipulator());
        keyswitchManipulator->addMatrixManipulator('8', "NodeTracker", nodeTrackerManipulator_.get());
        keyswitchManipulator->addMatrixManipulator('9', "Trackball", trackBallManipulator.get());

        osgViewer_->setCameraManipulator(keyswitchManipulator.get());
    }

    // add the state manipulator
    osg::ref_ptr<osgGA::StateSetManipulator> stateSetManipulator = new osgGA::StateSetManipulator(camera->getOrCreateStateSet());
    osgViewer_->addEventHandler(stateSetManipulator);

    if (SE_Env::Inst().GetOptions().GetOptionSet("wireframe"))
    {
        stateSetManipulator->setPolygonMode(osg::PolygonMode::Mode::LINE);
    }

    if (SE_Env::Inst().GetOptions().GetOptionSetByEnum(esmini_options::HIDE_OBJ_OUTLINE))
    {
        ClearNodeMaskBits(NodeMask::NODE_MASK_OBJ_OUTLINE);
    }

    // Light
    osgViewer_->setLightingMode(osg::View::LightingMode::SKY_LIGHT);
    osg::Light* light = osgViewer_->getLight();
    light->setPosition(osg::Vec4(-7500., 5000., 10000., 1.0));
    light->setDirection(osg::Vec3(7.5, -5., -10.));

    // set minimum ambient scene lighting to avoid complete darkness in tunnels or at night
    osg::ref_ptr<osg::LightModel> lightModel = new osg::LightModel;
    lightModel->setAmbientIntensity(osg::Vec4(MIN_AMBIENT_LEVEL, MIN_AMBIENT_LEVEL, MIN_AMBIENT_LEVEL, 1.0f));
    rootnode_->getOrCreateStateSet()->setAttributeAndModes(lightModel.get(), osg::StateAttribute::ON);

    // Set default sky color, at noon
    SetSkyColor(1.0, 0.0, 0.0);

    // Overlay text
    float font_size = 12.0f;
    if (opt->IsOptionArgumentSet("text_scale"))
    {
        font_size *= atof(opt->GetOptionValue("text_scale").c_str());
    }
    osg::ref_ptr<osg::Geode> textGeode = new osg::Geode;
    infoText                           = new osgText::Text;
    infoText->setColor(osg::Vec4(0.9f, 0.9f, 0.9f, 1.0f));
    infoText->setCharacterSize(font_size);
    infoText->setAxisAlignment(osgText::Text::SCREEN);
    infoText->setPosition(osg::Vec3(10, 10, 0));
    infoText->setDataVariance(osg::Object::DYNAMIC);
    infoText->setNodeMask(NodeMask::NODE_MASK_INFO);

    textGeode->addDrawable(infoText);

    // Some tricks from https://osg-users.openscenegraph.narkive.com/XFhfB4ug/problem-in-osgtext-text
    osg::StateSet* ptrTextState = textGeode->getOrCreateStateSet();
    ptrTextState->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::PROTECTED | osg::StateAttribute::OVERRIDE);
    ptrTextState->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF | osg::StateAttribute::PROTECTED | osg::StateAttribute::OVERRIDE);
    ptrTextState->setRenderBinDetails(INT_MAX, "RenderBin", osg::StateSet::RenderBinMode::OVERRIDE_RENDERBIN_DETAILS);

    infoTextCamera = new osg::Camera;
    infoTextCamera->setReferenceFrame(osg::Transform::ABSOLUTE_RF);
    infoTextCamera->setClearMask(GL_DEPTH_BUFFER_BIT);
    infoTextCamera->setRenderOrder(osg::Camera::POST_RENDER, 10);
    infoTextCamera->setAllowEventFocus(false);
    infoTextCamera->addChild(textGeode.get());
    infoTextCamera->getOrCreateStateSet()->setMode(GL_LIGHTING, osg::StateAttribute::OFF);
    infoTextCamera->setProjectionMatrix(osg::Matrix::ortho2D(0, traits->width, 0, traits->height));
    rootnode_->addChild(infoTextCamera);

    rootnode_->addChild(CreateAxisIndicator());

    fetch_image_ = new FetchImage(this);
    if (opt->GetOptionSet("osg_screenshot_event_handler"))
    {
        osg_screenshot_event_handler_ = true;
        osgViewer_->addEventHandler(new osgViewer::ScreenCaptureHandler);
    }

    SetOffScreenActive(SE_Env::Inst().GetSaveImagesToRAM());

    initialThreadingModel_ = osgViewer_->getThreadingModel();

#ifdef _USE_IMPLOT
    // Imgui initialization
    if (overlay)
    {
        osgViewer_->setRealizeOperation(new ImGuiInitOperation);
        imguiOverlay_ = new ImGuiOverlay;
        osgViewer_->addEventHandler(imguiOverlay_.get());
    }
#endif  // _USE_IMPLOT

    osgViewer_->realize();
}

void Viewer::CreateFog(const double range, const double sunIntensityFactor, const double cloudinessFactor)
{
    /*
        Generate fog based on the following equation:
        fogColor = color_gray * cloudiness + color_background_gray * (1 - cloudiness)

        Apply fog with sunIntensityFactor, but keep the fogColor as gray for blending with sky color later.
    */
    osg::ref_ptr<osg::Fog> fog = new osg::Fog;
    fog->setMode(osg::Fog::EXP);
    fog->setDensity(1 / range);
    fog->setStart(static_cast<float>(-range));
    fog->setEnd(static_cast<float>(range));

    double skyGray   = (color_background[0] + color_background[1] + color_background[2]) / 3.0;
    double cloudGray = (color_gray[0] + color_gray[1] + color_gray[2]) / 3.0;
    double grayFog   = cloudGray * cloudinessFactor + skyGray * (1 - cloudinessFactor);

    fogColor_[0] = grayFog;
    fogColor_[1] = grayFog;
    fogColor_[2] = grayFog;

    fog->setColor(osg::Vec4(sunIntensityFactor * fogColor_[0], sunIntensityFactor * fogColor_[1], sunIntensityFactor * fogColor_[2], 1.0f));
    rootnode_->getOrCreateStateSet()->setAttributeAndModes(fog.get());
}

void viewer::Viewer::SetSkyColor(const double sunIntensityFactor, const double fogVisualRangeFactor, const double cloudinessFactor)
{
    /*
     Sky color equation: sunIntensity * ((1 - cloudiness) * background + cloudiness * fogcolor), where:
     background = visual_range * fogcolor + (1 - visual_range) * color_background
     fogColor = color_gray * cloudiness + color_background_gray * (1 - cloudiness)
    */
    osg::Light* light = osgViewer_->getLight();

    // downscale sun intensity slightly to avoid too bright environment
    double scaled_sunIntensity = CLAMP(0.0, MAX_SUN_INTENSITY, MAX_SUN_INTENSITY * sunIntensityFactor);

    light->setDiffuse(osg::Vec4(scaled_sunIntensity, scaled_sunIntensity, SUN_WARMTH_FACTOR * scaled_sunIntensity, 1));

    double ambientLevel = MAX_AMBIENT_LEVEL * (scaled_sunIntensity / MAX_SUN_INTENSITY);
    light->setAmbient(osg::Vec4(ambientLevel, ambientLevel, SUN_WARMTH_FACTOR * ambientLevel, 1.0));

    double specLevel = 0.4 * scaled_sunIntensity;
    light->setSpecular(osg::Vec4(specLevel, specLevel, specLevel, 1.0));

    if (!clearColorSet_)
    {
        // Blend background color (blue) with fog color (gray) based on fogVisualRangeFactor (scaled up to have higher influence of fog with low
        // visual range) This creates a smooth transition from blue sky to gray fog as the visual range decreases. blue component degrading slower
        // than red and green with sun intensity to keep the sky from looking too gray under low sun intensity.

        float clamped_visual_range = CLAMP(0.0, 1.0, fogVisualRangeFactor * 100.0);
        float blended_background_r = clamped_visual_range * fogColor_[0] + (1 - clamped_visual_range) * sunIntensityFactor * color_background[0];
        float blended_background_g = clamped_visual_range * fogColor_[1] + (1 - clamped_visual_range) * sunIntensityFactor * color_background[1];
        float blended_background_b =
            clamped_visual_range * fogColor_[2] + (1 - clamped_visual_range) * pow(sunIntensityFactor, 0.75) * color_background[2];

        // Blend the background color with fog color based on cloudinessFactor (very cloudy sky will be overwhelmingly gray), else blue sky with fog
        // influence
        float r = (1 - cloudinessFactor) * blended_background_r + cloudinessFactor * fogColor_[0];
        float g = (1 - cloudinessFactor) * blended_background_g + cloudinessFactor * fogColor_[1];
        float b = (1 - cloudinessFactor) * blended_background_b + cloudinessFactor * fogColor_[2];

        osgViewer_->getCamera()->setClearColor(osg::Vec4(r, g, b, 0.0f));

        LOG_DEBUG("sunIntensity {:.2f} scaledSunIntensity {:.2f} clear color ({:.2f}, {:.2f}, {:.2f})",
                  sunIntensityFactor,
                  scaled_sunIntensity,
                  r,
                  g,
                  b);
    }
    else
    {
        // sky background color overrided by option, only sun values updated
        LOG_DEBUG("sunIntensity {:.2f} scaledSunIntensity {:.2f}", sunIntensityFactor, scaled_sunIntensity);
    }
}

void Viewer::CreateWeatherGroup(const scenarioengine::OSCEnvironment& environment)
{
    if (environment.IsFogSet())
    {
        CreateFog(environment.GetFog().visibility_range, environment.GetSunIntensityFactor(), environment.GetFractionalCloudStateFactor());
    }

    SetSkyColor(environment.GetSunIntensityFactor(), environment.GetFogVisibilityRangeFactor(), environment.GetFractionalCloudStateFactor());

    if (environment.IsRoadConditionSet())
    {
        UpdateFrictonScaleFactorInMaterial(environment.GetRoadCondition().friction_scale_factor);
    }
}

void viewer::Viewer::UpdateFrictonScaleFactorInMaterial(const double factor)
{
    if (roadGeom != nullptr)
    {
        for (const auto& [key, std_material] : roadGeom->std_materials_)
        {
            double material_friction;
            if (std_material->getUserValue("friction", material_friction))
            {
                osg::Vec4 friction_color = roadGeom->GetFrictionColor(material_friction * factor);
                std_material->setAmbient(osg::Material::FRONT_AND_BACK, friction_color);
                std_material->setDiffuse(osg::Material::FRONT_AND_BACK, friction_color);
            }
        }
    }
}

Viewer::~Viewer()
{
    renderSemaphore.Wait();  //  wait for any ongoing rendering

    if (osgViewer_ != nullptr)
    {
#ifdef _USE_IMPLOT
        if (imguiOverlay_ != nullptr)
        {
            osgViewer::Viewer::Contexts contexts;
            osgViewer_->getContexts(contexts);
            for (auto* context : contexts)
            {
                context->add(new ImGuiShutdownOperation());
            }
            osgViewer_->removeEventHandler(imguiOverlay_.get());
            imguiOverlay_ = nullptr;
        }
#endif

        osgViewer_->setDone(true);  // flag OSG to tear down

        while (!osgViewer_->done() || osgViewer_->areThreadsRunning())
        {
            osgViewer_->stopThreading();
            SE_sleepMilliseconds(100);  // In case viewer still not closed
        }

        osgViewer_->setCameraManipulator(nullptr);
        osgViewer_->setSceneData(nullptr);
    }

    for (size_t i = 0; i < entities_.size(); i++)
    {
        delete (entities_[i]);
    }

    for (size_t i = 0; i < polyLine_.size(); i++)
    {
        delete (polyLine_[i]);
    }

    entities_.clear();
    polyLine_.clear();

    if (rootnode_ != nullptr)
    {
        rootnode_->removeChildren(0, rootnode_->getNumChildren());
        rootnode_->releaseGLObjects();
    }

    if (infoTextCamera.valid())
    {
        infoTextCamera->removeChildren(0, infoTextCamera->getNumChildren());
        infoTextCamera->releaseGLObjects();
        infoTextCamera = nullptr;
    }

    infoText           = nullptr;
    onScreenTextCamera = nullptr;
    roadGeom.reset();
    environment_     = nullptr;
    envGroup_        = nullptr;
    env_origin2odr_  = nullptr;
    root_origin2odr_ = nullptr;
    roadSensors_     = nullptr;
    trails_          = nullptr;
    odrLines_        = nullptr;
    osiFeatures_     = nullptr;
    trajectoryLines_ = nullptr;
    routewaypoints_  = nullptr;
    line_node_       = nullptr;
    dot_node_        = nullptr;

    if (osgViewer_ != nullptr)
    {
        osgViewer_->releaseGLObjects();
    }

    osgDB::Registry* registry = osgDB::Registry::instance();
    if (registry != nullptr)
    {
        registry->releaseGLObjects();
        registry->clearObjectCache();
    }

    osgViewer_ = nullptr;
}

void Viewer::AddCustomCamera(double x, double y, double z, double h, double p, bool fixed_pos)
{
    osgGA::RubberbandManipulator::CustomCamera cam(osg::Vec3(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)),
                                                   osg::Vec3(static_cast<float>(h), static_cast<float>(p), 0.0f),
                                                   fixed_pos);
    rubberbandManipulator_->AddCustomCamera(cam);

    UpdateCameraFOV();
}

void Viewer::AddCustomCamera(double x, double y, double z, bool fixed_pos)
{
    osgGA::RubberbandManipulator::CustomCamera cam(osg::Vec3(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)), fixed_pos);
    rubberbandManipulator_->AddCustomCamera(cam);

    UpdateCameraFOV();
}

void Viewer::AddCustomFixedTopCamera(double x, double y, double z, double rot)
{
    osgGA::RubberbandManipulator::CustomCamera cam(osg::Vec3(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)),
                                                   static_cast<float>(rot));
    rubberbandManipulator_->AddCustomCamera(cam);

    UpdateCameraFOV();
}

int Viewer::GetCameraPosAndRot(osg::Vec3& pos, osg::Vec3& rot)
{
    osg::Matrix m    = osgViewer_->getCamera()->getInverseViewMatrix();
    osg::Quat   quat = m.getRotate();
    pos              = m.getTrans();

    double qx = quat.x();
    double qy = quat.y();
    double qz = quat.z();
    double qw = quat.w();

    double sqx = qx * qx;
    double sqy = qy * qy;
    double sqz = qz * qz;
    double sqw = qw * qw;

    double term1 = 2 * (qx * qy + qw * qz);
    double term2 = sqw + sqx - sqy - sqz;
    double term3 = -2 * (qx * qz - qw * qy);
    double term4 = 2 * (qw * qx + qy * qz);
    double term5 = sqw - sqx - sqy + sqz;

    rot[0] = static_cast<float>(GetAngleInInterval2PI(M_PI_2 + atan2(term1, term2)));
    rot[1] = static_cast<float>(GetAngleInInterval2PI(M_PI_2 - atan2(term4, term5)));
    rot[2] = static_cast<float>(asin(term3));

    return 0;
}

int Viewer::GetCameraRelativePos(osg::Vec3& pos)
{
    pos = rubberbandManipulator_->getRelativePos();

    return 0;
}

void Viewer::SetCameraMode(int mode)
{
    renderSemaphore.Wait();
    if (mode < 0 || mode >= GetNumberOfCameraModes())
    {
        // set to last camera mode
        mode = static_cast<int>(rubberbandManipulator_->GetNumberOfCameraModes() - 1);
    }

    camMode_ = mode;
    rubberbandManipulator_->setMode(static_cast<unsigned int>(camMode_));
    UpdateCameraFOV();
}

int Viewer::GetCameraMode()
{
    return camMode_;
}

int Viewer::GetNumberOfCameraModes()
{
    return static_cast<int>(rubberbandManipulator_->GetNumberOfCameraModes());
}

void Viewer::UpdateCameraFOV()
{
    double                                      fov;
    osgGA::RubberbandManipulator::CustomCamera* custom_cam = rubberbandManipulator_->GetCurrentCustomCamera();

    if (camMode_ == osgGA::RubberbandManipulator::RB_MODE_TOP || (custom_cam && custom_cam->GetOrtho()))
    {
        fov = ORTHO_FOV;
    }
    else
    {
        fov = PERSP_FOV;
    }

    osg::ref_ptr<osg::GraphicsContext>         gc = osgViewer_->getCamera()->getGraphicsContext();
    osg::ref_ptr<osg::GraphicsContext::Traits> traits =
        const_cast<osg::GraphicsContext::Traits*>(osgViewer_->getCamera()->getGraphicsContext()->getTraits());

    osgViewer_->getCamera()->setProjectionMatrixAsPerspective(fov,
                                                              static_cast<double>(traits->width) / traits->height,
                                                              1.0 * PERSP_FOV / fov,
                                                              1E5 * PERSP_FOV / fov);

    osgViewer_->getCamera()->setLODScale(static_cast<float>(fov / PERSP_FOV));
}

int Viewer::AddCustomLightSource(double x, double y, double z, double intensity)
{
    if (lightCounter_ > 2)
    {
        return -1;
    }

    osg::ref_ptr<osg::Light> light = new osg::Light;
    light->setPosition(osg::Vec4(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), 1.0f));
    light->setDirection(osg::Vec3(static_cast<float>(-x), static_cast<float>(-y), static_cast<float>(-z)));
    light->setAmbient(osg::Vec4(0.0f, 0.0f, 0.0f, 1.0f));
    light->setDiffuse(osg::Vec4(static_cast<float>(intensity), static_cast<float>(intensity), 0.95f * static_cast<float>(intensity), 1.0f));
    light->setSpecular(osg::Vec4(0.0f, 0.0f, 0.0f, 1.0f));
    light->setLightNum(lightCounter_);

    osg::ref_ptr<osg::LightSource> lightSource = new osg::LightSource;
    lightSource->setLight(light.get());  // Add to a light source node
    rootnode_->addChild(lightSource.get());
    lightSource->setStateSetModes(*rootnode_->getOrCreateStateSet(), osg::StateAttribute::ON);

    lightCounter_++;

    return 0;
}

void Viewer::CreateEntityOutline2D(osg::ref_ptr<osg::Group>       modelgroup,
                                   const std::vector<SE_Point2D>* outline,
                                   double                         refpoint_x_offset,
                                   osg::Material*                 material)
{
    if (!outline)
    {
        return;
    }

    osg::ref_ptr<osg::Geode>     outlineGeode    = new osg::Geode;
    osg::ref_ptr<osg::Geometry>  outlineGeometry = new osg::Geometry;
    osg::ref_ptr<osg::Vec3Array> vertices        = new osg::Vec3Array;

    for (const auto& p : *outline)
    {
        vertices->push_back(osg::Vec3(static_cast<float>(p.x - refpoint_x_offset), static_cast<float>(p.y), 0.05f));
    }

    outlineGeometry->setVertexArray(vertices.get());
    outlineGeometry->addPrimitiveSet(new osg::DrawArrays(GL_LINE_LOOP, 0, vertices->size()));

    osg::ref_ptr<osg::StateSet> stateSet = outlineGeometry->getOrCreateStateSet();
    stateSet->setAttributeAndModes(material, osg::StateAttribute::ON);
    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);

    osg::ref_ptr<osg::Point> pointSize = new osg::Point();
    pointSize->setSize(20.0f);
    pointSize->setDistanceAttenuation(osg::Vec3(1.0f, 1.0f, 0.0f));  // Enable distance attenuation for world-scale point size
    outlineGeometry->getOrCreateStateSet()->setAttributeAndModes(pointSize, osg::StateAttribute::ON);

    osg::ref_ptr<osg::Vec4Array> pointColors = new osg::Vec4Array;
    pointColors->push_back(osg::Vec4(color_white[0], color_white[1], color_white[2], 1.0f));  // Red color for points
    outlineGeometry->setColorArray(pointColors, osg::Array::BIND_OVERALL);
    outlineGeometry->addPrimitiveSet(new osg::DrawArrays(GL_POINTS, 0, vertices->size()));

    outlineGeode->addDrawable(outlineGeometry.get());
    outlineGeode->setNodeMask(NODE_MASK_OBJ_OUTLINE);
    modelgroup->addChild(outlineGeode);
}

EntityModel* Viewer::CreateEntityModel(std::string                    modelFilepath,
                                       osg::Vec4                      trail_color,
                                       EntityModel::EntityType        type,
                                       bool                           road_sensor,
                                       std::string                    name,
                                       OSCBoundingBox*                boundingBox,
                                       double                         refpoint_x_offset,
                                       double                         model_x_offset,
                                       const std::vector<SE_Point2D>* outline,
                                       EntityScaleMode                scaleMode,
                                       std::string                    bb_color)
{
    // Load 3D model
    osg::ref_ptr<osg::Group>                     group             = new osg::Group;
    osg::ref_ptr<osg::Group>                     modelgroup        = nullptr;
    osg::ref_ptr<osg::Group>                     bbGroup           = nullptr;
    osg::ref_ptr<osg::PositionAttitudeTransform> txVehicleDynamics = new osg::PositionAttitudeTransform;
    osg::BoundingBox                             modelBB;
    osg::BoundingBox                             scaledBB;
    double                                       carStdDim[]  = {4.5, 1.8, 1.5};
    double                                       carStdOrig[] = {1.5, 0.0, 0.75};
    osg::Vec3d                                   bbCenter(carStdOrig[0], carStdOrig[1], carStdOrig[2]);
    osg::Vec3d                                   bbDimensions(carStdDim[0], carStdDim[1], carStdDim[2]);

    // Check if model already loaded
    for (size_t i = 0; i < entities_.size(); i++)
    {
        if (entities_[i]->filename_ == modelFilepath)
        {
            modelgroup = dynamic_cast<osg::Group*>(entities_[i]->group_->getChild(0)->asGroup()->getChild(0)->clone(
                osg::CopyOp::DEEP_COPY_DRAWABLES | osg::CopyOp::DEEP_COPY_NODES | osg::CopyOp::DEEP_COPY_STATEATTRIBUTES |
                osg::CopyOp::DEEP_COPY_STATESETS));
            modelBB    = entities_[i]->modelBB_;
            break;
        }
    }

    // First try to load 3d model
    if (modelgroup == nullptr && !modelFilepath.empty())
    {
        modelgroup = LoadEntityModel(modelFilepath.c_str(), modelBB);
        if (modelgroup != nullptr)
        {
            txVehicleDynamics->addChild(modelgroup->getChild(0));
            modelgroup->addChild(txVehicleDynamics);
            modelgroup->removeChild(0, 1);
        }
        else  // model not loaded
        {
            // ignore model_x_offset since bounding box standin will be created at correct position
            model_x_offset = 0.0;

            // ignore refpoint_x_offset since bounding box already adjusted for the stand-in model
            refpoint_x_offset = 0.0;
        }
    }

    // Make sure we have a 3D model
    // Set color of vehicle based on its index
    const float(*color)[3] = nullptr;
    float custom_color[3]  = {0.0f, 0.0f, 0.0f};
    float b                = 1.0;  // brighness
    int   index            = entities_.size() % 4;

    if (bb_color.empty())
    {
        if (index == 0)
        {
            color = &SE_Color::Color2RBG(SE_Color::Color::LIGHT_GRAY);
        }
        else if (index == 1)
        {
            color = &SE_Color::Color2RBG(SE_Color::Color::RED);
        }
        else if (index == 2)
        {
            color = &SE_Color::Color2RBG(SE_Color::Color::BLUE);
        }
        else
        {
            color = &SE_Color::Color2RBG(SE_Color::Color::YELLOW);
        }
    }
    else
    {
        auto rgb        = HexToDouble(bb_color);
        custom_color[0] = static_cast<float>(rgb.r);
        custom_color[1] = static_cast<float>(rgb.g);
        custom_color[2] = static_cast<float>(rgb.b);
        color           = &custom_color;
    }

    osg::Material* material = new osg::Material();
    material->setDiffuse(osg::Material::FRONT, osg::Vec4(b * (*color)[0], b * (*color)[1], b * (*color)[2], 1.0f));
    material->setAmbient(osg::Material::FRONT, osg::Vec4(b * (*color)[0], b * (*color)[1], b * (*color)[2], 1.0f));
    osg::ref_ptr<osg::PositionAttitudeTransform> modeltx = new osg::PositionAttitudeTransform;
    if (modelgroup == nullptr)
    {
        if (modelFilepath.empty())
        {
            LOG_WARN("No filename specified for model - show as bounding box");
        }
        else
        {
            LOG_ERROR("Failed to load {} - show as bounding box ", FileNameOf(modelFilepath));
        }

        // Create a dummy cuboid
        osg::ref_ptr<osg::Geode> geode = new osg::Geode;
        if (boundingBox != nullptr && !(boundingBox->dimensions_.length_ < SMALL_NUMBER && boundingBox->dimensions_.width_ < SMALL_NUMBER &&
                                        boundingBox->dimensions_.height_ < SMALL_NUMBER))
        {
            geode->addDrawable(
                new osg::ShapeDrawable(new osg::Box(osg::Vec3d(boundingBox->center_.x_, boundingBox->center_.y_, boundingBox->center_.z_),
                                                    boundingBox->dimensions_.length_,
                                                    boundingBox->dimensions_.width_,
                                                    boundingBox->dimensions_.height_)));
        }
        else
        {
            geode->addDrawable(new osg::ShapeDrawable(
                new osg::Box(osg::Vec3d(carStdOrig[0] - refpoint_x_offset, carStdOrig[1], carStdOrig[2]), carStdDim[0], carStdDim[1], carStdDim[2])));
        }
        geode->setNodeMask(NodeMask::NODE_MASK_ENTITY_MODEL);
        geode->getOrCreateStateSet()->setAttribute(material);

        // and extract the OSG bounding box
        osg::ComputeBoundsVisitor cbv;
        geode->accept(cbv);
        modelBB    = cbv.getBoundingBox();
        modelgroup = geode;
    }

    // Then create a bounding box visual representation and any specified outline
    bbGroup                                = new osg::Group;
    osg::ref_ptr<osg::Geode> bbGeode       = new osg::Geode;
    osg::ref_ptr<osg::Geode> bbFilledGeode = new osg::Geode;

    // Create 2D shape outline, if specified
    if (outline != nullptr)
    {
        CreateEntityOutline2D(bbGroup, outline, refpoint_x_offset, material);
    }

    if (scaleMode == EntityScaleMode::NONE || scaleMode == EntityScaleMode::MODEL_TO_BB)
    {
        // Bounding box should not scale, create one from OSC description if available
        if (boundingBox != nullptr && !(boundingBox->dimensions_.length_ < SMALL_NUMBER && boundingBox->dimensions_.width_ < SMALL_NUMBER &&
                                        boundingBox->dimensions_.height_ < SMALL_NUMBER))
        {
            bbCenter.set(boundingBox->center_.x_, boundingBox->center_.y_, boundingBox->center_.z_);
            bbDimensions.set(boundingBox->dimensions_.length_, boundingBox->dimensions_.width_, boundingBox->dimensions_.height_);

            osg::ref_ptr<osg::Box> sharedBox = new osg::Box(osg::Vec3d(boundingBox->center_.x_, boundingBox->center_.y_, boundingBox->center_.z_),
                                                            boundingBox->dimensions_.length_,
                                                            boundingBox->dimensions_.width_,
                                                            boundingBox->dimensions_.height_);

            bbGeode->addDrawable(new osg::ShapeDrawable(sharedBox.get()));
            bbFilledGeode->addDrawable(new osg::ShapeDrawable(sharedBox.get()));
        }
        else
        {
            if (scaleMode == EntityScaleMode::MODEL_TO_BB)
            {
                LOG_WARN("Request to scale model ({} / {}) to non existing or 0 size bounding box. Created a dummy BB of typical car dimension.",
                         name,
                         modelFilepath);
            }
            else if (scaleMode == EntityScaleMode::NONE)
            {
                LOG_WARN("Non existing or 0 size bounding box. Created a dummy BB of typical car dimension.");
            }

            // No bounding box specified. Create a bounding box of typical car dimension.
            osg::ref_ptr<osg::Box> sharedBox =
                new osg::Box(osg::Vec3d(carStdOrig[0], carStdOrig[1], carStdOrig[2]), carStdDim[0], carStdDim[1], carStdDim[2]);

            bbGeode->addDrawable(new osg::ShapeDrawable(sharedBox.get()));
            bbFilledGeode->addDrawable(new osg::ShapeDrawable(sharedBox.get()));

            if (boundingBox != nullptr)
            {
                // Update OSC boundingbox
                boundingBox->center_.x_          = carStdOrig[0];
                boundingBox->center_.y_          = carStdOrig[1];
                boundingBox->center_.z_          = carStdOrig[2];
                boundingBox->dimensions_.length_ = carStdDim[0];
                boundingBox->dimensions_.width_  = carStdDim[1];
                boundingBox->dimensions_.height_ = carStdDim[2];
            }
        }
    }

    if (scaleMode == EntityScaleMode::NONE)
    {
        modeltx->setPosition(osg::Vec3d(model_x_offset - refpoint_x_offset, 0.0, 0.0));
    }
    else if (scaleMode == EntityScaleMode::BB_TO_MODEL)
    {
        modeltx->setPosition(osg::Vec3d(model_x_offset - refpoint_x_offset, 0.0, 0.0));

        // Create visual model of object bounding box, copy values from model bounding box
        bbCenter.set(modelBB.center().x() - model_x_offset, modelBB.center().y(), modelBB.center().z());
        bbDimensions.set(modelBB._max.x() - modelBB._min.x(), modelBB._max.y() - modelBB._min.y(), modelBB._max.z() - modelBB._min.z());

        osg::ref_ptr<osg::Box> sharedBox =
            new osg::Box(osg::Vec3d(bbCenter.x(), bbCenter.y(), bbCenter.z()), bbDimensions.x(), bbDimensions.y(), bbDimensions.z());

        bbGeode->addDrawable(new osg::ShapeDrawable(sharedBox.get()));
        bbFilledGeode->addDrawable(new osg::ShapeDrawable(sharedBox.get()));

        // Also update OSC boundingbox
        if (boundingBox != nullptr)
        {
            boundingBox->center_.x_          = static_cast<double>(modelBB.center().x());
            boundingBox->center_.y_          = static_cast<double>(modelBB.center().y());
            boundingBox->center_.z_          = static_cast<double>(modelBB.center().z());
            boundingBox->dimensions_.length_ = static_cast<double>(modelBB._max.x() - modelBB._min.x());
            boundingBox->dimensions_.width_  = static_cast<double>(modelBB._max.y() - modelBB._min.y());
            boundingBox->dimensions_.height_ = static_cast<double>(modelBB._max.z() - modelBB._min.z());

            LOG_INFO("Adjusted {} bounding box to model {} - xyz: {:.2f}, {:.2f}, {:.2f} lwh: {:.2f}, {:.2f}, {:.2f}",
                     name,
                     FileNameOf(modelFilepath),
                     boundingBox->center_.x_,
                     boundingBox->center_.y_,
                     boundingBox->center_.z_,
                     boundingBox->dimensions_.length_,
                     boundingBox->dimensions_.width_,
                     boundingBox->dimensions_.height_);
        }
    }
    else if (scaleMode == EntityScaleMode::MODEL_TO_BB)
    {
        // Scale loaded 3d model
        modeltx->getOrCreateStateSet()->setMode(GL_NORMALIZE, osg::StateAttribute::ON);

        double sx = boundingBox->dimensions_.length_ / (static_cast<double>(modelBB._max.x() - modelBB._min.x()));
        double sy = boundingBox->dimensions_.width_ / (static_cast<double>(modelBB._max.y() - modelBB._min.y()));
        double sz = boundingBox->dimensions_.height_ / (static_cast<double>(modelBB._max.z() - modelBB._min.z()));

        modeltx->setPosition(osg::Vec3d(boundingBox->center_.x_ - sx * static_cast<double>(modelBB.center().x()),
                                        boundingBox->center_.y_ - sy * static_cast<double>(modelBB.center().y()),
                                        boundingBox->center_.z_ - sz * static_cast<double>(modelBB.center().z())));
        modeltx->setScale(osg::Vec3d(sx, sy, sz));

        osg::Matrix scaleMatrix = osg::Matrix::scale(sx, sy, sz);
        for (unsigned int i = 0; i < 8; ++i)
        {
            scaledBB.expandBy(modelBB.corner(i) * scaleMatrix);
        }
    }

    modeltx->addChild(modelgroup);

    // Create shadows for models and filled boundingboxes
    osg::BoundingBox tempModelBB = modelBB;
    if (scaleMode == EntityScaleMode::MODEL_TO_BB)
    {
        tempModelBB = scaledBB;
    }

    float  length = tempModelBB._max.x() - tempModelBB._min.x();
    float  width  = tempModelBB._max.y() - tempModelBB._min.y();
    float  height = tempModelBB._max.z() - tempModelBB._min.z();
    float  xc     = (modelBB._max.x() + modelBB._min.x()) / 2.0f + model_x_offset;
    double bbMinZ = bbCenter.z() - bbDimensions.z() / 2.0;

    // Draw only wireframe
    osg::PolygonMode* polygonMode = new osg::PolygonMode;
    polygonMode->setMode(osg::PolygonMode::FRONT_AND_BACK, osg::PolygonMode::LINE);
    osg::ref_ptr<osg::StateSet> stateset = bbGeode->getOrCreateStateSet();  // Get the StateSet of the group
    stateset->setAttributeAndModes(polygonMode, osg::StateAttribute::OVERRIDE | osg::StateAttribute::ON);
    stateset->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);

    bbGeode->setNodeMask(NodeMask::NODE_MASK_ENTITY_BB);
    bbFilledGeode->setNodeMask(NodeMask::NODE_MASK_ENTITY_BB_FILLED);
    bbFilledGeode->getOrCreateStateSet()->setAttribute(material);

    osg::ref_ptr<osg::Geode> center = new osg::Geode;
    center->addDrawable(new osg::ShapeDrawable(new osg::Sphere(osg::Vec3(0.0f, 0.0f, 0.0f), 0.2f)));
    center->setNodeMask(NodeMask::NODE_MASK_ENTITY_BB);

    bbGroup->addChild(bbFilledGeode);
    bbGroup->addChild(bbGeode);
    bbGroup->addChild(center);
    bbGroup->getOrCreateStateSet()->setAttribute(material);
    bbGroup->setName("BoundingBox");

    group->addChild(modeltx);
    group->addChild(bbGroup);
    group->setName(name);

    EntityModel* emodel;
    if (type == EntityModel::EntityType::VEHICLE)
    {
        emodel = new CarModel(this, group, root_origin2odr_, trails_, trajectoryLines_, dot_node_, routewaypoints_, trail_color, name, showLights_);
    }
    else if (type == EntityModel::EntityType::MOVING)
    {
        emodel = new MovingModel(this, group, root_origin2odr_, trails_, trajectoryLines_, dot_node_, routewaypoints_, trail_color, name);
    }
    else
    {
        emodel = new EntityModel(this, group, root_origin2odr_, trails_, trajectoryLines_, dot_node_, routewaypoints_, trail_color, name);
    }

    if (shadow_texture_ == nullptr)
    {
        const int    tex_size  = 256;  // pixels
        const double max_alpha = 0.6;  // Max alpha (min trasparency) for the shadow

#if SHADOW_INTERACTION
        const double roundness = shadow_params.roundness;
#else
        const double roundness = 0.3;
#endif

        shadow_texture_ = new osg::Texture2D(CreateShadowTexture(tex_size, max_alpha, roundness, 2));
        shadow_texture_->setFilter(osg::Texture::MIN_FILTER, osg::Texture::LINEAR);
        shadow_texture_->setFilter(osg::Texture::MAG_FILTER, osg::Texture::LINEAR);
        shadow_texture_->setWrap(osg::Texture::WRAP_S, osg::Texture::CLAMP_TO_EDGE);
        shadow_texture_->setWrap(osg::Texture::WRAP_T, osg::Texture::CLAMP_TO_EDGE);
    }

    if (!SE_Env::Inst().GetOptions().GetOptionSetByEnum(esmini_options::CONFIG_ENUM::DISABLE_SHADOWS))
    {
        const double flat_scene_z           = roadGeom ? roadGeom->flat_scene_z_ : std::nan("");
        const bool   entity_shadow_fallback = roadGeom && roadGeom->entity_shadow_fallback_;

        Shadow* shadow_model_ = new Shadow("shadow_tx_model",
                                           xc - refpoint_x_offset,
                                           tempModelBB._min.z(),
                                           roadGeom ? roadGeom->ground_plane_z_ : 0.0,
                                           length,
                                           width,
                                           height,
                                           NodeMask::NODE_MASK_ENTITY_MODEL,
                                           type == EntityModel::EntityType::VEHICLE,
                                           shadow_texture_,
                                           flat_scene_z,
                                           entity_shadow_fallback);

        Shadow* shadow_bb_ = new Shadow("shadow_tx_filled_bb",
                                        xc - refpoint_x_offset,
                                        bbMinZ,
                                        roadGeom ? roadGeom->ground_plane_z_ : 0.0,
                                        bbDimensions.x(),
                                        bbDimensions.y(),
                                        bbDimensions.z(),
                                        NodeMask::NODE_MASK_ENTITY_BB_FILLED,
                                        type == EntityModel::EntityType::VEHICLE,
                                        shadow_texture_,
                                        flat_scene_z,
                                        entity_shadow_fallback);

        emodel->SetShadowModel(shadow_model_);
        emodel->SetShadowBB(shadow_bb_);
    }

    // if file found, set full path, else use the requested filename
    emodel->filename_ = modelFilepath;

    emodel->blend_color_ = new osg::BlendColor(osg::Vec4(1, 1, 1, 1));
    emodel->blend_color_->setDataVariance(osg::Object::DYNAMIC);
    emodel->blend_func_ = new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    emodel->state_set_ = emodel->lod_->getOrCreateStateSet();  // Creating material
    emodel->state_set_->setAttributeAndModes(emodel->blend_color_);
    emodel->state_set_->setAttributeAndModes(emodel->blend_func_);

    emodel->state_set_->setMode(GL_DEPTH_TEST, osg::StateAttribute::ON);
    emodel->state_set_->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);

    emodel->modelBB_ = modelBB;
    emodel->model_   = modelgroup;
    emodel->bbGroup_ = bbGroup;

    emodel->txVehicleDynamics_ = txVehicleDynamics;

    if (emodel->IsMoving())
    {
        MovingModel* mov = static_cast<MovingModel*>(emodel);
        CreateRoadSensors(mov);

        if (road_sensor)
        {
            mov->road_sensor_->Show();
        }
        else
        {
            mov->road_sensor_->Hide();
        }
    }

    // on-screen text
    emodel->on_screen_info_.geode_    = new osg::Geode;
    emodel->on_screen_info_.osg_text_ = new osgText::Text;
    emodel->on_screen_info_.osg_text_->setColor(osg::Vec4(1.0f, 1.0f, 0.1f, 1.0f));
    float font_size = 10.0f;
    if (SE_Env::Inst().GetOptions().IsOptionArgumentSet("text_scale"))
    {
        font_size *= atof(SE_Env::Inst().GetOptions().GetOptionValue("text_scale").c_str());
    }
    emodel->on_screen_info_.osg_text_->setCharacterSize(font_size);
    emodel->on_screen_info_.osg_text_->setCharacterSizeMode(osgText::TextBase::CharacterSizeMode::SCREEN_COORDS);
    emodel->on_screen_info_.osg_text_->setAxisAlignment(osgText::Text::SCREEN);
    emodel->on_screen_info_.osg_text_->setDrawMode(osgText::Text::TEXT);
    emodel->on_screen_info_.osg_text_->setPosition(osg::Vec3(0.0f, 0.0f, (boundingBox ? boundingBox->dimensions_.height_ : modelBB.zMax()) + 0.5f));
    emodel->on_screen_info_.osg_text_->setDataVariance(osg::Object::DYNAMIC);
    emodel->on_screen_info_.osg_text_->setNodeMask(NodeMask::NODE_MASK_INFO_PER_OBJ);
    emodel->on_screen_info_.osg_text_->setAlignment(osgText::Text::LEFT_BOTTOM);

    osg::StateSet* text_state = emodel->on_screen_info_.osg_text_->getOrCreateStateSet();
    text_state->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF | osg::StateAttribute::PROTECTED | osg::StateAttribute::OVERRIDE);
    osg::ref_ptr<osg::BlendFunc> bf2 = new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    text_state->setAttributeAndModes(bf2);
    text_state->setAttributeAndModes(emodel->blend_color_);
    text_state->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::PROTECTED | osg::StateAttribute::OVERRIDE);
    text_state->setRenderBinDetails(INT_MAX - 1, "RenderBin", osg::StateSet::RenderBinMode::OVERRIDE_RENDERBIN_DETAILS);
    emodel->on_screen_info_.geode_->addDrawable(emodel->on_screen_info_.osg_text_);
    group->addChild(emodel->on_screen_info_.geode_.get());

    return emodel;
}

int Viewer::SaveModelToFileAll(const std::string& filename)
{
    if (roadGeom == nullptr)
    {
        return -1;
    }

    return roadGeom->SaveToFileAll(filename);
}

int Viewer::SaveModelToFileVisible(const std::string& filename, unsigned int mask)
{
    if (roadGeom == nullptr)
    {
        return -1;
    }

    return roadGeom->SaveToFileVisible(filename, mask);
}

osg::ref_ptr<osg::Image> Viewer::CreateShadowTexture(int tex_size, double max_alpha, double radius_offset, int mode)
{
    // First create the texture image, one quadrant of a circle with smooth alpha falloff to the edges

    osg::ref_ptr<osg::Image> shadow_texture = new osg::Image;
    shadow_texture->allocateImage(tex_size, tex_size, 1, GL_RGBA, GL_UNSIGNED_BYTE);

    unsigned char* data = shadow_texture->data();

    // The "center" of the circle is now the bottom-left corner of the texture
    double maxDist = tex_size - 1;

    for (int y = 0; y < tex_size; ++y)
    {
        for (int x = 0; x < tex_size; ++x)
        {
            // Normalize coordinates to [0, 1] relative to the origin (0,0)
            double dx    = x / maxDist;
            double dy    = y / maxDist;
            double alpha = 0.0;

            if (mode == 0)  // gaussian falloff
            {
                // Choose a sigma that controls the "width" of the glow.
                // A smaller sigma makes a tighter spot; a larger one makes it spread out.
                const float sigma = 0.35f;
                const float k     = 1.0f / (2.0f * sigma * sigma);

                double dSquared = dx * dx + dy * dy;  // No need for sqrt() for Gaussian!

                // Gaussian: e^(-d^2 / 2sigma^2)
                // This is 1.0 at d=0 and drops as d increases
                alpha = exp(-dSquared * k);

                // Clamp it (optional, as Gaussian naturally stays within [0,1])
                alpha = std::max(0.0, std::min(1.0, alpha));
            }
            else if (mode == 1)  // cubic falloff
            {
                // Calculate distance from the origin (0,0)
                double d = sqrt(dx * dx + dy * dy);

                // Clamp distance to [0, 1]
                double t = std::max(0.0, std::min(1.0, d));

                // Invert t: at dist 0, weight is 1. At dist 1, weight is 0.
                double invT = 1.0f - t;

                // Cubic transition: 3x^2 - 2x^3
                alpha = (3.0f * invT * invT) - (2.0f * invT * invT * invT);
            }
            else if (mode == 2)  // biased cubic falloff
            {
                // Calculate distance from the origin (0,0)
                double d = sqrt(dx * dx + dy * dy);

                // transorm distance to [radius_offset, 1]
                double t = std::max(0.0, std::min(1.0, d));
                if (t < radius_offset)
                {
                    t = 0.0;
                }
                else
                {
                    t = (t - radius_offset) / (1.0 - radius_offset);  // remap [radius_offset,1] to [0,1]
                }

                // Invert t: at dist 0, weight is 1. At dist 1, weight is 0.
                double invT = 1.0f - t;

                // Cubic transition: 3x^2 - 2x^3
                alpha = (3.0f * invT * invT) - (2.0f * invT * invT * invT);
            }

            // Remap to [0, max_alpha]
            float alphaFinal = max_alpha * alpha;

            int offset       = (y * tex_size + x) * 4;
            data[offset + 0] = 0;  // R
            data[offset + 1] = 0;  // G
            data[offset + 2] = 0;  // B
            data[offset + 3] = static_cast<unsigned char>(alphaFinal * 255);
        }
    }

    return shadow_texture;
}

viewer::Shadow::Shadow(std::string                  name,
                       double                       x,
                       double                       z,
                       double                       ground_plane_z,
                       double                       bb_length,
                       double                       bb_width,
                       double                       bb_height,
                       NodeMask                     node_mask,
                       bool                         is_vehicle,
                       osg::ref_ptr<osg::Texture2D> texture,
                       double                       flat_scene_z,
                       bool                         entity_shadow_fallback)
    : z_(z),
      ground_plane_z_(ground_plane_z),
      flat_scene_z_(flat_scene_z),
      entity_shadow_fallback_(entity_shadow_fallback),
      p_(0.0),
      r_(0.0),
      length_(bb_length),
      width_(bb_width),
      height_(bb_height),
      node_mask_(node_mask),
      max_z_(10.0),
      min_alpha_(0.2),
      is_vehicle_(is_vehicle),
      x_offset_(x),
#if SHADOW_INTERACTION
      height_factor_(shadow_params.height_factor),
      roundness_(shadow_params.roundness),
      collar_min_size_(shadow_params.collar_min_size),
      collar_max_size_(shadow_params.collar_max_size),
      collar_offset_factor_(shadow_params.collar_offset_factor),
      vehicle_z_offset_(shadow_params.vehicle_z_offset),
      offset_z_factor_(shadow_params.offset_z_factor)
#else
      height_factor_(0.35),
      roundness_(0.3),
      collar_min_size_(0.2),
      collar_max_size_(1.0),
      collar_offset_factor_(0.0),
      vehicle_z_offset_(0.5),
      offset_z_factor_(-0.15)
#endif
{
    // --- 1. Vertices (4x4 Grid) ---
    osg::ref_ptr<osg::Geometry> geom = new osg::Geometry;
    vertices_                        = new osg::Vec3Array(16);
    geom->setVertexArray(vertices_);

    // --- 2. Texture Coordinates (First Quadrant Mapping) ---
    osg::ref_ptr<osg::Vec2Array> texcoords = new osg::Vec2Array(16);

    /* UV Layout Map (mapping to the 0-90 degree quadrant):
        (1,1) (0,1) (0,1) (1,1)  <- Top row
        (1,0) (0,0) (0,0) (1,0)
        (1,0) (0,0) (0,0) (1,0)
        (1,1) (0,1) (0,1) (1,1)  <- Bottom row
    */

    // Inner Rectangle: All map to the circle center (0,0)
    (*texcoords)[5]  = osg::Vec2(0.0f, 0.0f);
    (*texcoords)[6]  = osg::Vec2(0.0f, 0.0f);
    (*texcoords)[9]  = osg::Vec2(0.0f, 0.0f);
    (*texcoords)[10] = osg::Vec2(0.0f, 0.0f);

    // Collar Sides: Fade along one axis to the edge of the radius (1.0)
    // Vertical sides
    (*texcoords)[4]  = osg::Vec2(1.0f, 0.0f);  // Left-Mid
    (*texcoords)[8]  = osg::Vec2(1.0f, 0.0f);
    (*texcoords)[7]  = osg::Vec2(1.0f, 0.0f);  // Right-Mid
    (*texcoords)[11] = osg::Vec2(1.0f, 0.0f);

    // Horizontal sides
    (*texcoords)[1]  = osg::Vec2(0.0f, 1.0f);  // Bottom-Mid
    (*texcoords)[2]  = osg::Vec2(0.0f, 1.0f);
    (*texcoords)[13] = osg::Vec2(0.0f, 1.0f);  // Top-Mid
    (*texcoords)[14] = osg::Vec2(0.0f, 1.0f);

    // Collar Corners: Map to the outer corner of the quadrant (1.1)
    (*texcoords)[0]  = osg::Vec2(1.0f, 1.0f);  // Bottom-Left
    (*texcoords)[3]  = osg::Vec2(1.0f, 1.0f);  // Bottom-Right
    (*texcoords)[12] = osg::Vec2(1.0f, 1.0f);  // Top-Left
    (*texcoords)[15] = osg::Vec2(1.0f, 1.0f);  // Top-Right

    geom->setTexCoordArray(0, texcoords);

    // --- 3. Indexing (Same 9 Quads) ---
    osg::ref_ptr<osg::DrawElementsUInt> indices = new osg::DrawElementsUInt(osg::PrimitiveSet::QUADS, 0);
    for (int r = 0; r < 3; ++r)
    {
        for (int c = 0; c < 3; ++c)
        {
            unsigned int base = r * 4 + c;
            indices->push_back(base);
            indices->push_back(base + 1);
            indices->push_back(base + 5);
            indices->push_back(base + 4);
        }
    }
    geom->addPrimitiveSet(indices);

    // Set the Geometry Color to control additional alpha based on elevation of the object
    color_       = new osg::Vec4Array(1);
    (*color_)[0] = osg::Vec4(1.0f, 1.0f, 1.0f, 1.0f);
    geom->setColorArray(color_);
    geom->setColorBinding(osg::Geometry::BIND_OVERALL);
    geom->setDataVariance(osg::Object::DYNAMIC);
    color_->setDataVariance(osg::Object::DYNAMIC);
    vertices_->setDataVariance(osg::Object::DYNAMIC);
    geom->setUseDisplayList(false);
    geom->getOrCreateStateSet()->setAttributeAndModes(new osg::PolygonOffset(-POLYGON_OFFSET_SHADOW, -POLYGON_OFFSET_SHADOW));

    // 4: Apply texture
    osg::StateSet* ss = geom->getOrCreateStateSet();
    ss->setTextureAttributeAndModes(0, texture, osg::StateAttribute::ON);

    // 5. Enable Blending (Crucial for Alpha)
    ss->setMode(GL_BLEND, osg::StateAttribute::ON);
    ss->setAttributeAndModes(new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA));
    ss->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);

    // Only draw on pixels that doesn't have a 1 written on them in any of the bits in 0xFF
    osg::ref_ptr<osg::Stencil> stencil = new osg::Stencil;
    stencil->setFunction(osg::Stencil::NOTEQUAL, 1, 0xFF);
    /*
        arg1: sFail (stencil fail), what to do with the pixel if setFunction test failed, we keep the value already written
        arg2: zFail (depth fail), pixel passed sFail, but there's something else in the way, we keep whats "in the way"
        arg3: zPass (all tests passed), the pixel is clear, we can write
    */
    stencil->setOperation(osg::Stencil::KEEP, osg::Stencil::KEEP, osg::Stencil::REPLACE);
    stencil->setWriteMask(0xFF);  // What to write into the stencil
    ss->setAttributeAndModes(stencil, osg::StateAttribute::ON);
    ss->setMode(GL_STENCIL_TEST, osg::StateAttribute::ON);

    osg::ref_ptr<osg::Geode> geode = new osg::Geode;
    geode->addChild(geom);

    pat_ = new osg::PositionAttitudeTransform;
    pat_->addChild(geode.get());

    pat_->setName(name);
    pat_->setPosition(osg::Vec3d(0, 0, z));
    pat_->getOrCreateStateSet()->setMode(GL_NORMALIZE, osg::StateAttribute::ON);
    pat_->setNodeMask(node_mask);

    Recalculate();
    if (color_->at(0).a() == 0.0f)
    {
        // A zero-footprint shadow must not mask other shadows in the stencil buffer.
        geode->setNodeMask(0u);
    }
}

void viewer::Shadow::UpdatePositionAndOrientation(roadmanager::Position* pos, double origin_x, double origin_y)
{
    bool recalculate = false;

    // Prefer a known surface over using the entity's own elevation.
    double z_ground       = std::nan("");
    double z_relative     = std::nan("");
    bool   follows_entity = false;
    if (roadmanager::Position::GetOpenDrive()->GetNumOfRoads() > 0)
    {
        z_ground   = pos->GetZRoad();
        z_relative = pos->GetZRelative();
    }
    else if (!std::isnan(ground_plane_z_))
    {
        z_ground   = ground_plane_z_;
        z_relative = pos->GetZ() - z_ground;
    }
    else if (!std::isnan(flat_scene_z_))
    {
        z_ground   = flat_scene_z_;
        z_relative = pos->GetZ() - z_ground;
        // An entity at the base of a thin scene may be just below its top.
        if (z_relative >= -RoadGeom::FLAT_SCENE_HEIGHT_LIMIT)
        {
            z_relative = MAX(0.0, z_relative);
        }
    }
    else if (entity_shadow_fallback_)
    {
        z_ground       = pos->GetZ();
        z_relative     = 0.0;
        follows_entity = true;
    }

    if (std::isnan(z_ground) || z_relative < -1e-2)
    {
        // no ground or entity below ground level
        pat_->setNodeMask(0x0);
        return;
    }

    if (!z_initialized_ || abs(z_relative - z_) > 1e-2)
    {
        z_             = z_relative;
        z_initialized_ = true;
        recalculate    = true;
    }

    if (pat_->getNodeMask() != static_cast<osg::Node::NodeMask>(node_mask_))
    {
        // probably was hidden due to no road or ground plane, now we have one, show it again
        pat_->setNodeMask(node_mask_);
    }

    pat_->setPosition(osg::Vec3(pos->GetX() - origin_x, pos->GetY() - origin_y, z_ground));

    if (follows_entity)
    {
        pat_->setAttitude(osg::Quat(pos->GetH(), osg::Vec3(osg::Z_AXIS)));
    }
    else
    {
        // Include pitch from the road's roll change rate in absolute pitch mode.
        int    mode     = (pos->GetMode(roadmanager::Position::PosModeType::SET) & roadmanager::Position::PosMode::P_MASK);
        double p_offset = (mode == roadmanager::Position::PosMode::P_ABS) ? pos->GetPOffset() : 0.0;

        pat_->setAttitude(osg::Quat(pos->GetR() - pos->GetRRelative(),
                                    osg::Vec3(osg::X_AXIS),
                                    pos->GetP() - pos->GetPRelative() + p_offset,
                                    osg::Vec3(osg::Y_AXIS),
                                    pos->GetH(),
                                    osg::Vec3(osg::Z_AXIS)));
    }

    double p = pos->GetP();
    double r = pos->GetR();

    if (abs(p - p_) > 0.1 || abs(r - r_) > 0.1)
    {
        // rescale - projection of object changing wrt orientation
        scale_x_    = abs(cos(p)) + abs((height_ / length_) * sin(p));
        scale_y_    = abs(cos(r)) + abs((height_ / width_) * sin(r));
        p_          = p;
        r_          = r;
        recalculate = true;
    }

    if (recalculate)
    {
        Recalculate();
    }
}

void viewer::Shadow::Recalculate()
{
    double add_z = is_vehicle_ ? vehicle_z_offset_ : 0.0;  // For vehicles, consider some ground clearance for shadow softening

    const double thickness        = MAX(length_, width_);
    const double thickness_factor = collar_min_size_ > 0.0 && thickness < collar_min_size_ ? MAX(0.0, thickness) / collar_min_size_ : 1.0;
    double       collar_size      = MAX(collar_min_size_, MIN((z_ + add_z + height_) * height_factor_, collar_max_size_)) * thickness_factor;

    // calculate collar offset, from center at object edge, + outwards, - inwards
    double collar_offset = collar_offset_factor_ * collar_size / 2 + add_z * offset_z_factor_;

    // limit offset to half collar size
    collar_offset = ABS_LIMIT(collar_offset, collar_size / 2);

    // the inner rectangle to the center of the circle quadrant and the collar to the edges of the circle
    double inner_width  = MAX(0, scale_x_ * length_ - (collar_size / 2.0 - collar_offset) * 2);
    double inner_height = MAX(0, scale_y_ * width_ - (collar_size / 2.0 - collar_offset) * 2);

    double x_coords[4] = {-inner_width / 2.0 - collar_size, -inner_width / 2.0, inner_width / 2.0, inner_width / 2.0 + collar_size};
    double y_coords[4] = {-inner_height / 2.0 - collar_size, -inner_height / 2.0, inner_height / 2.0, inner_height / 2.0 + collar_size};

    // update vertices based on the new dimensions, keeping the same 4x4 grid structure
    double z_coord = is_vehicle_ ? 0.05 : 0.01;
    for (int r = 0; r < 4; ++r)
    {
        for (int c = 0; c < 4; ++c)
        {
            vertices_->at(r * 4 + c) = osg::Vec3(x_coords[c] + x_offset_, y_coords[r], z_coord);
        }
    }
    vertices_->dirty();

    color_->at(0).a() = static_cast<float>(MAX(min_alpha_, 1.0 - z_ / max_z_) * thickness_factor);
    color_->dirty();
}

int Viewer::AddEntityModel(EntityModel* model)
{
    entities_.push_back(model);

    // Focus on first added car
    if (entities_.size() == 1)
    {
        (static_cast<osgGA::KeySwitchMatrixManipulator*>(osgViewer_->getCameraManipulator()))->selectMatrixManipulator(0);
        SetVehicleInFocus(0);
    }

    return 0;
}

void Viewer::RemoveCar(int index)
{
    if (entities_[static_cast<unsigned int>(index)] != nullptr)
    {
        entities_[static_cast<unsigned int>(index)]->parent_->removeChild(entities_[static_cast<unsigned int>(index)]->lod_);
        delete (entities_[static_cast<unsigned int>(index)]);
    }
    entities_.erase(entities_.begin() + index);

    if (currentCarInFocus_ > index && currentCarInFocus_ > 0)
    {
        // Shift with reduces list
        currentCarInFocus_--;
        SetVehicleInFocus((currentCarInFocus_) % static_cast<int>(entities_.size()));
    }
    else if (currentCarInFocus_ == index)
    {
        if (entities_.size() > 0)
        {
            // Reset camera focus
            SetVehicleInFocus((currentCarInFocus_) % static_cast<int>(entities_.size()));
        }
    }

    if (entities_.size() == 0)
    {
        // No more objects to follow, switch camera model
        currentCarInFocus_ = -1;
        (static_cast<osgGA::KeySwitchMatrixManipulator*>(osgViewer_->getCameraManipulator()))->selectMatrixManipulator(5);
    }
}

void Viewer::ReplaceCar(int index, EntityModel* model)
{
    if (entities_[static_cast<unsigned int>(index)] != nullptr)
    {
        entities_[static_cast<unsigned int>(index)]->parent_->removeChild(entities_[static_cast<unsigned int>(index)]->txNode_);
        delete (entities_[static_cast<unsigned int>(index)]);
        entities_[static_cast<unsigned int>(index)] = model;
    }

    if (currentCarInFocus_ == index)
    {
        if (entities_.size() > 0)
        {
            SetVehicleInFocus((currentCarInFocus_) % static_cast<int>(entities_.size()));
        }
        else
        {
            // No more objects to follow, switch camera model
            currentCarInFocus_ = -1;
            (static_cast<osgGA::KeySwitchMatrixManipulator*>(osgViewer_->getCameraManipulator()))->selectMatrixManipulator(5);
        }
    }
}

void Viewer::RemoveCar(std::string name)
{
    for (size_t i = 0; i < entities_.size(); i++)
    {
        if (entities_[i]->name_ == name)
        {
            if (entities_[i] != nullptr)
            {
                RemoveCar(static_cast<int>(i));
                return;
            }
        }
    }
}

osg::ref_ptr<osg::Group> Viewer::LoadEntityModel(const char* filename, osg::BoundingBox& bb)
{
    osg::ref_ptr<osg::Node>  node;
    osg::ref_ptr<osg::Group> group = new osg::Group;

    node = osgDB::readNodeFile(filename);
    if (!node)
    {
        return 0;
    }

    osg::ComputeBoundsVisitor cbv;
    node->accept(cbv);
    bb = cbv.getBoundingBox();

    node->setNodeMask(NodeMask::NODE_MASK_ENTITY_MODEL);
    group->addChild(node);

    return group;
}

bool Viewer::CreateRoadMarkLines(roadmanager::OpenDrive* od)
{
    double    z_offset = 0.10;
    osg::Vec3 point(0, 0, 0);

    for (unsigned int r = 0; r < od->GetNumOfRoads(); r++)
    {
        roadmanager::Road* road = od->GetRoadByIdx(r);
        for (unsigned int i = 0; i < road->GetNumberOfLaneSections(); i++)
        {
            roadmanager::LaneSection* lane_section = road->GetLaneSectionByIdx(i);
            for (unsigned int j = 0; j < lane_section->GetNumberOfLanes(); j++)
            {
                roadmanager::Lane* lane = lane_section->GetLaneByIdx(j);
                for (unsigned int k = 0; k < lane->GetNumberOfRoadMarks(); k++)
                {
                    roadmanager::LaneRoadMark* lane_roadmark = lane->GetLaneRoadMarkByIdx(k);
                    for (unsigned int m = 0; m < lane_roadmark->GetNumberOfRoadMarkTypes(); m++)
                    {
                        roadmanager::LaneRoadMarkType* lane_roadmarktype = lane_roadmark->GetLaneRoadMarkTypeByIdx(m);

                        for (unsigned int n = 0; n < lane_roadmarktype->GetNumberOfRoadMarkTypeLines(); n++)
                        {
                            roadmanager::LaneRoadMarkTypeLine* lane_roadmarktypeline = lane_roadmarktype->GetLaneRoadMarkTypeLineByIdx(n);
                            roadmanager::OSIPoints*            curr_osi_rm           = lane_roadmarktypeline->GetOSIPoints();

                            // osg references for road mark osi points
                            osg::ref_ptr<osg::Geometry>  osi_rm_geom   = new osg::Geometry;
                            osg::ref_ptr<osg::Vec3Array> osi_rm_points = new osg::Vec3Array;
                            osg::ref_ptr<osg::Vec4Array> osi_rm_color  = new osg::Vec4Array;
                            osg::ref_ptr<osg::Point>     osi_rm_point  = new osg::Point();
                            osi_rm_color->push_back(ODR2OSGColor(lane_roadmark->GetColor()));

                            // osg references for drawing lines between each road mark osi points
                            osg::ref_ptr<osg::Vec4Array> color     = new osg::Vec4Array;
                            osg::ref_ptr<osg::LineWidth> lineWidth = new osg::LineWidth();
                            osg::ref_ptr<osg::Geometry>  geom;
                            osg::ref_ptr<osg::Vec3Array> points;

                            if (lane_roadmark->GetWeight() == roadmanager::LaneRoadMark::BOLD)
                            {
                                lineWidth->setWidth(OSI_LINE_WIDTH_BOLD);
                            }
                            else
                            {
                                lineWidth->setWidth(OSI_LINE_WIDTH);
                            }

                            int startpoint = 0;

                            for (int q = 0; q < static_cast<int>(curr_osi_rm->GetPoints().size()); q++)
                            {
                                if (q == startpoint)
                                {
                                    // new geometry at new startpoint
                                    geom   = new osg::Geometry;
                                    points = new osg::Vec3Array;
                                }

                                roadmanager::PointStruct osi_point = curr_osi_rm->GetPoint(q);

                                // start point of each road mark
                                point.set(static_cast<float>(osi_point.x - origin_[0]),
                                          static_cast<float>(osi_point.y - origin_[1]),
                                          static_cast<float>(osi_point.z + z_offset));

                                points->push_back(point);

                                if (q == startpoint || osi_point.endpoint)
                                {
                                    osi_rm_points->push_back(point);
                                }

                                if (osi_point.endpoint)
                                {
                                    // Draw lines from the start of the roadmark to the end of the roadmark
                                    geom->setVertexArray(points.get());
                                    geom->setColorArray(osi_rm_color.get());
                                    geom->setColorBinding(osg::Geometry::BIND_OVERALL);
                                    geom->addPrimitiveSet(new osg::DrawArrays(GL_LINE_STRIP, 0, static_cast<int>(points->size())));
                                    geom->getOrCreateStateSet()->setAttributeAndModes(lineWidth, osg::StateAttribute::ON);
                                    geom->getOrCreateStateSet()->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);

                                    geom->setNodeMask(NodeMask::NODE_MASK_OSI_LINES);
                                    osiFeatures_->addChild(geom);

                                    startpoint = q + 1;  // next point after endpoint is always a start point
                                }
                            }

                            // Put points at the start and end of the roadmark
                            osi_rm_point->setSize(6.0f);
                            osi_rm_geom->setVertexArray(osi_rm_points.get());
                            osi_rm_geom->setColorArray(osi_rm_color.get());
                            osi_rm_geom->setColorBinding(osg::Geometry::BIND_OVERALL);
                            osi_rm_geom->addPrimitiveSet(new osg::DrawArrays(GL_POINTS, 0, static_cast<int>(osi_rm_points->size())));
                            osi_rm_geom->getOrCreateStateSet()->setAttributeAndModes(osi_rm_point, osg::StateAttribute::ON);
                            osi_rm_geom->getOrCreateStateSet()->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);

                            osi_rm_geom->setNodeMask(NodeMask::NODE_MASK_OSI_POINTS);
                            osiFeatures_->addChild(osi_rm_geom);
                        }
                    }
                }
            }
        }
    }

    return true;
}

bool Viewer::CreateRoadLines(Viewer* viewer, roadmanager::OpenDrive* od)
{
    double                z_offset = 0.10;
    roadmanager::Position pos;
    osg::Vec3             point(0, 0, 0);

    for (unsigned int r = 0; r < od->GetNumOfRoads(); r++)
    {
        roadmanager::Road* road = od->GetRoadByIdx(r);

        if (road->GetNumberOfGeometries() == 0)
        {
            continue;
        }

        // Road key points
        osg::ref_ptr<osg::Geometry>  kp_geom   = new osg::Geometry;
        osg::ref_ptr<osg::Vec3Array> kp_points = new osg::Vec3Array;
        osg::ref_ptr<osg::Vec4Array> kp_color  = new osg::Vec4Array;
        osg::ref_ptr<osg::Point>     kp_point  = new osg::Point();

        roadmanager::Geometry* geom = nullptr;
        for (unsigned int i = 0; i < road->GetNumberOfGeometries() + 1; i++)
        {
            if (i < road->GetNumberOfGeometries())
            {
                geom = road->GetGeometry(i);
                pos.SetTrackPos(road->GetId(), geom->GetS(), 0.0);
            }
            else
            {
                pos.SetTrackPos(road->GetId(), geom->GetS() + geom->GetLength(), 0.0);
            }

            point.set(static_cast<float>(pos.GetX() - origin_[0]),
                      static_cast<float>(pos.GetY() - origin_[1]),
                      static_cast<float>(pos.GetZ() + z_offset));
            kp_points->push_back(point);

            if (i == 0)
            {
                kp_color->push_back(osg::Vec4(SE_Color::Color2RBG(SE_Color::Color::YELLOW)[0],
                                              SE_Color::Color2RBG(SE_Color::Color::YELLOW)[1],
                                              SE_Color::Color2RBG(SE_Color::Color::YELLOW)[2],
                                              1.0));
            }
            else
            {
                kp_color->push_back(osg::Vec4(SE_Color::Color2RBG(SE_Color::Color::RED)[0],
                                              SE_Color::Color2RBG(SE_Color::Color::RED)[1],
                                              SE_Color::Color2RBG(SE_Color::Color::RED)[2],
                                              1.0));
            }
        }

        kp_point->setSize(12.0f);
        kp_geom->setVertexArray(kp_points.get());
        kp_geom->setColorArray(kp_color.get());
        kp_geom->setColorBinding(osg::Geometry::BIND_PER_VERTEX);
        kp_geom->addPrimitiveSet(new osg::DrawArrays(GL_POINTS, 0, static_cast<int>(kp_points->size())));
        kp_geom->getOrCreateStateSet()->setAttributeAndModes(kp_point, osg::StateAttribute::ON);
        kp_geom->getOrCreateStateSet()->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
        kp_geom->setNodeMask(NODE_MASK_ODR_FEATURES);

        odrLines_->addChild(kp_geom);

        for (unsigned int i = 0; i < road->GetNumberOfLaneSections(); i++)
        {
            roadmanager::LaneSection* lane_section = road->GetLaneSectionByIdx(i);
            for (unsigned int j = 0; j < lane_section->GetNumberOfLanes(); j++)
            {
                roadmanager::Lane* lane = lane_section->GetLaneByIdx(j);

                // For laneId = 0, visualize reference line (k=0, laneId=0) and center lane (k=1)
                // Other lanes visualize lane center (k=0) and lane boundary (k=1)
                for (unsigned int k = 0; k < 2; k++)
                {
                    // osg references for drawing lines on the lane center using osi points
                    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array;

                    if (lane->GetId() == 0 && k == 0)
                    {
                        // road reference line
                        roadmanager::OSIPoints ref_line_osi_points = lane_section->GetRefLineOSIPoints();
                        for (const auto& ref_line_point : ref_line_osi_points.GetPoints())
                        {
                            vertices->push_back(osg::Vec3(static_cast<float>(ref_line_point.x - origin_[0]),
                                                          static_cast<float>(ref_line_point.y - origin_[1]),
                                                          static_cast<float>(ref_line_point.z + z_offset)));
                        }
                    }
                    else
                    {
                        roadmanager::OSIPoints* curr_osi = nullptr;

                        if (k == 0)
                        {
                            curr_osi = lane->GetOSIPoints();  // road center lane and mid driving lanes
                        }
                        else if (lane->GetLaneBoundary() != nullptr)
                        {
                            curr_osi = lane->GetLaneBoundary()->GetOSIPoints();  // lane boundary when available
                        }

                        if (curr_osi == nullptr)
                        {
                            continue;
                        }

                        for (const auto& osi_point_s : curr_osi->GetPoints())
                        {
                            vertices->push_back(osg::Vec3(static_cast<float>(osi_point_s.x - origin_[0]),
                                                          static_cast<float>(osi_point_s.y - origin_[1]),
                                                          static_cast<float>(osi_point_s.z + z_offset)));
                        }
                    }

                    PolyLine* pline = nullptr;
                    if (lane->GetId() == 0)
                    {
                        if (k == 0)
                        {
                            // reference line
                            pline = AddPolyLine(viewer,
                                                odrLines_,
                                                vertices,
                                                osg::Vec4(SE_Color::Color2RBG(SE_Color::Color::YELLOW)[0],
                                                          SE_Color::Color2RBG(SE_Color::Color::YELLOW)[1],
                                                          SE_Color::Color2RBG(SE_Color::Color::YELLOW)[2],
                                                          1.0),
                                                2.0,
                                                OSI_DOT_SIZE);
                        }
                        else
                        {
                            // center lane
                            pline = AddPolyLine(viewer,
                                                odrLines_,
                                                vertices,
                                                osg::Vec4(SE_Color::Color2RBG(SE_Color::Color::RED)[0],
                                                          SE_Color::Color2RBG(SE_Color::Color::RED)[1],
                                                          SE_Color::Color2RBG(SE_Color::Color::RED)[2],
                                                          1.0),
                                                6.0,
                                                OSI_DOT_SIZE);
                        }
                    }
                    else if (k == 0)
                    {
                        pline = AddPolyLine(viewer,
                                            odrLines_,
                                            vertices,
                                            osg::Vec4(SE_Color::Color2RBG(SE_Color::Color::BLUE)[0],
                                                      SE_Color::Color2RBG(SE_Color::Color::BLUE)[1],
                                                      SE_Color::Color2RBG(SE_Color::Color::BLUE)[2],
                                                      1.0),
                                            1.5,
                                            OSI_DOT_SIZE);
                    }
                    else
                    {
                        pline = AddPolyLine(viewer,
                                            odrLines_,
                                            vertices,
                                            osg::Vec4(SE_Color::Color2RBG(SE_Color::Color::GRAY)[0],
                                                      SE_Color::Color2RBG(SE_Color::Color::GRAY)[1],
                                                      SE_Color::Color2RBG(SE_Color::Color::GRAY)[2],
                                                      1.0),
                                            1.5,
                                            OSI_DOT_SIZE);
                    }
                    if (pline != nullptr)
                    {
                        pline->SetNodeMaskLines(NodeMask::NODE_MASK_ODR_FEATURES);

                        if (lane->GetId() == 0 && k == 1)
                        {
                            pline->SetNodeMaskDots(NodeMask::NODE_MASK_ODR_FEATURES);
                        }
                        else
                        {
                            pline->SetNodeMaskDots(NodeMask::NODE_MASK_OSI_POINTS);
                        }
                    }
                }
            }
        }
    }

    return true;
}

bool Viewer::CreateRoadSensors(MovingModel* moving_model)
{
    moving_model->road_sensor_  = CreateSensor(SE_Color::Color2RBG(SE_Color::Color::GRAY), {0.0, 0.0, 0.0}, true, false, 0.35, 2.5);
    moving_model->route_sensor_ = CreateSensor(SE_Color::Color2RBG(SE_Color::Color::BLUE), {0.0, 0.0, 0.0}, true, false, 0.30, 2.5);
    moving_model->lane_sensor_  = CreateSensor(SE_Color::Color2RBG(SE_Color::Color::GRAY), {0.0, 0.0, 0.0}, true, true, 0.25, 2.5);

    return true;
}

PointSensor* Viewer::CreateSensor(const float (&color)[3],
                                  const double (&pos)[3],
                                  bool   create_ball,
                                  bool   create_line,
                                  double ball_radius,
                                  double line_width)
{
    PointSensor* sensor = new PointSensor();
    sensor->group_      = new osg::Group();

    // Point
    if (create_ball)
    {
        osg::ref_ptr<osg::ShapeDrawable> shape = new osg::ShapeDrawable(new osg::Sphere(osg::Vec3(0.0, 0.0, 0.0), static_cast<float>(ball_radius)));
        shape->setColor(osg::Vec4(color[0], color[1], color[2], 1.0));

        osg::ref_ptr<osg::Geode> geode = new osg::Geode;
        geode->addDrawable(shape);

        sensor->ball_ = new osg::PositionAttitudeTransform;
        sensor->ball_->addChild(geode);
        sensor->ball_->setPosition(osg::Vec3(pos[0], pos[1], pos[2]));

        sensor->ball_radius_ = ball_radius;
        sensor->group_->addChild(sensor->ball_);
    }

    // line
    if (create_line)
    {
        sensor->line_vertex_data_ = new osg::Vec3Array;
        sensor->line_vertex_data_->push_back(osg::Vec3d(pos[0], pos[1], pos[2]));
        sensor->line_vertex_data_->push_back(osg::Vec3d(pos[0], pos[1], pos[2]));

        osg::ref_ptr<osg::Group> group = new osg::Group;
        sensor->line_                  = new osg::Geometry();
        group->addChild(sensor->line_);
        // sensor->line_->setCullingActive(false);
        sensor->line_->setVertexArray(sensor->line_vertex_data_.get());
        sensor->line_->addPrimitiveSet(new osg::DrawArrays(osg::PrimitiveSet::LINE_STRIP, 0, 2));

        osg::ref_ptr<osg::LineWidth> lineWidth = new osg::LineWidth();
        lineWidth->setWidth(static_cast<float>(line_width));
        sensor->line_->getOrCreateStateSet()->setAttributeAndModes(lineWidth, osg::StateAttribute::ON);
        sensor->line_->getOrCreateStateSet()->setMode(GL_LIGHTING, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);

        osg::ref_ptr<osg::Vec4Array> color_ = new osg::Vec4Array;
        color_->push_back(osg::Vec4(color[0], color[1], color[2], 1.0));
        sensor->line_->setColorArray(color_.get());
        sensor->line_->setColorBinding(osg::Geometry::BIND_PER_PRIMITIVE_SET);
        // sensor->line_->setDataVariance(osg::Object::DYNAMIC);
        sensor->group_->addChild(group);
    }

    SensorSetPivotPos(sensor, pos[0], pos[1], pos[2]);
    SensorSetTargetPos(sensor, pos[0], pos[1], pos[2]);

    // Make sensor visible as default
    roadSensors_->addChild(sensor->group_);
    sensor->Show();

    return sensor;
}

void Viewer::SetLightMaterialAndColor(Object::VehicleLightStatus* light, CarModel* model)
{
    light->mode  = Object::VehicleLightMode::UNKNOWN;
    light->color = Object::VehicleLightColor::UNKNOWN;

    for (const auto& material : model->light_material_)
    {
        if (material == nullptr || light->LightType2Str(light->type) != material->getName())
        {
            continue;
        }

        // Get diffuse and emission colors
        const osg::Vec4& diffuseColor =
            material->getDiffuseFrontAndBack() ? material->getDiffuse(osg::Material::FRONT_AND_BACK) : material->getDiffuse(osg::Material::FRONT);

        const osg::Vec4& emissionColor =
            material->getEmissionFrontAndBack() ? material->getEmission(osg::Material::FRONT_AND_BACK) : material->getEmission(osg::Material::FRONT);

        // Update light status with material colors
        light->rgb[0] = diffuseColor.r();
        light->rgb[1] = diffuseColor.g();
        light->rgb[2] = diffuseColor.b();

        // Save the material color
        light->baseRgb[0] = diffuseColor.r();
        light->baseRgb[1] = diffuseColor.g();
        light->baseRgb[2] = diffuseColor.b();

        light->emission[0] = emissionColor.r();
        light->emission[1] = emissionColor.g();
        light->emission[2] = emissionColor.b();

        GetRgbMinMaxColor(light->baseRgb, light->rgb, light->maxRgb);
        LOG_DEBUG(
            "Init LightState: Setting light {} with rgb {:.2f}, {:.2f}, {:.2f} to min rgb {:.2f}, {:.2f}, {:.2f} and max rgb {:.2f}, {:.2f}, {:.2f}",
            light->LightType2Str(light->type),
            light->baseRgb[0],
            light->baseRgb[1],
            light->baseRgb[2],
            light->rgb[0],
            light->rgb[1],
            light->rgb[2],
            light->maxRgb[0],
            light->maxRgb[1],
            light->maxRgb[2]);

        break;
    }
}

void Viewer::UpdateRoadSensors(PointSensor*           road_sensor,
                               PointSensor*           route_sensor,
                               PointSensor*           lane_sensor,
                               roadmanager::Position* pos,
                               roadmanager::Layer     current_layer)
{
    if (road_sensor == 0 || route_sensor == 0 || lane_sensor == 0)
    {
        return;
    }

    roadmanager::Position track_pos(*pos);
    track_pos.SetTrackPos(pos->GetTrackId(), pos->GetS(), 0);

    SensorSetPivotPos(road_sensor, pos->GetX(), pos->GetY(), pos->GetZ());
    SensorSetTargetPos(road_sensor, track_pos.GetX(), track_pos.GetY(), track_pos.GetZ());
    UpdateSensor(road_sensor);

    roadmanager::Position route_pos(track_pos);
    roadmanager::Route*   r = pos->GetRoute();
    if (r && r->IsValid())
    {
        route_pos.SetLanePos(r->GetTrackId(), r->GetLaneId(), r->GetTrackS(), 0.0);
    }

    SensorSetPivotPos(route_sensor, pos->GetX(), pos->GetY(), pos->GetZ());
    SensorSetTargetPos(route_sensor, route_pos.GetX(), route_pos.GetY(), route_pos.GetZ());
    UpdateSensor(route_sensor);

    roadmanager::Position lane_pos(*pos);
    lane_pos.SetLanePos(pos->GetTrackId(), pos->GetLaneId(), pos->GetS(), 0, IDX_UNDEFINED, current_layer);

    SensorSetPivotPos(lane_sensor, pos->GetX(), pos->GetY(), pos->GetZ());
    SensorSetTargetPos(lane_sensor, lane_pos.GetX(), lane_pos.GetY(), lane_pos.GetZ());
    UpdateSensor(lane_sensor);
}

void Viewer::SensorSetPivotPos(PointSensor* sensor, double x, double y, double z)
{
    double z_offset   = 0.2;
    sensor->pivot_pos = osg::Vec3(static_cast<float>(x - origin_[0]),
                                  static_cast<float>(y - origin_[1]),
                                  static_cast<float>(z + MAX(sensor->ball_radius_ / 3.0, z_offset)));
}

void Viewer::SensorSetTargetPos(PointSensor* sensor, double x, double y, double z)
{
    double z_offset    = 0.2;
    sensor->target_pos = osg::Vec3(static_cast<float>(x - origin_[0]),
                                   static_cast<float>(y - origin_[1]),
                                   static_cast<float>(z + MAX(sensor->ball_radius_ / 3.0, z_offset)));
}

void Viewer::UpdateSensor(PointSensor* sensor)
{
    if (sensor == 0)
    {
        return;
    }

    // Line
    if (sensor->line_)
    {
        sensor->line_vertex_data_->clear();
        sensor->line_vertex_data_->push_back(sensor->pivot_pos);
        sensor->line_vertex_data_->push_back(sensor->target_pos);
        sensor->line_->dirtyGLObjects();
        sensor->line_->dirtyBound();
        sensor->line_vertex_data_->dirty();
    }

    // Point/ball
    if (sensor->ball_)
    {
        sensor->ball_->setPosition(sensor->target_pos);
    }
}

int Viewer::LoadEnvironment(const char* filename)
{
    // First, assume absolute path or relative current directory
    if (strcmp(FileNameOf(filename).c_str(), ""))
    {
        if ((environment_ = osgDB::readNodeFile(filename)) == 0)
        {
            return -1;
        }
    }
    else
    {
        LOG_WARN("AddEnvironment: No environment 3D model specified ({}) - go ahead without", filename);
    }

    return 0;
}

void Viewer::SetInfoText(const char* text)
{
    if (GetNodeMaskBit(NodeMask::NODE_MASK_INFO))
    {
        infoText->setText(text);
    }
    else
    {
        infoText->setText("");
    }
}

void Viewer::SetNodeMaskBits(int bits)
{
    osgViewer_->getCamera()->setCullMask(osgViewer_->getCamera()->getCullMask() | static_cast<unsigned int>(bits));
}

void Viewer::SetNodeMaskBits(int mask, int bits)
{
    osgViewer_->getCamera()->setCullMask((osgViewer_->getCamera()->getCullMask() & static_cast<unsigned int>(~mask)) |
                                         static_cast<unsigned int>(bits));
}

void Viewer::ClearNodeMaskBits(int bits)
{
    osgViewer_->getCamera()->setCullMask(osgViewer_->getCamera()->getCullMask() & static_cast<unsigned int>(~bits));
}

void Viewer::ToggleNodeMaskBits(int bits)
{
    osgViewer_->getCamera()->setCullMask(osgViewer_->getCamera()->getCullMask() ^ static_cast<unsigned int>(bits));
}

int Viewer::GetNodeMaskBit(int mask)
{
    return static_cast<int>(osgViewer_->getCamera()->getCullMask() & static_cast<unsigned int>(mask));
}

int Viewer::GetNodeMask()
{
    return static_cast<int>(osgViewer_->getCamera()->getCullMask());
}

void Viewer::SetCameraTrackNode(osg::ref_ptr<osg::Node> node, bool calcDistance)
{
    rubberbandManipulator_->setTrackNode(node, calcDistance);
    nodeTrackerManipulator_->setTrackNode(node);
}

void Viewer::SetVehicleInFocus(int idx, bool calcDistance)
{
    if (idx >= 0 && idx < static_cast<int>(entities_.size()))
    {
        // focus on entity, calculate distance only when  first vehicle and non top views
        SetCameraTrackNode(entities_[static_cast<unsigned int>(idx)]->bbGroup_, calcDistance);
        rubberbandManipulator_->setTrackTransform(entities_[static_cast<unsigned int>(idx)]->txNode_);
    }
    else if (idx >= static_cast<int>(entities_.size()) && entities_.size() > 1)
    {
        // special mode 1: Fit all entities in view, focus on geometric center
        SetCameraTrackNode(nullptr, false);
    }
    else if (idx < 0 && environment_ != nullptr)
    {
        // special mode 2: Track environment model
        SetCameraTrackNode(environment_, true);
        rubberbandManipulator_->setTrackTransform(nullptr);
    }
    else
    {
        LOG_WARN("SetVehicleInFocus: Invalid vehicle index {} - no change in focus", idx);
        return;
    }
    currentCarInFocus_ = CLAMP(idx, -1, static_cast<int>(entities_.size()));
}

void SetFixCameraFlag(bool fixed)
{
    (void)fixed;
}

void SetFixCameraPosition(osg::Vec3 pos, osg::Vec3 rot)
{
    (void)pos;
    (void)rot;
}

void Viewer::SetWindowTitle(std::string title)
{
    // Decorate window border with application name
    osgViewer::ViewerBase::Windows wins;
    osgViewer_->getWindows(wins);
    if (wins.size() > 0)
    {
        wins[0]->setWindowName(title);
    }
}

void Viewer::SetWindowTitleFromArgs(std::vector<std::string>& args)
{
    std::string titleString;
    SE_Options& opt               = SE_Env::Inst().GetOptions();
    bool        osc_active        = false;
    bool        param_dist_active = false;
    for (unsigned int i = 0; i < args.size(); i++)
    {
        std::string arg = args[i];
        if (i == 0)
        {
            if (args[i].compare(0, 2, "--"))
            {
                // first argument is not an esmini argument, assume it's the name of the application.
                titleString += FileNameWithoutExtOf(arg) + " ";
            }
            else
            {
                // add esmini as application name
                arg = "esmini";
                titleString += arg + " ";
            }
        }
        else if (arg == "--osc" || arg == "--odr" || arg == "--model")
        {
            titleString += arg + " ";
            i++;
            if (opt.IsOptionArgumentSet("osc"))
            {
                titleString += FileNameOf(opt.GetOptionValue("osc")) + " ";
            }
            else
            {
                titleString += FileNameOf(args[i]) + " ";
            }

            if (opt.IsOptionArgumentSet("param_dist"))
            {
                OSCParameterDistribution& dist = OSCParameterDistribution::Inst();
                titleString += " " + std::to_string(dist.GetIndex() + 1) + " of " + std::to_string(dist.GetNumPermutations()) + " ";
                param_dist_active = true;
            }
            osc_active = true;
        }
        else if (arg == "--window")
        {
            i += 4;
        }
        else if (arg == "--param_dist" &&
                 !param_dist_active)  // if only --param_dist directly set in command line and not parm_dist already set by --osc <param_dist_file>
        {
            if (opt.IsOptionArgumentSet("osc") && !osc_active)  // if ony --param_dist <param_dist_file>, set osc file name
            {
                arg = "--osc";
                titleString += arg + " ";
                titleString += FileNameOf(opt.GetOptionValue("osc")) + " ";
            }
            i += 1;
            OSCParameterDistribution& dist = OSCParameterDistribution::Inst();
            titleString += " " + std::to_string(dist.GetIndex() + 1) + " of " + std::to_string(dist.GetNumPermutations()) + " ";
        }
        else if (arg == "--param_permutation")
        {
            i += 1;
        }
    }

    SetWindowTitle(titleString);
}

void Viewer::SetWindowTitleFromArgs(int argc, char* argv[])
{
    std::vector<std::string> args;

    for (int i = 0; i < argc; i++)
    {
        args.push_back(argv[i]);
    }

    SetWindowTitleFromArgs(args);
}

PolyLine* Viewer::AddPolyLine(Viewer* viewer, osg::ref_ptr<osg::Vec3Array> points, osg::Vec4 color, double width, double dotsize)
{
    PolyLine* pline = new PolyLine(viewer, root_origin2odr_, points, color, width, dotsize);
    polyLine_.push_back(pline);
    return polyLine_.back();
}

PolyLine* Viewer::AddPolyLine(Viewer* viewer, osg::Group* parent, osg::ref_ptr<osg::Vec3Array> points, osg::Vec4 color, double width, double dotsize)
{
    PolyLine* pline = new PolyLine(viewer, parent, points, color, width, dotsize);
    polyLine_.push_back(pline);
    return pline;
}

void Viewer::RegisterKeyEventCallback(KeyEventCallbackFunc func, void* data)
{
    KeyEventCallback cb;
    cb.func = func;
    cb.data = data;
    callback_.push_back(cb);
}

void Viewer::RegisterImageCallback(ImageCallbackFunc func, void* data)
{
    imgCallback_.func = func;
    imgCallback_.data = data;
    UpdateOffScreenStatus();
}

void Viewer::SaveImagesToFile(int nrOfFrames)
{
    saveImagesToFile_ = nrOfFrames;
    UpdateOffScreenStatus();
}

bool Viewer::IsOffScreenRequested()
{
    return saveImagesToFile_ != 0 || SE_Env::Inst().GetSaveImagesToRAM() || imgCallback_.func != nullptr;
}

void Viewer::UpdateOffScreenStatus()
{
    SetOffScreenActive(IsOffScreenRequested());
}

void Viewer::SetOffScreenActive(bool state)
{
    // Register callback for fetch rendered image into RAM buffer
    if (state == true)
    {
        if (osgViewer_->getCamera()->getFinalDrawCallback() != fetch_image_)
        {
            osgViewer_->getCamera()->setFinalDrawCallback(fetch_image_);
        }
    }
    else
    {
        if (osgViewer_->getCamera()->getFinalDrawCallback() == fetch_image_)
        {
            osgViewer_->getCamera()->removeFinalDrawCallback(fetch_image_);
        }
    }
}

void Viewer::Frame(double time)
{
    if (rubberbandManipulator_->getTrackNode() == nullptr)
    {
        if (entities_.size() > 1)
        {
            // calculate center point of all entities, and set distance based on bounding box size
            double min_x = 0.0, min_y = 0.0, max_x = 0.0, max_y = 0.0, min_z = 0.0, max_z = 0.0;
            for (unsigned int i = 0; i < entities_.size(); i++)
            {
                const osg::Vec3d* v = entities_[i]->GetPosition();
                if (v == nullptr)
                {
                    continue;  // no position available
                }
                double x = v->x() + origin_[0];
                double y = v->y() + origin_[1];
                double z = v->z() + origin_[2];
                if (i == 0)
                {
                    min_x = max_x = x;
                    min_y = max_y = y;
                    min_z = max_z = z;
                }
                else
                {
                    min_x = MIN(min_x, x);
                    max_x = MAX(max_x, x);
                    min_y = MIN(min_y, y);
                    max_y = MAX(max_y, y);
                    min_z = MIN(min_z, z);
                    max_z = MAX(max_z, z);
                }
            }

            float  center_x = static_cast<float>((min_x + max_x) / 2.0);
            float  center_y = static_cast<float>((min_y + max_y) / 2.0);
            float  center_z = static_cast<float>((min_z + max_z) / 2.0);
            double distance = GetLengthOfLine2D(min_x, min_y, max_x, max_y);
            rubberbandManipulator_->setCenterAndDistance(osg::Vec3(center_x, center_y, center_z), 20 + distance);
        }
        else
        {
            rubberbandManipulator_->setTrackNode(environment_, true);
        }
    }

    time_ = time;

    if (IsOffScreenRequested())
    {
        renderSemaphore.Set();  // Raise semaphore to flag rendering ongoing
    }

    osgViewer_->frame();
    if (!IsOffScreenRequested())
    {
        frameCounter_++;
    }
}

void Viewer::SetFrictionScaleFactor(const double factor)
{
    frictionScaleFactor_ = factor;
}

double Viewer::GetFrictionScaleFactor() const
{
    return frictionScaleFactor_;
}

#include <osg/Geode>
#include <osg/Geometry>
#include <osg/LineWidth>
#include <osgText/Text>
#include <osgViewer/Viewer>

/**
 * @brief Creates a 3D coordinate system indicator node.
 *
 * This function generates an OpenSceneGraph node that draws a visual
 * representation of the X, Y, and Z axes at the origin.
 * - X-axis is Red
 * - Y-axis is Green
 * - Z-axis is Blue
 * Each axis line is 1 meter long.
 *
 * @return A pointer to an osg::Node containing the axis geometry.
 */
osg::Node* Viewer::CreateAxisIndicator()
{
    // Create a Geode to hold our geometry
    osg::ref_ptr<osg::Geode> geode = new osg::Geode();

    // --- Create the axis lines ---
    osg::ref_ptr<osg::Geometry> geom = new osg::Geometry();

    // Define the vertices for the 3 lines
    osg::ref_ptr<osg::Vec3Array> vertices = new osg::Vec3Array();
    // X-axis
    vertices->push_back(osg::Vec3(0.0f, 0.0f, 0.0f));
    vertices->push_back(osg::Vec3(1.0f, 0.0f, 0.0f));
    // Y-axis
    vertices->push_back(osg::Vec3(0.0f, 0.0f, 0.0f));
    vertices->push_back(osg::Vec3(0.0f, 1.0f, 0.0f));
    // Z-axis
    vertices->push_back(osg::Vec3(0.0f, 0.0f, 0.0f));
    vertices->push_back(osg::Vec3(0.0f, 0.0f, 1.0f));
    geom->setVertexArray(vertices.get());

    // Define the colors for each vertex
    osg::ref_ptr<osg::Vec4Array> colors = new osg::Vec4Array();

    colors->push_back(osg::Vec4(1.0, 0.1, 0.1, 1.0f));  // Red for X
    colors->push_back(osg::Vec4(1.0, 0.1, 0.1, 1.0f));
    colors->push_back(osg::Vec4(0.1, 0.9, 0.2, 1.0f));  // Green for Y
    colors->push_back(osg::Vec4(0.1, 0.9, 0.2, 1.0f));
    colors->push_back(osg::Vec4(0.1, 0.1, 1.0, 1.0f));  // Blue for Z
    colors->push_back(osg::Vec4(0.1, 0.1, 1.0, 1.0f));
    geom->setColorArray(colors.get());

    // Use BIND_PER_VERTEX to apply the color to each vertex
    geom->setColorBinding(osg::Geometry::BIND_PER_VERTEX);

    // Tell OSG to draw the 6 vertices as 3 separate lines
    geom->addPrimitiveSet(new osg::DrawArrays(GL_LINES, 0, 6));

    // Add the geometry to the geode
    geode->addDrawable(geom.get());

    // --- Set rendering states ---
    axis_indicator_stateset_ = geode->getOrCreateStateSet();
    // Disable lighting to see the raw colors
    axis_indicator_stateset_->setMode(GL_LIGHTING, osg::StateAttribute::OFF);
    // Set line width to make them more visible
    axis_indicator_stateset_->setAttributeAndModes(new osg::LineWidth(2.5f), osg::StateAttribute::ON);

    geom->setNodeMask(NodeMask::NODE_MASK_AXIS_INDICATOR);

    SetAxisIndicatorMode(strtoi(SE_Env::Inst().GetOptions().GetOptionValueByEnum(esmini_options::AXIS_INDICATOR)));

    return geode.release();
}

void Viewer::SetAxisIndicatorMode(int mode)
{
    switch (mode)
    {
        case 0:  // off
            ClearNodeMaskBits(NodeMask::NODE_MASK_AXIS_INDICATOR);
            break;
        case 1:  // on, depth test
            SetNodeMaskBits(NodeMask::NODE_MASK_AXIS_INDICATOR);
            // Disable depth test to always show on top
            axis_indicator_stateset_->setMode(GL_DEPTH, osg::StateAttribute::ON);
            axis_indicator_stateset_->setMode(GL_DEPTH_TEST, osg::StateAttribute::ON);
            axis_indicator_stateset_->setRenderBinToInherit();
            break;
        case 2:  // on, no depth test
            SetNodeMaskBits(NodeMask::NODE_MASK_AXIS_INDICATOR);
            // Disable depth test to always show on top
            axis_indicator_stateset_->setMode(GL_DEPTH, osg::StateAttribute::OFF);
            axis_indicator_stateset_->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF);
            axis_indicator_stateset_->setRenderBinDetails(INT_MAX, "RenderBin");
            break;
        default:
            LOG_WARN("SetAxisIndicatorMode: Invalid mode {} - no change", mode);
            return;
    }

    axis_indicator_mode_ = mode;
}

void Viewer::CycleAxisIndicatorMode()
{
    SetAxisIndicatorMode((axis_indicator_mode_ + 1) % 3);
}

bool ViewerEventHandler::handle(const osgGA::GUIEventAdapter& ea, osgGA::GUIActionAdapter&)
{
    switch (ea.getEventType())
    {
        case (osgGA::GUIEventAdapter::NONE):
            break;
        case (osgGA::GUIEventAdapter::PUSH):
            break;
        case (osgGA::GUIEventAdapter::RELEASE):
            break;
        case (osgGA::GUIEventAdapter::DOUBLECLICK):
            break;
        case (osgGA::GUIEventAdapter::DRAG):
            break;
        case (osgGA::GUIEventAdapter::MOVE):
            break;
        case (osgGA::GUIEventAdapter::KEYDOWN):
            break;
        case (osgGA::GUIEventAdapter::KEYUP):
            break;
        case (osgGA::GUIEventAdapter::FRAME):
            break;
        case (osgGA::GUIEventAdapter::SCROLL):
            break;
        case (osgGA::GUIEventAdapter::PEN_PRESSURE):
            break;
        case (osgGA::GUIEventAdapter::PEN_ORIENTATION):
            break;
        case (osgGA::GUIEventAdapter::PEN_PROXIMITY_ENTER):
            break;
        case (osgGA::GUIEventAdapter::PEN_PROXIMITY_LEAVE):
            break;
        case (osgGA::GUIEventAdapter::USER):
            break;
        case (osgGA::GUIEventAdapter::RESIZE):
            viewer_->infoTextCamera->setProjectionMatrix(osg::Matrix::ortho2D(0, ea.getWindowWidth(), 0, ea.getWindowHeight()));
            break;
        case (osgGA::GUIEventAdapter::CLOSE_WINDOW):
            viewer_->renderSemaphore.Release();  // no more rendering will happen
            viewer_->SetQuitRequest(true);
            break;
        case (osgGA::GUIEventAdapter::QUIT_APPLICATION):
            viewer_->SetQuitRequest(true);
            break;
    }

#if SHADOW_INTERACTION  // keep code showing how interaction with visualization can be implemented
    if (ea.getModKeyMask() & osgGA::GUIEventAdapter::MODKEY_RIGHT_SHIFT)
    {
        if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
        {
            double step    = 0.05 * ((ea.getModKeyMask() & osgGA::GUIEventAdapter::MODKEY_RIGHT_CTRL) ? -1 : 1);
            bool   updated = true;

            switch (ea.getKey())
            {
                case (0xff57):
                    shadow_params.height_factor += step;
                    break;
                case (0xff54):
                    shadow_params.roundness += step;
                    break;
                case (0xff56):
                    shadow_params.collar_min_size += step;
                    break;
                case (0xff51):
                    shadow_params.collar_max_size += step;
                    break;
                case (0xff0b):
                    shadow_params.collar_offset_factor += step;
                    break;
                case (0xff53):
                    shadow_params.offset_z_factor += step;
                    break;
                case (0xff50):
                    shadow_params.vehicle_z_offset += step;
                    break;
                case (0xff52):
                    break;
                default:
                    updated = false;
            }

            if (updated)
            {
                printf("key 0x%x step %.2f\n", ea.getKey(), step);
                printf(
                    "  height_factor: %.2f\n  roundness: %.2f\n  collar_min_size: %.2f\n  collar_max_size: %.2f\n  collar_offset_factor: %.2f\n  offset_z_factor %.2f\n  vehicle_z_offset: %.2f\n",
                    shadow_params.height_factor,
                    shadow_params.roundness,
                    shadow_params.collar_min_size,
                    shadow_params.collar_max_size,
                    shadow_params.collar_offset_factor,
                    shadow_params.offset_z_factor,
                    shadow_params.vehicle_z_offset);

                viewer_->renderSemaphore.Wait();  // Wait for current rendering to finish before updating parameters and recreating entities
                viewer_->shadow_texture_ = nullptr;

                for (auto& entity : viewer_->entities_)
                {
                    entity->parent_->removeChild(entity->group_);
                    delete entity;
                }
                viewer_->entities_.clear();  // trig recreate entities with new parameters
                viewer_->renderSemaphore.Release();
            }
            return true;
        }
    }
#endif
    switch (ea.getKey())
    {
        case ('C'):
        case ('c'):
            if (!viewer_->GetOSGScreenShotHandlerActive())
            {
                if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
                {
                    if (ea.getModKeyMask() & osgGA::GUIEventAdapter::MODKEY_SHIFT)
                    {
                        if (viewer_->GetSaveImagesToFile() == 0)
                        {
                            viewer_->SaveImagesToFile(-1);
                        }
                        else
                        {
                            viewer_->SaveImagesToFile(0);
                        }
                    }
                    else
                    {
                        viewer_->SaveImagesToFile(1);  // single frame
                    }
                }
            }
            break;
        case ('k'):
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->SetCameraMode((viewer_->camMode_ + 1) % static_cast<int>(viewer_->rubberbandManipulator_->GetNumberOfCameraModes()));
            }
            break;
        case ('K'):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                // Print current camera position
                osg::Vec3 pos, rot, rel_pos;
                viewer_->GetCameraPosAndRot(pos, rot);
                viewer_->GetCameraRelativePos(rel_pos);
                printf("Camera pos: %.5f, %.5f, %.5f rot: %.5f, %.5f, %.5f rel_pos: %.5f, %.5f, %.5f\n",
                       static_cast<double>(pos[0]),
                       static_cast<double>(pos[1]),
                       static_cast<double>(pos[2]),
                       static_cast<double>(rot[0]),
                       static_cast<double>(rot[1]),
                       static_cast<double>(rot[2]),
                       static_cast<double>(rel_pos[0]),
                       static_cast<double>(rel_pos[1]),
                       static_cast<double>(rel_pos[2]));
            }
        }
        break;
        case ('o'):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->ToggleNodeMaskBits(NodeMask::NODE_MASK_ODR_FEATURES);
            }
        }
        break;
        case ('R'):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->ToggleNodeMaskBits(NodeMask::NODE_MASK_ROUTE_WAYPOINTS);
            }
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_N):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->ToggleNodeMaskBits(NodeMask::NODE_MASK_TRAJECTORY_LINES);
            }
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_U):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->ToggleNodeMaskBits(NodeMask::NODE_MASK_OSI_LINES);
            }
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_V):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN && viewer_->roadGeom)
            {
                viewer_->roadGeom->SaveToFileVisible("generated_road_visible_filtered.osgb", viewer_->GetNodeMask());
            }
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_Y):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->ToggleNodeMaskBits(NodeMask::NODE_MASK_OSI_POINTS);
            }
        }
        break;
        case ('L'):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->ToggleNodeMaskBits(NodeMask::NODE_MASK_LIGHT_STATE);
            }
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_P):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->ToggleNodeMaskBits(NodeMask::NODE_MASK_ENV_MODEL);
            }
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_Right):
        {
            viewer_->setKeyRight(ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN);
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_Left):
        {
            viewer_->setKeyLeft(ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN);
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_Up):
        {
            viewer_->setKeyUp(ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN);
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_Down):
        {
            viewer_->setKeyDown(ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN);
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_Tab):
        case (osgGA::GUIEventAdapter::KEY_BackSpace):  // Also map backspace
        case (0xFE20):                                 // Cover left_shift+Tab on Linux
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                int step = 1;
                if (ea.getKey() == 0xFF08 || ea.getModKeyMask() & osgGA::GUIEventAdapter::MODKEY_LEFT_SHIFT)
                {
                    step = -1;
                }
                int idx = viewer_->currentCarInFocus_ + step;

                if ((idx < -1 && viewer_->environment_ != nullptr) || (idx == -1 && viewer_->environment_ == nullptr))
                {
                    if (viewer_->entities_.size() > 1)
                    {
                        // wrap to group of all entities
                        idx = static_cast<int>(viewer_->entities_.size());
                    }
                    else if (viewer_->entities_.size() > 0)
                    {
                        // wrap to first and single entities
                        idx = 0;
                    }
                    else
                    {
                        // fall back to NONE
                        idx = -1;
                    }
                }
                else if ((idx > static_cast<int>(viewer_->entities_.size())) ||
                         ((idx > static_cast<int>(viewer_->entities_.size() - 1) && (viewer_->entities_.size() < 2))))
                {
                    // wrap to NONE
                    idx = -1;
                }

                // handle resulting index
                if (idx == -1)
                {
                    if (viewer_->environment_ == nullptr)
                    {
                        if (viewer_->entities_.size() > 0)
                        {
                            // entity 0 exists, focus on that instead of environment
                            idx = 0;
                        }
                    }
                }

                // calculate distance only when moving focus from ALL or NONE to a single entity
                viewer_->SetVehicleInFocus(idx, (step == 1 && idx == 0) || (step == -1 && idx == viewer_->entities_.size() - 1));
            }
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_Comma):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                const int entity_mask = NodeMask::NODE_MASK_ENTITY_MODEL | NodeMask::NODE_MASK_ENTITY_BB | NodeMask::NODE_MASK_ENTITY_BB_FILLED;
                int       mask        = viewer_->GetNodeMaskBit(entity_mask);

                // Toggle order: 0: none, 1: model only, 2: bounding box, 3: model + bounding box, 4: filled bounding box
                switch (mask)
                {
                    case NodeMask::NODE_MASK_NONE:
                        mask = NodeMask::NODE_MASK_ENTITY_MODEL;
                        break;
                    case NodeMask::NODE_MASK_ENTITY_MODEL:
                        mask = NodeMask::NODE_MASK_ENTITY_BB;
                        break;
                    case NodeMask::NODE_MASK_ENTITY_BB:
                        mask = NodeMask::NODE_MASK_ENTITY_MODEL | NodeMask::NODE_MASK_ENTITY_BB;
                        break;
                    case (NodeMask::NODE_MASK_ENTITY_MODEL | NodeMask::NODE_MASK_ENTITY_BB):
                        mask = NodeMask::NODE_MASK_ENTITY_BB_FILLED;
                        break;
                    default:
                        mask = NodeMask::NODE_MASK_NONE;
                        break;
                }

                viewer_->SetNodeMaskBits(entity_mask, mask);
            }
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_Semicolon):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->ToggleNodeMaskBits(NodeMask::NODE_MASK_OBJ_OUTLINE);
            }
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_I):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                int mask = viewer_->GetNodeMaskBit(NodeMask::NODE_MASK_INFO | NodeMask::NODE_MASK_INFO_PER_OBJ) / NodeMask::NODE_MASK_INFO;

                // Toggle between modes: 0: none, 1: global info, 2: per object only, 3. both
                mask = ((mask + 1) % 4) * NodeMask::NODE_MASK_INFO;

                viewer_->SetNodeMaskBits(NodeMask::NODE_MASK_INFO | NodeMask::NODE_MASK_INFO_PER_OBJ, mask);
            }
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_J):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                int mask =
                    viewer_->GetNodeMaskBit(NodeMask::NODE_MASK_TRAIL_LINES | NodeMask::NODE_MASK_TRAIL_DOTS) / NodeMask::NODE_MASK_TRAIL_LINES;

                // Toggle between modes: 0: none, 1: lines only, 2: dots only, 3. lines and dots
                mask = ((mask + 1) % 4) * NodeMask::NODE_MASK_TRAIL_LINES;

                viewer_->SetNodeMaskBits(NodeMask::NODE_MASK_TRAIL_LINES | NodeMask::NODE_MASK_TRAIL_DOTS, mask);
            }
        }
        break;
        case ('r'):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->ToggleNodeMaskBits(NodeMask::NODE_MASK_OBJECT_SENSORS);
            }
        }
        break;
        case ('x'):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->CycleAxisIndicatorMode();
            }
        }
        break;
        case (osgGA::GUIEventAdapter::KEY_Escape):
        {
            if (ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN)
            {
                viewer_->SetQuitRequest(true);
            }
        }
        break;
    }

    // Send key event to registered callback subscribers
    if (ea.getKey() > 0)
    {
        for (size_t i = 0; i < viewer_->callback_.size(); i++)
        {
            KeyEvent ke = {ea.getKey(), ea.getModKeyMask(), ea.getEventType() & osgGA::GUIEventAdapter::KEYDOWN ? true : false};
            viewer_->callback_[i].func(&ke, viewer_->callback_[i].data);
        }
    }

    if (ea.getKey() == osgGA::GUIEventAdapter::KEY_Space)  // prevent OSG "view reset" action on space key
    {
        return true;
    }
    else
    {
        // forward all other key events to OSG
        return false;
    }
}
